//! The RP setup macro for capek.
//!
//! `robot!` knows no platform. It hands the driver blocks of a robot, the
//! peripherals the `peripherals` section takes and the `interrupts` section
//! to `::capek::__setup!`, which the facade re-exports from here. This macro
//! knows the RP chips: it allocates the PIO state machines and DMA channels
//! the drivers need, binds the interrupts of exactly those, initialises the
//! chip, gives the `RpCtx` exactly those, and builds each driver from its
//! block on its allocated resources. Running out is a compile error at the
//! driver that did not fit.

use proc_macro::TokenStream;
use proc_macro2::{Span, TokenStream as TokenStream2};
use quote::{format_ident, quote};
use syn::parse::{Parse, ParseStream};
use syn::punctuated::Punctuated;
use syn::{Error, Expr, ExprStruct, Ident, Member, Result, Token, Type, braced, bracketed};

/// Allocates and binds the PIO and DMA resources of a robot's drivers.
///
/// Called twice by `robot!` with the same drivers: once at module level as
/// `setup! { items Irqs; .. }`, which writes the firmware's single
/// `bind_interrupts!`, and once inside `init` as
/// `setup! { init p, ctx, Irqs; .. }`, which binds `p` to the chip's
/// peripherals, `ctx` to an `RpCtx` holding exactly the allocated resources,
/// and each driver's name to the driver built from its block:
///
/// ```ignore
/// setup! {
///     init p, ctx, Irqs;
///     drivers [
///         left = StepDir { step: p.PIN_6, dir: p.PIN_5, en: p.PIN_10 },
///         lift = StepDir { step: p.PIN_7, dir: p.PIN_8, pio: p.PIO1, sm: 3 },
///     ];
///     reserved [PIN_25, DMA_CH5];
///     interrupts { I2C0_IRQ => i2c::InterruptHandler<I2C0>; }
/// }
/// ```
///
/// `StepDir` and `FourWire`, under those names or as `PioStepDir` and
/// `PioFourWire`, each take one state machine and one DMA channel: the
/// `pio` and `sm` and the `dma` fields name them, and the next free ones are
/// taken otherwise, PIO0 first, skipping any named elsewhere or in
/// `reserved`. A driver of any other type takes only the resources its own
/// `pio`, `sm` and `dma` fields name, and keeps those fields.
#[proc_macro]
pub fn setup(input: TokenStream) -> TokenStream {
    let input = syn::parse_macro_input!(input as Setup);
    expand(input, CHIP)
        .unwrap_or_else(Error::into_compile_error)
        .into()
}

/// The resources of a chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Chip {
    blocks: u8,
    channels: u8,
}

const RP2040: Chip = Chip {
    blocks: 2,
    channels: 12,
};

const RP2350: Chip = Chip {
    blocks: 3,
    channels: 16,
};

/// The chip selected through capek-rp's feature.
const CHIP: Chip = if cfg!(feature = "rp2350") {
    RP2350
} else {
    RP2040
};

/// Which code the macro writes.
enum Mode {
    /// Module-level items: the `bind_interrupts!`.
    Items { irqs: Ident },
    /// Statements inside `init`: peripherals, context and drivers.
    Init { p: Ident, ctx: Ident, irqs: Ident },
}

/// A driver: the name it is bound to and its block.
struct Driver {
    name: Ident,
    block: ExprStruct,
}

/// One line of an interrupt binding.
struct Line {
    irq: Ident,
    handlers: Vec<Type>,
}

/// The macro's input.
struct Setup {
    mode: Mode,
    drivers: Vec<Driver>,
    reserved: Vec<Ident>,
    interrupts: Vec<Line>,
}

impl Parse for Setup {
    fn parse(input: ParseStream) -> Result<Self> {
        let keyword: Ident = input.parse()?;
        let mode = if keyword == "items" {
            let irqs = input.parse()?;
            Mode::Items { irqs }
        } else if keyword == "init" {
            let p = input.parse()?;
            input.parse::<Token![,]>()?;
            let ctx = input.parse()?;
            input.parse::<Token![,]>()?;
            let irqs = input.parse()?;
            Mode::Init { p, ctx, irqs }
        } else {
            return Err(Error::new_spanned(keyword, "expected `items` or `init`"));
        };
        input.parse::<Token![;]>()?;

        let mut drivers = Vec::new();
        let mut reserved = Vec::new();
        let mut interrupts = Vec::new();
        while !input.is_empty() {
            let section: Ident = input.parse()?;
            if section == "drivers" {
                let content;
                bracketed!(content in input);
                while !content.is_empty() {
                    let name = content.parse()?;
                    content.parse::<Token![=]>()?;
                    let block = content.parse()?;
                    drivers.push(Driver { name, block });
                    if !content.is_empty() {
                        content.parse::<Token![,]>()?;
                    }
                }
            } else if section == "reserved" {
                let content;
                bracketed!(content in input);
                reserved = Punctuated::<Ident, Token![,]>::parse_terminated(&content)?
                    .into_iter()
                    .collect();
            } else if section == "interrupts" {
                let content;
                braced!(content in input);
                while !content.is_empty() {
                    let irq = content.parse()?;
                    content.parse::<Token![=>]>()?;
                    let mut handlers = vec![content.parse()?];
                    while content.peek(Token![,]) {
                        content.parse::<Token![,]>()?;
                        handlers.push(content.parse()?);
                    }
                    content.parse::<Token![;]>()?;
                    interrupts.push(Line { irq, handlers });
                }
            } else {
                return Err(Error::new_spanned(
                    section,
                    "expected `drivers`, `reserved` or `interrupts`",
                ));
            }
            if input.peek(Token![;]) {
                input.parse::<Token![;]>()?;
            }
        }
        Ok(Setup {
            mode,
            drivers,
            reserved,
            interrupts,
        })
    }
}

/// What one driver asks for.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Request {
    /// One of this crate's PIO drivers, which takes a state machine and a DMA
    /// channel.
    platform: bool,
    /// The `pio` field: a block.
    block: Option<u8>,
    /// The `sm` field: a state machine of `block`, or of PIO0.
    sm: Option<u8>,
    /// The `dma` field: a channel.
    dma: Option<u8>,
}

/// What one driver got: a state machine and a DMA channel, if it needs them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Grant {
    sm: Option<(u8, u8)>,
    dma: Option<u8>,
}

/// Allocates `requests` in order on `chip`, skipping the blocks and channels
/// in `reserved`. An error names the request it failed on.
fn allocate(
    chip: Chip,
    requests: &[Request],
    reserved_blocks: &[u8],
    reserved_channels: &[u8],
) -> std::result::Result<Vec<Grant>, (usize, String)> {
    let mut sms = vec![[false; 4]; usize::from(chip.blocks)];
    let mut channels = vec![false; usize::from(chip.channels)];
    for &block in reserved_blocks {
        if let Some(sms) = sms.get_mut(usize::from(block)) {
            *sms = [true; 4];
        }
    }
    for &channel in reserved_channels {
        if let Some(channel) = channels.get_mut(usize::from(channel)) {
            *channel = true;
        }
    }

    let mut grants = vec![Grant::default(); requests.len()];
    // Named resources first, so the next free ones skip them.
    for (i, request) in requests.iter().enumerate() {
        if let Some(sm) = request.sm {
            let block = request.block.unwrap_or(0);
            if block >= chip.blocks || sm >= 4 {
                return Err((i, format!("PIO{block} state machine {sm} does not exist")));
            }
            let taken = &mut sms[usize::from(block)][usize::from(sm)];
            if *taken {
                return Err((i, format!("PIO{block} state machine {sm} is already taken")));
            }
            *taken = true;
            grants[i].sm = Some((block, sm));
        }
        if let Some(channel) = request.dma {
            if channel >= chip.channels {
                return Err((i, format!("DMA_CH{channel} does not exist")));
            }
            let taken = &mut channels[usize::from(channel)];
            if *taken {
                return Err((i, format!("DMA_CH{channel} is already taken")));
            }
            *taken = true;
            grants[i].dma = Some(channel);
        }
    }
    for (i, request) in requests.iter().enumerate() {
        if !request.platform {
            continue;
        }
        if grants[i].sm.is_none() {
            let blocks = match request.block {
                Some(block) => block..block + 1,
                None => 0..chip.blocks,
            };
            let free = blocks
                .flat_map(|b| (0..4).map(move |s| (b, s)))
                .find(|&(b, s)| {
                    sms.get(usize::from(b))
                        .is_some_and(|sms| !sms[usize::from(s)])
                });
            let Some((block, sm)) = free else {
                return Err((i, "no PIO state machine left for this driver".into()));
            };
            sms[usize::from(block)][usize::from(sm)] = true;
            grants[i].sm = Some((block, sm));
        }
        if grants[i].dma.is_none() {
            let Some(channel) = channels.iter().position(|taken| !taken) else {
                return Err((i, "no DMA channel left for this driver".into()));
            };
            channels[channel] = true;
            grants[i].dma = Some(channel as u8);
        }
    }
    Ok(grants)
}

/// Whether a block's type is one of this crate's PIO drivers.
fn is_platform_driver(block: &ExprStruct) -> bool {
    block.path.segments.last().is_some_and(|segment| {
        matches!(
            segment.ident.to_string().as_str(),
            "StepDir" | "FourWire" | "PioStepDir" | "PioFourWire"
        )
    })
}

/// The identifier a field value names, as `PIO1` in `p.PIO1` or `PIO1`.
fn named(expr: &Expr) -> Option<String> {
    match expr {
        Expr::Field(field) => match &field.member {
            Member::Named(ident) => Some(ident.to_string()),
            Member::Unnamed(_) => None,
        },
        Expr::Path(path) => path.path.get_ident().map(Ident::to_string),
        _ => None,
    }
}

/// The number after `prefix` in a peripheral's name, as 3 for `DMA_CH3`.
fn number(name: &str, prefix: &str) -> Option<u8> {
    name.strip_prefix(prefix)?.parse().ok()
}

/// Reads a driver's `pio`, `sm` and `dma` fields.
fn request(block: &ExprStruct) -> Result<Request> {
    let mut request = Request {
        platform: is_platform_driver(block),
        ..Request::default()
    };
    for field in &block.fields {
        let Member::Named(name) = &field.member else {
            continue;
        };
        let value = &field.expr;
        if name == "pio" {
            request.block = Some(named(value).and_then(|n| number(&n, "PIO")).ok_or_else(
                || Error::new_spanned(value, "expected a PIO block, such as `PIO1`"),
            )?);
        } else if name == "sm" {
            let Expr::Lit(syn::ExprLit {
                lit: syn::Lit::Int(int),
                ..
            }) = value
            else {
                return Err(Error::new_spanned(
                    value,
                    "expected a state machine number, 0 to 3",
                ));
            };
            request.sm = Some(int.base10_parse()?);
        } else if name == "dma" {
            request.dma = Some(named(value).and_then(|n| number(&n, "DMA_CH")).ok_or_else(
                || Error::new_spanned(value, "expected a DMA channel, such as `DMA_CH1`"),
            )?);
        }
    }
    Ok(request)
}

fn expand(setup: Setup, chip: Chip) -> Result<TokenStream2> {
    let requests = setup
        .drivers
        .iter()
        .map(|driver| request(&driver.block))
        .collect::<Result<Vec<_>>>()?;
    let reserved: Vec<String> = setup.reserved.iter().map(Ident::to_string).collect();
    let reserved_blocks: Vec<u8> = reserved.iter().filter_map(|n| number(n, "PIO")).collect();
    let reserved_channels: Vec<u8> = reserved
        .iter()
        .filter_map(|n| number(n, "DMA_CH"))
        .collect();
    let grants = allocate(chip, &requests, &reserved_blocks, &reserved_channels)
        .map_err(|(i, message)| Error::new_spanned(&setup.drivers[i].block, message))?;

    // Only the platform drivers' resources go to the context.
    let mut blocks = Vec::new();
    let mut channels = Vec::new();
    for (grant, request) in grants.iter().zip(&requests) {
        if !request.platform {
            continue;
        }
        if let Some((block, _)) = grant.sm
            && !blocks.contains(&block)
        {
            blocks.push(block);
        }
        if let Some(channel) = grant.dma {
            channels.push(channel);
        }
    }
    blocks.sort_unstable();
    channels.sort_unstable();

    let rp = quote!(::capek::rp);
    let hal = quote!(#rp::embassy_rp);
    match setup.mode {
        Mode::Items { irqs } => {
            let mut lines: Vec<(Ident, Vec<TokenStream2>)> = Vec::new();
            for &block in &blocks {
                let irq = format_ident!("PIO{}_IRQ_0", block);
                let pio = format_ident!("PIO{}", block);
                lines.push((
                    irq,
                    vec![quote!(#hal::pio::InterruptHandler<#hal::peripherals::#pio>)],
                ));
            }
            if !channels.is_empty() {
                let handlers = channels
                    .iter()
                    .map(|&n| {
                        let ch = format_ident!("DMA_CH{}", n);
                        quote!(#hal::dma::InterruptHandler<#hal::peripherals::#ch>)
                    })
                    .collect();
                lines.push((Ident::new("DMA_IRQ_0", Span::call_site()), handlers));
            }
            // The user's lines, merged into capek's when they share one.
            for line in setup.interrupts {
                let handlers = line.handlers.iter().map(|h| quote!(#h));
                match lines.iter_mut().find(|(irq, _)| *irq == line.irq) {
                    Some((_, existing)) => existing.extend(handlers),
                    None => lines.push((line.irq, handlers.collect())),
                }
            }
            let lines = lines
                .iter()
                .map(|(irq, handlers)| quote!(#irq => #(#handlers),*;));
            Ok(quote! {
                #hal::bind_interrupts!(pub struct #irqs {
                    #(#lines)*
                });
            })
        }
        Mode::Init { p, ctx, irqs } => {
            let pios = blocks.iter().map(|&block| {
                let method = format_ident!("pio{}", block);
                let pio = format_ident!("PIO{}", block);
                quote!(.#method(#p.#pio, #irqs))
            });
            let dmas = channels.iter().map(|&n| {
                let ch = format_ident!("DMA_CH{}", n);
                quote!(.dma(#p.#ch, #irqs))
            });
            let drivers = setup.drivers.iter().zip(grants.iter().zip(&requests)).map(
                |(driver, (grant, request))| {
                    let name = &driver.name;
                    let path = &driver.block.path;
                    let setters = driver.block.fields.iter().filter_map(|field| {
                        let Member::Named(field_name) = &field.member else {
                            return None;
                        };
                        let resource =
                            field_name == "pio" || field_name == "sm" || field_name == "dma";
                        if request.platform && resource {
                            return None;
                        }
                        let value = &field.expr;
                        Some(quote!(.#field_name(#value)))
                    });
                    let granted = request.platform.then(|| {
                        let (block, sm) = grant.sm.expect("a platform driver gets a state machine");
                        let block = format_ident!("Pio{}", block);
                        let dma = grant.dma.expect("a platform driver gets a DMA channel");
                        quote!(.sm((#rp::ctx::PioBlock::#block, #sm)).dma(#dma))
                    });
                    quote! {
                        let #name = #path!(build)(
                            <#path!(Block)>::new() #(#setters)* #granted,
                            &mut #ctx,
                        );
                    }
                },
            );
            Ok(quote! {
                let #p = #hal::init(::core::default::Default::default());
                let mut #ctx = #rp::RpCtx::new() #(#pios)* #(#dmas)*;
                #(#drivers)*
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn platform() -> Request {
        Request {
            platform: true,
            ..Request::default()
        }
    }

    #[test]
    fn platform_drivers_take_the_next_free_resources_in_order() {
        let grants = allocate(RP2040, &[platform(), platform()], &[], &[]).unwrap();
        assert_eq!(grants[0].sm, Some((0, 0)));
        assert_eq!(grants[0].dma, Some(0));
        assert_eq!(grants[1].sm, Some((0, 1)));
        assert_eq!(grants[1].dma, Some(1));
    }

    #[test]
    fn named_and_reserved_resources_are_skipped() {
        let named = Request {
            block: Some(0),
            sm: Some(0),
            dma: Some(0),
            ..platform()
        };
        // The second driver comes later but named PIO0 0 and DMA_CH0, so the
        // first takes the next ones; DMA_CH1 is the user's.
        let grants = allocate(RP2040, &[platform(), named], &[], &[1]).unwrap();
        assert_eq!(grants[0].sm, Some((0, 1)));
        assert_eq!(grants[0].dma, Some(2));
        assert_eq!(grants[1].sm, Some((0, 0)));
        assert_eq!(grants[1].dma, Some(0));
    }

    #[test]
    fn a_reserved_block_moves_drivers_to_the_next_one() {
        let grants = allocate(RP2040, &[platform()], &[0], &[]).unwrap();
        assert_eq!(grants[0].sm, Some((1, 0)));
    }

    #[test]
    fn running_out_names_the_driver_that_did_not_fit() {
        let requests = vec![platform(); 9];
        let (i, message) = allocate(RP2040, &requests, &[], &[]).unwrap_err();
        assert_eq!(i, 8);
        assert!(message.contains("state machine"));
        // The RP2350's third block fits it.
        assert!(allocate(RP2350, &requests, &[], &[]).is_ok());
    }

    #[test]
    fn a_resource_named_twice_is_an_error() {
        let named = Request {
            dma: Some(3),
            ..Request::default()
        };
        let (i, message) = allocate(RP2040, &[named.clone(), named], &[], &[]).unwrap_err();
        assert_eq!(i, 1);
        assert!(message.contains("DMA_CH3 is already taken"));
    }

    #[test]
    fn other_drivers_take_only_what_they_name() {
        let custom = Request {
            dma: Some(4),
            ..Request::default()
        };
        let grants = allocate(RP2040, &[custom, platform()], &[], &[]).unwrap();
        assert_eq!(
            grants[0],
            Grant {
                sm: None,
                dma: Some(4)
            }
        );
        assert_eq!(grants[1].dma, Some(0));
    }

    #[test]
    fn init_builds_platform_drivers_on_their_grants_and_binds_only_those() {
        let setup: Setup = syn::parse_quote! {
            init p, ctx, Irqs;
            drivers [
                left = StepDir { step: p.PIN_6, dir: p.PIN_5, en: p.PIN_10 },
                lift = StepDir { step: p.PIN_7, dir: p.PIN_8, pio: p.PIO1, sm: 3 },
            ];
        };
        let code = expand(setup, RP2040).unwrap().to_string();
        assert!(code.contains(". pio0 (p . PIO0 , Irqs)"));
        assert!(code.contains(". pio1 (p . PIO1 , Irqs)"));
        assert!(code.contains(". dma (p . DMA_CH1 , Irqs)"));
        assert!(!code.contains("DMA_CH2"));
        assert!(code.contains("PioBlock :: Pio1 , 3u8"));
        // The resource fields are the macro's, not the driver's.
        assert!(!code.contains(". sm (3"));
        assert!(!code.contains(". pio (p . PIO1)"));
    }

    #[test]
    fn items_merge_the_users_lines_into_capeks() {
        let setup: Setup = syn::parse_quote! {
            items Irqs;
            drivers [left = StepDir { step: p.PIN_6, dir: p.PIN_5 }];
            reserved [DMA_CH5];
            interrupts {
                DMA_IRQ_0 => dma::InterruptHandler<DMA_CH5>;
                I2C0_IRQ => i2c::InterruptHandler<I2C0>;
            }
        };
        let code = expand(setup, RP2040).unwrap().to_string();
        assert_eq!(code.matches("DMA_IRQ_0").count(), 1);
        assert!(code.contains("DMA_CH0 > , dma :: InterruptHandler < DMA_CH5 >"));
        assert!(code.contains("I2C0_IRQ"));
        assert!(!code.contains("PIO1_IRQ_0"));
    }
}
