//! The syntax of a `robot!` block.
//!
//! It reads only shapes: a `Type { .. }` value is a block, an all-caps
//! identifier is a peripheral, `Type = expr` is an expression with its type,
//! and anything else is an expression. It knows no component and no
//! platform.

use proc_macro2::{Span, TokenStream};
use syn::parse::discouraged::Speculative;
use syn::parse::{Parse, ParseStream};
use syn::visit_mut::VisitMut;
use syn::{Error, Expr, Ident, Path, Result, Token, Type, braced, parse_quote};

/// A whole `robot!` block.
pub struct Robot {
    /// The robot struct's name.
    pub name: Ident,
    /// The command mutexes.
    pub commands: Vec<CommandMutex>,
    /// The components, owned or commanded.
    pub components: Vec<Part>,
    /// The sensors.
    pub sensors: Vec<Part>,
    /// Raw peripherals handed to user code, by field name.
    pub peripherals: Vec<(Ident, Ident)>,
    /// The `interrupts` section's lines, passed on unchanged.
    pub interrupts: TokenStream,
}

/// A command mutex from the `commands` section.
pub struct CommandMutex {
    pub name: Ident,
    /// The command type as written, for readers and the link.
    pub command: Type,
    /// The policy type and its value; `PerWriterHold` when not given.
    pub policy: Option<(Type, Expr)>,
}

/// A named top-level component or sensor.
pub struct Part {
    pub name: Ident,
    pub block: Block,
    /// `commands: <mutex>`, which makes a component commanded.
    pub commands: Option<Ident>,
    /// A sensor's `on` triggers and the callbacks they fire.
    pub on: Vec<(Expr, Expr)>,
}

/// A `Type { .. }` block.
pub struct Block {
    pub path: Path,
    pub fields: Vec<Field>,
    pub span: Span,
}

/// One field of a block.
pub struct Field {
    pub name: Ident,
    pub value: Value,
}

/// What a field holds.
// A few per block, alive only while the macro runs, so size does not matter.
#[allow(clippy::large_enum_variant)]
pub enum Value {
    /// A nested block.
    Block(Block),
    /// An expression, with its type when written as `Type = expr` or when it
    /// is a single peripheral or a tuple of them.
    Expr { expr: Expr, ty: Option<Type> },
}

/// Whether `ident` names a peripheral: all caps, digits and underscores, with
/// at least one letter, such as `PIN_6` or `DMA_CH1`.
pub fn is_peripheral(ident: &Ident) -> bool {
    let name = ident.to_string();
    name.chars().any(|c| c.is_ascii_uppercase())
        && name
            .chars()
            .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
}

/// The peripheral a path names, if it is a single all-caps identifier.
fn peripheral(expr: &Expr) -> Option<Ident> {
    match expr {
        Expr::Path(path) if path.qself.is_none() => {
            path.path.get_ident().filter(|i| is_peripheral(i)).cloned()
        }
        _ => None,
    }
}

/// The type of a peripheral, or of a tuple of them, as the facade names it.
fn peripheral_type(expr: &Expr) -> Option<Type> {
    if let Some(name) = peripheral(expr) {
        return Some(parse_quote!(::capek::Peripheral<::capek::peripherals::#name>));
    }
    if let Expr::Tuple(tuple) = expr {
        let types = tuple
            .elems
            .iter()
            .map(peripheral_type)
            .collect::<Option<Vec<_>>>()?;
        return Some(parse_quote!((#(#types,)*)));
    }
    None
}

/// Rewrites every peripheral in an expression to `p.NAME`.
struct Peripherals;

impl VisitMut for Peripherals {
    fn visit_expr_mut(&mut self, expr: &mut Expr) {
        if let Some(name) = peripheral(expr) {
            *expr = parse_quote!(p.#name);
            return;
        }
        syn::visit_mut::visit_expr_mut(self, expr);
    }
}

/// Parses a field's value: `Type { .. }`, `Type = expr`, or an expression.
fn parse_value(input: ParseStream) -> Result<Value> {
    // A block: a path followed by braces.
    let fork = input.fork();
    if fork.parse::<Path>().is_ok() && fork.peek(syn::token::Brace) {
        return Ok(Value::Block(input.parse()?));
    }
    // An expression with its type: `Type = expr`.
    let fork = input.fork();
    if fork.parse::<Type>().is_ok() && fork.peek(Token![=]) && !fork.peek(Token![==]) {
        let ty: Type = input.parse()?;
        input.parse::<Token![=]>()?;
        let mut expr: Expr = input.parse()?;
        Peripherals.visit_expr_mut(&mut expr);
        return Ok(Value::Expr { expr, ty: Some(ty) });
    }
    let fork = input.fork();
    let mut expr: Expr = fork.parse()?;
    input.advance_to(&fork);
    let ty = peripheral_type(&expr);
    Peripherals.visit_expr_mut(&mut expr);
    Ok(Value::Expr { expr, ty })
}

impl Parse for Block {
    fn parse(input: ParseStream) -> Result<Self> {
        let path: Path = input.parse()?;
        let span = path
            .segments
            .last()
            .map_or(Span::call_site(), |s| s.ident.span());
        let content;
        braced!(content in input);
        let mut fields = Vec::new();
        while !content.is_empty() {
            let name: Ident = content.parse()?;
            content.parse::<Token![:]>()?;
            let value = parse_value(&content)?;
            fields.push(Field { name, value });
            if !content.is_empty() {
                content.parse::<Token![,]>()?;
            }
        }
        Ok(Block { path, fields, span })
    }
}

/// Parses a top-level part, taking `commands:` and `on:` out of its fields.
fn parse_part(input: ParseStream) -> Result<Part> {
    let name: Ident = input.parse()?;
    input.parse::<Token![:]>()?;
    let path: Path = input.parse()?;
    let span = path
        .segments
        .last()
        .map_or(Span::call_site(), |s| s.ident.span());
    let content;
    braced!(content in input);
    let mut fields = Vec::new();
    let mut commands = None;
    let mut on = Vec::new();
    while !content.is_empty() {
        let field: Ident = content.parse()?;
        content.parse::<Token![:]>()?;
        if field == "commands" {
            commands = Some(content.parse()?);
        } else if field == "on" {
            let triggers;
            braced!(triggers in content);
            while !triggers.is_empty() {
                let trigger: Expr = triggers.parse()?;
                triggers.parse::<Token![=>]>()?;
                let action: Expr = triggers.parse()?;
                on.push((trigger, action));
                if !triggers.is_empty() {
                    triggers.parse::<Token![,]>()?;
                }
            }
        } else {
            let value = parse_value(&content)?;
            fields.push(Field { name: field, value });
        }
        if !content.is_empty() {
            content.parse::<Token![,]>()?;
        }
    }
    Ok(Part {
        name,
        block: Block { path, fields, span },
        commands,
        on,
    })
}

/// Parses the entries of a braced section with `entry`.
fn section<T>(input: ParseStream, entry: fn(ParseStream) -> Result<T>) -> Result<Vec<T>> {
    let content;
    braced!(content in input);
    let mut entries = Vec::new();
    while !content.is_empty() {
        entries.push(entry(&content)?);
        if !content.is_empty() {
            content.parse::<Token![,]>()?;
        }
    }
    Ok(entries)
}

/// Parses a command mutex: `name: Type`, optionally `{ policy: .. }`.
fn parse_command(input: ParseStream) -> Result<CommandMutex> {
    let name: Ident = input.parse()?;
    input.parse::<Token![:]>()?;
    let command: Type = input.parse()?;
    let mut policy = None;
    if input.peek(syn::token::Brace) {
        let content;
        braced!(content in input);
        while !content.is_empty() {
            let key: Ident = content.parse()?;
            if key != "policy" {
                return Err(Error::new_spanned(
                    key,
                    "a command mutex takes only `policy`",
                ));
            }
            content.parse::<Token![:]>()?;
            let ty: Type = content.parse()?;
            let value = if content.peek(Token![=]) {
                content.parse::<Token![=]>()?;
                content.parse()?
            } else {
                parse_quote!(<#ty>::new())
            };
            policy = Some((ty, value));
            if !content.is_empty() {
                content.parse::<Token![,]>()?;
            }
        }
    }
    Ok(CommandMutex {
        name,
        command,
        policy,
    })
}

/// Parses a raw peripheral: `name: PERIPHERAL`.
fn parse_peripheral(input: ParseStream) -> Result<(Ident, Ident)> {
    let name: Ident = input.parse()?;
    input.parse::<Token![:]>()?;
    let peripheral: Ident = input.parse()?;
    if !is_peripheral(&peripheral) {
        return Err(Error::new_spanned(
            peripheral,
            "expected a peripheral, such as `PIN_25`",
        ));
    }
    Ok((name, peripheral))
}

impl Parse for Robot {
    fn parse(input: ParseStream) -> Result<Self> {
        let mut name = None;
        let mut commands = Vec::new();
        let mut components = Vec::new();
        let mut sensors = Vec::new();
        let mut peripherals = Vec::new();
        let mut interrupts = TokenStream::new();
        while !input.is_empty() {
            let key: Ident = input.parse()?;
            match key.to_string().as_str() {
                "name" => {
                    input.parse::<Token![:]>()?;
                    name = Some(input.parse()?);
                }
                "commands" => commands = section(input, parse_command)?,
                "components" => components = section(input, parse_part)?,
                "sensors" => sensors = section(input, parse_part)?,
                "peripherals" => peripherals = section(input, parse_peripheral)?,
                "interrupts" => {
                    let content;
                    braced!(content in input);
                    interrupts = content.parse()?;
                }
                "link" => {
                    return Err(Error::new_spanned(key, "the link arrives in M5"));
                }
                _ => {
                    return Err(Error::new_spanned(
                        key,
                        "expected `name`, `commands`, `components`, `sensors`, `peripherals` or `interrupts`",
                    ));
                }
            }
            if input.peek(Token![,]) {
                input.parse::<Token![,]>()?;
            }
        }
        let name =
            name.ok_or_else(|| Error::new(Span::call_site(), "robot! needs `name: Type`"))?;
        for part in &sensors {
            if let Some(commands) = &part.commands {
                return Err(Error::new_spanned(
                    commands,
                    "a sensor writes to mutexes from its `on` callbacks and takes no `commands`",
                ));
            }
        }
        for part in &components {
            if let Some(trigger) = part.on.first() {
                return Err(Error::new_spanned(
                    &trigger.0,
                    "only a sensor has `on` triggers",
                ));
            }
            if let Some(mutex) = &part.commands
                && !commands.iter().any(|c: &CommandMutex| c.name == *mutex)
            {
                return Err(Error::new_spanned(
                    mutex,
                    "no command mutex of this name in `commands`",
                ));
            }
        }
        Ok(Robot {
            name,
            commands,
            components,
            sensors,
            peripherals,
            interrupts,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use quote::ToTokens;

    fn tokens(value: &impl ToTokens) -> String {
        value.to_token_stream().to_string()
    }

    fn robot() -> Robot {
        syn::parse_quote! {
            name: Ninja,
            commands {
                drive: DriveCommand,
                lift: LiftCommand { policy: LastWins },
            }
            components {
                drivetrain: Drivetrain {
                    commands: drive,
                    left: Stepper {
                        steps_per_rev: 400,
                        driver: StepDir { step: PIN_6, dir: PIN_5, en: PIN_10 },
                    },
                    profile: SCurve { max_speed: 400.mm_per_s() },
                    geometry: Differential::new(56.mm(), 159.mm()),
                },
                conveyor: Stepper {
                    driver: FourWire { coils: (PIN_2, PIN_3, PIN_4, PIN_5), mode: Mode::HalfStep },
                },
            }
            sensors {
                proximity: Proximity {
                    sensor: Hcsr04 { trig: PIN_21, echo: PIN_19 },
                    filter: Ema = Ema::new(0.2),
                    on: {
                        Below(60.mm()) => drive.send(DriveCommand::Stop),
                        Above(80.mm()) => drive.send(DriveCommand::Start),
                    },
                },
            }
            peripherals {
                led: PIN_25,
            }
            interrupts {
                I2C0_IRQ => i2c::InterruptHandler<I2C0>;
            }
        }
    }

    #[test]
    fn sections_parse_into_their_parts() {
        let robot = robot();
        assert_eq!(robot.name, "Ninja");
        assert_eq!(robot.commands.len(), 2);
        assert!(robot.commands[0].policy.is_none());
        let (ty, value) = robot.commands[1].policy.as_ref().unwrap();
        assert_eq!(tokens(ty), "LastWins");
        assert_eq!(tokens(value), "< LastWins > :: new ()");
        assert_eq!(robot.components.len(), 2);
        assert_eq!(robot.components[0].commands.as_ref().unwrap(), "drive");
        assert_eq!(robot.sensors[0].on.len(), 2);
        assert_eq!(robot.peripherals[0].0, "led");
        assert!(tokens(&robot.interrupts).contains("I2C0_IRQ"));
    }

    #[test]
    fn blocks_nest_and_peripherals_become_moves_with_their_types() {
        let robot = robot();
        let drivetrain = &robot.components[0].block;
        let Value::Block(left) = &drivetrain.fields[0].value else {
            panic!("left is a block");
        };
        let Value::Block(driver) = &left.fields[1].value else {
            panic!("driver is a block");
        };
        assert_eq!(tokens(&driver.path), "StepDir");
        let Value::Expr { expr, ty } = &driver.fields[0].value else {
            panic!("step is an expression");
        };
        assert_eq!(tokens(expr), "p . PIN_6");
        assert_eq!(
            tokens(ty.as_ref().unwrap()),
            ":: capek :: Peripheral < :: capek :: peripherals :: PIN_6 >"
        );
    }

    #[test]
    fn a_tuple_of_peripherals_has_a_tuple_type() {
        let robot = robot();
        let Value::Block(driver) = &robot.components[1].block.fields[0].value else {
            panic!("driver is a block");
        };
        let Value::Expr { expr, ty } = &driver.fields[0].value else {
            panic!("coils is an expression");
        };
        assert_eq!(
            tokens(expr),
            "(p . PIN_2 , p . PIN_3 , p . PIN_4 , p . PIN_5)"
        );
        assert!(tokens(ty.as_ref().unwrap()).starts_with("(:: capek :: Peripheral"));
        // A plain expression has no type, and a path with segments is no
        // peripheral.
        let Value::Expr { expr, ty } = &driver.fields[1].value else {
            panic!("mode is an expression");
        };
        assert_eq!(tokens(expr), "Mode :: HalfStep");
        assert!(ty.is_none());
    }

    #[test]
    fn an_expression_may_name_its_type() {
        let robot = robot();
        let Value::Expr { expr, ty } = &robot.sensors[0].block.fields[1].value else {
            panic!("filter is an expression");
        };
        assert_eq!(tokens(expr), "Ema :: new (0.2)");
        assert_eq!(tokens(ty.as_ref().unwrap()), "Ema");
    }

    #[test]
    fn a_component_on_an_unknown_mutex_is_an_error() {
        let error = syn::parse2::<Robot>(quote::quote! {
            name: R,
            components { d: Drivetrain { commands: steer } }
        })
        .err()
        .unwrap();
        assert!(error.to_string().contains("no command mutex"));
    }
}
