//! The code a `robot!` block expands to.
//!
//! It names only paths under `::capek`, plus `::embassy_executor` for tasks,
//! and everything about a block comes from the block's lookup macro: its
//! builder, its field markers and the type it resolves to.

use super::parse::{Block, Part, Robot, Value};
use proc_macro2::TokenStream;
use quote::{format_ident, quote};
use syn::visit::Visit;
use syn::{Error, Expr, Ident, Result, Type, parse_quote};

/// A block flattened for generation: where it is bound, its type alias and
/// how it is built.
struct Flat<'a> {
    binding: Ident,
    alias: Ident,
    block: &'a Block,
    driver: bool,
}

/// Flattens `block` and its nested blocks, children first, so each is bound
/// before the block that takes it.
fn flatten<'a>(
    robot: &Ident,
    binding: Ident,
    block: &'a Block,
    driver: bool,
    out: &mut Vec<Flat<'a>>,
) -> Result<()> {
    for field in &block.fields {
        if let Value::Block(child) = &field.value {
            if driver {
                return Err(Error::new(child.span, "a driver block holds no blocks"));
            }
            let child_binding = format_ident!("{}_{}", binding, field.name);
            flatten(robot, child_binding, child, field.name == "driver", out)?;
        }
    }
    let alias = format_ident!("__capek_{}_{}", robot, binding);
    out.push(Flat {
        binding,
        alias,
        block,
        driver,
    });
    Ok(())
}

/// The resolved type of a flattened block: its fields with known types fill
/// their slots in the order written, against the platform's context.
fn type_of(flat: &Flat, aliases: &[(Ident, Ident)]) -> TokenStream {
    let path = &flat.block.path;
    let mut ty = quote!(#path!(Block));
    for field in &flat.block.fields {
        let name = &field.name;
        let field_ty = match &field.value {
            Value::Block(_) => {
                let child = format_ident!("{}_{}", flat.binding, name);
                let alias = &aliases
                    .iter()
                    .find(|(binding, _)| *binding == child)
                    .expect("children are flattened first")
                    .1;
                Some(quote!(#alias))
            }
            Value::Expr { ty: Some(ty), .. } => Some(quote!(#ty)),
            Value::Expr { ty: None, .. } => None,
        };
        if let Some(field_ty) = field_ty {
            ty = quote!(<#ty as ::capek::block::Fill<#path!(fields::#name), #field_ty>>::Out);
        }
    }
    quote!(<#ty as ::capek::block::Resolve<::capek::Ctx>>::Out)
}

/// The value given to a field's setter.
fn value_of(flat: &Flat, name: &Ident, value: &Value) -> TokenStream {
    match value {
        Value::Block(_) => {
            let child = format_ident!("{}_{}", flat.binding, name);
            quote!(#child)
        }
        Value::Expr { expr, .. } => quote!(#expr),
    }
}

/// The driver blocks as the setup macro takes them: `name = Type { .. }`.
fn driver_list(flats: &[Flat]) -> Vec<TokenStream> {
    flats
        .iter()
        .filter(|flat| flat.driver)
        .map(|flat| {
            let binding = &flat.binding;
            let path = &flat.block.path;
            let fields = flat.block.fields.iter().map(|field| {
                let name = &field.name;
                let value = value_of(flat, name, &field.value);
                quote!(#name: #value)
            });
            quote!(#binding = #path { #(#fields),* })
        })
        .collect()
}

/// The mutex names an expression mentions, so a sensor binds a writer for
/// each mutex its callbacks use.
fn mentioned(expr: &Expr, names: &[Ident]) -> Vec<Ident> {
    struct Finder<'a> {
        names: &'a [Ident],
        found: Vec<Ident>,
    }
    impl<'ast> Visit<'ast> for Finder<'_> {
        fn visit_ident(&mut self, ident: &'ast Ident) {
            if self.names.contains(ident) && !self.found.contains(ident) {
                self.found.push(ident.clone());
            }
        }
    }
    let mut finder = Finder {
        names,
        found: Vec::new(),
    };
    finder.visit_expr(expr);
    finder.found
}

/// The task running a part, snake case as functions are.
fn task_name(robot: &Ident, part: &Ident) -> Ident {
    format_ident!("__capek_{}_task_{}", robot.to_string().to_lowercase(), part)
}

/// The static holding a mutex.
fn mutex_static(name: &Ident) -> Ident {
    format_ident!("{}", name.to_string().to_uppercase())
}

pub fn generate(robot: Robot) -> Result<TokenStream> {
    let name = &robot.name;
    let topics = format_ident!("__capek_{}_topics", name);

    // Every block, children first, components then sensors.
    let mut flats = Vec::new();
    for part in robot.components.iter().chain(&robot.sensors) {
        flatten(name, part.name.clone(), &part.block, false, &mut flats)?;
    }
    let mut aliases: Vec<(Ident, Ident)> = Vec::new();
    let mut type_aliases = Vec::new();
    for flat in &flats {
        let ty = type_of(flat, &aliases);
        let alias = &flat.alias;
        type_aliases.push(quote! {
            #[allow(non_camel_case_types, clippy::type_complexity)]
            #[doc(hidden)]
            type #alias = #ty;
        });
        aliases.push((flat.binding.clone(), flat.alias.clone()));
    }
    let alias_of = |binding: &Ident| -> Ident {
        aliases
            .iter()
            .find(|(b, _)| b == binding)
            .expect("every part is flattened")
            .1
            .clone()
    };

    // The mutexes, each typed by the component it commands.
    let mut statics = Vec::new();
    let mut writer_fields = Vec::new();
    let mut writer_values = Vec::new();
    let mut mutex_types = Vec::new();
    for mutex in &robot.commands {
        let commanded = robot
            .components
            .iter()
            .find(|part| part.commands.as_ref() == Some(&mutex.name))
            .ok_or_else(|| {
                Error::new_spanned(&mutex.name, "no component takes `commands` from this mutex")
            })?;
        let component = alias_of(&commanded.name);
        let command = quote!(<#component as ::capek::block::Commanded>::Command);
        let (policy_ty, policy_value): (Type, TokenStream) = match &mutex.policy {
            Some((ty, value)) => (ty.clone(), quote!(#value)),
            None => (
                parse_quote!(::capek::command::policy::PerWriterHold),
                quote!(::capek::command::policy::PerWriterHold::new()),
            ),
        };
        let static_name = mutex_static(&mutex.name);
        let doc = format!("The `{}` command mutex.", mutex.name);
        statics.push(quote! {
            #[doc = #doc]
            pub static #static_name: ::capek::command::CommandMutex<#command, #policy_ty> =
                ::capek::command::CommandMutex::new(#policy_value);
        });
        let field = &mutex.name;
        let field_doc = format!("Commands the component on the `{}` mutex.", mutex.name);
        writer_fields.push(quote! {
            #[doc = #field_doc]
            pub #field: ::capek::command::Writer<'static, #command, #policy_ty>
        });
        writer_values.push(quote! {
            #field: #topics::#static_name.writer(::capek::command::WriterId::new(0))
        });
        mutex_types.push((mutex.name.clone(), command, policy_ty));
    }

    // Parts are built in `init`, children first; drivers by the setup macro.
    let drivers = driver_list(&flats);
    let reserved: Vec<&Ident> = robot.peripherals.iter().map(|(_, p)| p).collect();
    let interrupts = &robot.interrupts;
    let builds = flats.iter().filter(|flat| !flat.driver).map(|flat| {
        let binding = &flat.binding;
        let alias = &flat.alias;
        let path = &flat.block.path;
        let setters = flat.block.fields.iter().map(|field| {
            let field_name = &field.name;
            let value = value_of(flat, field_name, &field.value);
            quote!(.#field_name(#value))
        });
        quote! {
            let #binding: #alias = #path!(build)(<#path!(Block)>::new() #(#setters)*, &mut ctx);
        }
    });

    // One task per commanded component and per sensor.
    let mut tasks = Vec::new();
    let mut spawns = Vec::new();
    let mut owned_fields = Vec::new();
    let mut owned_values = Vec::new();
    for part in &robot.components {
        let binding = &part.name;
        let alias = alias_of(binding);
        match &part.commands {
            Some(mutex) => {
                let task = task_name(name, binding);
                let static_name = mutex_static(mutex);
                tasks.push(quote! {
                    #[::embassy_executor::task]
                    async fn #task(part: #alias) -> ! {
                        ::capek::service::Service::run(part, &#topics::#static_name).await
                    }
                });
                spawns.push(quote!(spawner.spawn(#task(#binding).unwrap());));
            }
            None => {
                let doc = format!("The `{binding}` component.");
                owned_fields.push(quote! {
                    #[doc = #doc]
                    pub #binding: #alias
                });
                owned_values.push(quote!(#binding));
            }
        }
    }
    let mutex_names: Vec<Ident> = robot.commands.iter().map(|m| m.name.clone()).collect();
    for (k, part) in robot.sensors.iter().enumerate() {
        tasks.push(sensor_task(
            name,
            &topics,
            part,
            k,
            &mutex_names,
            &mutex_types,
            &alias_of(&part.name),
        ));
        let task = task_name(name, &part.name);
        let binding = &part.name;
        spawns.push(quote!(spawner.spawn(#task(#binding).unwrap());));
    }

    let peripheral_fields = robot.peripherals.iter().map(|(field, peripheral)| {
        let doc = format!("The `{peripheral}` peripheral, for your own code.");
        quote! {
            #[doc = #doc]
            pub #field: ::capek::Peripheral<::capek::peripherals::#peripheral>
        }
    });
    let peripheral_values = robot
        .peripherals
        .iter()
        .map(|(field, peripheral)| quote!(#field: p.#peripheral));

    let topics_doc = format!("The command mutexes of `{name}`.");
    let struct_doc = "The robot declared by `robot!`: owned components, a writer per commanded component and raw peripherals.";
    Ok(quote! {
        #(#type_aliases)*

        #[doc = #topics_doc]
        #[doc(hidden)]
        #[allow(non_snake_case)]
        mod #topics {
            #[allow(unused_imports)]
            use super::*;
            #(#statics)*
        }

        ::capek::__setup! {
            items Irqs;
            drivers [#(#drivers),*];
            reserved [#(#reserved),*];
            interrupts { #interrupts }
        }

        #[doc = #struct_doc]
        pub struct #name {
            #(#writer_fields,)*
            #(#owned_fields,)*
            #(#peripheral_fields,)*
        }

        impl #name {
            /// Sets up the chip, builds every part, spawns the tasks and
            /// returns the robot. Called once by `#[capek::main]`.
            #[doc(hidden)]
            pub fn init(spawner: ::embassy_executor::Spawner) -> Self {
                ::capek::__setup! {
                    init p, ctx, Irqs;
                    drivers [#(#drivers),*];
                    reserved [#(#reserved),*];
                }
                #(#builds)*
                #(#spawns)*
                Self {
                    #(#writer_values,)*
                    #(#owned_values,)*
                    #(#peripheral_values,)*
                }
            }
        }

        #(#tasks)*
    })
}

/// A sensor's task: a writer for each mutex its callbacks use, the callbacks
/// as closures returning `()`, and its service run over its triggers.
fn sensor_task(
    robot: &Ident,
    topics: &Ident,
    part: &Part,
    k: usize,
    mutex_names: &[Ident],
    mutex_types: &[(Ident, TokenStream, Type)],
    alias: &Ident,
) -> TokenStream {
    let task = task_name(robot, &part.name);
    // The robot writes as 0; each sensor after it.
    let id = (k + 1) as u8;
    let mut used = Vec::new();
    for (_, action) in &part.on {
        for name in mentioned(action, mutex_names) {
            if !used.contains(&name) {
                used.push(name);
            }
        }
    }
    let writers = used.iter().map(|name| {
        let static_name = mutex_static(name);
        let (_, command, policy) = mutex_types
            .iter()
            .find(|(n, _, _)| n == name)
            .expect("every mutex has a type");
        quote! {
            let #name: ::capek::command::Writer<'static, #command, #policy> =
                #topics::#static_name.writer(::capek::command::WriterId::new(#id));
        }
    });
    let callbacks: Vec<Ident> = (0..part.on.len())
        .map(|i| format_ident!("on_{}", i))
        .collect();
    let closures = part
        .on
        .iter()
        .zip(&callbacks)
        .map(|((_, action), callback)| {
            quote! {
                let #callback = || {
                    #action;
                };
            }
        });
    let triggers = part
        .on
        .iter()
        .zip(&callbacks)
        .map(|((trigger, _), callback)| quote!((#trigger, &#callback as &dyn Fn())));
    let n = part.on.len();
    quote! {
        #[::embassy_executor::task]
        async fn #task(part: #alias) -> ! {
            #[allow(unused_imports)]
            use ::capek::trigger::Trigger::*;
            #(#writers)*
            #(#closures)*
            let on: [(::capek::trigger::Trigger<_>, &dyn Fn()); #n] = [#(#triggers),*];
            ::capek::service::Service::run(part, on).await
        }
    }
}
