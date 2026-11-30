//! `#[capek::block]`: the builder and type map of a type used as a block.

use proc_macro2::TokenStream;
use quote::{format_ident, quote};
use std::collections::HashSet;
use syn::ext::IdentExt;
use syn::parse::discouraged::Speculative;
use syn::parse::{Parse, ParseStream};
use syn::visit::Visit;
use syn::visit_mut::VisitMut;
use syn::{
    Attribute, Error, Expr, FnArg, GenericParam, Generics, Ident, ImplItem, ItemImpl, LitStr, Pat,
    Path, Result, Token, Type, parse_quote,
};

/// The attribute's arguments: `at = path`, the public module the type is
/// reached through, starting with `crate`, and `crate = path`, the crate whose
/// `block` module the generated code names, `::capek` unless given.
struct Args {
    at: Path,
    krate: Path,
}

impl Parse for Args {
    fn parse(input: ParseStream) -> Result<Self> {
        let mut at = None;
        let mut krate = None;
        while !input.is_empty() {
            if input.peek(Token![crate]) {
                input.parse::<Token![crate]>()?;
                input.parse::<Token![=]>()?;
                krate = Some(input.call(Path::parse_mod_style)?);
            } else {
                let key: Ident = input.parse()?;
                if key != "at" {
                    return Err(Error::new_spanned(key, "expected `at` or `crate`"));
                }
                input.parse::<Token![=]>()?;
                let path = input.call(Path::parse_mod_style)?;
                if path.leading_colon.is_some() || path.segments[0].ident != "crate" {
                    return Err(Error::new_spanned(
                        path,
                        "`at` is a path from this crate's root, starting with `crate`",
                    ));
                }
                at = Some(path);
            }
            if !input.is_empty() {
                input.parse::<Token![,]>()?;
            }
        }
        let at = at.ok_or_else(|| {
            Error::new(
                input.span(),
                "#[capek::block] needs `at = crate::path::to::module`, the public module of the type",
            )
        })?;
        Ok(Args {
            at,
            krate: krate.unwrap_or_else(|| parse_quote!(::capek)),
        })
    }
}

/// How a field fills its slot.
// A few per block, alive only while the macro runs, so size does not matter.
#[allow(clippy::large_enum_variant)]
enum Kind {
    /// Its type names a generic parameter, so a value or a declared default
    /// gives the type.
    Generic { default: Option<(Type, Expr)> },
    /// Its type is concrete and known even while it is unset.
    Concrete { default: Option<Expr>, into: bool },
    /// An `Option` of a concrete type: `None` while unset.
    Optional { inner: Type, into: bool },
}

/// One parameter of the block function other than `ctx`.
struct Field {
    name: Ident,
    ty: Type,
    kind: Kind,
}

/// Expands `#[capek::block]` on `item`, an impl block holding the block
/// function.
pub fn expand(attr: TokenStream, item: TokenStream) -> Result<TokenStream> {
    let Args { at, krate } = syn::parse2(attr)?;
    let mut imp: ItemImpl = syn::parse2(item)?;
    if imp.trait_.is_some() {
        return Err(Error::new_spanned(
            &imp,
            "#[capek::block] goes on an inherent impl block",
        ));
    }
    let [ImplItem::Fn(f)] = imp.items.as_mut_slice() else {
        return Err(Error::new_spanned(
            &imp.self_ty,
            "#[capek::block] needs an impl block holding exactly one function, the block function",
        ));
    };
    let name = type_name(&imp.self_ty)?;

    let generic_idents = generic_idents(&imp.generics, &f.sig.generics);
    let mut fields = Vec::new();
    let mut ctx_ty = None;
    let mut args = Vec::new();
    for input in &mut f.sig.inputs {
        let FnArg::Typed(param) = input else {
            return Err(Error::new_spanned(
                input,
                "the block function takes no `self`",
            ));
        };
        let Pat::Ident(pat) = &*param.pat else {
            return Err(Error::new_spanned(
                &param.pat,
                "a block function parameter must be a plain name, the field's name",
            ));
        };
        let ident = pat.ident.clone();
        let (default, into) = take_attrs(&mut param.attrs)?;
        if ident == "ctx" {
            let Type::Reference(reference) = &*param.ty else {
                return Err(Error::new_spanned(
                    &param.ty,
                    "`ctx` must be a `&mut` reference to the context",
                ));
            };
            if reference.mutability.is_none() {
                return Err(Error::new_spanned(
                    reference,
                    "`ctx` must be a `&mut` reference",
                ));
            }
            ctx_ty = Some((*reference.elem).clone());
            args.push(quote!(ctx));
            continue;
        }
        if has_impl_trait(&param.ty) {
            return Err(Error::new_spanned(
                &param.ty,
                "use a named generic parameter instead of `impl Trait`",
            ));
        }
        let ty = (*param.ty).clone();
        let kind = if let Some(inner) = option_inner(&ty) {
            if mentions(&inner, &generic_idents) {
                return Err(Error::new_spanned(
                    &ty,
                    "an optional field must have a concrete type",
                ));
            }
            if default.is_some() {
                return Err(Error::new_spanned(
                    &ty,
                    "an optional field defaults to `None`",
                ));
            }
            Kind::Optional { inner, into }
        } else if mentions(&ty, &generic_idents) {
            if into {
                return Err(Error::new_spanned(&ty, "`#[into]` needs a concrete type"));
            }
            let default = match default {
                None => None,
                Some((Some(ty), expr)) => Some((ty, expr)),
                Some((None, expr)) => Some((default_type(&expr)?, expr)),
            };
            Kind::Generic { default }
        } else {
            Kind::Concrete {
                default: default.map(|(_, expr)| expr),
                into,
            }
        };
        args.push(quote!(#ident));
        fields.push(Field {
            name: ident,
            ty,
            kind,
        });
    }

    let self_ty = (*imp.self_ty).clone();
    let module = format_ident!("__capek_{}", name);
    let block = quote!(#krate::block);
    let fn_name = &f.sig.ident;
    let mut ret = match &f.sig.output {
        syn::ReturnType::Default => {
            return Err(Error::new_spanned(
                &f.sig,
                "the block function returns the type it builds",
            ));
        }
        syn::ReturnType::Type(_, ty) => (**ty).clone(),
    };
    ReplaceSelf(&self_ty).visit_type_mut(&mut ret);
    let mut field_tys: Vec<Type> = fields.iter().map(|field| field.ty.clone()).collect();
    for ty in &mut field_tys {
        ReplaceSelf(&self_ty).visit_type_mut(ty);
    }

    // The block function's generics, from the impl and the function, with a
    // context parameter of its own when the function takes no `ctx`.
    let mut generics = merge(&imp.generics, &f.sig.generics);
    let ignore_ctx = ctx_ty.is_none().then(|| quote!(let _ = ctx;));
    let ctx_ty = match ctx_ty {
        Some(mut ty) => {
            ReplaceSelf(&self_ty).visit_type_mut(&mut ty);
            ty
        }
        None => {
            generics.params.push(parse_quote!(__CapekCtx));
            parse_quote!(__CapekCtx)
        }
    };
    let (impl_g, _, where_c) = generics.split_for_impl();

    let slots: Vec<Ident> = (0..fields.len())
        .map(|i| format_ident!("__S{}", i))
        .collect();
    let names: Vec<&Ident> = fields.iter().map(|field| &field.name).collect();
    let ty_traits: Vec<Ident> = names
        .iter()
        .map(|n| format_ident!("ty_{}", n.unraw()))
        .collect();
    let val_traits: Vec<Ident> = names
        .iter()
        .map(|n| format_ident!("val_{}", n.unraw()))
        .collect();

    let mut per_field = Vec::new();
    for (i, field) in fields.iter().enumerate() {
        let field_name = &field.name;
        let others: Vec<&Ident> = slots
            .iter()
            .enumerate()
            .filter(|&(j, _)| j != i)
            .map(|(_, s)| s)
            .collect();
        let other_names: Vec<&Ident> = names
            .iter()
            .enumerate()
            .filter(|&(j, _)| j != i)
            .map(|(_, n)| *n)
            .collect();
        let before: Vec<TokenStream> = slots
            .iter()
            .enumerate()
            .map(|(j, s)| {
                if j == i {
                    quote!(#block::Unset)
                } else {
                    quote!(#s)
                }
            })
            .collect();
        let after = |t: TokenStream| -> Vec<TokenStream> {
            slots
                .iter()
                .enumerate()
                .map(|(j, s)| {
                    if j == i {
                        quote!(#block::Set<#t>)
                    } else {
                        quote!(#s)
                    }
                })
                .collect()
        };
        // A concrete setter declares the lifetimes its type names.
        let lifetimes = |ty: &Type| {
            let lifetimes = lifetimes(ty);
            quote!(<#(#lifetimes),*>)
        };
        let (setter_g, value_ty, stored_ty, stored) = match &field.kind {
            Kind::Generic { .. } => (quote!(<__T>), quote!(__T), quote!(__T), quote!(value)),
            Kind::Concrete { into: false, .. } => {
                let ty = &field.ty;
                (lifetimes(ty), quote!(#ty), quote!(#ty), quote!(value))
            }
            Kind::Concrete { into: true, .. } => {
                let ty = &field.ty;
                (
                    lifetimes(ty),
                    quote!(impl ::core::convert::Into<#ty>),
                    quote!(#ty),
                    quote!(::core::convert::Into::into(value)),
                )
            }
            Kind::Optional { inner, into: false } => (
                lifetimes(inner),
                quote!(#inner),
                quote!(#inner),
                quote!(value),
            ),
            Kind::Optional { inner, into: true } => (
                lifetimes(inner),
                quote!(impl ::core::convert::Into<#inner>),
                quote!(#inner),
                quote!(::core::convert::Into::into(value)),
            ),
        };
        let after_value = after(stored_ty);
        let after_t = after(quote!(__T));
        let setter_doc = format!("Sets the `{}` field.", field_name.unraw());
        per_field.push(quote! {
            impl<#(#others),*> Block<#(#before),*> {
                #[doc = #setter_doc]
                pub fn #field_name #setter_g (self, value: #value_ty) -> Block<#(#after_value),*> {
                    Block {
                        #field_name: #block::Set(#stored),
                        #(#other_names: self.#other_names,)*
                    }
                }
            }

            impl<__T, #(#others),*> #block::Fill<fields::#field_name, __T> for Block<#(#before),*> {
                type Out = Block<#(#after_t),*>;
            }
        });

        let ty_trait = &ty_traits[i];
        let val_trait = &val_traits[i];
        let unknown = LitStr::new(
            &format!(
                "the type of field `{}` of this `{}` block is not known",
                field_name.unraw(),
                name
            ),
            field_name.span(),
        );
        let missing = LitStr::new(
            &format!(
                "missing field `{}` in this `{}` block",
                field_name.unraw(),
                name
            ),
            field_name.span(),
        );
        // The type a field contributes: a generic field's comes from its value
        // or default, a concrete field's is its own whatever it is filled with,
        // so a converted value or an unknown one still resolves.
        let (ty_impls, val_unset, set_out, set_fill) = match &field.kind {
            Kind::Generic { default } => {
                let unset = default.as_ref().map(|(ty, expr)| {
                    (
                        quote!(impl #ty_trait for #block::Unset { type Out = #ty; }),
                        quote! {
                            impl #val_trait for #block::Unset {
                                type Out = #ty;
                                fn fill(self) -> #ty { #expr }
                            }
                        },
                    )
                });
                let (ty_unset, val_unset) = unset.unzip();
                (
                    quote! {
                        impl<__T> #ty_trait for #block::Set<__T> { type Out = __T; }
                        #ty_unset
                    },
                    val_unset,
                    quote!(__T),
                    quote!(self.0),
                )
            }
            Kind::Concrete { default, .. } => {
                let ty = static_lifetimes(&field.ty);
                let val_unset = default.as_ref().map(|expr| {
                    quote! {
                        impl #val_trait for #block::Unset {
                            type Out = #ty;
                            fn fill(self) -> #ty { #expr }
                        }
                    }
                });
                (
                    quote!(impl<__S> #ty_trait for __S { type Out = #ty; }),
                    val_unset,
                    quote!(__T),
                    quote!(self.0),
                )
            }
            Kind::Optional { inner, .. } => {
                let inner = static_lifetimes(inner);
                (
                    quote! {
                        impl<__S> #ty_trait for __S {
                            type Out = ::core::option::Option<#inner>;
                        }
                    },
                    Some(quote! {
                        impl #val_trait for #block::Unset {
                            type Out = ::core::option::Option<#inner>;
                            fn fill(self) -> ::core::option::Option<#inner> {
                                ::core::option::Option::None
                            }
                        }
                    }),
                    quote!(::core::option::Option<__T>),
                    quote!(::core::option::Option::Some(self.0)),
                )
            }
        };
        per_field.push(quote! {
            #[diagnostic::on_unimplemented(
                message = #unknown,
                note = "a generic field written as an expression must name its type"
            )]
            pub trait #ty_trait {
                type Out;
            }

            #ty_impls

            #[diagnostic::on_unimplemented(message = #missing)]
            pub trait #val_trait {
                type Out;
                fn fill(self) -> Self::Out;
            }

            impl<__T> #val_trait for #block::Set<__T> {
                type Out = #set_out;
                fn fill(self) -> #set_out {
                    #set_fill
                }
            }

            #val_unset
        });
    }

    let doc = format!("The `{name}` block: builder and type map generated by `#[capek::block]`.");
    let module_tokens = quote! {
        #[doc = #doc]
        #[doc(hidden)]
        #[allow(non_snake_case, non_camel_case_types, dead_code, clippy::all)]
        pub mod #module {
            #[allow(unused_imports)]
            use super::*;

            /// One marker type per field, naming it to `Fill`.
            pub mod fields {
                #(
                    #[doc = "Marks a field."]
                    pub struct #names;
                )*
            }

            /// The block, one slot per field.
            pub struct Block<#(#slots = #block::Unset),*> {
                #(#names: #slots,)*
            }

            impl Block {
                /// A block with every field unset.
                pub const fn new() -> Self {
                    Block {
                        #(#names: #block::Unset,)*
                    }
                }
            }

            #(#per_field)*

            /// The block function, taking its fields as a tuple.
            pub trait Sig<__Ctx> {
                type Out;
                fn call(ctx: &mut __Ctx, args: Self) -> Self::Out;
            }

            impl #impl_g Sig<#ctx_ty> for (#(#field_tys,)*) #where_c {
                type Out = #ret;
                fn call(ctx: &mut #ctx_ty, (#(#names,)*): Self) -> #ret {
                    #ignore_ctx
                    <#self_ty>::#fn_name(#(#args),*)
                }
            }

            impl<__Ctx, #(#slots),*> #block::Resolve<__Ctx> for Block<#(#slots),*>
            where
                #(#slots: #ty_traits,)*
                (#(<#slots as #ty_traits>::Out,)*): Sig<__Ctx>,
            {
                type Out = <(#(<#slots as #ty_traits>::Out,)*) as Sig<__Ctx>>::Out;
            }

            /// Building a block: its fields, filled in, passed to the block
            /// function.
            pub trait Build<__Ctx> {
                type Out;
                fn build(self, ctx: &mut __Ctx) -> Self::Out;
            }

            impl<__Ctx, #(#slots),*> Build<__Ctx> for Block<#(#slots),*>
            where
                #(#slots: #val_traits,)*
                (#(<#slots as #val_traits>::Out,)*): Sig<__Ctx>,
            {
                type Out = <(#(<#slots as #val_traits>::Out,)*) as Sig<__Ctx>>::Out;
                fn build(self, ctx: &mut __Ctx) -> Self::Out {
                    <(#(<#slots as #val_traits>::Out,)*) as Sig<__Ctx>>::call(
                        ctx,
                        (#(#val_traits::fill(self.#names),)*),
                    )
                }
            }

            impl<#(#slots),*> Block<#(#slots),*> {
                /// Builds the block's type with `ctx`, the platform's context.
                pub fn build<__Ctx>(self, ctx: &mut __Ctx) -> <Self as Build<__Ctx>>::Out
                where
                    Self: Build<__Ctx>,
                {
                    <Self as Build<__Ctx>>::build(self, ctx)
                }
            }

            /// Builds `block` with `ctx`, the platform's context. `robot!` calls
            /// this rather than the method, so a missing field is reported by
            /// name.
            pub fn build<__B: Build<__Ctx>, __Ctx>(block: __B, ctx: &mut __Ctx) -> __B::Out {
                block.build(ctx)
            }
        }
    };

    // An exported macro reaching the module from anywhere, imported along
    // with the type through a macro-only re-export under the type's name.
    let rest: Vec<&Ident> = at.segments.iter().skip(1).map(|s| &s.ident).collect();
    let mut mac_name = String::from("__capek_block");
    for segment in &rest {
        mac_name.push('_');
        mac_name.push_str(&segment.unraw().to_string());
    }
    mac_name.push('_');
    mac_name.push_str(&name.to_string());
    let mac = Ident::new(&mac_name, name.span());
    let type_ident = &name;
    let lookup = quote! {
        #[doc(hidden)]
        #[macro_export]
        macro_rules! #mac {
            ($($path:tt)*) => { $crate #(::#rest)* :: #module :: $($path)* };
        }

        #[doc(hidden)]
        pub use #mac as #type_ident;
    };

    Ok(quote! {
        #imp
        #module_tokens
        #lookup
    })
}

/// The last segment of the impl's type, which names the generated module.
fn type_name(ty: &Type) -> Result<Ident> {
    match ty {
        Type::Path(path) if path.qself.is_none() => path
            .path
            .segments
            .last()
            .map(|segment| segment.ident.unraw())
            .ok_or_else(|| Error::new_spanned(ty, "expected a type name")),
        _ => Err(Error::new_spanned(
            ty,
            "#[capek::block] goes on an impl of a named type",
        )),
    }
}

/// The type and const parameters of the impl and the function.
fn generic_idents(a: &Generics, b: &Generics) -> HashSet<Ident> {
    a.params
        .iter()
        .chain(&b.params)
        .filter_map(|param| match param {
            GenericParam::Type(t) => Some(t.ident.clone()),
            GenericParam::Const(c) => Some(c.ident.clone()),
            GenericParam::Lifetime(_) => None,
        })
        .collect()
}

/// The impl's generics followed by the function's, lifetimes first as Rust
/// requires.
fn merge(a: &Generics, b: &Generics) -> Generics {
    let mut params: Vec<GenericParam> = a.params.iter().chain(&b.params).cloned().collect();
    params.sort_by_key(|param| !matches!(param, GenericParam::Lifetime(_)));
    let mut generics = Generics {
        params: params.into_iter().collect(),
        ..Generics::default()
    };
    let predicates: Vec<_> = a
        .where_clause
        .iter()
        .chain(&b.where_clause)
        .flat_map(|w| w.predicates.iter().cloned())
        .collect();
    if !predicates.is_empty() {
        generics.make_where_clause().predicates.extend(predicates);
    }
    generics
}

/// A field's `#[default(..)]`: its type when written as `Type = expr`, and the
/// expression.
type FieldDefault = (Option<Type>, Expr);

/// Takes `#[default(..)]` and `#[into]` off a parameter.
fn take_attrs(attrs: &mut Vec<Attribute>) -> Result<(Option<FieldDefault>, bool)> {
    let mut default = None;
    let mut into = false;
    let mut kept = Vec::new();
    for attr in attrs.drain(..) {
        if attr.path().is_ident("default") {
            default = Some(attr.parse_args_with(|input: ParseStream| {
                let fork = input.fork();
                if fork.parse::<Type>().is_ok() && fork.peek(Token![=]) && !fork.peek(Token![==]) {
                    let ty: Type = input.parse()?;
                    input.parse::<Token![=]>()?;
                    Ok((Some(ty), input.parse::<Expr>()?))
                } else {
                    let speculative = input.fork();
                    let expr: Expr = speculative.parse()?;
                    input.advance_to(&speculative);
                    Ok((None, expr))
                }
            })?);
        } else if attr.path().is_ident("into") {
            attr.meta.require_path_only()?;
            into = true;
        } else {
            kept.push(attr);
        }
    }
    *attrs = kept;
    Ok((default, into))
}

/// The type of a generic field's default, read off its expression: a unit
/// struct such as `Realtime`, a struct literal, or a call such as
/// `Ema::new(0.2)`.
fn default_type(expr: &Expr) -> Result<Type> {
    let path = match expr {
        Expr::Path(path) if path.qself.is_none() => Some(path.path.clone()),
        Expr::Struct(s) if s.qself.is_none() => Some(s.path.clone()),
        Expr::Call(call) => match &*call.func {
            Expr::Path(func) if func.qself.is_none() && func.path.segments.len() > 1 => {
                let mut path = func.path.clone();
                path.segments.pop();
                path.segments.pop_punct();
                Some(path)
            }
            _ => None,
        },
        _ => None,
    };
    path.map(|path| parse_quote!(#path)).ok_or_else(|| {
        Error::new_spanned(
            expr,
            "name the default's type for a generic field: #[default(Type = expr)]",
        )
    })
}

/// The `T` of `Option<T>`.
fn option_inner(ty: &Type) -> Option<Type> {
    let Type::Path(path) = ty else { return None };
    let last = path.path.segments.last()?;
    if last.ident != "Option" {
        return None;
    }
    let syn::PathArguments::AngleBracketed(args) = &last.arguments else {
        return None;
    };
    match args.args.first()? {
        syn::GenericArgument::Type(inner) if args.args.len() == 1 => Some(inner.clone()),
        _ => None,
    }
}

/// Whether `ty` names one of `idents`.
fn mentions(ty: &Type, idents: &HashSet<Ident>) -> bool {
    struct Finder<'a> {
        idents: &'a HashSet<Ident>,
        found: bool,
    }
    impl<'ast> Visit<'ast> for Finder<'_> {
        fn visit_path(&mut self, path: &'ast Path) {
            if path.leading_colon.is_none()
                && let Some(first) = path.segments.first()
                && self.idents.contains(&first.ident)
            {
                self.found = true;
            }
            syn::visit::visit_path(self, path);
        }
    }
    let mut finder = Finder {
        idents,
        found: false,
    };
    finder.visit_type(ty);
    finder.found
}

/// Whether `ty` holds an `impl Trait`.
fn has_impl_trait(ty: &Type) -> bool {
    struct Finder(bool);
    impl<'ast> Visit<'ast> for Finder {
        fn visit_type_impl_trait(&mut self, _: &'ast syn::TypeImplTrait) {
            self.0 = true;
        }
    }
    let mut finder = Finder(false);
    finder.visit_type(ty);
    finder.0
}

/// The named lifetimes in `ty`, other than `'static`, each once.
fn lifetimes(ty: &Type) -> Vec<syn::Lifetime> {
    struct Finder(Vec<syn::Lifetime>);
    impl<'ast> Visit<'ast> for Finder {
        fn visit_lifetime(&mut self, lifetime: &'ast syn::Lifetime) {
            if lifetime.ident != "static" && lifetime.ident != "_" && !self.0.contains(lifetime) {
                self.0.push(lifetime.clone());
            }
        }
    }
    let mut finder = Finder(Vec::new());
    finder.visit_type(ty);
    finder.0
}

/// `ty` with every lifetime made `'static`, for the type of an unset field,
/// which no impl lifetime can reach. Blocks in `robot!` are all `'static`.
fn static_lifetimes(ty: &Type) -> Type {
    struct Static;
    impl VisitMut for Static {
        fn visit_lifetime_mut(&mut self, lifetime: &mut syn::Lifetime) {
            *lifetime = parse_quote!('static);
        }
    }
    let mut ty = ty.clone();
    Static.visit_type_mut(&mut ty);
    ty
}

/// Replaces `Self` with the impl's type, for code outside the impl.
struct ReplaceSelf<'a>(&'a Type);

impl VisitMut for ReplaceSelf<'_> {
    fn visit_type_mut(&mut self, ty: &mut Type) {
        if let Type::Path(path) = ty
            && path.qself.is_none()
            && path.path.is_ident("Self")
        {
            *ty = self.0.clone();
            return;
        }
        syn::visit_mut::visit_type_mut(self, ty);
    }
}
