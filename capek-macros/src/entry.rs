//! `#[capek::main]`: the Embassy entry point around a robot's `main`.

use proc_macro2::TokenStream;
use quote::{format_ident, quote};
use syn::{Error, FnArg, ItemFn, Result};

/// Renames `main` to `__capek_main`, as Embassy's entry point takes the name
/// `main`, and adds the entry point, which builds the robot and awaits it.
pub fn expand(attr: TokenStream, item: TokenStream) -> Result<TokenStream> {
    if !attr.is_empty() {
        return Err(Error::new_spanned(
            attr,
            "#[capek::main] takes no arguments",
        ));
    }
    let mut f: ItemFn = syn::parse2(item)?;
    if f.sig.asyncness.is_none() {
        return Err(Error::new_spanned(
            f.sig.fn_token,
            "the robot's `main` must be `async`",
        ));
    }
    let robot = match f.sig.inputs.iter().collect::<Vec<_>>().as_slice() {
        [FnArg::Typed(param)] => (*param.ty).clone(),
        _ => {
            return Err(Error::new_spanned(
                &f.sig.inputs,
                "the robot's `main` takes the robot alone, as `main(robot: Ninja)`",
            ));
        }
    };
    let user = format_ident!("__capek_main");
    f.sig.ident = user.clone();
    Ok(quote! {
        #f

        #[::embassy_executor::main]
        async fn __capek_entry(spawner: ::embassy_executor::Spawner) {
            #user(<#robot>::init(spawner)).await;
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn main_is_renamed_and_handed_the_robot() {
        let code = expand(
            TokenStream::new(),
            quote! {
                async fn main(mut robot: Ninja) {
                    robot.drive.forward(1.mm()).await;
                }
            },
        )
        .unwrap()
        .to_string();
        assert!(code.contains("async fn __capek_main (mut robot : Ninja)"));
        assert!(code.contains("__capek_main (< Ninja > :: init (spawner)) . await"));
        assert!(code.contains("# [:: embassy_executor :: main]"));
    }

    #[test]
    fn a_main_that_is_not_async_is_an_error() {
        let error = expand(
            TokenStream::new(),
            quote!(
                fn main(robot: Ninja) {}
            ),
        )
        .unwrap_err();
        assert!(error.to_string().contains("async"));
    }
}
