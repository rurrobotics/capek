//! `robot!`: a robot's topics, tasks, `init` and struct from one block.

// shortcut: unread until the generating commit lands, which removes this allow.
#[allow(dead_code)]
mod parse;

use proc_macro2::TokenStream;
use syn::{Error, Result};

/// Expands `robot!`.
pub fn expand(input: TokenStream) -> Result<TokenStream> {
    let robot: parse::Robot = syn::parse2(input)?;
    Err(Error::new(
        robot.name.span(),
        "robot! parses this block; the code it generates arrives with the next commits",
    ))
}
