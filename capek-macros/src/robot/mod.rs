//! `robot!`: a robot's topics, tasks, `init` and struct from one block.

mod generate;
mod parse;

use proc_macro2::TokenStream;
use syn::Result;

/// Expands `robot!`.
pub fn expand(input: TokenStream) -> Result<TokenStream> {
    generate::generate(syn::parse2(input)?)
}
