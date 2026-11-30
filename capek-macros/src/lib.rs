//! Procedural macros for capek.
//!
//! `#[capek::block]` lives here, and `robot!` and `#[capek::main]` will. They
//! are intentionally thin: everything they generate is ordinary public API
//! that could also be written by hand. None of them knows a platform or a
//! component; what a type needs comes from the type itself.

use proc_macro::TokenStream;

mod block;
mod entry;
mod robot;

/// Makes a type usable as a block in `robot!`.
///
/// It goes on an impl block holding one function, the block function, whose
/// parameters are the block's fields and which returns the type it builds.
/// Next to the impl it generates a hidden module `__capek_<Type>` holding
/// `Block`, both the builder `robot!` fills and the type map it resolves:
///
/// - `Block::new()`, then one setter method per field, in any order, then
///   `build(&mut ctx)`, which calls the block function. `robot!` calls the
///   module's `build(block, &mut ctx)` function instead, so a missing field
///   is reported by name;
/// - a marker type per field in `fields`, so `robot!` can name the built
///   type as `<<Block as Fill<fields::a, A>>::Out as .. as Resolve<Ctx>>::Out`
///   without knowing which generic parameter a field fills.
///
/// It also exports a hidden macro under the type's own name, which a `use` of
/// the type imports along with it: `Type!(Block)`, `Type!(fields::a)` and
/// `Type!(build)` reach the module from anywhere. `at = crate::path` names the
/// public module the type is reached through, where `__capek_<Type>` must be
/// reachable too; put the impl in the module that defines the type, and
/// re-export `__capek_<Type>` if that module is private.
///
/// Fields:
///
/// - A parameter named `ctx`, a `&mut` reference to the platform's context,
///   is not a field: `build` passes its context there. Without one, `build`
///   still takes a context and ignores it.
/// - A field whose type names a generic parameter takes its type from its
///   value. `#[default(Type = expr)]`, or `#[default(expr)]` when the type can
///   be read off the expression, such as `Realtime` or `Ema::new(0.2)`, gives
///   it a default, used with its type only when the field is left out.
/// - A field of a concrete type has that type even while unset.
///   `#[default(expr)]` gives it a default, and `#[into]` lets its setter take
///   anything that converts into it.
/// - An `Option` of a concrete type is `None` unless set, and its setter
///   takes the inner value.
/// - Any other field left out is a compile error naming it.
///
/// The optional `crate = path` argument names the crate whose `block` module
/// the generated code uses, `::capek` by default; capek's own crates pass
/// `crate = crate` or `crate = ::capek_core`.
///
/// ```
/// use capek_core::block::Resolve;
///
/// /// Two wheels, the gap between them, and how they are driven.
/// pub struct Pair<D, S> {
///     pub left: D,
///     pub right: D,
///     pub gap: u32,
///     pub strategy: S,
///     pub label: Option<&'static str>,
/// }
///
/// #[derive(Debug, PartialEq)]
/// pub struct Slow;
///
/// #[capek_macros::block(at = crate, crate = ::capek_core)]
/// impl<D: Copy, S> Pair<D, S> {
///     fn block(
///         left: D,
///         right: D,
///         #[default(10)] gap: u32,
///         #[default(Slow)] strategy: S,
///         label: Option<&'static str>,
///     ) -> Self {
///         Pair { left, right, gap, strategy, label }
///     }
/// }
///
/// fn main() {
///     use capek_core::block::Fill;
///
///     // What `robot!` writes for `Pair { right: .., left: .. }` on `u8`
///     // wheels: the type, then the value, both through the `Pair!` lookup.
///     type Built = <<<Pair!(Block) as Fill<Pair!(fields::right), u8>>::Out
///         as Fill<Pair!(fields::left), u8>>::Out as Resolve<()>>::Out;
///     let pair: Built = Pair!(build)(<Pair!(Block)>::new().right(2u8).left(1u8), &mut ());
///
///     assert_eq!(pair.left + pair.right, 3);
///     assert_eq!((pair.gap, pair.strategy, pair.label), (10, Slow, None));
/// }
/// ```
///
/// A required field left out does not compile:
///
/// ```compile_fail,E0277
/// # pub struct Pair<D> { pub left: D, pub right: D }
/// # #[capek_macros::block(at = crate, crate = ::capek_core)]
/// # impl<D: Copy> Pair<D> {
/// #     fn block(left: D, right: D) -> Self { Pair { left, right } }
/// # }
/// # fn main() {
/// // error: missing field `right` in this `Pair` block
/// let pair = Pair!(build)(<Pair!(Block)>::new().left(1u8), &mut ());
/// # }
/// ```
#[proc_macro_attribute]
pub fn block(attr: TokenStream, item: TokenStream) -> TokenStream {
    block::expand(attr.into(), item.into())
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}

/// Declares a robot: its command mutexes, components, sensors and the
/// peripherals and interrupts handed to user code, as described in the
/// BLUEPRINT's `robot!` section.
///
/// It reads only the block's shape: a `Type { .. }` value is a block, an
/// all-caps identifier anywhere in a value is a peripheral, `Type = expr` is
/// an expression with its type, and anything else is an expression.
#[proc_macro]
pub fn robot(input: TokenStream) -> TokenStream {
    robot::expand(input.into())
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}

/// The firmware's entry point: hands the robot to an `async fn main`.
///
/// ```ignore
/// #[capek::main]
/// async fn main(mut robot: Ninja) {
///     robot.starter.wait_press().await.unwrap();
///     robot.drive.forward(500.mm()).await;
/// }
/// ```
///
/// It renames the function to `__capek_main`, as Embassy's entry point takes
/// the name `main`, and adds that entry point through
/// `#[embassy_executor::main]`, which builds the robot with its `init` and
/// awaits the function. The firmware depends on `embassy-executor` itself,
/// to choose its architecture features.
#[proc_macro_attribute]
pub fn main(attr: TokenStream, item: TokenStream) -> TokenStream {
    entry::expand(attr.into(), item.into())
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}
