//! The types `robot!` reads from a block.
//!
//! `robot!` knows no component, so it cannot know which generic parameter a
//! field fills. Every type usable as a block carries `#[capek::block]` on its
//! builder, which generates a type-level map next to it: a `Block` type with
//! one slot per builder parameter, a setter trait per field that fills its
//! slot, and an impl of [`Resolve`] giving the type the builder makes.
//! `robot!` chains the setters in the order the fields were written, and
//! Rust's trait solver does the rest. A commanded component then names its
//! command type through [`Commanded`], and a sensor its reading's type
//! through [`Sensor`].
//!
//! The map for a pair of wheels on one driver, as the attribute writes it,
//! and the type `robot!` writes for `Pair { right: .., left: .. }`:
//!
//! ```
//! # #![allow(non_camel_case_types)]
//! use capek_core::block::{Resolve, Unset};
//! use core::marker::PhantomData;
//!
//! /// Two wheels on the same kind of driver.
//! pub struct Pair<D> {
//!     pub left: D,
//!     pub right: D,
//! }
//!
//! // Generated for the builder `fn(left: D, right: D) -> Pair<D>` with
//! // `D: Copy`: slots in parameter order, all unset to begin with.
//! pub struct PairBlock<Left = Unset, Right = Unset>(PhantomData<(Left, Right)>);
//! pub trait left<T> { type Out; }
//! impl<T, R> left<T> for PairBlock<Unset, R> { type Out = PairBlock<T, R>; }
//! pub trait right<T> { type Out; }
//! impl<T, L> right<T> for PairBlock<L, Unset> { type Out = PairBlock<L, T>; }
//! // The builder's own bounds keep an unset slot from resolving.
//! impl<D: Copy> Resolve for PairBlock<D, D> { type Out = Pair<D>; }
//!
//! // Written by `robot!`, fields in the order the block lists them.
//! type Built = <<<PairBlock as right<u8>>::Out as left<u8>>::Out as Resolve>::Out;
//!
//! let pair: Built = Pair { left: 1, right: 2 };
//! assert_eq!(pair.left + pair.right, 3);
//! ```

use crate::command::Command;

/// A block's field types, resolved to the type its builder makes.
///
/// Implemented by the `Block` types `#[capek::block]` generates, never by
/// hand. See the [module documentation](self) for an example.
///
/// A block with a field left out does not resolve, because `Unset` does not
/// meet the builder's bounds:
///
/// ```compile_fail,E0277
/// # #![allow(non_camel_case_types)]
/// # use capek_core::block::{Resolve, Unset};
/// # use core::marker::PhantomData;
/// # pub struct Pair<D> { pub left: D, pub right: D }
/// # pub struct PairBlock<Left = Unset, Right = Unset>(PhantomData<(Left, Right)>);
/// # pub trait left<T> { type Out; }
/// # impl<T, R> left<T> for PairBlock<Unset, R> { type Out = PairBlock<T, R>; }
/// # impl<D: Copy> Resolve for PairBlock<D, D> { type Out = Pair<D>; }
/// // `right` is missing.
/// type Built = <<PairBlock as left<u8>>::Out as Resolve>::Out;
/// let pair: Built = Pair { left: 1, right: 2 };
/// ```
#[diagnostic::on_unimplemented(
    message = "the fields of this block do not make a `{Self}`",
    label = "this block cannot be resolved to a type",
    note = "a generic field may be missing, written as an expression without its type, \
            or of a type the builder does not accept"
)]
pub trait Resolve {
    /// The type the block builds.
    type Out;
}

/// A slot of a block that no field has filled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unset;

/// A component driven through a command mutex.
///
/// It names the mutex's command type, so `robot!` can declare the mutex from
/// the component's type alone.
///
/// ```
/// use capek_core::block::Commanded;
/// use capek_core::command::{Class, Command, CommandMutex};
///
/// /// A lamp switched by commands.
/// pub struct Lamp;
///
/// pub enum LampCommand {
///     On,
///     Off,
/// }
///
/// impl Command for LampCommand {
///     fn class(&self) -> Class {
///         Class::Goal
///     }
/// }
///
/// impl Commanded for Lamp {
///     type Command = LampCommand;
/// }
///
/// // What `robot!` declares for `commands { lamp: .. }` on a `Lamp`.
/// static LAMP: CommandMutex<<Lamp as Commanded>::Command> =
///     CommandMutex::new(capek_core::command::policy::PerWriterHold::new());
/// LAMP.writer(capek_core::command::WriterId::new(0)).send(LampCommand::On);
/// ```
pub trait Commanded {
    /// The commands its mutex carries.
    type Command: Command;
}

/// A sensor: a component run as a task that reads values and fires triggers.
///
/// It names the type of its readings, so `robot!` can type its triggers, as
/// `Trigger<S::Value>`, and the `Watch` it publishes to.
///
/// ```
/// use capek_core::block::Sensor;
/// use capek_core::trigger::Trigger;
/// use capek_core::units::{Angle, UnitExt};
///
/// /// A compass reading a heading.
/// pub struct Compass;
///
/// impl Sensor for Compass {
///     type Value = Angle;
/// }
///
/// // What `robot!` writes for a compass's `on: { Above(90.deg()) => .. }`.
/// let trigger: Trigger<<Compass as Sensor>::Value> = Trigger::Above(90.deg());
/// assert_eq!(trigger, Trigger::Above(90.deg()));
/// ```
pub trait Sensor {
    /// The type of one reading, such as `Length` for a distance sensor.
    type Value;
}
