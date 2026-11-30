//! `#[capek::block]` on the shapes capek's blocks take.

use capek_core::block::{Fill, Resolve};
use capek_macros::block;

/// How a drivetrain spaces its steps.
#[derive(Debug, PartialEq)]
pub struct Realtime;

#[derive(Debug, PartialEq)]
pub struct Buffered(pub u32);

/// A generic part with a generic default and a concrete default.
#[derive(Debug, PartialEq)]
pub struct Drive<D, S> {
    pub left: D,
    pub right: D,
    pub microsteps: u32,
    pub strategy: S,
}

#[block(at = crate, crate = ::capek_core)]
impl<D: Copy, S> Drive<D, S> {
    fn block(
        left: D,
        right: D,
        #[default(1)] microsteps: u32,
        #[default(Realtime)] strategy: S,
    ) -> Drive<D, S> {
        Drive {
            left,
            right,
            microsteps,
            strategy,
        }
    }
}

#[test]
fn left_out_generic_field_takes_its_default_type_and_value() {
    type Built = <<<Drive!(Block) as Fill<Drive!(fields::left), u8>>::Out as Fill<
        Drive!(fields::right),
        u8,
    >>::Out as Resolve<()>>::Out;
    let drive: Built = Drive!(build)(<Drive!(Block)>::new().left(1u8).right(2u8), &mut ());
    assert_eq!(
        drive,
        Drive {
            left: 1,
            right: 2,
            microsteps: 1,
            strategy: Realtime
        }
    );
}

#[test]
fn set_generic_field_changes_the_type() {
    type Built = <<<<Drive!(Block) as Fill<Drive!(fields::strategy), Buffered>>::Out as Fill<
        Drive!(fields::right),
        u8,
    >>::Out as Fill<Drive!(fields::left), u8>>::Out as Resolve<()>>::Out;
    let drive: Built = <Drive!(Block)>::new()
        .strategy(Buffered(20))
        .microsteps(8)
        .right(2u8)
        .left(1u8)
        .build(&mut ());
    assert_eq!(drive.strategy, Buffered(20));
    assert_eq!(drive.microsteps, 8);
}

/// A context making pins, as a platform's would.
pub trait MakePin {
    type Pin;
    fn pin(&mut self, number: u8) -> Self::Pin;
}

pub struct Host;

#[derive(Debug, PartialEq)]
pub struct HostPin(u8);

impl MakePin for Host {
    type Pin = HostPin;
    fn pin(&mut self, number: u8) -> HostPin {
        HostPin(number)
    }
}

/// A name a label converts into.
#[derive(Debug, PartialEq)]
pub struct Name(&'static str);

impl From<&'static str> for Name {
    fn from(s: &'static str) -> Self {
        Name(s)
    }
}

/// A part whose type depends on the context, with an optional field.
#[derive(Debug, PartialEq)]
pub struct Lamp<P> {
    pub pin: P,
    pub name: Option<Name>,
}

#[block(at = crate, crate = ::capek_core)]
impl<P> Lamp<P> {
    fn block<C: MakePin<Pin = P>>(ctx: &mut C, pin: u8, #[into] name: Option<Name>) -> Self {
        Lamp {
            pin: ctx.pin(pin),
            name,
        }
    }
}

#[test]
fn type_follows_the_context_and_optional_fields_default_to_none() {
    type Built = <Lamp!(Block) as Resolve<Host>>::Out;
    let lamp: Built = Lamp!(build)(<Lamp!(Block)>::new().pin(25), &mut Host);
    assert_eq!(
        lamp,
        Lamp {
            pin: HostPin(25),
            name: None
        }
    );
    let named = <Lamp!(Block)>::new().name("status").pin(3).build(&mut Host);
    assert_eq!(named.name, Some(Name("status")));
}

#[test]
fn a_concrete_field_keeps_its_type_whatever_fills_it() {
    // `robot!` fills `name` with the type of the value it is given, a
    // `&str`, which the setter converts into a `Name`.
    type Built =
        <<Lamp!(Block) as Fill<Lamp!(fields::name), &'static str>>::Out as Resolve<Host>>::Out;
    let lamp: Built = Lamp!(build)(<Lamp!(Block)>::new().name("status").pin(3), &mut Host);
    assert_eq!(lamp.name, Some(Name("status")));
}

/// Plain data with a lifetime in a concrete field.
#[derive(Debug, PartialEq)]
pub struct Tag<'a> {
    pub text: &'a str,
}

#[block(at = crate, crate = ::capek_core)]
impl<'a> Tag<'a> {
    fn block(#[default("none")] text: &'a str) -> Self {
        Tag { text }
    }
}

#[test]
fn concrete_fields_with_lifetimes_resolve_and_default() {
    type Built = <Tag!(Block) as Resolve<()>>::Out;
    let tag: Built = <Tag!(Block)>::new().build(&mut ());
    assert_eq!(tag.text, "none");
    assert_eq!(<Tag!(Block)>::new().text("hi").build(&mut ()).text, "hi");
}

mod parts {
    /// A block reached through a module, re-exported at the crate root.
    #[derive(Debug, PartialEq)]
    pub struct Knob(pub u8);

    #[capek_macros::block(at = crate::parts, crate = ::capek_core)]
    impl Knob {
        fn block(#[default(5)] turns: u8) -> Self {
            Knob(turns)
        }
    }
}

pub use parts::Knob;

#[test]
fn a_re_exported_type_carries_its_lookup() {
    type Built = <Knob!(Block) as Resolve<()>>::Out;
    let knob: Built = Knob!(build)(<Knob!(Block)>::new(), &mut ());
    assert_eq!(knob, Knob(5));
}
