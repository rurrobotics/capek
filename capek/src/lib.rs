//! capek: a small robotics framework for Embassy.
//!
//! This is the crate users depend on. It re-exports everything from
//! [`capek_core`] and the platform selected by a feature, and names the
//! components with that platform's drivers filled in: [`Stepper`] is
//! `capek_core::Stepper<StepDir>`, [`Button`] is a button on the platform's
//! input pin, and so on. The generic components stay available under
//! [`components`].
//!
//! Exactly one platform feature must be enabled: `rp2040` or `rp2350`.
#![no_std]
#![warn(missing_docs)]

#[cfg(not(any(feature = "rp2350", feature = "rp2040")))]
compile_error!("capek: enable exactly one platform feature: `rp2350` or `rp2040`");

#[cfg(all(feature = "rp2350", feature = "rp2040"))]
compile_error!("capek: features `rp2350` and `rp2040` are mutually exclusive");

pub use capek_core::*;

/// `robot!`, `#[capek::main]` and `#[capek::block]`.
pub use capek_macros::{block, main, robot};

/// The RP2040 and RP2350 platform crate.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub use capek_rp as rp;

use capek_core::platform::Platform;

/// The platform selected by the chip feature.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub type Selected = capek_rp::Rp;

/// The selected platform's context, which builders take its resources from.
/// `robot!` resolves block types against it.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub type Ctx = capek_rp::RpCtx<'static>;

/// A peripheral of the selected chip, owned for the life of the firmware,
/// such as `Peripheral<peripherals::PIN_6>`.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub type Peripheral<T> = capek_rp::embassy_rp::Peri<'static, T>;

/// The selected chip's peripherals, by name.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub use capek_rp::embassy_rp::peripherals;

/// Stepper driver for step/dir wiring on the selected platform.
pub type StepDir = <Selected as Platform>::StepDir;

/// Stepper driver for four coil pins on the selected platform.
pub type FourWire = <Selected as Platform>::FourWire;

// The block lookups of the platform's drivers under the aliases' names, so
// `driver: StepDir { .. }` in `robot!` reaches the selected driver's block.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
#[doc(hidden)]
pub use capek_rp::{
    __capek_block_fourwire_PioFourWire as FourWire, __capek_block_stepdir_PioStepDir as StepDir,
};

/// The selected platform's setup macro, which `robot!` hands its driver
/// blocks to: it allocates their resources, binds their interrupts and
/// builds them.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
#[doc(hidden)]
pub use capek_rp::setup as __setup;

/// Waits on the selected platform's clock.
pub type Delay = <Selected as Platform>::Delay;

/// A stepper, on [`StepDir`] unless another driver is named, such as
/// `Stepper<FourWire>`.
pub type Stepper<D = StepDir> = capek_core::Stepper<D>;

/// A servo, on the selected platform's servo driver unless another is named.
pub type Servo<D = <Selected as Platform>::Servo> = capek_core::Servo<D>;

/// A button or switch on the selected platform's input pin, debouncing with
/// the platform's [`Delay`] when its config asks to.
pub type Button = capek_core::Button<<Selected as Platform>::Input, Delay>;

/// A digital output on the selected platform's output pin.
pub type Output = capek_core::Output<<Selected as Platform>::Output>;

/// An HC-SR04 on the selected platform's pulse timer.
pub type Hcsr04 = capek_core::Hcsr04<<Selected as Platform>::PulseTimer>;

/// A drivetrain with profile `P`, its wheels on [`StepDir`] and its steps
/// generated in real time unless another driver or strategy is named.
pub type Drivetrain<P, D = StepDir, S = motion::strategy::Realtime> =
    capek_core::Drivetrain<D, P, S>;

/// A proximity sensor on an [`Hcsr04`], unfiltered, unless another filter or
/// distance sensor is named, waiting on the platform's [`Delay`].
pub type Proximity<F = filter::NoFilter, S = Hcsr04> = capek_core::Proximity<S, F, Delay>;

// Every block `robot!` names through the facade has its lookup here: the
// drivers' under their aliases, the core's through the glob re-export.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
const _: () = {
    type _Blocks = (
        StepDir!(Block),
        FourWire!(Block),
        Stepper!(Block),
        Drivetrain!(Block),
        Button!(Block),
        Proximity!(Block),
    );
};
