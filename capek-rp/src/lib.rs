//! RP2040 and RP2350 platform for capek.
//!
//! This crate holds the drivers that implement the [`capek_core`] driver
//! traits on RP chips, together with chip setup and resource allocation.
//! Most users depend on the `capek` facade instead, which selects this crate
//! through its `rp2040` or `rp2350` feature.
//!
//! Chip setup comes from embassy-rp: its `rt` feature emits the RP2040 boot
//! loader or the RP2350 image definition, and this crate enables it together
//! with the time driver and the critical section implementation.
//!
//! Exactly one chip feature must be enabled: `rp2040` or `rp2350`.
#![no_std]
#![warn(missing_docs)]

#[cfg(not(any(feature = "rp2350", feature = "rp2040")))]
compile_error!("capek-rp: enable exactly one chip feature: `rp2350` or `rp2040`");

#[cfg(all(feature = "rp2350", feature = "rp2040"))]
compile_error!("capek-rp: features `rp2350` and `rp2040` are mutually exclusive");

pub mod ctx;
pub mod fourwire;
mod pio_stepper;
pub mod pulse;
pub mod servo;
pub mod stepdir;

pub use ctx::RpCtx;
pub use fourwire::PioFourWire;
pub use pulse::PulseTimer;
pub use servo::PwmServo;
pub use stepdir::PioStepDir;

use embassy_rp::gpio::{Input, Output};

/// The RP2040 and RP2350 platform: names this crate's driver for every kind
/// of component.
///
/// It is never built; the `capek` facade reads the driver types from it.
/// Drivers own their pins for the life of the firmware, hence `'static`.
pub enum Rp {}

impl capek_core::platform::Platform for Rp {
    type StepDir = PioStepDir<'static>;
    type FourWire = PioFourWire<'static>;
    type Servo = PwmServo<'static>;
    type PulseTimer = PulseTimer<'static>;
    type Input = Input<'static>;
    type Output = Output<'static>;
    type Delay = embassy_time::Delay;
}
