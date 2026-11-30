//! Hardware-independent core of the capek robotics framework.
//!
//! This crate never depends on a chip HAL. Everything in it compiles for the
//! host as well as for microcontrollers, so motion math, filters and
//! components can be unit-tested with `cargo test -p capek-core`.
//!
//! Platform crates, such as `capek-rp` for the RP2040 and RP2350, implement
//! the driver traits defined here. Components are generic over those traits,
//! so they work unchanged on any platform.
#![cfg_attr(not(test), no_std)]
#![warn(missing_docs)]

pub mod block;
pub mod command;
pub mod components;
pub mod ctx;
pub mod driver;
pub mod filter;
pub mod motion;
pub mod pid;
pub mod platform;
pub mod service;
pub mod trigger;
pub mod units;

#[cfg(test)]
mod mock;

pub use components::{Button, Drivetrain, Hcsr04, Output, Proximity, Servo, Stepper};
