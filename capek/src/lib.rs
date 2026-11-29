//! capek: a small robotics framework for Embassy.
//!
//! This is the crate users depend on. It re-exports everything from
//! [`capek_core`] and the platform selected by a feature.
//!
//! Exactly one platform feature must be enabled: `rp2040` or `rp2350`.
#![no_std]
#![warn(missing_docs)]

#[cfg(not(any(feature = "rp2350", feature = "rp2040")))]
compile_error!("capek: enable exactly one platform feature: `rp2350` or `rp2040`");

#[cfg(all(feature = "rp2350", feature = "rp2040"))]
compile_error!("capek: features `rp2350` and `rp2040` are mutually exclusive");

pub use capek_core::*;

/// The RP2040 and RP2350 platform crate.
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub use capek_rp as rp;
