//! RP2040 and RP2350 platform for capek.
//!
//! This crate holds the drivers that implement the [`capek_core`] driver
//! traits on RP chips, together with chip setup and resource allocation.
//! Most users depend on the `capek` facade instead, which selects this crate
//! through its `rp2040` or `rp2350` feature.
//!
//! Exactly one chip feature must be enabled: `rp2040` or `rp2350`.
#![no_std]
#![warn(missing_docs)]

#[cfg(not(any(feature = "rp2350", feature = "rp2040")))]
compile_error!("capek-rp: enable exactly one chip feature: `rp2350` or `rp2040`");

#[cfg(all(feature = "rp2350", feature = "rp2040"))]
compile_error!("capek-rp: features `rp2350` and `rp2040` are mutually exclusive");
