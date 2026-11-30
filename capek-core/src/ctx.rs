//! What builders take from the platform while a robot is set up.
//!
//! The `robot!` macro builds every part with its builder, which ends in
//! `build(&mut ctx)`, `ctx` being the platform's context, such as `RpCtx` on
//! RP. A core component that makes a platform primitive from its own fields
//! asks the context for it through these traits: a `Button { pin, pull }`
//! gets its input pin from [`InputCtx`], an `Hcsr04 { trig, echo }` its pulse
//! timer from [`PulseCtx`], and anything that waits gets the platform's delay
//! from [`Ctx`]. Pins are platform types, so each trait is generic over the
//! pin types it accepts, and the platform implements it for its own.
//!
//! ```
//! use capek_core::components::{Button, ButtonConfig};
//! use capek_core::ctx::{Ctx, InputCtx, Pull};
//! # use core::convert::Infallible;
//! # use embedded_hal::digital::{ErrorType, InputPin};
//! # use embedded_hal_async::delay::DelayNs;
//! # use embedded_hal_async::digital::Wait;
//! # pub struct Pin { pull: Pull }
//! # impl ErrorType for Pin { type Error = Infallible; }
//! # impl InputPin for Pin {
//! #     fn is_high(&mut self) -> Result<bool, Infallible> { Ok(self.pull == Pull::Up) }
//! #     fn is_low(&mut self) -> Result<bool, Infallible> { Ok(self.pull != Pull::Up) }
//! # }
//! # impl Wait for Pin {
//! #     async fn wait_for_high(&mut self) -> Result<(), Infallible> { Ok(()) }
//! #     async fn wait_for_low(&mut self) -> Result<(), Infallible> { Ok(()) }
//! #     async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> { Ok(()) }
//! #     async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> { Ok(()) }
//! #     async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> { Ok(()) }
//! # }
//! # pub struct NoDelay;
//! # impl DelayNs for NoDelay {
//! #     async fn delay_ns(&mut self, _ns: u32) {}
//! # }
//!
//! /// A host context whose pins are numbers.
//! struct Host;
//!
//! impl Ctx for Host {
//!     type Delay = NoDelay;
//!     fn delay(&mut self) -> NoDelay {
//!         NoDelay
//!     }
//! }
//!
//! impl InputCtx<u8> for Host {
//!     type Input = Pin;
//!     fn input(&mut self, _number: u8, pull: Pull) -> Pin {
//!         Pin { pull }
//!     }
//! }
//!
//! /// A button on any platform, as a core builder makes it.
//! fn button<P, C: InputCtx<P>>(ctx: &mut C, pin: P) -> Button<C::Input, C::Delay> {
//!     let delay = ctx.delay();
//!     Button::new(ctx.input(pin, Pull::Up), delay, ButtonConfig::default())
//! }
//!
//! let mut starter = button(&mut Host, 16);
//! // Pulled up and active low: not pressed.
//! assert!(!starter.is_pressed().unwrap());
//! ```

use crate::driver::PulseTimer;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::digital::Wait;

/// A platform context: what every builder may draw on.
///
/// See the [module documentation](self) for an example.
pub trait Ctx {
    /// The platform's delay, the same type as its `Platform::Delay`.
    type Delay: DelayNs;

    /// A delay on the board's clock, such as the wait between a sensor's
    /// readings.
    fn delay(&mut self) -> Self::Delay;
}

/// The pull resistor of an input pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pull {
    /// No pull resistor: the pin floats unless something drives it.
    None,
    /// Pulled up, as for a button to ground.
    Up,
    /// Pulled down, as for a button to the supply.
    Down,
}

/// A context that makes input pins from pins of type `P`.
///
/// See the [module documentation](self) for an example.
pub trait InputCtx<P>: Ctx {
    /// The input pin it makes, the same type as its `Platform::Input`.
    type Input: InputPin + Wait;

    /// An input on `pin` with `pull`.
    fn input(&mut self, pin: P, pull: Pull) -> Self::Input;
}

/// A context that makes output pins from pins of type `P`.
///
/// ```
/// use capek_core::ctx::{Ctx, OutputCtx};
/// # use core::convert::Infallible;
/// # use embedded_hal::digital::{ErrorType, OutputPin};
/// # use embedded_hal_async::delay::DelayNs;
/// # pub struct Pin(bool);
/// # impl ErrorType for Pin { type Error = Infallible; }
/// # impl OutputPin for Pin {
/// #     fn set_high(&mut self) -> Result<(), Infallible> { self.0 = true; Ok(()) }
/// #     fn set_low(&mut self) -> Result<(), Infallible> { self.0 = false; Ok(()) }
/// # }
/// # pub struct NoDelay;
/// # impl DelayNs for NoDelay { async fn delay_ns(&mut self, _ns: u32) {} }
///
/// struct Host;
/// impl Ctx for Host {
///     type Delay = NoDelay;
///     fn delay(&mut self) -> NoDelay { NoDelay }
/// }
/// impl OutputCtx<u8> for Host {
///     type Output = Pin;
///     fn output(&mut self, _number: u8) -> Pin { Pin(false) }
/// }
///
/// let led = Host.output(25);
/// assert!(!led.0); // starts low
/// ```
pub trait OutputCtx<P>: Ctx {
    /// The output pin it makes, the same type as its `Platform::Output`.
    type Output: OutputPin;

    /// An output on `pin`, starting low. The component switches it to its
    /// own off level.
    fn output(&mut self, pin: P) -> Self::Output;
}

/// A context that makes pulse timers from a trigger pin of type `T` and an
/// echo pin of type `E`.
///
/// ```
/// use capek_core::ctx::{Ctx, PulseCtx};
/// use capek_core::driver::PulseTimer;
/// use core::time::Duration;
/// # use embedded_hal_async::delay::DelayNs;
/// # pub struct NoDelay;
/// # impl DelayNs for NoDelay { async fn delay_ns(&mut self, _ns: u32) {} }
///
/// /// Hears an echo after 1 ms.
/// pub struct Echo;
/// impl PulseTimer for Echo {
///     async fn measure(&mut self, _trigger: Duration, _timeout: Duration) -> Option<Duration> {
///         Some(Duration::from_millis(1))
///     }
/// }
///
/// struct Host;
/// impl Ctx for Host {
///     type Delay = NoDelay;
///     fn delay(&mut self) -> NoDelay { NoDelay }
/// }
/// impl PulseCtx<u8, u8> for Host {
///     type PulseTimer = Echo;
///     fn pulse_timer(&mut self, _trig: u8, _echo: u8) -> Echo { Echo }
/// }
///
/// let mut echo = Host.pulse_timer(21, 19);
/// let time = embassy_futures::block_on(echo.measure(Duration::from_micros(10), Duration::from_millis(60)));
/// assert_eq!(time, Some(Duration::from_millis(1)));
/// ```
pub trait PulseCtx<T, E>: Ctx {
    /// The pulse timer it makes, the same type as its `Platform::PulseTimer`.
    type PulseTimer: PulseTimer;

    /// A pulse timer triggering on `trig` and timing the echo on `echo`.
    fn pulse_timer(&mut self, trig: T, echo: E) -> Self::PulseTimer;
}
