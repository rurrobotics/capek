//! Pulse timer for echo-ranging sensors.
//!
//! [`PulseTimer`] drives a trigger pin and times the echo pin's answer with
//! `embassy_time`, for sensors such as the HC-SR04. The waits are async, so
//! other tasks run while a measurement is in flight.
//!
//! Ported from ninja's ultrasonic sensor, which busy-waited on the echo pin
//! with no timeout. This version waits on pin edges and gives up after the
//! timeout, so a missing echo cannot hang the robot.
//!
//! ```ignore
//! use capek_core::driver::PulseTimer as _;
//! use capek_rp::PulseTimer;
//! use core::time::Duration;
//!
//! let mut sonar = PulseTimer::new(p.PIN_21, p.PIN_19);
//! let echo = sonar
//!     .measure(Duration::from_micros(10), Duration::from_millis(30))
//!     .await;
//! ```

use core::time::Duration;
use embassy_rp::Peri;
use embassy_rp::gpio::{Input, Level, Output, Pin, Pull};
use embassy_time::{Instant, Timer, with_timeout};

/// Triggers a device and times the pulse it answers with, using a trigger
/// output and an echo input.
///
/// See the [module documentation](self) for an example.
pub struct PulseTimer<'d> {
    trig: Output<'d>,
    echo: Input<'d>,
}

impl<'d> PulseTimer<'d> {
    /// A pulse timer on `trig`, an output starting low, and `echo`, an input
    /// without pull resistors.
    pub fn new(trig: Peri<'d, impl Pin>, echo: Peri<'d, impl Pin>) -> Self {
        Self {
            trig: Output::new(trig, Level::Low),
            echo: Input::new(echo, Pull::None),
        }
    }
}

/// `d` in embassy-time's microsecond ticks.
fn ticks(d: Duration) -> embassy_time::Duration {
    embassy_time::Duration::from_micros(d.as_micros() as u64)
}

impl capek_core::driver::PulseTimer for PulseTimer<'_> {
    /// Holds the trigger high for `trigger`, then times the echo. The timeout
    /// runs from the end of the trigger. Returns `None` without triggering
    /// while the echo is still high from an earlier ping.
    async fn measure(&mut self, trigger: Duration, timeout: Duration) -> Option<Duration> {
        // An echo still high from the last ping, such as an HC-SR04's 38 ms
        // no-obstacle echo after a shorter timeout, would be timed from its middle.
        if self.echo.is_high() {
            return None;
        }
        self.trig.set_high();
        Timer::after(ticks(trigger)).await;
        self.trig.set_low();
        let echo = async {
            self.echo.wait_for_high().await;
            let start = Instant::now();
            self.echo.wait_for_low().await;
            start.elapsed()
        };
        let width = with_timeout(ticks(timeout), echo).await.ok()?;
        Some(Duration::from_micros(width.as_micros()))
    }
}
