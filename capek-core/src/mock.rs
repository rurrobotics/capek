//! Drivers for host tests that record what they are asked to do.

use crate::ctx::{Ctx, InputCtx, OutputCtx, Pull, PulseCtx};
use crate::driver::{PulseTimer, ServoDriver, StepWord, StepperDriver};
use core::convert::Infallible;
use core::time::Duration;
use embedded_hal::digital::{ErrorType, InputPin, OutputPin};
use embedded_hal_async::digital::Wait;
use std::vec::Vec;

/// Records every word and enable change; `halt` reports `undone` steps.
#[derive(Debug, Default)]
pub struct MockStepper {
    pub words: Vec<StepWord>,
    pub enabled: bool,
    pub undone: u32,
}

impl StepperDriver for MockStepper {
    const TICK_HZ: u32 = 1_000_000;

    fn set_enabled(&mut self, on: bool) {
        self.enabled = on;
    }

    fn free(&mut self) -> usize {
        usize::MAX
    }

    async fn push(&mut self, words: &[StepWord]) {
        self.words.extend_from_slice(words);
    }

    async fn finish(&mut self) {}

    fn halt(&mut self) -> u32 {
        core::mem::take(&mut self.undone)
    }

    fn take_undelivered(&mut self) -> u32 {
        0
    }
}

/// Records the last pulse and whether pulses are being sent.
#[derive(Debug, Default)]
pub struct MockServo {
    pub pulse: Duration,
    pub enabled: bool,
}

impl ServoDriver for MockServo {
    fn set_pulse(&mut self, width: Duration) {
        self.pulse = width;
    }

    fn set_enabled(&mut self, on: bool) {
        self.enabled = on;
    }
}

/// A pin with a settable level that records which levels it waited for.
/// Waiting succeeds at once.
#[derive(Debug, Default)]
pub struct MockPin {
    pub level: bool,
    pub waited: Vec<bool>,
}

impl MockPin {
    pub fn low() -> Self {
        Self::default()
    }
}

impl ErrorType for MockPin {
    type Error = Infallible;
}

impl InputPin for MockPin {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(self.level)
    }

    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(!self.level)
    }
}

impl OutputPin for MockPin {
    fn set_high(&mut self) -> Result<(), Infallible> {
        self.level = true;
        Ok(())
    }

    fn set_low(&mut self) -> Result<(), Infallible> {
        self.level = false;
        Ok(())
    }
}

impl Wait for MockPin {
    async fn wait_for_high(&mut self) -> Result<(), Infallible> {
        self.waited.push(true);
        Ok(())
    }

    async fn wait_for_low(&mut self) -> Result<(), Infallible> {
        self.waited.push(false);
        Ok(())
    }

    async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
        self.waited.push(true);
        Ok(())
    }

    async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
        self.waited.push(false);
        Ok(())
    }

    async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

/// Returns from every delay at once.
#[derive(Debug, Default)]
pub struct NoDelay;

impl embedded_hal_async::delay::DelayNs for NoDelay {
    async fn delay_ns(&mut self, _ns: u32) {}
}

/// Answers every measurement with `echo` and records what it was asked for.
#[derive(Debug)]
pub struct MockPulseTimer {
    pub echo: Option<Duration>,
    pub asked: Option<(Duration, Duration)>,
}

impl MockPulseTimer {
    pub fn new(echo: Option<Duration>) -> Self {
        Self { echo, asked: None }
    }
}

impl PulseTimer for MockPulseTimer {
    async fn measure(&mut self, trigger: Duration, timeout: Duration) -> Option<Duration> {
        self.asked = Some((trigger, timeout));
        self.echo
    }
}

/// A context whose pins are numbers: inputs read their pull resistor's
/// level, outputs start low, and pulse timers hear no echo.
#[derive(Debug, Default)]
pub struct MockCtx;

impl Ctx for MockCtx {
    type Delay = NoDelay;
    fn delay(&mut self) -> NoDelay {
        NoDelay
    }
}

impl InputCtx<u8> for MockCtx {
    type Input = MockPin;
    fn input(&mut self, _pin: u8, pull: Pull) -> MockPin {
        MockPin {
            level: pull == Pull::Up,
            waited: Vec::new(),
        }
    }
}

impl OutputCtx<u8> for MockCtx {
    type Output = MockPin;
    fn output(&mut self, _pin: u8) -> MockPin {
        MockPin::low()
    }
}

impl PulseCtx<u8, u8> for MockCtx {
    type PulseTimer = MockPulseTimer;
    fn pulse_timer(&mut self, _trig: u8, _echo: u8) -> MockPulseTimer {
        MockPulseTimer::new(None)
    }
}
