//! Servo driver on hardware PWM.
//!
//! [`PwmServo`] drives a hobby servo from one output of a PWM slice: a pulse
//! every 20 ms, as wide as the component asks. No PIO is involved, so servos
//! leave the state machines to the steppers. The RP2040 has 8 slices and the
//! RP2350 12, each with two outputs, A and B, that share one period. Every
//! GPIO maps to one fixed slice and output, as listed in embassy-rp's
//! `ChannelAPin` and `ChannelBPin` implementations: GPIO 0 is slice 0 A,
//! GPIO 1 slice 0 B, GPIO 2 slice 1 A, and so on.
//!
//! The slice counts in microseconds, so the pulse width has 1 µs steps.
//!
//! Ported from ninja's PIO-based servo, with the same 20 ms period. The
//! pulse range and the angle mapping live in the `Servo` component.
//!
//! ```ignore
//! use capek_core::driver::ServoDriver;
//! use capek_rp::PwmServo;
//! use core::time::Duration;
//!
//! let mut gripper = PwmServo::a(p.PWM_SLICE7, p.PIN_14);
//! gripper.set_pulse(Duration::from_micros(1500));
//! gripper.set_enabled(true);
//!
//! // Two servos on the two outputs of one slice.
//! let (left, right) = PwmServo::pair(p.PWM_SLICE1, p.PIN_2, p.PIN_3);
//! ```

use capek_core::driver::ServoDriver;
use core::time::Duration;
use embassy_rp::Peri;
use embassy_rp::pwm::{ChannelAPin, ChannelBPin, Config, Pwm, PwmOutput, SetDutyCycle, Slice};

/// Slice counts per period: 20 ms at one count per microsecond.
const TOP: u16 = 20_000 - 1;

/// A slice configuration counting microseconds, with a 20 ms period and no
/// pulse yet.
fn config() -> Config {
    let mut cfg = Config::default();
    // shortcut: the divider is whole MHz of clk_sys, exact for the default
    // 125 MHz and 150 MHz; compute the fraction if clk_sys is ever not.
    cfg.divider *= (embassy_rp::clocks::clk_sys_freq() / 1_000_000) as u16;
    cfg.top = TOP;
    cfg
}

/// Servo driver on one output of a hardware PWM slice.
///
/// See the [module documentation](self) for how it works and an example.
pub struct PwmServo<'d> {
    out: PwmOutput<'d>,
    /// Pulse width in microseconds, kept while the servo is disabled.
    pulse: u16,
    enabled: bool,
}

impl<'d> PwmServo<'d> {
    fn new(out: Option<PwmOutput<'d>>) -> Self {
        Self {
            // `split` returns an output for every pin the slice was built with.
            out: out.expect("PWM slice built with this output"),
            pulse: 0,
            enabled: false,
        }
    }

    /// A servo on output A of `slice`.
    pub fn a<T: Slice>(slice: Peri<'d, T>, pin: Peri<'d, impl ChannelAPin<T>>) -> Self {
        Self::new(Pwm::new_output_a(slice, pin, config()).split().0)
    }

    /// A servo on output B of `slice`.
    pub fn b<T: Slice>(slice: Peri<'d, T>, pin: Peri<'d, impl ChannelBPin<T>>) -> Self {
        Self::new(Pwm::new_output_b(slice, pin, config()).split().1)
    }

    /// Two servos on outputs A and B of `slice`.
    pub fn pair<T: Slice>(
        slice: Peri<'d, T>,
        a: Peri<'d, impl ChannelAPin<T>>,
        b: Peri<'d, impl ChannelBPin<T>>,
    ) -> (Self, Self) {
        let (a, b) = Pwm::new_output_ab(slice, a, b, config()).split();
        (Self::new(a), Self::new(b))
    }

    fn apply(&mut self) {
        let duty = if self.enabled { self.pulse } else { 0 };
        // Cannot fail: `duty` is at most `TOP`, the slice's top.
        let _ = self.out.set_duty_cycle(duty);
    }
}

impl ServoDriver for PwmServo<'_> {
    /// Sets the pulse width, capped at the 20 ms period.
    fn set_pulse(&mut self, width: Duration) {
        self.pulse = width.as_micros().min(u128::from(TOP)) as u16;
        self.apply();
    }

    /// Starts or stops the pulses. Without pulses most servos go limp.
    fn set_enabled(&mut self, on: bool) {
        self.enabled = on;
        self.apply();
    }
}
