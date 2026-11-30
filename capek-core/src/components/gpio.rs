//! Buttons and plain outputs on digital pins.

use crate::ctx::{InputCtx, OutputCtx, Pull};
use core::time::Duration;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::digital::Wait;

/// Settings of a [`Button`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ButtonConfig {
    /// Whether the pin reads low while pressed, as for a button to ground
    /// with a pull-up. The default.
    pub active_low: bool,
    /// How long a level must hold before a wait accepts it, or `None`, the
    /// default, to accept it at once.
    pub debounce: Option<Duration>,
}

impl Default for ButtonConfig {
    fn default() -> Self {
        Self {
            active_low: true,
            debounce: None,
        }
    }
}

/// A button or switch on an input pin, such as the starter cord.
///
/// It waits on pin edges instead of polling. Debouncing is optional: with
/// [`debounce`](ButtonConfig::debounce) set, a wait accepts a level only once
/// it still holds after that long, waiting on `delay`. Without it, a
/// bouncing contact can report a press more than once.
///
/// ```
/// use capek_core::components::{Button, ButtonConfig};
/// # use core::convert::Infallible;
/// # use embedded_hal::digital::{ErrorType, InputPin};
/// # use embedded_hal_async::digital::Wait;
/// # struct Pin(bool);
/// # impl ErrorType for Pin { type Error = Infallible; }
/// # impl InputPin for Pin {
/// #     fn is_high(&mut self) -> Result<bool, Infallible> { Ok(self.0) }
/// #     fn is_low(&mut self) -> Result<bool, Infallible> { Ok(!self.0) }
/// # }
/// # impl Wait for Pin {
/// #     async fn wait_for_high(&mut self) -> Result<(), Infallible> { Ok(()) }
/// #     async fn wait_for_low(&mut self) -> Result<(), Infallible> { Ok(()) }
/// #     async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> { Ok(()) }
/// #     async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> { Ok(()) }
/// #     async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> { Ok(()) }
/// # }
/// # struct Delay;
/// # impl embedded_hal_async::delay::DelayNs for Delay {
/// #     async fn delay_ns(&mut self, _ns: u32) {}
/// # }
/// use core::time::Duration;
///
/// // A starter cord to ground with a pull-up reads low while pulled.
/// let config = ButtonConfig { debounce: Some(Duration::from_millis(20)), ..Default::default() };
/// let mut starter = Button::new(Pin(false), Delay, config);
/// assert_eq!(starter.is_pressed(), Ok(true));
/// ```
#[derive(Debug)]
pub struct Button<I: InputPin + Wait, T: DelayNs> {
    pin: I,
    delay: T,
    config: ButtonConfig,
}

impl<I: InputPin + Wait, T: DelayNs> Button<I, T> {
    /// A button on `pin`, debouncing with `delay` if its config asks to.
    pub fn new(pin: I, delay: T, config: ButtonConfig) -> Self {
        Self { pin, delay, config }
    }

    /// Whether the button is pressed now.
    pub fn is_pressed(&mut self) -> Result<bool, I::Error> {
        if self.config.active_low {
            self.pin.is_low()
        } else {
            self.pin.is_high()
        }
    }

    /// Waits until the button is pressed, returning at once if it already is
    /// and has stayed so for the debounce time.
    pub async fn wait_pressed(&mut self) -> Result<(), I::Error> {
        self.wait_until(true).await
    }

    /// Waits until the button is released, returning at once if it already
    /// is and has stayed so for the debounce time.
    pub async fn wait_released(&mut self) -> Result<(), I::Error> {
        self.wait_until(false).await
    }

    /// Waits for the next press: for the button to be released, if it is
    /// held, and then pressed.
    pub async fn wait_press(&mut self) -> Result<(), I::Error> {
        self.wait_released().await?;
        self.wait_pressed().await
    }

    /// Waits until the button is `pressed` or not, and still is after the
    /// debounce time.
    async fn wait_until(&mut self, pressed: bool) -> Result<(), I::Error> {
        loop {
            if pressed == self.config.active_low {
                self.pin.wait_for_low().await?;
            } else {
                self.pin.wait_for_high().await?;
            }
            let Some(debounce) = self.config.debounce else {
                return Ok(());
            };
            let us = u32::try_from(debounce.as_micros()).unwrap_or(u32::MAX);
            self.delay.delay_us(us).await;
            if self.is_pressed()? == pressed {
                return Ok(());
            }
        }
    }
}

/// Settings of an [`Output`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OutputConfig {
    /// Whether the pin is driven low to switch the output on, as for an LED
    /// to the supply. Off by default.
    pub active_low: bool,
}

/// A plain digital output, such as an LED, a relay or a pump.
///
/// ```
/// use capek_core::components::{Output, OutputConfig};
/// # use core::convert::Infallible;
/// # use embedded_hal::digital::{ErrorType, OutputPin};
/// # struct Pin(bool);
/// # impl ErrorType for Pin { type Error = Infallible; }
/// # impl OutputPin for Pin {
/// #     fn set_high(&mut self) -> Result<(), Infallible> { self.0 = true; Ok(()) }
/// #     fn set_low(&mut self) -> Result<(), Infallible> { self.0 = false; Ok(()) }
/// # }
///
/// let mut led = Output::new(Pin(false), OutputConfig::default());
/// led.on().unwrap();
/// assert!(led.is_on());
/// led.toggle().unwrap();
/// assert!(!led.is_on());
/// ```
#[derive(Debug)]
pub struct Output<O: OutputPin> {
    pin: O,
    config: OutputConfig,
    on: bool,
}

impl<O: OutputPin> Output<O> {
    /// An output on `pin`, switched off.
    pub fn new(pin: O, config: OutputConfig) -> Self {
        let mut output = Self {
            pin,
            config,
            on: true,
        };
        // An error here shows on the first switch; the state stays off.
        let _ = output.set(false);
        output.on = false;
        output
    }

    /// Switches the output on or off.
    pub fn set(&mut self, on: bool) -> Result<(), O::Error> {
        if on != self.config.active_low {
            self.pin.set_high()?;
        } else {
            self.pin.set_low()?;
        }
        self.on = on;
        Ok(())
    }

    /// Switches the output on.
    pub fn on(&mut self) -> Result<(), O::Error> {
        self.set(true)
    }

    /// Switches the output off.
    pub fn off(&mut self) -> Result<(), O::Error> {
        self.set(false)
    }

    /// Switches the output to the other state.
    pub fn toggle(&mut self) -> Result<(), O::Error> {
        self.set(!self.on)
    }

    /// Whether the output is on.
    pub fn is_on(&self) -> bool {
        self.on
    }
}

#[capek_macros::block(at = crate::components, crate = crate)]
impl<I: InputPin + Wait, T: DelayNs> Button<I, T> {
    fn block<P, C: InputCtx<P, Input = I, Delay = T>>(
        ctx: &mut C,
        pin: P,
        #[default(Pull::Up)] pull: Pull,
        #[default(ButtonConfig::default().active_low)] active_low: bool,
        debounce: Option<Duration>,
    ) -> Self {
        let delay = ctx.delay();
        Self::new(
            ctx.input(pin, pull),
            delay,
            ButtonConfig {
                active_low,
                debounce,
            },
        )
    }
}

#[capek_macros::block(at = crate::components, crate = crate)]
impl<O: OutputPin> Output<O> {
    fn block<P, C: OutputCtx<P, Output = O>>(
        ctx: &mut C,
        pin: P,
        #[default(OutputConfig::default().active_low)] active_low: bool,
    ) -> Self {
        Self::new(ctx.output(pin), OutputConfig { active_low })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mock::{MockPin, NoDelay};
    use embassy_futures::block_on;

    #[test]
    fn active_low_button() {
        let mut b = Button::new(MockPin::low(), NoDelay, ButtonConfig::default());
        assert_eq!(b.is_pressed(), Ok(true));
        b.pin.level = true;
        assert_eq!(b.is_pressed(), Ok(false));
    }

    #[test]
    fn active_high_button() {
        let config = ButtonConfig {
            active_low: false,
            ..Default::default()
        };
        let mut b = Button::new(MockPin::low(), NoDelay, config);
        assert_eq!(b.is_pressed(), Ok(false));
    }

    #[test]
    fn waits_for_the_right_level() {
        let mut b = Button::new(MockPin::low(), NoDelay, ButtonConfig::default());
        block_on(b.wait_pressed()).unwrap();
        assert_eq!(b.pin.waited, [false]);
        block_on(b.wait_press()).unwrap();
        // A press is a release followed by a press.
        assert_eq!(b.pin.waited, [false, true, false]);
    }

    /// Whatever level it waits for, it is there; then the delay moves it to
    /// the next level of `script`, as a bouncing contact would.
    struct Bouncy {
        level: std::rc::Rc<core::cell::Cell<bool>>,
        waits: u32,
    }

    impl embedded_hal::digital::ErrorType for Bouncy {
        type Error = core::convert::Infallible;
    }

    impl InputPin for Bouncy {
        fn is_high(&mut self) -> Result<bool, Self::Error> {
            Ok(self.level.get())
        }
        fn is_low(&mut self) -> Result<bool, Self::Error> {
            Ok(!self.level.get())
        }
    }

    impl Wait for Bouncy {
        async fn wait_for_high(&mut self) -> Result<(), Self::Error> {
            self.waits += 1;
            self.level.set(true);
            Ok(())
        }
        async fn wait_for_low(&mut self) -> Result<(), Self::Error> {
            self.waits += 1;
            self.level.set(false);
            Ok(())
        }
        async fn wait_for_rising_edge(&mut self) -> Result<(), Self::Error> {
            self.wait_for_high().await
        }
        async fn wait_for_falling_edge(&mut self) -> Result<(), Self::Error> {
            self.wait_for_low().await
        }
        async fn wait_for_any_edge(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    struct Settles {
        level: std::rc::Rc<core::cell::Cell<bool>>,
        script: std::vec::IntoIter<bool>,
    }

    impl DelayNs for Settles {
        async fn delay_ns(&mut self, _ns: u32) {
            if let Some(level) = self.script.next() {
                self.level.set(level);
            }
        }
    }

    #[test]
    fn debouncing_waits_out_a_bounce() {
        let level = std::rc::Rc::new(core::cell::Cell::new(true));
        let pin = Bouncy {
            level: std::rc::Rc::clone(&level),
            waits: 0,
        };
        // Pulled low, it bounces back high once, then holds low.
        let delay = Settles {
            level: std::rc::Rc::clone(&level),
            script: std::vec![true, false].into_iter(),
        };
        let config = ButtonConfig {
            debounce: Some(Duration::from_millis(20)),
            ..Default::default()
        };
        let mut b = Button::new(pin, delay, config);
        block_on(b.wait_pressed()).unwrap();
        assert_eq!(b.pin.waits, 2);
        assert_eq!(b.is_pressed(), Ok(true));
    }

    #[test]
    fn output_levels() {
        let mut o = Output::new(MockPin::low(), OutputConfig::default());
        assert!(!o.pin.level);
        o.on().unwrap();
        assert!(o.pin.level && o.is_on());

        let mut o = Output::new(MockPin::low(), OutputConfig { active_low: true });
        // Off means high for an active-low output.
        assert!(o.pin.level && !o.is_on());
        o.toggle().unwrap();
        assert!(!o.pin.level && o.is_on());
    }
}
