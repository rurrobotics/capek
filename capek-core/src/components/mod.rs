//! Components: what a `robot!` block is built from.
//!
//! A component holds every piece of logic that does not depend on the
//! hardware, and reaches the hardware through a driver supplied by the
//! platform. The same component works on any platform.

mod drivetrain;
mod gpio;
mod hcsr04;
mod proximity;
mod servo;
mod stepper;

pub use drivetrain::{DriveCommand, Drivetrain};
pub use gpio::{Button, ButtonConfig, Output, OutputConfig};
pub use hcsr04::{Hcsr04, Hcsr04Config};
pub use proximity::Proximity;
pub use servo::{Servo, ServoConfig};
pub use stepper::{Stepper, StepperConfig};

// The block modules `robot!` reaches through each component's lookup macro.
#[doc(hidden)]
pub use {
    drivetrain::__capek_Drivetrain, gpio::__capek_Button, gpio::__capek_Output,
    hcsr04::__capek_Hcsr04, proximity::__capek_Proximity, stepper::__capek_Stepper,
};

use crate::units::Length;

/// A sensor that measures the distance to the nearest object.
///
/// `Proximity` and other watchers accept any implementation, so one kind of
/// sensor can replace another, such as a time-of-flight sensor for an
/// [`Hcsr04`].
///
/// ```
/// use capek_core::components::DistanceSensor;
/// use capek_core::units::{Length, UnitExt};
///
/// /// Always sees a wall 300 mm away.
/// struct Wall;
/// impl DistanceSensor for Wall {
///     async fn distance(&mut self) -> Option<Length> {
///         Some(300.mm())
///     }
/// }
///
/// assert_eq!(embassy_futures::block_on(Wall.distance()), Some(300.mm()));
/// ```
#[allow(async_fn_in_trait)]
pub trait DistanceSensor {
    /// Takes a reading, or returns `None` when the sensor gives none, for
    /// example because it is not answering.
    async fn distance(&mut self) -> Option<Length>;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::block::{Fill, Resolve};
    use crate::mock::{MockCtx, MockPin, MockStepper, NoDelay};
    use crate::motion::kinematics::Differential;
    use crate::motion::profile::SCurve;
    use crate::motion::strategy::{Buffered, Realtime};
    use crate::units::{Angle, UnitExt};
    use core::time::Duration;

    /// A 400-step wheel built from its block, as `robot!` builds it.
    fn wheel() -> Stepper<MockStepper> {
        Stepper!(build)(
            <Stepper!(Block)>::new()
                .driver(MockStepper::default())
                .steps_per_rev(400),
            &mut MockCtx,
        )
    }

    fn profile() -> SCurve {
        SCurve!(build)(
            <SCurve!(Block)>::new()
                .max_speed(400.mm_per_s())
                .accel(1200.mm_per_s2())
                .jerk(8000.mm_per_s3()),
            &mut MockCtx,
        )
    }

    #[test]
    fn stepper_block_keeps_the_config_defaults_it_is_not_given() {
        // One revolution at the default single microstep.
        assert_eq!(wheel().steps_for(Angle::deg(360.0)), 400);
    }

    #[test]
    fn drivetrain_block_resolves_a_left_out_strategy_to_realtime() {
        type Built =
            <<<<Drivetrain!(Block) as Fill<Drivetrain!(fields::profile), SCurve>>::Out as Fill<
                Drivetrain!(fields::left),
                Stepper<MockStepper>,
            >>::Out as Fill<Drivetrain!(fields::right), Stepper<MockStepper>>>::Out as Resolve<
                MockCtx,
            >>::Out;
        let drivetrain: Built = Drivetrain!(build)(
            <Drivetrain!(Block)>::new()
                .profile(profile())
                .left(wheel())
                .geometry(Differential::new(56.mm(), 159.mm()))
                .right(wheel()),
            &mut MockCtx,
        );
        let _: &Drivetrain<MockStepper, SCurve, Realtime> = &drivetrain;
    }

    #[test]
    fn a_set_strategy_block_changes_the_drivetrain_type() {
        let strategy = Buffered!(build)(
            <Buffered!(Block)>::new().horizon(Duration::from_millis(20)),
            &mut MockCtx,
        );
        assert_eq!(strategy.checkpoint, Duration::ZERO);
        let drivetrain = Drivetrain!(build)(
            <Drivetrain!(Block)>::new()
                .left(wheel())
                .right(wheel())
                .geometry(Differential::new(56.mm(), 159.mm()))
                .profile(profile())
                .strategy(strategy),
            &mut MockCtx,
        );
        let _: &Drivetrain<MockStepper, SCurve, Buffered> = &drivetrain;
    }

    #[test]
    fn button_block_takes_its_pin_from_the_context() {
        let mut starter: Button<MockPin, NoDelay> = Button!(build)(
            <Button!(Block)>::new()
                .pin(16u8)
                .debounce(Duration::from_millis(20)),
            &mut MockCtx,
        );
        // Pulled up and active low: not pressed.
        assert_eq!(starter.is_pressed(), Ok(false));
    }
}
