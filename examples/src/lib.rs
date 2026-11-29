//! Code shared by the capek example binaries in `src/bin`.
#![no_std]
#![warn(missing_docs)]

use capek::components::Stepper;
use capek::driver::{StepWord, StepperDriver};
use capek::motion::planner::{Span, Trajectory, plan_speeds};
use capek::motion::profile::{State, Trapezoid};
use capek::motion::stepgen::StepGen;
use capek::units::{Length, UnitExt};
use core::time::Duration;
use embassy_time::Timer;
use heapless::Vec;

/// Drives `stepper` forward by `distance` and back again, forever, along
/// `profile`, with every motor step moving it by `step`.
///
/// The move is planned once per 1 ms slice and turned into step words by a
/// [`StepGen`]. No timer paces the loop: `push` waits while the driver's
/// queue is full, so it stays only a few steps ahead of the motor, and the
/// timing lives in the words themselves.
pub async fn shuttle<D: StepperDriver>(
    stepper: &mut Stepper<D>,
    step: Length,
    distance: Length,
    profile: Trapezoid,
) -> ! {
    let dt = Duration::from_millis(1);
    let mut stepgen = StepGen::new([step], D::TICK_HZ);
    stepper.enable();
    loop {
        for forward in [true, false] {
            let spans = [Span::new(distance)];
            let pieces = plan_speeds(&profile, &spans, 0.mm_per_s(), 0.mm_per_s());
            let mut trajectory = Trajectory::new(profile, pieces, State::REST);
            while !trajectory.is_done() {
                let s = trajectory.advance(dt).s;
                let position = if forward { s } else { distance - s };
                let mut words: Vec<StepWord, 32> = Vec::new();
                stepgen.slice([position], dt, |_, word| {
                    words.push(word).expect("at most 32 steps per 1 ms slice");
                });
                stepper.push(&words).await;
            }
            stepper.finish().await;
            Timer::after_millis(500).await;
        }
    }
}
