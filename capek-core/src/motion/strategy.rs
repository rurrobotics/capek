//! Step strategies: when step timings are computed and how they reach the
//! drivers.
//!
//! A parent component such as the drivetrain plans a move and hands its
//! slices to a [`StepStrategy`], which generates their words with a
//! [`StepGen`] and queues them on the steppers. When the interrupt fires, for
//! example a command, the strategy stops and returns the motion state the
//! parent should replan from.
//!
//! [`Realtime`] generates each slice just before the drivers need it.
//!
//! # Examples
//!
//! Run a 10 mm move slice by slice:
//!
//! ```
//! use capek_core::components::{Stepper, StepperConfig};
//! # use capek_core::driver::{StepWord, StepperDriver};
//! # struct Driver;
//! # impl StepperDriver for Driver {
//! #     const TICK_HZ: u32 = 1_000_000;
//! #     fn set_enabled(&mut self, _on: bool) {}
//! #     fn free(&mut self) -> usize { 8 }
//! #     async fn push(&mut self, _words: &[StepWord]) {}
//! #     async fn finish(&mut self) {}
//! #     fn halt(&mut self) -> u32 { 0 }
//! #     fn take_undelivered(&mut self) -> u32 { 0 }
//! # }
//! use capek_core::motion::profile::State;
//! use capek_core::motion::stepgen::StepGen;
//! use capek_core::motion::strategy::{Realtime, Slice, StepStrategy, Stopped};
//! use capek_core::units::UnitExt;
//! use core::time::Duration;
//!
//! let mut steppers = [Stepper::new(Driver, StepperConfig::default())];
//! let mut stepgen = StepGen::new([0.1.mm()], Driver::TICK_HZ);
//! // 1 mm per slice of 1 ms, for 10 slices.
//! let mut i = 0;
//! let next = || {
//!     i += 1;
//!     let state = State::at((i as f32).mm());
//!     (i <= 10).then(|| Slice { state, axes: [state.s], dt: Duration::from_millis(1) })
//! };
//! let stopped = embassy_futures::block_on(Realtime.run(
//!     &mut stepgen,
//!     &mut steppers,
//!     State::REST,
//!     next,
//!     |_| {},
//!     core::future::pending::<()>(),
//! ));
//! assert!(matches!(stopped, Stopped::Done));
//! assert_eq!(steppers[0].steps(), 100);
//! ```

use crate::components::Stepper;
use crate::driver::StepperDriver;
use crate::motion::profile::State;
use crate::motion::stepgen::StepGen;
use crate::units::Length;
use core::future::{Future, poll_fn};
use core::pin::pin;
use core::task::Poll;
use core::time::Duration;

/// One slice of a planned move: where it ends and how long it lasts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slice<const N: usize> {
    /// The motion state at the end of the slice.
    pub state: State,
    /// Where each axis is at the end of the slice.
    pub axes: [Length; N],
    /// How long the slice lasts.
    pub dt: Duration,
}

/// Why [`StepStrategy::run`] returned.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Stopped<E> {
    /// The slices ran out and every word is queued.
    Done,
    /// The interrupt fired with this event. Replan from the state: the end
    /// of the last slice whose words will all run.
    Interrupted(E, State),
}

/// Decides when slices are generated and how their words reach the drivers.
///
/// See the [module documentation](self) for an example.
#[allow(async_fn_in_trait)]
pub trait StepStrategy<const N: usize> {
    /// Runs the slices `next` gives, starting from `from`, until they run out
    /// or `interrupt` fires.
    ///
    /// It calls `moved` whenever the steppers' positions changed, after
    /// words were queued or taken back, so the parent can track them.
    async fn run<D: StepperDriver, E>(
        &mut self,
        stepgen: &mut StepGen<N>,
        steppers: &mut [Stepper<D>; N],
        from: State,
        next: impl FnMut() -> Option<Slice<N>>,
        moved: impl FnMut(&[Stepper<D>; N]),
        interrupt: impl Future<Output = E>,
    ) -> Stopped<E>;
}

/// Generates each slice just before the drivers need it, with
/// [`StepGen::feed`].
///
/// A move runs ahead of the motors only by what the drivers' queues hold, so
/// nothing is ever taken back: when the interrupt fires, the parent replans
/// from the last slice fed. The task has to come back within the queue depth
/// of the fastest axis, or steps come late.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Realtime;

impl<const N: usize> StepStrategy<N> for Realtime {
    async fn run<D: StepperDriver, E>(
        &mut self,
        stepgen: &mut StepGen<N>,
        steppers: &mut [Stepper<D>; N],
        from: State,
        mut next: impl FnMut() -> Option<Slice<N>>,
        mut moved: impl FnMut(&[Stepper<D>; N]),
        interrupt: impl Future<Output = E>,
    ) -> Stopped<E> {
        let mut interrupt = pin!(interrupt);
        let mut last = from;
        loop {
            if let Poll::Ready(event) = poll_fn(|cx| Poll::Ready(interrupt.as_mut().poll(cx))).await
            {
                return Stopped::Interrupted(event, last);
            }
            let Some(slice) = next() else {
                return Stopped::Done;
            };
            stepgen.feed(steppers, slice.axes, slice.dt).await;
            moved(steppers);
            last = slice.state;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::components::StepperConfig;
    use crate::mock::MockStepper;
    use crate::units::UnitExt;

    /// Pending for as many polls as it holds, then ready.
    struct ReadyAfter(u32);

    impl Future for ReadyAfter {
        type Output = &'static str;
        fn poll(
            mut self: core::pin::Pin<&mut Self>,
            cx: &mut core::task::Context<'_>,
        ) -> Poll<&'static str> {
            if self.0 == 0 {
                return Poll::Ready("stop");
            }
            self.0 -= 1;
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    }

    #[test]
    fn realtime_returns_the_last_slice_fed_when_interrupted() {
        let mut steppers = [Stepper::new(
            MockStepper::default(),
            StepperConfig::default(),
        )];
        let mut stepgen = StepGen::new([1.mm()], MockStepper::TICK_HZ);
        let mut i = 0;
        let next = || {
            i += 1;
            let state = State::at((i as f32).mm());
            Some(Slice {
                state,
                axes: [state.s],
                dt: Duration::from_millis(1),
            })
        };
        let mut moves = 0;
        let stopped = embassy_futures::block_on(Realtime.run(
            &mut stepgen,
            &mut steppers,
            State::REST,
            next,
            |_| moves += 1,
            ReadyAfter(3),
        ));
        // Three slices of one step each went out before the interrupt.
        assert_eq!(stopped, Stopped::Interrupted("stop", State::at(3.mm())));
        assert_eq!(steppers[0].steps(), 3);
        assert_eq!(moves, 3);
    }
}
