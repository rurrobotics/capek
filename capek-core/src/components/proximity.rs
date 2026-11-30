//! A proximity sensor: a distance sensor read periodically, with triggers.
//!
//! # Examples
//!
//! Stop below 60 mm and start again above 80 mm, with each trigger paired
//! with its callback:
//!
//! ```
//! use capek_core::components::{DistanceSensor, Proximity};
//! use capek_core::filter::NoFilter;
//! use capek_core::service::Service;
//! use capek_core::trigger::Trigger::{self, Above, Below};
//! use capek_core::units::{Length, UnitExt};
//! use core::cell::Cell;
//! use core::time::Duration;
//! use embassy_futures::{block_on, select::select};
//! # use embedded_hal_async::delay::DelayNs;
//! # struct NoDelay;
//! # impl DelayNs for NoDelay {
//! #     async fn delay_ns(&mut self, _ns: u32) {}
//! # }
//!
//! /// An obstacle coming closer, then no more readings.
//! struct Script(core::slice::Iter<'static, f32>);
//! impl DistanceSensor for Script {
//!     async fn distance(&mut self) -> Option<Length> {
//!         match self.0.next() {
//!             Some(&mm) => Some(mm.mm()),
//!             None => core::future::pending().await,
//!         }
//!     }
//! }
//!
//! let stopped = Cell::new(false);
//! let stop = || stopped.set(true);
//! let start = || stopped.set(false);
//! let on: [(Trigger<Length>, &dyn Fn()); 2] = [(Below(60.mm()), &stop), (Above(80.mm()), &start)];
//!
//! let sensor = Script([200.0, 50.0, 70.0].iter());
//! let proximity = Proximity::new(sensor, NoFilter, Duration::from_millis(60), NoDelay);
//! // Runs until the script ends.
//! block_on(select(proximity.run(on), core::future::ready(())));
//! assert!(stopped.get());
//! ```

use super::DistanceSensor;
use crate::block::Sensor;
use crate::ctx::Ctx;
use crate::filter::{Filter, NoFilter};
use crate::service::Service;
use crate::trigger::{Trigger, Watcher};
use crate::units::Length;
use core::time::Duration;
use embedded_hal_async::delay::DelayNs;

/// A [`DistanceSensor`] read every `period`, filtered, with triggers.
///
/// It runs as a [`Service`] whose topics are its triggers, each paired with
/// the callback to run when it fires. Callbacks run inside the sensor's task,
/// so they must be short, such as a `send` on a command mutex writer. Any
/// distance sensor fits, so a time-of-flight sensor can replace an
/// [`Hcsr04`](super::Hcsr04) without touching the triggers.
///
/// Like ninja's, it waits `period` after each reading, so readings come
/// `period` plus the time a reading takes apart. A missing reading passes
/// the filter by and reaches the triggers as `None`, firing
/// [`Error`](Trigger::Error).
///
/// See the [module documentation](self) for an example.
#[derive(Debug)]
pub struct Proximity<S, F, T> {
    sensor: S,
    filter: F,
    period: Duration,
    delay: T,
}

impl<S: DistanceSensor, F: Filter, T: DelayNs> Proximity<S, F, T> {
    /// A proximity sensor reading `sensor` every `period`, smoothed by
    /// `filter`, waiting with `delay`.
    pub fn new(sensor: S, filter: F, period: Duration, delay: T) -> Self {
        Self {
            sensor,
            filter,
            period,
            delay,
        }
    }
}

impl<S: DistanceSensor, F: Filter, T: DelayNs> Sensor for Proximity<S, F, T> {
    type Value = Length;
}

impl<S, F, T, const N: usize> Service<[(Trigger<Length>, &dyn Fn()); N]> for Proximity<S, F, T>
where
    S: DistanceSensor,
    F: Filter,
    T: DelayNs,
{
    async fn run(mut self, on: [(Trigger<Length>, &dyn Fn()); N]) -> ! {
        let mut on = on.map(|(trigger, callback)| (Watcher::new(trigger), callback));
        let period = u32::try_from(self.period.as_micros()).unwrap_or(u32::MAX);
        loop {
            let reading = self.sensor.distance().await.map(|d| self.filter.update(d));
            for (watcher, callback) in &mut on {
                if watcher.check(reading) {
                    callback();
                }
            }
            self.delay.delay_us(period).await;
        }
    }
}

#[capek_macros::block(at = crate::components, crate = crate)]
impl<S: DistanceSensor, F: Filter, T: DelayNs> Proximity<S, F, T> {
    fn block<C: Ctx<Delay = T>>(
        ctx: &mut C,
        sensor: S,
        #[default(NoFilter)] filter: F,
        period: Duration,
    ) -> Self {
        Self::new(sensor, filter, period, ctx.delay())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::filter::Ema;
    use crate::trigger::Trigger::{Above, Below, Error};
    use crate::units::UnitExt;
    use core::cell::{Cell, RefCell};
    use embassy_futures::block_on;
    use embassy_futures::select::select;
    use std::rc::Rc;
    use std::vec::Vec;

    /// Gives its readings in order, then never answers again.
    struct Script<I>(I);

    impl<I: Iterator<Item = Option<f32>>> DistanceSensor for Script<I> {
        async fn distance(&mut self) -> Option<Length> {
            match self.0.next() {
                Some(reading) => reading.map(|mm| mm.mm()),
                None => core::future::pending().await,
            }
        }
    }

    /// Returns at once, adding up the time it was asked to wait.
    struct Waited(Rc<Cell<u64>>);

    impl DelayNs for Waited {
        async fn delay_ns(&mut self, ns: u32) {
            self.0.set(self.0.get() + u64::from(ns));
        }
    }

    #[test]
    fn filtered_readings_fire_their_callbacks() {
        let readings = [Some(100.0), Some(40.0), Some(40.0), None, None, Some(100.0)];
        let waited = Rc::default();
        let proximity = Proximity::new(
            Script(readings.into_iter()),
            Ema::new(0.5),
            Duration::from_millis(60),
            Waited(Rc::clone(&waited)),
        );
        let log = RefCell::new(Vec::new());
        let stop = || log.borrow_mut().push("stop");
        let start = || log.borrow_mut().push("start");
        let error = || log.borrow_mut().push("error");
        let on: [(Trigger<Length>, &dyn Fn()); 3] = [
            (Below(60.mm()), &stop),
            (Above(80.mm()), &start),
            (Error, &error),
        ];
        block_on(select(proximity.run(on), core::future::ready(())));
        // Filtered: 100 (above at start), 70, 55 (below), none, none, 77.5.
        assert_eq!(*log.borrow(), ["start", "stop", "error"]);
        assert_eq!(waited.get(), 6 * 60_000_000);
    }
}
