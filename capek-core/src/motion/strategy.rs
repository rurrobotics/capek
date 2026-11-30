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
//! [`Buffered`] generates batches ahead and lets the DMA send one while the
//! next is generated, taking back what was not delivered when interrupted.
//! [`Precomputed`] is a `Buffered` that generates a whole move before it
//! starts.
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
use crate::driver::{StepWord, StepperDriver};
use crate::motion::profile::State;
use crate::motion::stepgen::{SLICE_WORDS, StepGen};
use crate::units::Length;
use core::future::{Future, poll_fn};
use core::pin::{Pin, pin};
use core::task::Poll;
use core::time::Duration;
use embassy_futures::join::join_array;
use embassy_futures::select::{Either, select};
use embassy_futures::yield_now;
use heapless::Vec;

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

/// Generates batches of up to half the horizon ahead: the DMA sends one
/// batch while the CPU generates the next.
///
/// Each batch holds up to `WORDS` words per axis and `CHECKPOINTS`
/// checkpoints: slice boundaries at least `checkpoint` apart and the end of
/// the batch, each with a copy of the generator and the motion state. When
/// the interrupt fires, it drops the push, asks each stepper how many words
/// never reached its queue, sends the words up to the next checkpoint, and
/// rewinds the generator to it: the parent replans from there. Other tasks may hold the executor for up to half the horizon
/// without a step coming late, as long as generating a batch takes less time
/// than sending one lasts.
///
/// On RP the drivers convert words 32 at a time before the DMA sees them, so
/// the DMA runs at most 32 words ahead of the CPU; the batch being sent is
/// polled between the slices of the next to keep it going.
///
/// ```
/// use capek_core::components::{Stepper, StepperConfig};
/// # use capek_core::driver::{StepWord, StepperDriver};
/// # struct Driver;
/// # impl StepperDriver for Driver {
/// #     const TICK_HZ: u32 = 1_000_000;
/// #     fn set_enabled(&mut self, _on: bool) {}
/// #     fn free(&mut self) -> usize { 8 }
/// #     async fn push(&mut self, _words: &[StepWord]) {}
/// #     async fn finish(&mut self) {}
/// #     fn halt(&mut self) -> u32 { 0 }
/// #     fn take_undelivered(&mut self) -> u32 { 0 }
/// # }
/// use capek_core::motion::profile::State;
/// use capek_core::motion::stepgen::StepGen;
/// use capek_core::motion::strategy::{Buffered, Slice, StepStrategy, Stopped};
/// use capek_core::units::UnitExt;
/// use core::time::Duration;
///
/// let mut steppers = [Stepper::new(Driver, StepperConfig::default())];
/// let mut stepgen = StepGen::new([0.1.mm()], Driver::TICK_HZ);
/// let mut i = 0;
/// let next = || {
///     i += 1;
///     let state = State::at((i as f32).mm());
///     (i <= 10).then(|| Slice { state, axes: [state.s], dt: Duration::from_millis(1) })
/// };
/// let mut buffered = Buffered::new(Duration::from_millis(20));
/// let stopped = embassy_futures::block_on(buffered.run(
///     &mut stepgen,
///     &mut steppers,
///     State::REST,
///     next,
///     |_| {},
///     core::future::pending::<()>(),
/// ));
/// assert!(matches!(stopped, Stopped::Done));
/// assert_eq!(steppers[0].steps(), 100);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Buffered<const WORDS: usize = 64, const CHECKPOINTS: usize = 16> {
    /// How far ahead of the motors steps are generated, at most.
    pub horizon: Duration,
    /// The least time between checkpoints; zero for one at every slice. The
    /// longer it is, the further an interrupted move runs on.
    pub checkpoint: Duration,
}

impl Buffered {
    /// Generates up to `horizon` ahead, in batches of the default sizes,
    /// with a checkpoint at every slice.
    pub const fn new(horizon: Duration) -> Self {
        Self {
            horizon,
            checkpoint: Duration::ZERO,
        }
    }
}

/// A [`Buffered`] that generates a whole move before it starts, if the move
/// fits a batch, as ninja's delay tables did. Build it with
/// [`Buffered::precomputed`].
///
/// A longer move goes on batch by batch. A command stops it at the next
/// checkpoint, at most 10 ms on; the stop is generated then, so the motion
/// may pause while it is computed if the queues run dry first. The default
/// sizes take about 48 KB with two axes.
pub type Precomputed<const WORDS: usize = 2048, const CHECKPOINTS: usize = 128> =
    Buffered<WORDS, CHECKPOINTS>;

impl Precomputed {
    /// Generates as much of each move as a batch of 2048 words per axis
    /// holds before it starts, with a checkpoint every 10 ms.
    ///
    /// ```
    /// use capek_core::motion::strategy::{Buffered, Precomputed};
    /// use core::time::Duration;
    ///
    /// let precomputed: Precomputed = Buffered::precomputed();
    /// assert_eq!(precomputed.checkpoint, Duration::from_millis(10));
    /// ```
    pub const fn precomputed() -> Self {
        Self {
            horizon: Duration::MAX,
            checkpoint: Duration::from_millis(10),
        }
    }
}

impl<const N: usize, const W: usize, const C: usize> StepStrategy<N> for Buffered<W, C> {
    async fn run<D: StepperDriver, E>(
        &mut self,
        stepgen: &mut StepGen<N>,
        steppers: &mut [Stepper<D>; N],
        from: State,
        mut next: impl FnMut() -> Option<Slice<N>>,
        mut moved: impl FnMut(&[Stepper<D>; N]),
        interrupt: impl Future<Output = E>,
    ) -> Stopped<E> {
        const {
            assert!(W >= SLICE_WORDS, "a batch must hold the largest slice");
            assert!(
                C >= 3,
                "a batch needs a checkpoint at each end of a slice and one spare"
            );
        }
        let half = self.horizon / 2;
        let mut interrupt = pin!(interrupt);
        let mut carry = None;
        let mut a = Batch::<N, W, C>::new(Checkpoint {
            state: from,
            stepgen: stepgen.clone(),
            words: [0; N],
        });
        let every = self.checkpoint;
        while a.fill(stepgen, &mut next, &mut carry, half, every) {}
        loop {
            if a.is_empty() {
                return Stopped::Done;
            }
            let mut b = Batch::<N, W, C>::new(a.end().restart());
            let event = {
                let mut k = 0;
                let mut push = pin!(join_array(steppers.each_mut().map(|stepper| {
                    let words = &a.words[k];
                    k += 1;
                    stepper.push(words)
                })));
                // Generate B while A goes out, polling A between slices so
                // the driver keeps its DMA going.
                let mut sent = false;
                loop {
                    if !sent {
                        sent = poll(push.as_mut()).await.is_some();
                    }
                    if !b.fill(stepgen, &mut next, &mut carry, half, every) {
                        break;
                    }
                }
                if sent {
                    None
                } else {
                    match select(push.as_mut(), interrupt.as_mut()).await {
                        Either::First(_) => None,
                        Either::Second(event) => Some(event),
                    }
                }
            };
            let event = match event {
                Some(event) => Some(event),
                None => poll(interrupt.as_mut()).await,
            };
            if let Some(event) = event {
                // The push is dropped: take back what it did not deliver.
                let delivered: [usize; N] = core::array::from_fn(|k| {
                    a.words[k]
                        .len()
                        .saturating_sub(steppers[k].take_undelivered() as usize)
                });
                let end = a
                    .checkpoints
                    .iter()
                    .find(|c| (0..N).all(|k| c.words[k] >= delivered[k]))
                    .expect("the last checkpoint covers the whole batch");
                // Send the words up to the next checkpoint.
                let mut k = 0;
                join_array(steppers.each_mut().map(|stepper| {
                    let words = &a.words[k][delivered[k]..end.words[k]];
                    k += 1;
                    stepper.push(words)
                }))
                .await;
                moved(steppers);
                *stepgen = end.stepgen.clone();
                return Stopped::Interrupted(event, end.state);
            }
            moved(steppers);
            a = b;
            // A batch of slices without a step pushes nothing that waits.
            yield_now().await;
        }
    }
}

/// Polls `future` once, with the task's waker.
async fn poll<F: Future>(mut future: Pin<&mut F>) -> Option<F::Output> {
    poll_fn(|cx| {
        Poll::Ready(match future.as_mut().poll(cx) {
            Poll::Ready(out) => Some(out),
            Poll::Pending => None,
        })
    })
    .await
}

/// A slice boundary to rewind to.
#[derive(Debug, Clone)]
struct Checkpoint<const N: usize> {
    state: State,
    stepgen: StepGen<N>,
    /// Words each axis has in the batch up to here.
    words: [usize; N],
}

impl<const N: usize> Checkpoint<N> {
    /// The same boundary as the start of the next batch.
    fn restart(&self) -> Self {
        Self {
            words: [0; N],
            ..self.clone()
        }
    }
}

/// A slice turned into words, with the generator as it left it.
struct Generated<const N: usize> {
    state: State,
    dt: Duration,
    stepgen: StepGen<N>,
    words: [Vec<StepWord, SLICE_WORDS>; N],
}

/// Words of whole slices for each axis, and the boundaries between them.
struct Batch<const N: usize, const W: usize, const C: usize> {
    words: [Vec<StepWord, W>; N],
    checkpoints: Vec<Checkpoint<N>, C>,
    /// The boundary after the last slice, while it is not a checkpoint.
    tail: Option<Checkpoint<N>>,
    time: Duration,
    /// Time since the last checkpoint.
    since: Duration,
}

impl<const N: usize, const W: usize, const C: usize> Batch<N, W, C> {
    fn new(start: Checkpoint<N>) -> Self {
        let mut checkpoints = Vec::new();
        let _ = checkpoints.push(start);
        Self {
            words: core::array::from_fn(|_| Vec::new()),
            checkpoints,
            tail: None,
            time: Duration::ZERO,
            since: Duration::ZERO,
        }
    }

    fn is_empty(&self) -> bool {
        self.checkpoints.len() == 1 && self.tail.is_none()
    }

    fn end(&self) -> &Checkpoint<N> {
        self.checkpoints
            .last()
            .expect("a batch starts with a checkpoint")
    }

    /// Adds the next slice, the one carried over or a new one from `next`,
    /// taking a checkpoint once `every` has passed since the last. Returns
    /// false once the batch covers `half`, is full, or the slices ran out,
    /// and then ends the batch with a checkpoint; a slice that does not fit
    /// is carried to the next batch.
    fn fill(
        &mut self,
        stepgen: &mut StepGen<N>,
        next: &mut impl FnMut() -> Option<Slice<N>>,
        carry: &mut Option<Generated<N>>,
        half: Duration,
        every: Duration,
    ) -> bool {
        let added = self.add(stepgen, next, carry, half, every);
        if !added && let Some(tail) = self.tail.take() {
            // There is always room: `add` keeps one checkpoint spare.
            let _ = self.checkpoints.push(tail);
        }
        added
    }

    fn add(
        &mut self,
        stepgen: &mut StepGen<N>,
        next: &mut impl FnMut() -> Option<Slice<N>>,
        carry: &mut Option<Generated<N>>,
        half: Duration,
        every: Duration,
    ) -> bool {
        if self.time >= half {
            return false;
        }
        let slice = match carry.take() {
            Some(slice) => slice,
            None => match next() {
                Some(slice) => generate(stepgen, slice),
                None => return false,
            },
        };
        // Room for the slice's words and a spare checkpoint, its own or the
        // one ending the batch.
        let fits = self.checkpoints.len() + 1 < C
            && (0..N).all(|k| self.words[k].len() + slice.words[k].len() <= W);
        if !fits {
            assert!(!self.is_empty(), "an empty batch holds any slice");
            *carry = Some(slice);
            return false;
        }
        for k in 0..N {
            let _ = self.words[k].extend_from_slice(&slice.words[k]);
        }
        self.time += slice.dt;
        self.since += slice.dt;
        let boundary = Checkpoint {
            state: slice.state,
            stepgen: slice.stepgen,
            words: core::array::from_fn(|k| self.words[k].len()),
        };
        if self.since >= every {
            let _ = self.checkpoints.push(boundary);
            self.tail = None;
            self.since = Duration::ZERO;
        } else {
            self.tail = Some(boundary);
        }
        true
    }
}

/// Runs `slice` through `stepgen` into words.
fn generate<const N: usize>(stepgen: &mut StepGen<N>, slice: Slice<N>) -> Generated<N> {
    let mut words: [Vec<StepWord, SLICE_WORDS>; N] = core::array::from_fn(|_| Vec::new());
    stepgen.slice(slice.axes, slice.dt, |k, w| {
        words[k]
            .push(w)
            .expect("more steps in one slice than SLICE_WORDS")
    });
    Generated {
        state: slice.state,
        dt: slice.dt,
        stepgen: stepgen.clone(),
        words,
    }
}

#[capek_macros::block(at = crate::motion::strategy, crate = crate)]
impl Realtime {
    fn block() -> Self {
        Realtime
    }
}

#[capek_macros::block(at = crate::motion::strategy, crate = crate)]
impl Buffered {
    fn block(horizon: Duration, #[default(Duration::ZERO)] checkpoint: Duration) -> Self {
        Buffered {
            horizon,
            checkpoint,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::components::StepperConfig;
    use crate::mock::MockStepper;
    use crate::units::UnitExt;
    use core::cell::{Cell, RefCell};
    use std::rc::Rc;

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

    /// Records the words it is given. Once it holds `accept` words, it stalls
    /// on the push that goes past, keeping that push's rest undelivered; it
    /// stalls only once.
    struct Partial {
        log: Rc<RefCell<std::vec::Vec<StepWord>>>,
        pushes: Rc<RefCell<std::vec::Vec<usize>>>,
        accept: usize,
        undelivered: u32,
    }

    impl Partial {
        fn new(accept: usize) -> Self {
            Self {
                log: Rc::default(),
                pushes: Rc::default(),
                accept,
                undelivered: 0,
            }
        }
    }

    impl StepperDriver for Partial {
        const TICK_HZ: u32 = 1_000_000;
        fn set_enabled(&mut self, _on: bool) {}
        fn free(&mut self) -> usize {
            usize::MAX
        }
        async fn push(&mut self, words: &[StepWord]) {
            self.pushes.borrow_mut().push(words.len());
            let room = self.accept.saturating_sub(self.log.borrow().len());
            if words.len() > room {
                self.log.borrow_mut().extend_from_slice(&words[..room]);
                self.undelivered += (words.len() - room) as u32;
                self.accept = usize::MAX;
                core::future::pending::<()>().await;
            }
            self.log.borrow_mut().extend_from_slice(words);
        }
        async fn finish(&mut self) {}
        fn halt(&mut self) -> u32 {
            0
        }
        fn take_undelivered(&mut self) -> u32 {
            core::mem::take(&mut self.undelivered)
        }
    }

    /// Ten slices of 1 ms moving one axis `mm` each, counted in `i`.
    fn source(i: &Cell<u32>, mm: f32) -> impl FnMut() -> Option<Slice<1>> + '_ {
        move || {
            let n = i.get() + 1;
            i.set(n);
            let state = State::at((n as f32 * mm).mm());
            (n <= 10).then_some(Slice {
                state,
                axes: [state.s],
                dt: Duration::from_millis(1),
            })
        }
    }

    /// The words of the ten slices, run through `Realtime` without a stop.
    fn realtime_words(mm: f32) -> std::vec::Vec<StepWord> {
        let driver = Partial::new(usize::MAX);
        let log = Rc::clone(&driver.log);
        let mut steppers = [Stepper::new(driver, StepperConfig::default())];
        let mut stepgen = StepGen::new([0.1.mm()], 1_000_000);
        let i = Cell::new(0);
        embassy_futures::block_on(Realtime.run(
            &mut stepgen,
            &mut steppers,
            State::REST,
            source(&i, mm),
            |_| {},
            core::future::pending::<()>(),
        ));
        log.take()
    }

    #[test]
    fn buffered_sends_the_words_of_realtime_in_batches() {
        let driver = Partial::new(usize::MAX);
        let (log, pushes) = (Rc::clone(&driver.log), Rc::clone(&driver.pushes));
        let mut steppers = [Stepper::new(driver, StepperConfig::default())];
        let mut stepgen = StepGen::new([0.1.mm()], 1_000_000);
        let i = Cell::new(0);
        // Half of a 4 ms horizon: batches of two slices of one step each.
        let mut buffered = Buffered::new(Duration::from_millis(4));
        let stopped = embassy_futures::block_on(buffered.run(
            &mut stepgen,
            &mut steppers,
            State::REST,
            source(&i, 0.1),
            |_| {},
            core::future::pending::<()>(),
        ));
        assert_eq!(stopped, Stopped::Done);
        assert_eq!(*pushes.borrow(), [2; 5]);
        assert_eq!(*log.borrow(), realtime_words(0.1));
    }

    #[test]
    fn buffered_takes_back_what_was_not_delivered_and_rewinds() {
        // Two steps per slice; the driver takes 3 words of the first batch.
        let driver = Partial::new(3);
        let log = Rc::clone(&driver.log);
        let mut steppers = [Stepper::new(driver, StepperConfig::default())];
        let mut stepgen = StepGen::new([0.1.mm()], 1_000_000);
        let i = Cell::new(0);
        let mut buffered = Buffered::new(Duration::from_millis(8));
        let stopped = embassy_futures::block_on(buffered.run(
            &mut stepgen,
            &mut steppers,
            State::REST,
            source(&i, 0.2),
            |_| {},
            ReadyAfter(0),
        ));
        // Word 3 ends in slice 2, so its fourth word went out too.
        assert_eq!(stopped, Stopped::Interrupted("stop", State::at(0.4.mm())));
        assert_eq!(log.borrow().len(), 4);
        assert_eq!(steppers[0].steps(), 4);
        // Going on from slice 2 gives the words of a run without a stop.
        i.set(2);
        embassy_futures::block_on(Realtime.run(
            &mut stepgen,
            &mut steppers,
            State::at(0.4.mm()),
            source(&i, 0.2),
            |_| {},
            core::future::pending::<()>(),
        ));
        assert_eq!(*log.borrow(), realtime_words(0.2));
        assert_eq!(steppers[0].steps(), 20);
    }

    #[test]
    fn sparse_checkpoints_send_the_words_up_to_the_next_one() {
        // One step per slice, a checkpoint every 4 ms; the driver takes 2.
        let driver = Partial::new(2);
        let log = Rc::clone(&driver.log);
        let mut steppers = [Stepper::new(driver, StepperConfig::default())];
        let mut stepgen = StepGen::new([0.1.mm()], 1_000_000);
        let i = Cell::new(0);
        let mut buffered = Buffered::<64, 16> {
            horizon: Duration::MAX,
            checkpoint: Duration::from_millis(4),
        };
        let stopped = embassy_futures::block_on(buffered.run(
            &mut stepgen,
            &mut steppers,
            State::REST,
            source(&i, 0.1),
            |_| {},
            ReadyAfter(0),
        ));
        // The next checkpoint after word 2 is the end of slice 4.
        assert_eq!(stopped, Stopped::Interrupted("stop", State::at(0.4.mm())));
        assert_eq!(log.borrow().len(), 4);
        i.set(4);
        embassy_futures::block_on(Realtime.run(
            &mut stepgen,
            &mut steppers,
            State::at(0.4.mm()),
            source(&i, 0.1),
            |_| {},
            core::future::pending::<()>(),
        ));
        assert_eq!(*log.borrow(), realtime_words(0.1));
    }

    #[test]
    fn precomputed_sends_a_short_move_in_one_batch() {
        let driver = Partial::new(usize::MAX);
        let (log, pushes) = (Rc::clone(&driver.log), Rc::clone(&driver.pushes));
        let mut steppers = [Stepper::new(driver, StepperConfig::default())];
        let mut stepgen = StepGen::new([0.1.mm()], 1_000_000);
        let i = Cell::new(0);
        let mut precomputed: Precomputed = Buffered::precomputed();
        embassy_futures::block_on(precomputed.run(
            &mut stepgen,
            &mut steppers,
            State::REST,
            source(&i, 0.1),
            |_| {},
            core::future::pending::<()>(),
        ));
        assert_eq!(*pushes.borrow(), [10]);
        assert_eq!(*log.borrow(), realtime_words(0.1));
    }
}
