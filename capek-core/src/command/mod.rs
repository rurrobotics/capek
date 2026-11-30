//! Command mutexes: commands from any number of writers to one component.
//!
//! A commanded component runs as its own task and is driven only through its
//! [`CommandMutex`]. The strategy, sensor callbacks and the link each hold a
//! [`Writer`] with an identity of its own, and send commands through it.
//! Every command has a [`Class`]: a goal to run, a hold, a release or an
//! abort. The mutex's [`Policy`](policy::Policy) decides what each command
//! does, so the component never has to know who sent it.
//!
//! - [`Writer::send`] never blocks, so a sensor callback can call it.
//! - [`Writer::call`] sends and waits for the [`Outcome`]. Dropping the
//!   `call` future aborts that goal, so `select` and timeouts cancel motion
//!   across the task boundary.
//! - The component task waits on [`CommandMutex::next`] for an [`Event`] and
//!   reports each finished goal with [`CommandMutex::done`].
//!
//! # Examples
//!
//! A proximity sensor stops a lift; the strategy cannot restart it, and the
//! goal waits until the sensor releases:
//!
//! ```
//! use capek_core::command::policy::PerWriterHold;
//! use capek_core::command::{Class, Command, CommandMutex, Event, Outcome, WriterId};
//! use embassy_futures::block_on;
//!
//! enum Lift {
//!     Up,
//!     Stop,
//!     Start,
//! }
//!
//! impl Command for Lift {
//!     fn class(&self) -> Class {
//!         match self {
//!             Lift::Up => Class::Goal,
//!             Lift::Stop => Class::Hold,
//!             Lift::Start => Class::Release,
//!         }
//!     }
//! }
//!
//! static LIFT: CommandMutex<Lift> = CommandMutex::new(PerWriterHold::new());
//! let strategy = LIFT.writer(WriterId::new(0));
//! let sensor = LIFT.writer(WriterId::new(1));
//!
//! sensor.send(Lift::Stop);
//! let up = strategy.send(Lift::Up);
//! strategy.send(Lift::Start); // not the strategy's hold: still held
//! assert!(matches!(block_on(LIFT.next()), Event::Pause));
//!
//! sensor.send(Lift::Start);
//! assert!(matches!(block_on(LIFT.next()), Event::Resume));
//! let Event::Run(seq, Lift::Up) = block_on(LIFT.next()) else { panic!() };
//! assert_eq!(seq, up);
//! LIFT.done(seq); // the component finished the goal
//!
//! assert_eq!(block_on(strategy.call(Lift::Stop)), Outcome::Completed);
//! ```

pub mod policy;

use core::cell::RefCell;
use core::future::poll_fn;
use core::task::Poll;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::waitqueue::{MultiWakerRegistration, WakerRegistration};
use policy::{Decision, PerWriterHold, Policy};

/// Most writers one mutex can tell apart: writer ids run from 0 to 31.
pub const MAX_WRITERS: usize = 32;

/// Tasks waiting in `call` that are woken individually. More still work:
/// they are all woken together.
const CALLERS: usize = 4;

/// What kind of command a command is, which is all a policy sees of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    /// Something to do, such as a move. It runs until done, aborted or
    /// replaced.
    Goal,
    /// Pause the component, keeping the running goal, such as `Stop`.
    Hold,
    /// Let a held component continue, such as `Start`.
    Release,
    /// Drop the running and the waiting goal, such as `Abort`.
    Abort,
}

/// A command a component accepts, usually an enum with one variant per
/// action.
///
/// ```
/// use capek_core::command::{Class, Command};
///
/// enum Gripper {
///     Open,
///     Close,
///     Stop,
/// }
///
/// impl Command for Gripper {
///     fn class(&self) -> Class {
///         match self {
///             Gripper::Open | Gripper::Close => Class::Goal,
///             Gripper::Stop => Class::Hold,
///         }
///     }
/// }
///
/// assert_eq!(Gripper::Open.class(), Class::Goal);
/// ```
pub trait Command {
    /// The class of this command.
    fn class(&self) -> Class;
}

/// The number a mutex gives each command it is sent, in order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Seq(u32);

/// The identity of a writer, from 0 to [`MAX_WRITERS`] − 1.
///
/// ```
/// use capek_core::command::WriterId;
///
/// let link = WriterId::new(2);
/// assert_eq!(link.index(), 2);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct WriterId(u8);

impl WriterId {
    /// Writer `n`.
    ///
    /// # Panics
    ///
    /// If `n` is not below [`MAX_WRITERS`]; at compile time in a `const`.
    pub const fn new(n: u8) -> Self {
        assert!((n as usize) < MAX_WRITERS, "writer id out of range");
        Self(n)
    }

    /// The id as an index, from 0 to [`MAX_WRITERS`] − 1.
    pub const fn index(self) -> usize {
        self.0 as usize
    }
}

/// A set of writers, such as those holding a component.
///
/// ```
/// use capek_core::command::{Holders, WriterId};
///
/// let sensor = WriterId::new(1);
/// let held = Holders::NONE.with(sensor);
/// assert!(held.contains(sensor));
/// assert!(held.without(sensor).is_empty());
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Holders(u32);

impl Holders {
    /// No writers.
    pub const NONE: Self = Self(0);

    /// The set with `writer` added.
    pub const fn with(self, writer: WriterId) -> Self {
        Self(self.0 | 1 << writer.0)
    }

    /// The set with `writer` removed.
    pub const fn without(self, writer: WriterId) -> Self {
        Self(self.0 & !(1 << writer.0))
    }

    /// Whether `writer` is in the set.
    pub const fn contains(self, writer: WriterId) -> bool {
        self.0 & 1 << writer.0 != 0
    }

    /// Whether the set is empty.
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }
}

/// How a command ended, as a `call` returns it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// The goal ran to its end, or the hold, release or abort was applied.
    Completed,
    /// The goal was dropped by an abort, or by dropping its `call`.
    Aborted,
    /// A newer goal took the goal's place.
    Replaced,
    /// The policy refused the command.
    Rejected,
}

/// What the component is doing, for anyone to observe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// Nothing has run yet.
    Idle,
    /// The goal is running.
    Running(Seq),
    /// These writers hold the component. A running goal is paused.
    Held(Holders),
    /// The last goal ended, as the outcome says, and nothing runs.
    Done(Seq, Outcome),
}

/// What the component task must do next.
///
/// The component runs its goal while it waits for the next event, and
/// reacts to each event as it comes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event<C> {
    /// Start this goal, and report it with [`CommandMutex::done`] when it
    /// ends. Only comes while no goal runs: after `done`, or after an
    /// [`Abort`](Event::Abort).
    Run(Seq, C),
    /// The component is held: decelerate and pause, keeping the goal.
    Pause,
    /// The last hold is released: continue the paused goal.
    Resume,
    /// Drop the running goal, if one still runs: decelerate and stop. A
    /// goal reported [`done`](CommandMutex::done) just before can leave
    /// nothing to drop. A replacing goal follows as a [`Run`](Event::Run).
    Abort,
}

/// A goal waiting to be handed to the component.
struct Goal<C> {
    seq: Seq,
    writer: WriterId,
    command: C,
}

/// Everything behind the lock.
struct State<C, P> {
    policy: P,
    next_seq: u32,
    /// The goal handed to the component and not yet done.
    running: Option<(Seq, WriterId)>,
    /// The goal waiting to be handed over.
    pending: Option<Goal<C>>,
    /// The component has a running goal to drop.
    abort: bool,
    /// Whether the component was last told to pause.
    paused: bool,
    /// The latest finished goal of each writer, for its `call`.
    outcomes: [Option<(Seq, Outcome)>; MAX_WRITERS],
    /// The latest finished goal, for the status.
    last: Option<(Seq, Outcome)>,
    component: WakerRegistration,
    callers: MultiWakerRegistration<CALLERS>,
}

impl<C, P> State<C, P> {
    /// The outcome of command `seq` from `writer`, once it has one.
    fn outcome(&self, seq: Seq, writer: WriterId) -> Option<Outcome> {
        let waiting = self.pending.as_ref().is_some_and(|g| g.seq == seq);
        if waiting || self.running.is_some_and(|r| r.0 == seq) {
            return None;
        }
        match self.outcomes[writer.index()] {
            Some((s, outcome)) if s == seq => Some(outcome),
            // A later goal of the same writer ended before this call looked:
            // it replaced this one, unless this one had already completed.
            _ => Some(Outcome::Replaced),
        }
    }
}

impl<C: Command, P: Policy> State<C, P> {
    /// Ends a goal, for its `call` and the status. Tells the policy once
    /// the writer has no goal left.
    fn finish_goal(&mut self, seq: Seq, writer: WriterId, outcome: Outcome) {
        self.outcomes[writer.index()] = Some((seq, outcome));
        self.last = Some((seq, outcome));
        self.callers.wake();
        let waiting = self.pending.as_ref().is_some_and(|g| g.writer == writer);
        if !waiting && !self.running.is_some_and(|r| r.1 == writer) {
            self.policy.ended(writer);
        }
    }

    /// Ends the waiting goal and the running one with `outcome`, telling the
    /// component to drop the running one.
    fn drop_goals(&mut self, outcome: Outcome) {
        if let Some(goal) = self.pending.take() {
            self.finish_goal(goal.seq, goal.writer, outcome);
        }
        if let Some((seq, writer)) = self.running.take() {
            self.abort = true;
            self.finish_goal(seq, writer, outcome);
        }
    }

    /// Aborts goal `seq` if it has not ended.
    fn cancel(&mut self, seq: Seq) {
        if let Some(goal) = self.pending.take_if(|g| g.seq == seq) {
            self.finish_goal(seq, goal.writer, Outcome::Aborted);
        } else if let Some((_, writer)) = self.running.take_if(|r| r.0 == seq) {
            self.abort = true;
            self.finish_goal(seq, writer, Outcome::Aborted);
            self.component.wake();
        }
    }

    /// Takes `command` from `writer`. Returns its number, and its outcome if
    /// it has one at once: every command but an accepted goal.
    fn submit(&mut self, writer: WriterId, command: C) -> (Seq, Option<Outcome>) {
        let seq = Seq(self.next_seq);
        self.next_seq = self.next_seq.wrapping_add(1);
        let class = command.class();
        let decision = self.policy.decide(writer, class);
        let outcome = match (decision, class) {
            (Decision::Reject, _) => Some(Outcome::Rejected),
            (_, Class::Goal) => {
                // Stored first, so a writer replacing its own goal still has
                // one when the old goal ends.
                let new = Goal {
                    seq,
                    writer,
                    command,
                };
                if let Some(old) = self.pending.replace(new) {
                    self.finish_goal(old.seq, old.writer, Outcome::Replaced);
                }
                if decision == Decision::Preempt
                    && let Some((old, old_writer)) = self.running.take()
                {
                    self.abort = true;
                    self.finish_goal(old, old_writer, Outcome::Replaced);
                }
                None
            }
            (_, Class::Abort) => {
                self.drop_goals(Outcome::Aborted);
                Some(Outcome::Completed)
            }
            (_, Class::Hold | Class::Release) => Some(Outcome::Completed),
        };
        self.component.wake();
        (seq, outcome)
    }

    fn next_event(&mut self) -> Option<Event<C>> {
        if core::mem::take(&mut self.abort) {
            return Some(Event::Abort);
        }
        let held = !self.policy.holders().is_empty();
        if held != self.paused {
            self.paused = held;
            return Some(if held { Event::Pause } else { Event::Resume });
        }
        if held || self.running.is_some() {
            return None;
        }
        let goal = self.pending.take()?;
        self.running = Some((goal.seq, goal.writer));
        Some(Event::Run(goal.seq, goal.command))
    }

    fn status(&self) -> Status {
        let holders = self.policy.holders();
        match (self.running, self.last) {
            _ if !holders.is_empty() => Status::Held(holders),
            (Some((seq, _)), _) => Status::Running(seq),
            (None, Some((seq, outcome))) => Status::Done(seq, outcome),
            (None, None) => Status::Idle,
        }
    }
}

/// Carries commands from any number of [`Writer`]s to one component task.
///
/// Declare it as a `static`, hand a [`Writer`] to each task that commands
/// the component, and let the component task wait on
/// [`next`](CommandMutex::next). The policy `P` decides between writers; it
/// defaults to [`PerWriterHold`]. See the [module documentation](self) for an
/// example.
pub struct CommandMutex<C, P = PerWriterHold> {
    state: Mutex<CriticalSectionRawMutex, RefCell<State<C, P>>>,
}

impl<C, P> CommandMutex<C, P> {
    /// A mutex deciding between writers with `policy`.
    pub const fn new(policy: P) -> Self {
        Self {
            state: Mutex::new(RefCell::new(State {
                policy,
                next_seq: 0,
                running: None,
                pending: None,
                abort: false,
                paused: false,
                outcomes: [None; MAX_WRITERS],
                last: None,
                component: WakerRegistration::new(),
                callers: MultiWakerRegistration::new(),
            })),
        }
    }

    /// The writer with identity `id`. Every task that commands the
    /// component should have its own id, or the policy cannot tell them
    /// apart.
    pub const fn writer(&self, id: WriterId) -> Writer<'_, C, P> {
        Writer { mutex: self, id }
    }

    fn with<R>(&self, f: impl FnOnce(&mut State<C, P>) -> R) -> R {
        self.state.lock(|state| f(&mut state.borrow_mut()))
    }
}

impl<C: Command, P: Policy> CommandMutex<C, P> {
    /// Waits for what the component must do next. For the component task
    /// only.
    pub async fn next(&self) -> Event<C> {
        poll_fn(|cx| {
            self.with(|state| match state.next_event() {
                Some(event) => Poll::Ready(event),
                None => {
                    state.component.register(cx.waker());
                    Poll::Pending
                }
            })
        })
        .await
    }

    /// Reports that goal `seq` ran to its end. For the component task only.
    /// A goal that was aborted or replaced meanwhile is left as it ended.
    pub fn done(&self, seq: Seq) {
        self.with(|state| {
            if let Some((_, writer)) = state.running.take_if(|r| r.0 == seq) {
                state.finish_goal(seq, writer, Outcome::Completed);
                state.component.wake();
            }
        });
    }

    /// What the component is doing.
    pub fn status(&self) -> Status {
        self.with(|state| state.status())
    }
}

/// Sends commands to one [`CommandMutex`] as one writer.
pub struct Writer<'a, C, P = PerWriterHold> {
    mutex: &'a CommandMutex<C, P>,
    id: WriterId,
}

impl<C, P> Clone for Writer<'_, C, P> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<C, P> Copy for Writer<'_, C, P> {}

impl<C: Command, P: Policy> Writer<'_, C, P> {
    /// This writer's identity.
    pub fn id(&self) -> WriterId {
        self.id
    }

    /// Sends `command` and returns at once with its number. Never blocks,
    /// so a sensor callback can use it.
    pub fn send(&self, command: C) -> Seq {
        self.mutex.with(|state| state.submit(self.id, command)).0
    }

    /// Sends `command` and waits for its outcome: when a goal ends, or at
    /// once for the other classes. Dropping the future aborts the goal.
    ///
    /// Takes the writer by value, a copy, so the future borrows only the
    /// mutex and can be stored or passed to `select`.
    pub async fn call(self, command: C) -> Outcome {
        // Only an accepted goal has to be waited for.
        let (seq, now) = self.mutex.with(|state| state.submit(self.id, command));
        if let Some(outcome) = now {
            return outcome;
        }
        let cancel = Cancel {
            mutex: self.mutex,
            seq,
        };
        let outcome = poll_fn(|cx| {
            self.mutex.with(|state| match state.outcome(seq, self.id) {
                Some(outcome) => Poll::Ready(outcome),
                None => {
                    state.callers.register(cx.waker());
                    Poll::Pending
                }
            })
        })
        .await;
        core::mem::forget(cancel);
        outcome
    }
}

/// Aborts goal `seq` when dropped, for a `call` that is dropped.
struct Cancel<'a, C: Command, P: Policy> {
    mutex: &'a CommandMutex<C, P>,
    seq: Seq,
}

impl<C: Command, P: Policy> Drop for Cancel<'_, C, P> {
    fn drop(&mut self) {
        self.mutex.with(|state| state.cancel(self.seq));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::pin::pin;
    use embassy_futures::poll_once;

    #[derive(Debug, PartialEq, Eq)]
    enum Cmd {
        Go(u32),
        Stop,
        Start,
        Abort,
    }

    impl Command for Cmd {
        fn class(&self) -> Class {
            match self {
                Cmd::Go(_) => Class::Goal,
                Cmd::Stop => Class::Hold,
                Cmd::Start => Class::Release,
                Cmd::Abort => Class::Abort,
            }
        }
    }

    const STRATEGY: WriterId = WriterId::new(0);
    const SENSOR: WriterId = WriterId::new(1);

    fn mutex() -> CommandMutex<Cmd> {
        CommandMutex::new(PerWriterHold::new())
    }

    /// The event the component would get now, if any.
    fn event(m: &CommandMutex<Cmd>) -> Option<Event<Cmd>> {
        match poll_once(m.next()) {
            Poll::Ready(e) => Some(e),
            Poll::Pending => None,
        }
    }

    #[test]
    fn a_goal_runs_and_its_call_completes() {
        let m = mutex();
        let mut call = pin!(m.writer(STRATEGY).call(Cmd::Go(5)));
        assert!(poll_once(call.as_mut()).is_pending());
        let Some(Event::Run(seq, Cmd::Go(5))) = event(&m) else {
            panic!()
        };
        assert_eq!(m.status(), Status::Running(seq));
        assert!(poll_once(call.as_mut()).is_pending());
        m.done(seq);
        assert_eq!(poll_once(call.as_mut()), Poll::Ready(Outcome::Completed));
        assert_eq!(m.status(), Status::Done(seq, Outcome::Completed));
    }

    #[test]
    fn a_hold_pauses_until_its_own_writer_releases() {
        let m = mutex();
        let seq = m.writer(STRATEGY).send(Cmd::Go(1));
        assert_eq!(event(&m), Some(Event::Run(seq, Cmd::Go(1))));
        m.writer(SENSOR).send(Cmd::Stop);
        assert_eq!(event(&m), Some(Event::Pause));
        assert_eq!(m.status(), Status::Held(Holders::NONE.with(SENSOR)));
        m.writer(STRATEGY).send(Cmd::Start);
        assert_eq!(event(&m), None);
        m.writer(SENSOR).send(Cmd::Start);
        assert_eq!(event(&m), Some(Event::Resume));
        assert_eq!(m.status(), Status::Running(seq));
    }

    #[test]
    fn a_goal_sent_while_held_waits() {
        let m = mutex();
        m.writer(SENSOR).send(Cmd::Stop);
        let seq = m.writer(STRATEGY).send(Cmd::Go(2));
        assert_eq!(event(&m), Some(Event::Pause));
        assert_eq!(event(&m), None);
        m.writer(SENSOR).send(Cmd::Start);
        assert_eq!(event(&m), Some(Event::Resume));
        assert_eq!(event(&m), Some(Event::Run(seq, Cmd::Go(2))));
    }

    #[test]
    fn a_new_goal_replaces_the_running_one() {
        let m = mutex();
        let mut first = pin!(m.writer(STRATEGY).call(Cmd::Go(1)));
        assert!(poll_once(first.as_mut()).is_pending());
        assert!(matches!(event(&m), Some(Event::Run(_, Cmd::Go(1)))));
        let second = m.writer(SENSOR).send(Cmd::Go(2));
        assert_eq!(poll_once(first.as_mut()), Poll::Ready(Outcome::Replaced));
        assert_eq!(event(&m), Some(Event::Abort));
        assert_eq!(event(&m), Some(Event::Run(second, Cmd::Go(2))));
    }

    #[test]
    fn abort_drops_the_goal_and_keeps_the_holds() {
        let m = mutex();
        let goal = m.writer(STRATEGY).send(Cmd::Go(1));
        assert!(matches!(event(&m), Some(Event::Run(..))));
        m.writer(SENSOR).send(Cmd::Stop);
        assert_eq!(event(&m), Some(Event::Pause));
        m.writer(STRATEGY).send(Cmd::Abort);
        assert_eq!(event(&m), Some(Event::Abort));
        assert_eq!(m.status(), Status::Held(Holders::NONE.with(SENSOR)));
        // The finished goal does not come back, and the next one waits.
        m.done(goal);
        m.writer(STRATEGY).send(Cmd::Go(3));
        assert_eq!(event(&m), None);
    }

    #[test]
    fn dropping_a_call_aborts_its_goal() {
        let m = mutex();
        {
            let mut call = pin!(m.writer(STRATEGY).call(Cmd::Go(1)));
            assert!(poll_once(call.as_mut()).is_pending());
            assert!(matches!(event(&m), Some(Event::Run(..))));
        }
        assert_eq!(event(&m), Some(Event::Abort));
        assert!(matches!(m.status(), Status::Done(_, Outcome::Aborted)));
        // Dropping a call whose goal still waits only removes it.
        m.writer(SENSOR).send(Cmd::Stop);
        // Polled once, then dropped by `poll_once`.
        assert!(poll_once(m.writer(STRATEGY).call(Cmd::Go(2))).is_pending());
        m.writer(SENSOR).send(Cmd::Start);
        // Held and released before the component looked: nothing to do.
        assert_eq!(event(&m), None);
    }

    #[test]
    fn a_hold_between_does_not_hide_a_completed_goal() {
        let m = mutex();
        let w = m.writer(STRATEGY);
        let mut call = pin!(w.call(Cmd::Go(1)));
        assert!(poll_once(call.as_mut()).is_pending());
        let Some(Event::Run(seq, _)) = event(&m) else {
            panic!()
        };
        m.done(seq);
        // The same writer stops and starts before the call looks again.
        w.send(Cmd::Stop);
        w.send(Cmd::Start);
        assert_eq!(poll_once(call.as_mut()), Poll::Ready(Outcome::Completed));
    }

    #[test]
    fn accepted_goals_queue_behind_the_running_one() {
        /// Queues goals instead of replacing the running one.
        struct Queue;
        impl Policy for Queue {
            fn decide(&mut self, _: WriterId, _: Class) -> Decision {
                Decision::Accept
            }
            fn holders(&self) -> Holders {
                Holders::NONE
            }
        }
        let m = CommandMutex::new(Queue);
        let w = m.writer(STRATEGY);
        let a = w.send(Cmd::Go(1));
        assert!(matches!(poll_once(m.next()), Poll::Ready(Event::Run(s, _)) if s == a));
        let mut b = pin!(w.call(Cmd::Go(2)));
        assert!(poll_once(b.as_mut()).is_pending());
        let c = w.send(Cmd::Go(3));
        // The newest waiting goal replaces the older one; the running one stays.
        assert_eq!(poll_once(b.as_mut()), Poll::Ready(Outcome::Replaced));
        assert!(poll_once(m.next()).is_pending());
        assert_eq!(m.status(), Status::Running(a));
        m.done(a);
        assert!(matches!(poll_once(m.next()), Poll::Ready(Event::Run(s, Cmd::Go(3))) if s == c));
    }

    #[test]
    fn priority_owner_keeps_control_until_its_last_goal_ends() {
        use policy::Priority;
        const LINK: WriterId = WriterId::new(2);
        let m = CommandMutex::new(Priority::new().with_level(LINK, 1));
        m.writer(LINK).send(Cmd::Go(1));
        assert!(matches!(poll_once(m.next()), Poll::Ready(Event::Run(..))));
        // Replacing its own goal does not end the link's ownership.
        let second = m.writer(LINK).send(Cmd::Go(2));
        let rejected = poll_once(m.writer(STRATEGY).call(Cmd::Go(3)));
        assert_eq!(rejected, Poll::Ready(Outcome::Rejected));
        assert!(matches!(poll_once(m.next()), Poll::Ready(Event::Abort)));
        assert!(matches!(poll_once(m.next()), Poll::Ready(Event::Run(s, _)) if s == second));
        // Once its last goal is done, the strategy may command again.
        m.done(second);
        let goal = m.writer(STRATEGY).send(Cmd::Go(4));
        assert!(matches!(poll_once(m.next()), Poll::Ready(Event::Run(s, _)) if s == goal));
    }

    #[test]
    fn a_rejected_command_never_reaches_the_component() {
        struct Deaf;
        impl Policy for Deaf {
            fn decide(&mut self, _: WriterId, _: Class) -> Decision {
                Decision::Reject
            }
            fn holders(&self) -> Holders {
                Holders::NONE
            }
        }
        let m = CommandMutex::new(Deaf);
        let outcome = embassy_futures::block_on(m.writer(STRATEGY).call(Cmd::Go(1)));
        assert_eq!(outcome, Outcome::Rejected);
        assert!(poll_once(m.next()).is_pending());
    }
}
