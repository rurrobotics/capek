//! Arbitration policies: what a command mutex does when several writers
//! share it.
//!
//! A [`Policy`] sees every command before the mutex acts on it, as the
//! writer that sent it and the command's [`Class`]. It answers with a
//! [`Decision`], and keeps the holds itself, so it alone decides who can stop
//! the component and who can let it go again.
//!
//! | Policy | Goals | Holds | Good for |
//! |---|---|---|---|
//! | [`PerWriterHold`] | replace the running goal | one per writer | safety stops the strategy cannot undo |
//! | [`LastWins`] | replace the running goal | one, shared | components with a single writer |
//! | [`Priority`] | only from the owner's level up | taken over by higher levels | layered control |

use super::{Class, Holders, MAX_WRITERS, WriterId};

/// What the mutex does with a command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Decision {
    /// Refuse the command. A `call` returns
    /// [`Outcome::Rejected`](super::Outcome::Rejected).
    Reject,
    /// Take the command. A goal waits for the running goal to end.
    Accept,
    /// Take a goal and replace the running goal at once. The same as
    /// [`Accept`](Decision::Accept) for the other classes.
    Preempt,
}

/// Decides, for each command, whether the mutex takes it, and keeps the
/// holds.
///
/// [`decide`](Policy::decide) is called for every command, in the order they
/// are sent. For a [`Class::Hold`] or [`Class::Release`] the policy updates
/// its holds before it answers; the mutex then reads them back with
/// [`holders`](Policy::holders) and pauses or resumes the component. When a
/// writer's last goal ends, the mutex calls [`ended`](Policy::ended).
///
/// ```
/// use capek_core::command::policy::{Decision, Policy};
/// use capek_core::command::{Class, Holders, WriterId};
///
/// /// Only writer 0 may command the component; it never holds.
/// struct OnlyFirst;
///
/// impl Policy for OnlyFirst {
///     fn decide(&mut self, writer: WriterId, _class: Class) -> Decision {
///         if writer == WriterId::new(0) { Decision::Preempt } else { Decision::Reject }
///     }
///     fn holders(&self) -> Holders {
///         Holders::NONE
///     }
/// }
///
/// let mut policy = OnlyFirst;
/// assert_eq!(policy.decide(WriterId::new(1), Class::Goal), Decision::Reject);
/// ```
pub trait Policy {
    /// Decides on a command of `class` from `writer`, updating the holds for
    /// a hold or a release.
    fn decide(&mut self, writer: WriterId, class: Class) -> Decision;

    /// The writers currently holding the component. It runs only while
    /// there are none.
    fn holders(&self) -> Holders;

    /// `writer` has no goal left: its last one completed, was aborted or was
    /// replaced. Does nothing unless the policy tracks goals.
    fn ended(&mut self, writer: WriterId) {
        let _ = writer;
    }
}

/// Every writer has a hold of its own. The default policy.
///
/// - A [`Class::Hold`] adds the writer's hold; a [`Class::Release`] removes
///   only that writer's hold. The component runs while no holds remain, so
///   the strategy cannot release a stop set by the proximity sensor.
/// - A new goal replaces the running goal at once. While held, it is
///   accepted and waits.
/// - An abort drops the goals but keeps the holds.
///
/// ```
/// use capek_core::command::policy::{Decision, PerWriterHold, Policy};
/// use capek_core::command::{Class, WriterId};
///
/// let (strategy, sensor) = (WriterId::new(0), WriterId::new(1));
/// let mut policy = PerWriterHold::new();
///
/// policy.decide(sensor, Class::Hold);
/// policy.decide(strategy, Class::Release); // not the strategy's hold
/// assert!(policy.holders().contains(sensor));
/// policy.decide(sensor, Class::Release);
/// assert!(policy.holders().is_empty());
/// assert_eq!(policy.decide(strategy, Class::Goal), Decision::Preempt);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PerWriterHold {
    holders: Holders,
}

impl PerWriterHold {
    /// A policy with no holds.
    pub const fn new() -> Self {
        Self {
            holders: Holders::NONE,
        }
    }
}

impl Policy for PerWriterHold {
    fn decide(&mut self, writer: WriterId, class: Class) -> Decision {
        match class {
            Class::Goal => return Decision::Preempt,
            Class::Hold => self.holders = self.holders.with(writer),
            Class::Release => self.holders = self.holders.without(writer),
            Class::Abort => {}
        }
        Decision::Accept
    }

    fn holders(&self) -> Holders {
        self.holders
    }
}

/// One hold shared by every writer, and the newest goal always wins.
///
/// - A [`Class::Hold`] from any writer holds; a [`Class::Release`] from any
///   writer releases.
/// - A new goal replaces the running goal at once. While held, it is
///   accepted and waits.
/// - An abort drops the goals but keeps the hold.
///
/// Meant for components with a single writer, where per-writer holds only
/// get in the way.
///
/// ```
/// use capek_core::command::policy::{LastWins, Policy};
/// use capek_core::command::{Class, WriterId};
///
/// let (strategy, link) = (WriterId::new(0), WriterId::new(2));
/// let mut policy = LastWins::new();
/// policy.decide(link, Class::Hold);
/// policy.decide(strategy, Class::Release); // anyone may release
/// assert!(policy.holders().is_empty());
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LastWins {
    /// The writer of the hold, if held.
    holder: Option<WriterId>,
}

impl LastWins {
    /// A policy with no hold.
    pub const fn new() -> Self {
        Self { holder: None }
    }
}

impl Policy for LastWins {
    fn decide(&mut self, writer: WriterId, class: Class) -> Decision {
        match class {
            Class::Goal => return Decision::Preempt,
            Class::Hold => self.holder = Some(writer),
            Class::Release => self.holder = None,
            Class::Abort => {}
        }
        Decision::Accept
    }

    fn holders(&self) -> Holders {
        match self.holder {
            Some(writer) => Holders::NONE.with(writer),
            None => Holders::NONE,
        }
    }
}

/// Writers have levels, and the writer of the last accepted goal or hold
/// owns the component until it lets go.
///
/// - A command from a writer below the owner's level is rejected.
/// - A goal makes its writer the owner and replaces the running goal.
/// - A hold makes its writer the owner and takes over the holds: holds of
///   writers at or below its level are dropped.
/// - A release drops the holds of writers at or below the releaser's level,
///   so a higher level can release a lower one's stop.
/// - The owner lets go when it releases, or once it has neither a hold nor a
///   goal left: when its last goal ends, or a higher level releases its
///   hold. Then any writer may command again.
/// - An abort drops the goals, which ends the owner's goal.
///
/// Every writer starts at level 0.
///
/// ```
/// use capek_core::command::policy::{Decision, Policy, Priority};
/// use capek_core::command::{Class, WriterId};
///
/// let (strategy, link, safety) = (WriterId::new(0), WriterId::new(1), WriterId::new(2));
/// let mut policy = Priority::new().with_level(link, 1).with_level(safety, 2);
///
/// assert_eq!(policy.decide(link, Class::Goal), Decision::Preempt);
/// assert_eq!(policy.decide(strategy, Class::Goal), Decision::Reject);
/// policy.ended(link); // the link's move is over
/// assert_eq!(policy.decide(strategy, Class::Goal), Decision::Preempt);
///
/// policy.decide(safety, Class::Hold);
/// assert_eq!(policy.decide(link, Class::Release), Decision::Reject);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Priority {
    levels: [u8; MAX_WRITERS],
    owner: Option<WriterId>,
    /// Whether the owner has a goal that has not ended.
    owner_goal: bool,
    holders: Holders,
}

impl Default for Priority {
    fn default() -> Self {
        Self::new()
    }
}

impl Priority {
    /// A policy with every writer at level 0 and no owner.
    pub const fn new() -> Self {
        Self {
            levels: [0; MAX_WRITERS],
            owner: None,
            owner_goal: false,
            holders: Holders::NONE,
        }
    }

    /// The policy with `writer` at `level`. Higher levels win.
    pub const fn with_level(mut self, writer: WriterId, level: u8) -> Self {
        self.levels[writer.index()] = level;
        self
    }

    fn level(&self, writer: WriterId) -> u8 {
        self.levels[writer.index()]
    }

    /// Lets go of the owner if it has neither a hold nor a goal left.
    fn let_go_if_idle(&mut self) {
        if let Some(owner) = self.owner
            && !self.owner_goal
            && !self.holders.contains(owner)
        {
            self.owner = None;
        }
    }

    /// Drops the holds of writers at or below `level`.
    fn drop_holds_up_to(&mut self, level: u8) {
        for n in 0..MAX_WRITERS as u8 {
            let w = WriterId::new(n);
            if self.level(w) <= level {
                self.holders = self.holders.without(w);
            }
        }
    }
}

impl Policy for Priority {
    fn decide(&mut self, writer: WriterId, class: Class) -> Decision {
        let level = self.level(writer);
        if self.owner.is_some_and(|owner| level < self.level(owner)) {
            return Decision::Reject;
        }
        match class {
            Class::Goal => {
                self.owner = Some(writer);
                self.owner_goal = true;
                return Decision::Preempt;
            }
            Class::Hold => {
                self.drop_holds_up_to(level);
                self.holders = self.holders.with(writer);
                if self.owner != Some(writer) {
                    self.owner = Some(writer);
                    self.owner_goal = false;
                }
            }
            Class::Release => {
                self.drop_holds_up_to(level);
                if self.owner == Some(writer) {
                    self.owner = None;
                } else {
                    self.let_go_if_idle();
                }
            }
            Class::Abort => {}
        }
        Decision::Accept
    }

    fn holders(&self) -> Holders {
        self.holders
    }

    fn ended(&mut self, writer: WriterId) {
        if self.owner == Some(writer) {
            self.owner_goal = false;
            self.let_go_if_idle();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_writer_releases_only_its_own_hold() {
        let (a, b) = (WriterId::new(0), WriterId::new(5));
        let mut p = PerWriterHold::new();
        p.decide(a, Class::Hold);
        p.decide(b, Class::Hold);
        p.decide(a, Class::Release);
        assert!(!p.holders().contains(a));
        assert!(p.holders().contains(b));
        p.decide(b, Class::Release);
        assert!(p.holders().is_empty());
    }

    #[test]
    fn last_wins_shares_one_hold() {
        let (a, b) = (WriterId::new(0), WriterId::new(1));
        let mut p = LastWins::new();
        p.decide(a, Class::Hold);
        p.decide(b, Class::Hold);
        assert_eq!(p.holders(), Holders::NONE.with(b));
        p.decide(a, Class::Release);
        assert!(p.holders().is_empty());
        assert_eq!(p.decide(a, Class::Goal), Decision::Preempt);
    }

    #[test]
    fn priority_hands_back_control_when_the_goal_ends() {
        let (strategy, link) = (WriterId::new(0), WriterId::new(1));
        let mut p = Priority::new().with_level(link, 1);
        assert_eq!(p.decide(strategy, Class::Goal), Decision::Preempt);
        assert_eq!(p.decide(link, Class::Goal), Decision::Preempt);
        assert_eq!(p.decide(strategy, Class::Hold), Decision::Reject);
        p.ended(strategy); // not the owner: nothing changes
        assert_eq!(p.decide(strategy, Class::Goal), Decision::Reject);
        p.ended(link);
        assert_eq!(p.decide(strategy, Class::Goal), Decision::Preempt);
    }

    #[test]
    fn priority_holds_are_taken_over_and_released_from_above() {
        let (strategy, link, safety) = (WriterId::new(0), WriterId::new(1), WriterId::new(2));
        let mut p = Priority::new().with_level(link, 1).with_level(safety, 2);
        p.decide(strategy, Class::Hold);
        p.decide(link, Class::Hold); // takes over the strategy's hold
        assert_eq!(p.holders(), Holders::NONE.with(link));
        // The owner keeps control while it holds, even when its goal ends.
        p.ended(link);
        assert_eq!(p.decide(strategy, Class::Release), Decision::Reject);
        // A higher level releases the link's hold and frees everyone.
        assert_eq!(p.decide(safety, Class::Release), Decision::Accept);
        assert!(p.holders().is_empty());
        assert_eq!(p.decide(strategy, Class::Goal), Decision::Preempt);
    }

    #[test]
    fn a_higher_release_leaves_the_owners_goal_alone() {
        let (strategy, link, safety) = (WriterId::new(0), WriterId::new(1), WriterId::new(2));
        let mut p = Priority::new().with_level(link, 1).with_level(safety, 2);
        p.decide(link, Class::Goal);
        p.decide(safety, Class::Release);
        // The link's move still runs, so the strategy cannot replace it.
        assert_eq!(p.decide(strategy, Class::Goal), Decision::Reject);
    }

    #[test]
    fn abort_keeps_the_holds() {
        let sensor = WriterId::new(1);
        let mut p = PerWriterHold::new();
        p.decide(sensor, Class::Hold);
        assert_eq!(p.decide(WriterId::new(0), Class::Abort), Decision::Accept);
        assert!(p.holders().contains(sensor));
    }
}
