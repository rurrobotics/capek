//! Arbitration policies: what a command mutex does when several writers
//! share it.
//!
//! A [`Policy`] sees every command before the mutex acts on it, as the
//! writer that sent it and the command's [`Class`]. It answers with a
//! [`Decision`], and keeps the holds itself, so it alone decides who can stop
//! the component and who can let it go again.

use super::{Class, Holders, WriterId};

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
/// [`holders`](Policy::holders) and pauses or resumes the component.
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
    fn abort_keeps_the_holds() {
        let sensor = WriterId::new(1);
        let mut p = PerWriterHold::new();
        p.decide(sensor, Class::Hold);
        assert_eq!(p.decide(WriterId::new(0), Class::Abort), Decision::Accept);
        assert!(p.holders().contains(sensor));
    }
}
