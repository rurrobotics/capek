//! Services: parts that run as their own task.
//!
//! Commanded components, sensors and the link each implement [`Service`].
//! Its [`run`](Service::run) is the body of the part's task: a loop that never
//! ends. Embassy tasks cannot be generic, so the `robot!` macro writes one
//! concrete task per service, which only builds the part and calls `run`.
//!
//! The topics a service reads and writes are a type parameter rather than an
//! associated type, so one implementation covers a command mutex with any
//! policy.
//!
//! Owned components are not services: the strategy calls them directly.
//!
//! # Examples
//!
//! A lift commanded through a [`CommandMutex`](crate::command::CommandMutex),
//! run next to a strategy that sends it one goal:
//!
//! ```
//! use capek_core::command::policy::PerWriterHold;
//! use capek_core::command::{Class, Command, CommandMutex, Event, Outcome, WriterId};
//! use capek_core::service::Service;
//! use embassy_futures::block_on;
//! use embassy_futures::select::{Either, select};
//!
//! enum Move {
//!     Up,
//! }
//!
//! impl Command for Move {
//!     fn class(&self) -> Class {
//!         Class::Goal
//!     }
//! }
//!
//! struct Lift;
//!
//! impl Service<&CommandMutex<Move>> for Lift {
//!     async fn run(self, commands: &CommandMutex<Move>) -> ! {
//!         loop {
//!             if let Event::Run(seq, Move::Up) = commands.next().await {
//!                 // A real lift would drive its motor here.
//!                 commands.done(seq);
//!             }
//!         }
//!     }
//! }
//!
//! static LIFT: CommandMutex<Move> = CommandMutex::new(PerWriterHold::new());
//! let strategy = LIFT.writer(WriterId::new(0));
//!
//! let outcome = block_on(select(Lift.run(&LIFT), strategy.call(Move::Up)));
//! assert!(matches!(outcome, Either::Second(Outcome::Completed)));
//! ```

/// A part that runs as its own task.
///
/// `T` is what the service reads and writes, such as its
/// [`CommandMutex`](crate::command::CommandMutex) or the channels a sensor
/// publishes to. See the [module documentation](self) for an example.
#[allow(async_fn_in_trait)]
pub trait Service<T> {
    /// Runs the part for the rest of the firmware's life.
    async fn run(self, topics: T) -> !;
}
