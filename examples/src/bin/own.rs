//! A component and a sensor of your own in `robot!`, used exactly like
//! capek's: a lamp switched by commands, and a sensor counting the presses of
//! a button, each press toggling the lamp.
//!
//! Wiring: an LED on GPIO 25 and a button to ground on GPIO 16.
#![no_std]
#![no_main]

use capek::block::{Commanded, Sensor};
use capek::command::policy::Policy;
use capek::command::{Class, Command, CommandMutex, Event};
use capek::components::{Button, Output};
use capek::service::Service;
use capek::trigger::{Trigger, Watcher};
use core::time::Duration;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::digital::Wait;
use panic_halt as _;

/// A lamp switched by commands: a commanded component of your own.
pub struct Lamp<O: OutputPin> {
    output: Output<O>,
}

#[capek::block(at = crate)]
impl<O: OutputPin> Lamp<O> {
    fn block(output: Output<O>) -> Self {
        Lamp { output }
    }
}

/// What a lamp can be told.
pub enum LampCommand {
    /// Switch on.
    On,
    /// Switch off.
    Off,
    /// Switch to the other state.
    Toggle,
}

impl Command for LampCommand {
    fn class(&self) -> Class {
        Class::Goal
    }
}

impl<O: OutputPin> Commanded for Lamp<O> {
    type Command = LampCommand;
}

impl<O: OutputPin, P: Policy> Service<&CommandMutex<LampCommand, P>> for Lamp<O> {
    async fn run(mut self, commands: &CommandMutex<LampCommand, P>) -> ! {
        loop {
            if let Event::Run(seq, command) = commands.next().await {
                // A pin error shows as the lamp not changing; nothing to retry.
                let _ = match command {
                    LampCommand::On => self.output.on(),
                    LampCommand::Off => self.output.off(),
                    LampCommand::Toggle => self.output.toggle(),
                };
                commands.done(seq);
            }
        }
    }
}

/// Counts the presses of a button, the count being its reading: a sensor of
/// your own.
pub struct Presses<I: InputPin + Wait, T: DelayNs> {
    button: Button<I, T>,
    count: u32,
}

#[capek::block(at = crate)]
impl<I: InputPin + Wait, T: DelayNs> Presses<I, T> {
    fn block(button: Button<I, T>) -> Self {
        Presses { button, count: 0 }
    }
}

impl<I: InputPin + Wait, T: DelayNs> Sensor for Presses<I, T> {
    type Value = u32;
}

impl<I: InputPin + Wait, T: DelayNs, const N: usize> Service<[(Trigger<u32>, &dyn Fn()); N]>
    for Presses<I, T>
{
    async fn run(mut self, on: [(Trigger<u32>, &dyn Fn()); N]) -> ! {
        let mut on = on.map(|(trigger, callback)| (Watcher::new(trigger), callback));
        loop {
            let reading = match self.button.wait_press().await {
                Ok(()) => {
                    self.count += 1;
                    Some(self.count)
                }
                Err(_) => None,
            };
            for (watcher, callback) in &mut on {
                if watcher.check(reading) {
                    callback();
                }
            }
        }
    }
}

capek::robot! {
    name: Bench,

    commands {
        lamp: LampCommand,
    }

    components {
        lamp: Lamp {
            commands: lamp,
            output: Output { pin: PIN_25 },
        },
    }

    sensors {
        presses: Presses {
            button: Button { pin: PIN_16, debounce: Duration::from_millis(20) },
            on: {
                Every => lamp.send(LampCommand::Toggle),
            },
        },
    }
}

/// Lights the lamp, then leaves it to the button.
#[capek::main]
async fn main(robot: Bench) {
    robot.lamp.send(LampCommand::On);
}
