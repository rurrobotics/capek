//! The robot of the expansion example, declared with `robot!`: a commanded
//! drivetrain, a starter cord and a proximity sensor that stops the
//! drivetrain.
//!
//! Wiring: wheels on step/dir drivers at GPIO 6/5/10 and 27/28/12, the
//! starter cord on GPIO 16, an HC-SR04 on GPIO 21 and 19, an LED on GPIO 25.
#![no_std]
#![no_main]

use capek::components::DriveCommand;
use capek::filter::Ema;
use capek::motion::kinematics::Differential;
use capek::motion::profile::SCurve;
use capek::motion::strategy::Buffered;
use capek::units::UnitExt;
use capek::{Button, Drivetrain, Hcsr04, Proximity, StepDir, Stepper};
use core::time::Duration;
use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use panic_halt as _;

capek::robot! {
    name: Ninja,

    commands {
        drive: DriveCommand,
    }

    components {
        drivetrain: Drivetrain {
            commands: drive,
            left: Stepper {
                steps_per_rev: 400,
                driver: StepDir { step: PIN_6, dir: PIN_5, en: PIN_10 },
            },
            right: Stepper {
                steps_per_rev: 400,
                invert: true,
                driver: StepDir { step: PIN_27, dir: PIN_28, en: PIN_12 },
            },
            geometry: Differential::new(56.mm(), 159.mm()),
            profile: SCurve { max_speed: 400.mm_per_s(), accel: 1200.mm_per_s2(), jerk: 8000.mm_per_s3() },
            strategy: Buffered { horizon: Duration::from_millis(20) },
        },
        starter: Button { pin: PIN_16, debounce: Duration::from_millis(20) },
    }

    sensors {
        proximity: Proximity {
            sensor: Hcsr04 { trig: PIN_21, echo: PIN_19 },
            filter: Ema = Ema::new(0.2),
            period: Duration::from_millis(60),
            on: {
                Below(60.mm()) => drive.send(DriveCommand::Stop),
                Above(80.mm()) => drive.send(DriveCommand::Start),
                Error          => drive.send(DriveCommand::Stop),
            },
        },
    }

    peripherals {
        led: PIN_25,
    }
}

/// Waits for the starter cord, lights the LED and drives.
async fn strategy(mut robot: Ninja) {
    robot.starter.wait_press().await.unwrap();
    let _led = Output::new(robot.led, Level::High);
    robot.drive.forward(500.mm()).await;
    robot.drive.turn(90.deg()).await;
    robot.drive.backward(200.mm()).await;
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    strategy(Ninja::init(spawner)).await
}
