//! A step/dir stepper, such as an A4988 or a TMC2209, driving a 60 mm wheel
//! 200 mm forward and back.
//!
//! Wiring: STEP on GPIO 6, DIR on GPIO 5, EN on GPIO 10. The driver is set
//! to 8 microsteps on a 200-step motor.
#![no_std]
#![no_main]

use capek::Stepper;
use capek::components::StepperConfig;
use capek::motion::profile::Trapezoid;
use capek::rp::{PioStepDir, RpCtx};
use capek::units::UnitExt;
use core::f32::consts::PI;
use embassy_executor::Spawner;
use embassy_rp::peripherals::{DMA_CH0, PIO0};
use embassy_rp::{bind_interrupts, dma, pio};
use panic_halt as _;

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let mut ctx = RpCtx::new().pio0(p.PIO0, Irqs).dma(p.DMA_CH0, Irqs);
    let driver = PioStepDir::new(&mut ctx, p.PIN_6, p.PIN_5).with_enable(p.PIN_10);
    let config = StepperConfig {
        steps_per_rev: 200,
        microsteps: 8,
        ..Default::default()
    };
    let mut stepper = Stepper::new(driver, config);

    // A 60 mm wheel moves 60π mm per turn of 200 × 8 microsteps.
    let step = (60.0 * PI / 1600.0).mm();
    let profile = Trapezoid {
        max_speed: 200.mm_per_s(),
        accel: 400.mm_per_s2(),
    };
    capek_examples::shuttle(&mut stepper, step, 200.mm(), profile).await
}
