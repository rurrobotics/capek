//! A 28BYJ-48 on a ULN2003 board, half-stepping, driving a 60 mm wheel
//! 100 mm forward and back.
//!
//! Wiring: IN1 to IN4 on GPIO 2 to 5.
#![no_std]
#![no_main]

use capek::components::StepperConfig;
use capek::motion::profile::Trapezoid;
use capek::rp::RpCtx;
use capek::rp::fourwire::{Mode, PioFourWire};
use capek::units::UnitExt;
use capek::{FourWire, Stepper};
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
    let coils = (p.PIN_2, p.PIN_3, p.PIN_4, p.PIN_5);
    let driver = PioFourWire::new(&mut ctx, coils, Mode::HalfStep);
    // 4096 half steps per turn, counted as 2048 steps of 2 microsteps.
    let config = StepperConfig {
        steps_per_rev: 2048,
        microsteps: 2,
        ..Default::default()
    };
    let mut stepper: Stepper<FourWire> = Stepper::new(driver, config);

    // A 60 mm wheel moves 60π mm per turn of 4096 half steps. The 28BYJ-48
    // tops out near 1000 half steps per second, about 46 mm/s here.
    let step = (60.0 * PI / 4096.0).mm();
    let profile = Trapezoid {
        max_speed: 30.mm_per_s(),
        accel: 60.mm_per_s2(),
    };
    capek_examples::shuttle(&mut stepper, step, 100.mm(), profile).await
}
