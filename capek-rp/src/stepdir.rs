//! Step/dir stepper driver on PIO.
//!
//! [`PioStepDir`] drives a step/dir stepper driver chip, such as an A4988, a
//! DRV8825 or a TMC22xx in step/dir mode, from one PIO state machine fed by
//! one DMA channel. The CPU never times a pulse.
//!
//! One PIO program serves every step/dir stepper on a block and is loaded
//! once. For each [`StepWord`] it sets the direction pin from bit 31, waits
//! out the delay, and pulses the step pin high for 3 µs. An end word raises
//! the state machine's PIO interrupt flag, which [`finish`] waits for.
//!
//! The PIO runs at one cycle per tick, at [`TICK_HZ`](StepperDriver::TICK_HZ)
//! = 1 MHz. Each step costs 10 cycles on top of its delay loop, and the driver
//! subtracts them from every delay, so the time between two rising edges of
//! the step pin is exactly the word's delay. Delays shorter than 10 ticks are
//! stretched to 10, which caps the step rate at 100 kHz.
//!
//! Differences from ninja's PIO stepper, which this is ported from:
//!
//! - The direction pin is driven by the PIO from each word, not by the CPU
//!   before a move, so a reversal lands on exactly the right pulse.
//! - Moves are a stream of words ended by an end word, rather than a step
//!   count followed by the delays.
//! - The step pulse is 3 µs high, instead of 32 µs high and 32 µs low added
//!   to every delay. The delay in a word is the whole step period.
//!
//! [`finish`]: StepperDriver::finish
//!
//! ```ignore
//! use capek_core::driver::{StepWord, StepperDriver};
//! use capek_rp::{PioStepDir, RpCtx};
//!
//! let mut ctx = RpCtx::new().pio0(p.PIO0, Irqs).dma(p.DMA_CH0, Irqs);
//! let mut driver = PioStepDir::new(&mut ctx, p.PIN_6, p.PIN_5).with_enable(p.PIN_10);
//!
//! driver.set_enabled(true);
//! driver.push(&[StepWord::new(true, 1000); 400]).await; // one turn at 1 kHz
//! driver.finish().await;
//! ```

use crate::GpioPin;
use crate::ctx::{PioBlock, RpCtx, Slot, SmSlot, variants};
use crate::pio_stepper::{self, END, Feeder, Inner, Machine, from_slot};
use capek_core::driver::{StepWord, StepperDriver};
use embassy_rp::Peri;
use embassy_rp::dma::Channel;
use embassy_rp::gpio::{self, Level, Output};
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{Direction, Instance, PioPin, ShiftDirection};

/// PIO cycles each step takes besides its delay loop.
const OVERHEAD: u32 = 10;

/// The word the PIO program expects for `word`: the same direction, and the
/// delay less the cycles the program spends outside its delay loop.
const fn pio_word(word: StepWord) -> u32 {
    (word.bits() & !StepWord::MAX_DELAY) | word.delay().saturating_sub(OVERHEAD)
}

// The end word must stay distinct from every step word.
const _: () = assert!(pio_word(StepWord::new(true, StepWord::MAX_DELAY)) != END);
const _: () = assert!(pio_word(StepWord::new(false, OVERHEAD - 1)) == 0);

/// Sets up a state machine for the step/dir program, loading it into the
/// block if it is not there yet.
fn machine<'d, P: Instance, const N: usize>(
    slot: Slot<'_, 'd, P, N>,
    step: Peri<'d, impl PioPin + 'd>,
    dir: Peri<'d, impl PioPin + 'd>,
) -> Machine<'d, P, N> {
    let Slot {
        common,
        programs,
        mut sm,
        irq,
    } = slot;
    // Each cycle of the delay loop is one tick; see the module docs for the
    // cycle count of a whole step.
    let program = programs.step_dir.get_or_insert_with(|| {
        let prg = pio_asm!(
            ".wrap_target",
            "start:",
            "    pull block",
            "    mov x, ~osr",
            "    jmp !x end",
            "    out pins, 1",
            "    out y, 31",
            "delay:",
            "    jmp y-- delay",
            "    set pins, 1 [2]",
            "    set pins, 0",
            ".wrap",
            "end:",
            "    irq 0 rel",
            "    jmp start",
        );
        common.load_program(&prg.program)
    });
    let step = common.make_pio_pin(step);
    let dir = common.make_pio_pin(dir);
    sm.set_pin_dirs(Direction::Out, &[&step, &dir]);
    sm.set_pins(Level::Low, &[&step, &dir]);

    let mut cfg = pio_stepper::config(program, ShiftDirection::Left);
    cfg.set_out_pins(&[&dir]);
    cfg.set_set_pins(&[&step]);
    sm.set_config(&cfg);
    sm.set_enable(true);

    Machine {
        sm,
        irq,
        start: program.origin,
        low_on_reset: Some(step),
    }
}

/// Step/dir stepper driver on one PIO state machine and one DMA channel.
///
/// See the [module documentation](self) for how it works and an example.
pub struct PioStepDir<'d> {
    feeder: Feeder<'d>,
    en: Option<Output<'d>>,
}

impl<'d> PioStepDir<'d> {
    /// A driver on the next free state machine and DMA channel of `ctx`.
    ///
    /// # Panics
    ///
    /// If `ctx` has no free state machine or no free DMA channel.
    pub fn new(
        ctx: &mut RpCtx<'d>,
        step: Peri<'d, impl PioPin + 'd>,
        dir: Peri<'d, impl PioPin + 'd>,
    ) -> Self {
        let dma = ctx.take_dma().expect("RpCtx has no free DMA channel");
        let sm = ctx.take_sm().expect("RpCtx has no free state machine");
        Self::from_parts(sm, dma, step, dir)
    }

    /// A driver on a given state machine and DMA channel, such as ones taken
    /// with [`RpCtx::take_sm_at`] and [`RpCtx::take_dma_at`].
    pub fn from_parts(
        sm: SmSlot<'_, 'd>,
        dma: Channel<'d>,
        step: Peri<'d, impl PioPin + 'd>,
        dir: Peri<'d, impl PioPin + 'd>,
    ) -> Self {
        let inner: Inner<'d> = variants!(from_slot!(sm, slot => machine(slot, step, dir)));
        Self {
            feeder: Feeder::new(inner, dma),
            en: None,
        }
    }

    /// Adds an enable pin, driven low to power the coils as on the A4988,
    /// DRV8825 and TMC22xx. The coils start unpowered.
    ///
    /// Without an enable pin, [`set_enabled`](StepperDriver::set_enabled)
    /// does nothing.
    pub fn with_enable(mut self, en: Peri<'d, impl gpio::Pin>) -> Self {
        self.en = Some(Output::new(en, Level::High));
        self
    }
}

impl StepperDriver for PioStepDir<'_> {
    const TICK_HZ: u32 = pio_stepper::TICK_HZ;

    fn set_enabled(&mut self, on: bool) {
        if let Some(en) = &mut self.en {
            en.set_level(if on { Level::Low } else { Level::High });
        }
    }

    fn free(&mut self) -> usize {
        self.feeder.free()
    }

    /// Queues `words`, returning once the last one is in the FIFO.
    ///
    /// Dropping the future stops feeding the FIFO, but the words already in
    /// it, up to 8, still run. Call [`halt`](StepperDriver::halt) to stop at
    /// once; it also counts the words that never reached the FIFO.
    async fn push(&mut self, words: &[StepWord]) {
        self.feeder.push(words, pio_word).await;
    }

    /// Waits until every queued step has been emitted. Dropping the future
    /// halts the motor, and the next [`halt`](StepperDriver::halt) counts
    /// the steps it threw away.
    async fn finish(&mut self) {
        self.feeder.finish().await;
    }

    fn halt(&mut self) -> u32 {
        self.feeder.halt()
    }

    fn take_undelivered(&mut self) -> u32 {
        self.feeder.take_unsent()
    }
}

#[capek_macros::block(at = crate::stepdir, crate = ::capek_core)]
impl<'d> PioStepDir<'d> {
    fn block<S: PioPin + 'd, D: PioPin + 'd>(
        ctx: &mut RpCtx<'d>,
        step: Peri<'d, S>,
        dir: Peri<'d, D>,
        #[into] en: Option<GpioPin<'d>>,
        sm: Option<(PioBlock, u8)>,
        dma: Option<u8>,
    ) -> Self {
        let dma = match dma {
            Some(n) => ctx.take_dma_at(n).expect("the DMA channel is not in RpCtx"),
            None => ctx.take_dma().expect("RpCtx has no free DMA channel"),
        };
        let sm = match sm {
            Some((block, n)) => ctx
                .take_sm_at(block, n)
                .expect("the state machine is not in RpCtx"),
            None => ctx.take_sm().expect("RpCtx has no free state machine"),
        };
        let driver = Self::from_parts(sm, dma, step, dir);
        match en {
            Some(en) => driver.with_enable(en.into_inner()),
            None => driver,
        }
    }
}

/// The block resolves to the driver on `'static` pins, the type `Rp` names.
const _: () = {
    use capek_core::block::{Fill, Resolve};
    use embassy_rp::peripherals::{PIN_5, PIN_6};
    type Built = <<<PioStepDir!(Block) as Fill<PioStepDir!(fields::step), Peri<'static, PIN_6>>>::Out
        as Fill<PioStepDir!(fields::dir), Peri<'static, PIN_5>>>::Out
        as Resolve<RpCtx<'static>>>::Out;
    fn same(built: Built) -> PioStepDir<'static> {
        built
    }
    let _ = same;
};
