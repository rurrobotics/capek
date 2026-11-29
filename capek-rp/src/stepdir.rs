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

use crate::ctx::{RpCtx, Slot, SmSlot, variants};
use capek_core::driver::{StepWord, StepperDriver};
use embassy_rp::dma::Channel;
use embassy_rp::gpio::{self, Level, Output};
#[cfg(feature = "rp2350")]
use embassy_rp::peripherals::PIO2;
use embassy_rp::peripherals::{PIO0, PIO1};
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{
    Config, Direction, FifoJoin, Instance, Irq, Pin, PioPin, ShiftConfig, ShiftDirection,
    StateMachine,
};
use embassy_rp::pio_programs::clock_divider::calculate_pio_clock_divider;
use embassy_rp::{Peri, pac};

/// The word that ends a move. No step word can equal it, because every
/// delay is reduced by [`OVERHEAD`] before it reaches the PIO.
const END: u32 = u32::MAX;

/// PIO cycles each step takes besides its delay loop.
const OVERHEAD: u32 = 10;

/// Depth of the TX FIFO, joined from both FIFOs.
const FIFO_DEPTH: usize = 8;

/// Words converted and sent per DMA transfer.
const CHUNK: usize = 32;

/// The word the PIO program expects for `word`: the same direction, and the
/// delay less the cycles the program spends outside its delay loop.
const fn pio_word(word: StepWord) -> u32 {
    (word.bits() & !StepWord::MAX_DELAY) | word.delay().saturating_sub(OVERHEAD)
}

// The end word must stay distinct from every step word.
const _: () = assert!(pio_word(StepWord::new(true, StepWord::MAX_DELAY)) != END);
const _: () = assert!(pio_word(StepWord::new(false, OVERHEAD - 1)) == 0);

/// One state machine running the step/dir program.
struct Machine<'d, P: Instance, const N: usize> {
    sm: StateMachine<'d, P, N>,
    irq: Irq<'d, P, N>,
    step: Pin<'d, P>,
    _dir: Pin<'d, P>,
    /// Address of the program's first instruction.
    start: u8,
}

impl<'d, P: Instance, const N: usize> Machine<'d, P, N> {
    fn new(
        slot: Slot<'_, 'd, P, N>,
        step: Peri<'d, impl PioPin + 'd>,
        dir: Peri<'d, impl PioPin + 'd>,
    ) -> Self {
        let Slot {
            common,
            programs,
            mut sm,
            irq,
        } = slot;
        // Each cycle of the delay loop is one tick; see the module docs for
        // the cycle count of a whole step.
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

        let mut cfg = Config::default();
        cfg.use_program(program, &[]);
        cfg.set_out_pins(&[&dir]);
        cfg.set_set_pins(&[&step]);
        cfg.shift_out = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Left,
            auto_fill: false,
        };
        cfg.fifo_join = FifoJoin::TxOnly;
        cfg.clock_divider = calculate_pio_clock_divider(PioStepDir::TICK_HZ);
        sm.set_config(&cfg);
        sm.set_enable(true);

        Self {
            sm,
            irq,
            step,
            _dir: dir,
            start: program.origin,
        }
    }

    fn free(&mut self) -> usize {
        FIFO_DEPTH - usize::from(self.sm.tx().level())
    }

    /// Sends `words` to the FIFO by DMA, and takes the words it delivered off
    /// `unsent`, also when the future is dropped partway.
    async fn push(&mut self, dma: &mut Channel<'d>, words: &[u32], unsent: &mut u32) {
        // Declared before the transfer, so on a drop it runs after the
        // transfer's own drop has aborted the DMA.
        let _count = Delivered {
            regs: dma.regs(),
            len: words.len() as u32,
            unsent,
        };
        self.sm.tx().dma_push(dma, words, false).await;
    }

    /// Waits for the end word. A drop halts and adds the steps it threw away
    /// to `unsent`.
    async fn finish(&mut self, unsent: &mut u32) {
        // Clear a flag left by an end word whose `finish` was dropped.
        let _ = embassy_futures::poll_once(self.irq.wait());
        self.sm.tx().wait_push(END).await;
        // Dropping the wait halts, so no end word is left queued.
        let guard = HaltOnDrop {
            sm: &mut self.sm,
            step: &self.step,
            start: self.start,
            unsent,
        };
        self.irq.wait().await;
        core::mem::forget(guard);
    }

    fn halt(&mut self) -> u32 {
        // shortcut: does not count the word the PIO is in the middle of;
        // count it if a component ever needs an exact position after a halt.
        let queued = u32::from(self.sm.tx().level());
        reset(&mut self.sm, &self.step, self.start);
        let _ = embassy_futures::poll_once(self.irq.wait());
        queued
    }
}

/// Stops the state machine, empties its FIFO, pulls the step pin low and
/// restarts the program, ready for new words.
fn reset<'d, P: Instance, const N: usize>(
    sm: &mut StateMachine<'d, P, N>,
    step: &Pin<'d, P>,
    start: u8,
) {
    sm.set_enable(false);
    sm.clear_fifos();
    sm.restart();
    // SAFETY: `start` is the first instruction of the loaded program.
    unsafe { sm.exec_jmp(start) };
    sm.set_pins(Level::Low, &[step]);
    sm.set_enable(true);
}

/// Resets the state machine when dropped, adding the steps still queued to
/// `unsent`.
struct HaltOnDrop<'a, 'd, P: Instance, const N: usize> {
    sm: &'a mut StateMachine<'d, P, N>,
    step: &'a Pin<'d, P>,
    start: u8,
    unsent: &'a mut u32,
}

impl<P: Instance, const N: usize> Drop for HaltOnDrop<'_, '_, P, N> {
    fn drop(&mut self) {
        // The end word is last in the FIFO while it is there, and is no step.
        let level = u32::from(self.sm.tx().level());
        *self.unsent += level.saturating_sub(1);
        reset(self.sm, self.step, self.start);
    }
}

/// Takes the words a DMA transfer delivered off `unsent` when dropped, which
/// is after the transfer completed or was aborted.
struct Delivered<'a> {
    regs: pac::dma::Channel,
    len: u32,
    unsent: &'a mut u32,
}

impl Drop for Delivered<'_> {
    fn drop(&mut self) {
        // The live transfer counter: words left, 0 once the transfer is done.
        #[cfg(feature = "rp2040")]
        let left = self.regs.trans_count().read();
        #[cfg(feature = "rp2350")]
        let left = self.regs.trans_count().read().count();
        *self.unsent -= self.len - left;
    }
}

/// A [`Machine`] on whichever block and state machine number it was given.
enum Inner<'d> {
    Pio0Sm0(Machine<'d, PIO0, 0>),
    Pio0Sm1(Machine<'d, PIO0, 1>),
    Pio0Sm2(Machine<'d, PIO0, 2>),
    Pio0Sm3(Machine<'d, PIO0, 3>),
    Pio1Sm0(Machine<'d, PIO1, 0>),
    Pio1Sm1(Machine<'d, PIO1, 1>),
    Pio1Sm2(Machine<'d, PIO1, 2>),
    Pio1Sm3(Machine<'d, PIO1, 3>),
    #[cfg(feature = "rp2350")]
    Pio2Sm0(Machine<'d, PIO2, 0>),
    #[cfg(feature = "rp2350")]
    Pio2Sm1(Machine<'d, PIO2, 1>),
    #[cfg(feature = "rp2350")]
    Pio2Sm2(Machine<'d, PIO2, 2>),
    #[cfg(feature = "rp2350")]
    Pio2Sm3(Machine<'d, PIO2, 3>),
}

/// Evaluates `$body` with the [`Machine`] inside an [`Inner`] bound to `$m`.
/// One `match`, so one jump per call.
macro_rules! on_machine {
    ($inner:expr, $m:ident => $body:expr;
        $($_b:ident $_f:ident $_n:literal $_s:ident $v:ident),*;
        $($_b2:ident $_f2:ident $_n2:literal $_s2:ident $v2:ident),*) => {
        match $inner {
            $(Inner::$v($m) => $body,)*
            $(#[cfg(feature = "rp2350")] Inner::$v2($m) => $body,)*
        }
    };
}

/// Builds the [`Inner`] variant matching an [`SmSlot`] variant from `$body`,
/// with the [`Slot`] bound to `$s`.
macro_rules! from_slot {
    ($slot:expr, $s:ident => $body:expr;
        $($_b:ident $_f:ident $_n:literal $_s:ident $v:ident),*;
        $($_b2:ident $_f2:ident $_n2:literal $_s2:ident $v2:ident),*) => {
        match $slot {
            $(SmSlot::$v($s) => Inner::$v($body),)*
            $(#[cfg(feature = "rp2350")] SmSlot::$v2($s) => Inner::$v2($body),)*
        }
    };
}

/// Step/dir stepper driver on one PIO state machine and one DMA channel.
///
/// See the [module documentation](self) for how it works and an example.
pub struct PioStepDir<'d> {
    inner: Inner<'d>,
    dma: Channel<'d>,
    en: Option<Output<'d>>,
    /// Words given to `push` or queued that the PIO will never emit, because
    /// a dropped future cut them off. Reported by the next `halt`.
    unsent: u32,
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
        let inner = variants!(from_slot!(sm, slot => Machine::new(slot, step, dir)));
        Self {
            inner,
            dma,
            en: None,
            unsent: 0,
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
    const TICK_HZ: u32 = 1_000_000;

    fn set_enabled(&mut self, on: bool) {
        if let Some(en) = &mut self.en {
            en.set_level(if on { Level::Low } else { Level::High });
        }
    }

    fn free(&mut self) -> usize {
        variants!(on_machine!(&mut self.inner, m => m.free()))
    }

    /// Queues `words`, returning once the last one is in the FIFO.
    ///
    /// Dropping the future stops feeding the FIFO, but the words already in
    /// it, up to 8, still run. Call [`halt`](StepperDriver::halt) to stop at
    /// once; it also counts the words that never reached the FIFO.
    async fn push(&mut self, words: &[StepWord]) {
        self.unsent += words.len() as u32;
        let mut buf = [0u32; CHUNK];
        for chunk in words.chunks(CHUNK) {
            for (b, w) in buf.iter_mut().zip(chunk) {
                *b = pio_word(*w);
            }
            let buf = &buf[..chunk.len()];
            variants!(
                on_machine!(&mut self.inner, m => m.push(&mut self.dma, buf, &mut self.unsent).await)
            );
        }
    }

    /// Waits until every queued step has been emitted. Dropping the future
    /// halts the motor, and the next [`halt`](StepperDriver::halt) counts
    /// the steps it threw away.
    async fn finish(&mut self) {
        variants!(on_machine!(&mut self.inner, m => m.finish(&mut self.unsent).await));
    }

    fn halt(&mut self) -> u32 {
        let queued = variants!(on_machine!(&mut self.inner, m => m.halt()));
        queued + core::mem::take(&mut self.unsent)
    }
}
