//! What the PIO stepper drivers share: feeding words to a state machine by
//! DMA, waiting for the end of a move, and halting.
//!
//! Each driver loads its own program and turns [`StepWord`]s into the words
//! that program expects. Every program pulls a word, ends the move on
//! [`END`] by raising the state machine's PIO interrupt flag, and runs at
//! one cycle per tick of [`TICK_HZ`].

use crate::ctx::variants;
use capek_core::driver::StepWord;
use embassy_rp::dma::Channel;
use embassy_rp::gpio::Level;
use embassy_rp::pac;
#[cfg(feature = "rp2350")]
use embassy_rp::peripherals::PIO2;
use embassy_rp::peripherals::{PIO0, PIO1};
use embassy_rp::pio::{
    Config, FifoJoin, Instance, Irq, LoadedProgram, Pin, ShiftConfig, ShiftDirection, StateMachine,
};
use embassy_rp::pio_programs::clock_divider::calculate_pio_clock_divider;

/// Rate of the PIO stepper programs: one cycle per tick.
pub(crate) const TICK_HZ: u32 = 1_000_000;

/// The word that ends a move. Each driver makes sure no step word equals it.
pub(crate) const END: u32 = u32::MAX;

/// Depth of the TX FIFO, joined from both FIFOs.
const FIFO_DEPTH: usize = 8;

/// Words converted and sent per DMA transfer.
const CHUNK: usize = 32;

/// `set pins, 0` encoded: opcode `111`, destination `000`, data in bits 0-4.
const SET_PINS: u16 = 0xE000;

/// The configuration every PIO stepper program shares: `program`, a TX FIFO
/// joined to 8 words, manual pulls shifting in `shift`, and the clock at
/// [`TICK_HZ`]. The driver adds its pins.
pub(crate) fn config<'d, P: Instance>(
    program: &LoadedProgram<'d, P>,
    shift: ShiftDirection,
) -> Config<'d, P> {
    let mut cfg = Config::default();
    cfg.use_program(program, &[]);
    cfg.shift_out = ShiftConfig {
        threshold: 32,
        direction: shift,
        auto_fill: false,
    };
    cfg.fifo_join = FifoJoin::TxOnly;
    cfg.clock_divider = calculate_pio_clock_divider(TICK_HZ);
    cfg
}

/// One state machine running a stepper program.
pub(crate) struct Machine<'d, P: Instance, const N: usize> {
    pub(crate) sm: StateMachine<'d, P, N>,
    pub(crate) irq: Irq<'d, P, N>,
    /// Address of the program's first instruction.
    pub(crate) start: u8,
    /// A pin pulled low when the machine is reset, such as a step pin that
    /// must not be left high.
    pub(crate) low_on_reset: Option<Pin<'d, P>>,
}

impl<'d, P: Instance, const N: usize> Machine<'d, P, N> {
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
            low: self.low_on_reset.as_ref(),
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
        reset(&mut self.sm, self.low_on_reset.as_ref(), self.start);
        let _ = embassy_futures::poll_once(self.irq.wait());
        queued
    }

    /// Drives the program's `set` pins to `value` at once.
    fn set_pins(&mut self, value: u8) {
        self.sm.set_enable(false);
        // SAFETY: a `set pins` touches nothing but the pins; the program
        // carries on where it was when the machine is enabled again.
        unsafe { self.sm.exec_instr(SET_PINS | u16::from(value & 0x1f)) };
        self.sm.set_enable(true);
    }
}

/// Stops the state machine, empties its FIFO, pulls `low` low and restarts
/// the program, ready for new words.
fn reset<'d, P: Instance, const N: usize>(
    sm: &mut StateMachine<'d, P, N>,
    low: Option<&Pin<'d, P>>,
    start: u8,
) {
    sm.set_enable(false);
    sm.clear_fifos();
    sm.restart();
    // SAFETY: `start` is the first instruction of the loaded program.
    unsafe { sm.exec_jmp(start) };
    if let Some(pin) = low {
        sm.set_pins(Level::Low, &[pin]);
    }
    sm.set_enable(true);
}

/// Resets the state machine when dropped, adding the steps still queued to
/// `unsent`.
struct HaltOnDrop<'a, 'd, P: Instance, const N: usize> {
    sm: &'a mut StateMachine<'d, P, N>,
    low: Option<&'a Pin<'d, P>>,
    start: u8,
    unsent: &'a mut u32,
}

impl<P: Instance, const N: usize> Drop for HaltOnDrop<'_, '_, P, N> {
    fn drop(&mut self) {
        // The end word is last in the FIFO while it is there, and is no step.
        let level = u32::from(self.sm.tx().level());
        *self.unsent += level.saturating_sub(1);
        reset(self.sm, self.low, self.start);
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
pub(crate) enum Inner<'d> {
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
/// One `match`, so one jump per call. Called through [`variants!`].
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

/// Builds the [`Inner`] variant matching an
/// [`SmSlot`](crate::ctx::SmSlot) variant from `$body`, with the
/// [`Slot`](crate::ctx::Slot) bound to `$s`. Called through [`variants!`].
macro_rules! from_slot {
    ($slot:expr, $s:ident => $body:expr;
        $($_b:ident $_f:ident $_n:literal $_s:ident $v:ident),*;
        $($_b2:ident $_f2:ident $_n2:literal $_s2:ident $v2:ident),*) => {
        match $slot {
            $($crate::ctx::SmSlot::$v($s) => $crate::pio_stepper::Inner::$v($body),)*
            $(#[cfg(feature = "rp2350")]
            $crate::ctx::SmSlot::$v2($s) => $crate::pio_stepper::Inner::$v2($body),)*
        }
    };
}
pub(crate) use from_slot;

/// Feeds words to one state machine through one DMA channel, and keeps count
/// of the words a dropped future cut off.
pub(crate) struct Feeder<'d> {
    inner: Inner<'d>,
    dma: Channel<'d>,
    /// Words given to `push` or queued that the PIO will never emit, because
    /// a dropped future cut them off. Reported by the next `halt`.
    unsent: u32,
}

impl<'d> Feeder<'d> {
    pub(crate) fn new(inner: Inner<'d>, dma: Channel<'d>) -> Self {
        Self {
            inner,
            dma,
            unsent: 0,
        }
    }

    /// Words a dropped future cut off since the last `halt`.
    /// Words of pushes dropped partway that never reached the FIFO, which it
    /// then forgets.
    pub(crate) fn take_unsent(&mut self) -> u32 {
        core::mem::take(&mut self.unsent)
    }

    /// Room in the FIFO, in words.
    pub(crate) fn free(&mut self) -> usize {
        variants!(on_machine!(&mut self.inner, m => m.free()))
    }

    /// Queues `words`, each turned into a program word by `convert`,
    /// returning once the last one is in the FIFO.
    pub(crate) async fn push(
        &mut self,
        words: &[StepWord],
        mut convert: impl FnMut(StepWord) -> u32,
    ) {
        self.unsent += words.len() as u32;
        let mut buf = [0u32; CHUNK];
        for chunk in words.chunks(CHUNK) {
            for (b, w) in buf.iter_mut().zip(chunk) {
                *b = convert(*w);
            }
            let buf = &buf[..chunk.len()];
            variants!(
                on_machine!(&mut self.inner, m => m.push(&mut self.dma, buf, &mut self.unsent).await)
            );
        }
    }

    /// Waits until every queued word has run.
    pub(crate) async fn finish(&mut self) {
        variants!(on_machine!(&mut self.inner, m => m.finish(&mut self.unsent).await));
    }

    /// Stops at once and returns how many steps will now never run.
    pub(crate) fn halt(&mut self) -> u32 {
        let queued = variants!(on_machine!(&mut self.inner, m => m.halt()));
        queued + core::mem::take(&mut self.unsent)
    }

    /// Drives the program's `set` pins to `value` at once.
    pub(crate) fn set_pins(&mut self, value: u8) {
        variants!(on_machine!(&mut self.inner, m => m.set_pins(value)));
    }
}

/// The GPIO levels of the pins `base` to `base + count - 1`, read back from
/// the pads, with `base` in bit 0.
pub(crate) fn read_pins(base: u8, count: u8) -> u8 {
    let levels = pac::SIO.gpio_in(0).read();
    ((levels >> base) & ((1 << count) - 1)) as u8
}
