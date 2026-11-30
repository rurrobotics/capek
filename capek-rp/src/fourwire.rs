//! Four-wire stepper driver on PIO.
//!
//! [`PioFourWire`] drives a stepper through its four coil pins, such as a
//! 28BYJ-48 on a ULN2003 board or a bipolar motor on two H-bridges, from one
//! PIO state machine fed by one DMA channel.
//!
//! The driver keeps track of the motor's phase. It turns each [`StepWord`]
//! into the next coil pattern of its [`Mode`]'s sequence, forward or back,
//! before the word reaches the PIO. One PIO program serves every four-wire
//! stepper on a block and is loaded once: for each word it waits out the
//! delay, then drives the four coil pins with the pattern at once. An end
//! word raises the state machine's PIO interrupt flag, which
//! [`finish`](StepperDriver::finish) waits for.
//!
//! The PIO runs at one cycle per tick, at [`TICK_HZ`](StepperDriver::TICK_HZ)
//! = 1 MHz. Each step costs 6 cycles on top of its delay loop, and the driver
//! subtracts them from every delay, so the time between two pattern changes is
//! exactly the word's delay. A word carries the pattern in its top 4 bits, so
//! delays are capped at 2^28 − 1 ticks, about 268 s.
//!
//! The four coil pins must be consecutive GPIOs, in the order the sequence
//! energises them: on a ULN2003 board, `IN1` to `IN4`. They are passed as a
//! tuple, since each GPIO is a type of its own.
//!
//! ```ignore
//! use capek_core::driver::{StepWord, StepperDriver};
//! use capek_rp::fourwire::{Mode, PioFourWire};
//! use capek_rp::RpCtx;
//!
//! let mut ctx = RpCtx::new().pio0(p.PIO0, Irqs).dma(p.DMA_CH0, Irqs);
//! let mut driver = PioFourWire::new(
//!     &mut ctx,
//!     (p.PIN_2, p.PIN_3, p.PIN_4, p.PIN_5),
//!     Mode::HalfStep,
//! );
//!
//! driver.set_enabled(true);
//! driver.push(&[StepWord::new(true, 1000); 4096]).await; // one turn of a 28BYJ-48
//! driver.finish().await;
//! ```

use crate::ctx::{PioBlock, RpCtx, Slot, SmSlot, variants};
use crate::pio_stepper::{self, Feeder, Inner, Machine, from_slot};
use capek_core::driver::{StepWord, StepperDriver};
use embassy_rp::Peri;
use embassy_rp::dma::Channel;
use embassy_rp::gpio::Level;
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{Direction, Instance, PioPin, ShiftDirection};

/// PIO cycles each step takes besides its delay loop.
const OVERHEAD: u32 = 6;

/// The longest delay a four-wire word can hold, in ticks: the bits below the
/// pattern.
const MAX_DELAY: u32 = (1 << 28) - 1;

/// Full-step sequence, two coils on at a time, for the most torque.
const FULL_STEP: [u8; 4] = [0b0011, 0b0110, 0b1100, 0b1001];

/// Half-step sequence, alternating one and two coils on: twice the steps per
/// revolution, smoother, a little less torque.
const HALF_STEP: [u8; 8] = [
    0b0001, 0b0011, 0b0010, 0b0110, 0b0100, 0b1100, 0b1000, 0b1001,
];

/// Coil sequence of a four-wire stepper.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Four steps per cycle, two coils on at a time.
    FullStep,
    /// Eight steps per cycle, alternating one and two coils on. A 28BYJ-48
    /// takes 4096 half steps per revolution.
    HalfStep,
}

impl Mode {
    const fn sequence(self) -> &'static [u8] {
        match self {
            Mode::FullStep => &FULL_STEP,
            Mode::HalfStep => &HALF_STEP,
        }
    }
}

/// The word the PIO program expects: `pattern` in the top 4 bits, then the
/// delay less the cycles the program spends outside its delay loop.
const fn pio_word(pattern: u8, delay: u32) -> u32 {
    let delay = if delay > MAX_DELAY { MAX_DELAY } else { delay };
    ((pattern as u32) << 28) | delay.saturating_sub(OVERHEAD)
}

/// Whether some pattern of `seq` is all coils on, the pattern of the end word
/// [`END`](pio_stepper::END).
const fn has_all_on(seq: &[u8]) -> bool {
    let mut i = 0;
    while i < seq.len() {
        if seq[i] == 0b1111 {
            return true;
        }
        i += 1;
    }
    false
}

// The end word must stay distinct from every step word.
const _: () = assert!(!has_all_on(&FULL_STEP) && !has_all_on(&HALF_STEP));

/// Sets up a state machine for the four-wire program, loading it into the
/// block if it is not there yet.
fn machine<'d, P: Instance, const N: usize>(
    slot: Slot<'_, 'd, P, N>,
    coils: (
        Peri<'d, impl PioPin + 'd>,
        Peri<'d, impl PioPin + 'd>,
        Peri<'d, impl PioPin + 'd>,
        Peri<'d, impl PioPin + 'd>,
    ),
) -> Machine<'d, P, N> {
    let Slot {
        common,
        programs,
        mut sm,
        irq,
    } = slot;
    // Each cycle of the delay loop is one tick; see the module docs for the
    // cycle count of a whole step.
    let program = programs.four_wire.get_or_insert_with(|| {
        let prg = pio_asm!(
            ".wrap_target",
            "start:",
            "    pull block",
            "    mov x, ~osr",
            "    jmp !x end",
            "    out y, 28",
            "delay:",
            "    jmp y-- delay",
            "    out pins, 4",
            ".wrap",
            "end:",
            "    irq 0 rel",
            "    jmp start",
        );
        common.load_program(&prg.program)
    });
    let coils = [
        common.make_pio_pin(coils.0),
        common.make_pio_pin(coils.1),
        common.make_pio_pin(coils.2),
        common.make_pio_pin(coils.3),
    ];
    let coils = [&coils[0], &coils[1], &coils[2], &coils[3]];
    sm.set_pin_dirs(Direction::Out, &coils);
    sm.set_pins(Level::Low, &coils);

    // Shifting right, the delay comes out first and the pattern last.
    let mut cfg = pio_stepper::config(program, ShiftDirection::Right);
    cfg.set_out_pins(&coils);
    cfg.set_set_pins(&coils);
    sm.set_config(&cfg);
    sm.set_enable(true);

    Machine {
        sm,
        irq,
        start: program.origin,
        low_on_reset: None,
    }
}

/// Four-wire stepper driver on one PIO state machine and one DMA channel.
///
/// See the [module documentation](self) for how it works and an example.
pub struct PioFourWire<'d> {
    feeder: Feeder<'d>,
    sequence: &'static [u8],
    /// Index in `sequence` of the pattern of the last step queued.
    phase: usize,
    /// GPIO number of the first coil pin.
    base: u8,
    /// Whether a push was dropped partway, so the phase may have run ahead
    /// of the steps queued.
    dropped: bool,
}

impl<'d> PioFourWire<'d> {
    /// A driver on the next free state machine and DMA channel of `ctx`.
    ///
    /// # Panics
    ///
    /// If `ctx` has no free state machine or no free DMA channel, or if the
    /// coil pins are not consecutive.
    pub fn new(
        ctx: &mut RpCtx<'d>,
        coils: (
            Peri<'d, impl PioPin + 'd>,
            Peri<'d, impl PioPin + 'd>,
            Peri<'d, impl PioPin + 'd>,
            Peri<'d, impl PioPin + 'd>,
        ),
        mode: Mode,
    ) -> Self {
        let dma = ctx.take_dma().expect("RpCtx has no free DMA channel");
        let sm = ctx.take_sm().expect("RpCtx has no free state machine");
        Self::from_parts(sm, dma, coils, mode)
    }

    /// A driver on a given state machine and DMA channel, such as ones taken
    /// with [`RpCtx::take_sm_at`] and [`RpCtx::take_dma_at`].
    ///
    /// # Panics
    ///
    /// If the coil pins are not consecutive.
    pub fn from_parts(
        sm: SmSlot<'_, 'd>,
        dma: Channel<'d>,
        coils: (
            Peri<'d, impl PioPin + 'd>,
            Peri<'d, impl PioPin + 'd>,
            Peri<'d, impl PioPin + 'd>,
            Peri<'d, impl PioPin + 'd>,
        ),
        mode: Mode,
    ) -> Self {
        let base = coils.0.pin();
        let inner: Inner<'d> = variants!(from_slot!(sm, slot => machine(slot, coils)));
        Self {
            feeder: Feeder::new(inner, dma),
            sequence: mode.sequence(),
            phase: 0,
            base,
            dropped: false,
        }
    }

    /// Takes the phase from the coils, which hold the last step made. Coils
    /// that are all off leave it as it is.
    fn resync(&mut self) {
        let coils = pio_stepper::read_pins(self.base, 4);
        if let Some(i) = self.sequence.iter().position(|&p| p == coils) {
            self.phase = i;
        }
    }
}

impl StepperDriver for PioFourWire<'_> {
    const TICK_HZ: u32 = pio_stepper::TICK_HZ;

    /// Energises the coils with the current phase's pattern, or turns them
    /// all off. Off, the motor holds no position and draws no current; a
    /// queued step energises the coils again.
    fn set_enabled(&mut self, on: bool) {
        self.feeder
            .set_pins(if on { self.sequence[self.phase] } else { 0 });
    }

    fn free(&mut self) -> usize {
        self.feeder.free()
    }

    /// Queues `words`, returning once the last one is in the FIFO.
    ///
    /// Dropping the future stops feeding the FIFO, but the words already in
    /// it, up to 8, still run. Call [`halt`](StepperDriver::halt) to stop at
    /// once; it also counts the words that never reached the FIFO. The next
    /// push after a dropped one first waits for the queued words, so it can
    /// take the phase from the coils.
    async fn push(&mut self, words: &[StepWord]) {
        if self.dropped {
            self.feeder.finish().await;
            self.resync();
        }
        self.dropped = true;
        let seq = self.sequence;
        let phase = &mut self.phase;
        self.feeder
            .push(words, |w| {
                *phase = if w.forward() {
                    (*phase + 1) % seq.len()
                } else {
                    (*phase + seq.len() - 1) % seq.len()
                };
                pio_word(seq[*phase], w.delay())
            })
            .await;
        self.dropped = false;
    }

    /// Waits until every queued step has been emitted. Dropping the future
    /// halts the motor, and the next [`halt`](StepperDriver::halt) counts
    /// the steps it threw away.
    async fn finish(&mut self) {
        self.feeder.finish().await;
    }

    fn halt(&mut self) -> u32 {
        let dropped = self.feeder.halt();
        // The phase ran ahead to the last step queued.
        self.resync();
        self.dropped = false;
        dropped
    }

    /// The next push after a dropped one still waits for the queued words
    /// first, to take the phase from the coils.
    fn take_undelivered(&mut self) -> u32 {
        self.feeder.take_unsent()
    }
}

#[capek_macros::block(at = crate::fourwire, crate = ::capek_core)]
impl<'d> PioFourWire<'d> {
    #[allow(clippy::type_complexity)]
    fn block<A: PioPin + 'd, B: PioPin + 'd, C: PioPin + 'd, D: PioPin + 'd>(
        ctx: &mut RpCtx<'d>,
        coils: (Peri<'d, A>, Peri<'d, B>, Peri<'d, C>, Peri<'d, D>),
        mode: Mode,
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
        Self::from_parts(sm, dma, coils, mode)
    }
}
