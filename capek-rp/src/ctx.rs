//! Resource allocation for RP drivers.
//!
//! [`RpCtx`] holds the PIO blocks and DMA channels that capek may use, and
//! hands them out to drivers as they are built. It holds only what it is
//! given: PIO blocks, DMA channels and everything else left out of it stay in
//! the `Peripherals` struct for plain embassy-rp code, such as async SPI with
//! DMA or a PIO program of your own.
//!
//! `RpCtx` also implements the context traits of
//! [`capek_core::ctx`], so core builders get the platform's delay, input and
//! output pins and pulse timers from it, of the same types as
//! [`Rp`](crate::Rp) names.
//!
//! `RpCtx` binds no interrupts itself. embassy-rp allows one
//! `bind_interrupts!` per interrupt line in the whole firmware, and all DMA
//! channels share `DMA_IRQ_0`, so the one `bind_interrupts!` of the firmware
//! lists both the handlers for the resources given to `RpCtx` and those for
//! the resources the rest of the code uses.
//!
//! ```ignore
//! use capek_rp::ctx::{PioBlock, RpCtx};
//! use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, PIO0};
//! use embassy_rp::{bind_interrupts, dma, pio};
//!
//! bind_interrupts!(struct Irqs {
//!     PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
//!     DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>, dma::InterruptHandler<DMA_CH1>;
//! });
//!
//! let p = embassy_rp::init(Default::default());
//! let mut ctx = RpCtx::new()
//!     .pio0(p.PIO0, Irqs)
//!     .dma(p.DMA_CH0, Irqs)
//!     .dma(p.DMA_CH1, Irqs);
//!
//! let first = ctx.take_sm().unwrap(); // PIO0 state machine 0
//! let pinned = ctx.take_sm_at(PioBlock::Pio0, 3).unwrap();
//! let ch = ctx.take_dma().unwrap(); // DMA_CH0
//! assert!(ctx.take_dma_at(0).is_none()); // already taken
//! ```
//!
//! The examples in this crate do not run as doctests: they need an RP target
//! and `Peripherals`, which do not exist on the host.

use crate::PulseTimer;
use capek_core::ctx::{Ctx, InputCtx, OutputCtx, Pull, PulseCtx};
use embassy_rp::Peri;
use embassy_rp::dma::{self, Channel, ChannelInstance};
use embassy_rp::gpio::{self, Input, Level, Output};
use embassy_rp::interrupt::typelevel::Binding;
#[cfg(feature = "rp2350")]
use embassy_rp::peripherals::PIO2;
use embassy_rp::peripherals::{PIO0, PIO1};
use embassy_rp::pio::{self, Common, Instance, Irq, LoadedProgram, Pio, StateMachine};

/// Number of DMA channels on the selected chip.
pub const DMA_CHANNELS: usize = if cfg!(feature = "rp2350") { 16 } else { 12 };

/// Number of PIO blocks on the selected chip.
pub const PIO_BLOCKS: usize = if cfg!(feature = "rp2350") { 3 } else { 2 };

/// Number of PIO state machines on the selected chip, four per block.
pub const STATE_MACHINES: usize = PIO_BLOCKS * 4;

/// A PIO block, used to request a specific state machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PioBlock {
    /// `PIO0`.
    Pio0,
    /// `PIO1`.
    Pio1,
    /// `PIO2`, only on the RP2350.
    #[cfg(feature = "rp2350")]
    Pio2,
}

impl PioBlock {
    /// Every block of the selected chip, in allocation order.
    pub const ALL: [PioBlock; PIO_BLOCKS] = [
        PioBlock::Pio0,
        PioBlock::Pio1,
        #[cfg(feature = "rp2350")]
        PioBlock::Pio2,
    ];
}

/// A state machine handed out by [`RpCtx`], with what a driver needs to set
/// it up.
///
/// State machine `N` comes with PIO interrupt flag `N`, so each driver owns
/// one flag to signal the end of a move.
pub struct Slot<'a, 'd, P: Instance, const N: usize> {
    /// The block's shared handle, to load programs and claim pins.
    pub common: &'a mut Common<'d, P>,
    /// The state machine.
    pub sm: StateMachine<'d, P, N>,
    /// The interrupt flag matching the state machine.
    pub irq: Irq<'d, P, N>,
    /// Programs already loaded into the block.
    pub(crate) programs: &'a mut Programs<'d, P>,
}

/// The capek PIO programs loaded into one block, each at most once.
pub(crate) struct Programs<'d, P: Instance> {
    /// The step/dir stepper program.
    pub(crate) step_dir: Option<LoadedProgram<'d, P>>,
    /// The four-wire stepper program.
    pub(crate) four_wire: Option<LoadedProgram<'d, P>>,
}

/// One block given to [`RpCtx`], with the state machines not yet handed out.
struct Block<'d, P: Instance> {
    common: Common<'d, P>,
    programs: Programs<'d, P>,
    sm0: Option<(StateMachine<'d, P, 0>, Irq<'d, P, 0>)>,
    sm1: Option<(StateMachine<'d, P, 1>, Irq<'d, P, 1>)>,
    sm2: Option<(StateMachine<'d, P, 2>, Irq<'d, P, 2>)>,
    sm3: Option<(StateMachine<'d, P, 3>, Irq<'d, P, 3>)>,
}

impl<'d, P: Instance> Block<'d, P> {
    fn new(pio: Pio<'d, P>) -> Self {
        let Pio {
            common,
            irq0,
            irq1,
            irq2,
            irq3,
            sm0,
            sm1,
            sm2,
            sm3,
            ..
        } = pio;
        Self {
            common,
            programs: Programs {
                step_dir: None,
                four_wire: None,
            },
            sm0: Some((sm0, irq0)),
            sm1: Some((sm1, irq1)),
            sm2: Some((sm2, irq2)),
            sm3: Some((sm3, irq3)),
        }
    }
}

/// PIO blocks and DMA channels for capek's drivers.
///
/// Build it with [`RpCtx::new`] and the builder methods, giving it only the
/// resources capek may use. Drivers then take state machines and DMA channels
/// from it, either the next free one or a specific one. See the
/// [module documentation](self) for an example.
pub struct RpCtx<'d> {
    pio0: Option<Block<'d, PIO0>>,
    pio1: Option<Block<'d, PIO1>>,
    #[cfg(feature = "rp2350")]
    pio2: Option<Block<'d, PIO2>>,
    dma: [Option<Channel<'d>>; DMA_CHANNELS],
}

impl Default for RpCtx<'_> {
    fn default() -> Self {
        Self::new()
    }
}

/// Calls `$mac!` with its arguments followed by every state machine, as
/// `block field number sm variant`: those of both chips, then those only on
/// the RP2350.
macro_rules! variants {
    ($mac:ident!($($args:tt)*)) => {
        $mac!($($args)*;
            Pio0 pio0 0 sm0 Pio0Sm0, Pio0 pio0 1 sm1 Pio0Sm1,
            Pio0 pio0 2 sm2 Pio0Sm2, Pio0 pio0 3 sm3 Pio0Sm3,
            Pio1 pio1 0 sm0 Pio1Sm0, Pio1 pio1 1 sm1 Pio1Sm1,
            Pio1 pio1 2 sm2 Pio1Sm2, Pio1 pio1 3 sm3 Pio1Sm3;
            Pio2 pio2 0 sm0 Pio2Sm0, Pio2 pio2 1 sm1 Pio2Sm1,
            Pio2 pio2 2 sm2 Pio2Sm2, Pio2 pio2 3 sm3 Pio2Sm3)
    };
}
pub(crate) use variants;

/// A `match` over every (block, state machine) pair, either taking the slot
/// or checking that it is free. Called through [`variants!`].
macro_rules! slots {
    (@take $ctx:expr, $block:expr, $sm:expr;
        $($b:ident $f:ident $n:literal $s:ident $v:ident),*;
        $($b2:ident $f2:ident $n2:literal $s2:ident $v2:ident),*) => {
        match ($block, $sm) {
            $((PioBlock::$b, $n) => {
                let block = $ctx.$f.as_mut()?;
                let (sm, irq) = block.$s.take()?;
                Some(SmSlot::$v(Slot { common: &mut block.common, programs: &mut block.programs, sm, irq }))
            })*
            $(#[cfg(feature = "rp2350")]
            (PioBlock::$b2, $n2) => {
                let block = $ctx.$f2.as_mut()?;
                let (sm, irq) = block.$s2.take()?;
                Some(SmSlot::$v2(Slot { common: &mut block.common, programs: &mut block.programs, sm, irq }))
            })*
            _ => None,
        }
    };
    (@free $ctx:expr, $block:expr, $sm:expr;
        $($b:ident $f:ident $n:literal $s:ident $v:ident),*;
        $($b2:ident $f2:ident $n2:literal $s2:ident $v2:ident),*) => {
        match ($block, $sm) {
            $((PioBlock::$b, $n) => $ctx.$f.as_ref().is_some_and(|b| b.$s.is_some()),)*
            $(#[cfg(feature = "rp2350")]
            (PioBlock::$b2, $n2) => $ctx.$f2.as_ref().is_some_and(|b| b.$s2.is_some()),)*
            _ => false,
        }
    };
}

impl<'d> RpCtx<'d> {
    /// An empty context, holding no resources.
    pub fn new() -> Self {
        Self {
            pio0: None,
            pio1: None,
            #[cfg(feature = "rp2350")]
            pio2: None,
            dma: [const { None }; DMA_CHANNELS],
        }
    }

    /// Gives `PIO0` to capek.
    pub fn pio0(
        mut self,
        pio: Peri<'d, PIO0>,
        irq: impl Binding<<PIO0 as Instance>::Interrupt, pio::InterruptHandler<PIO0>>,
    ) -> Self {
        self.pio0 = Some(Block::new(Pio::new(pio, irq)));
        self
    }

    /// Gives `PIO1` to capek.
    pub fn pio1(
        mut self,
        pio: Peri<'d, PIO1>,
        irq: impl Binding<<PIO1 as Instance>::Interrupt, pio::InterruptHandler<PIO1>>,
    ) -> Self {
        self.pio1 = Some(Block::new(Pio::new(pio, irq)));
        self
    }

    /// Gives `PIO2` to capek. Only on the RP2350.
    #[cfg(feature = "rp2350")]
    pub fn pio2(
        mut self,
        pio: Peri<'d, PIO2>,
        irq: impl Binding<<PIO2 as Instance>::Interrupt, pio::InterruptHandler<PIO2>>,
    ) -> Self {
        self.pio2 = Some(Block::new(Pio::new(pio, irq)));
        self
    }

    /// Gives a DMA channel to capek.
    pub fn dma<T: ChannelInstance>(
        mut self,
        ch: Peri<'d, T>,
        irq: impl Binding<T::Interrupt, dma::InterruptHandler<T>> + 'd,
    ) -> Self {
        self.dma[usize::from(T::number())] = Some(Channel::new(ch, irq));
        self
    }

    /// Takes the next free state machine: blocks in order, and state machines
    /// 0 to 3 within a block. `None` when every given state machine is taken.
    pub fn take_sm(&mut self) -> Option<SmSlot<'_, 'd>> {
        let (block, sm) = PioBlock::ALL
            .into_iter()
            .flat_map(|b| (0..4).map(move |sm| (b, sm)))
            .find(|&(b, sm)| self.sm_free(b, sm))?;
        self.take_sm_at(block, sm)
    }

    /// Takes state machine `sm` of `block`. `None` when that block was not
    /// given, `sm` is not 0 to 3, or the state machine is already taken.
    pub fn take_sm_at(&mut self, block: PioBlock, sm: u8) -> Option<SmSlot<'_, 'd>> {
        variants!(slots!(@take self, block, sm))
    }

    /// Whether state machine `sm` of `block` was given and is not yet taken.
    pub fn sm_free(&self, block: PioBlock, sm: u8) -> bool {
        variants!(slots!(@free self, block, sm))
    }

    /// Takes the lowest-numbered free DMA channel. `None` when every given
    /// channel is taken.
    pub fn take_dma(&mut self) -> Option<Channel<'d>> {
        self.dma.iter_mut().find_map(Option::take)
    }

    /// Takes DMA channel `number`, such as 3 for `DMA_CH3`. `None` when that
    /// channel was not given or is already taken.
    pub fn take_dma_at(&mut self, number: u8) -> Option<Channel<'d>> {
        self.dma.get_mut(usize::from(number))?.take()
    }
}

/// A state machine taken from [`RpCtx`], whichever block and number it has.
///
/// Drivers match on it once while they are set up, and pass the [`Slot`] to
/// code generic over the block and state machine number.
pub enum SmSlot<'a, 'd> {
    /// `PIO0` state machine 0.
    Pio0Sm0(Slot<'a, 'd, PIO0, 0>),
    /// `PIO0` state machine 1.
    Pio0Sm1(Slot<'a, 'd, PIO0, 1>),
    /// `PIO0` state machine 2.
    Pio0Sm2(Slot<'a, 'd, PIO0, 2>),
    /// `PIO0` state machine 3.
    Pio0Sm3(Slot<'a, 'd, PIO0, 3>),
    /// `PIO1` state machine 0.
    Pio1Sm0(Slot<'a, 'd, PIO1, 0>),
    /// `PIO1` state machine 1.
    Pio1Sm1(Slot<'a, 'd, PIO1, 1>),
    /// `PIO1` state machine 2.
    Pio1Sm2(Slot<'a, 'd, PIO1, 2>),
    /// `PIO1` state machine 3.
    Pio1Sm3(Slot<'a, 'd, PIO1, 3>),
    /// `PIO2` state machine 0.
    #[cfg(feature = "rp2350")]
    Pio2Sm0(Slot<'a, 'd, PIO2, 0>),
    /// `PIO2` state machine 1.
    #[cfg(feature = "rp2350")]
    Pio2Sm1(Slot<'a, 'd, PIO2, 1>),
    /// `PIO2` state machine 2.
    #[cfg(feature = "rp2350")]
    Pio2Sm2(Slot<'a, 'd, PIO2, 2>),
    /// `PIO2` state machine 3.
    #[cfg(feature = "rp2350")]
    Pio2Sm3(Slot<'a, 'd, PIO2, 3>),
}

impl Ctx for RpCtx<'_> {
    type Delay = embassy_time::Delay;

    fn delay(&mut self) -> embassy_time::Delay {
        embassy_time::Delay
    }
}

impl<'d, P: gpio::Pin> InputCtx<Peri<'d, P>> for RpCtx<'d> {
    type Input = Input<'d>;

    fn input(&mut self, pin: Peri<'d, P>, pull: Pull) -> Input<'d> {
        let pull = match pull {
            Pull::None => gpio::Pull::None,
            Pull::Up => gpio::Pull::Up,
            Pull::Down => gpio::Pull::Down,
        };
        Input::new(pin, pull)
    }
}

impl<'d, P: gpio::Pin> OutputCtx<Peri<'d, P>> for RpCtx<'d> {
    type Output = Output<'d>;

    fn output(&mut self, pin: Peri<'d, P>) -> Output<'d> {
        Output::new(pin, Level::Low)
    }
}

impl<'d, T: gpio::Pin, E: gpio::Pin> PulseCtx<Peri<'d, T>, Peri<'d, E>> for RpCtx<'d> {
    type PulseTimer = PulseTimer<'d>;

    fn pulse_timer(&mut self, trig: Peri<'d, T>, echo: Peri<'d, E>) -> PulseTimer<'d> {
        PulseTimer::new(trig, echo)
    }
}

/// The types the context makes for `'static` pins are the ones [`Rp`](crate::Rp)
/// names, so a part built from `RpCtx<'static>` has the facade's type.
const _: () = {
    use capek_core::platform::Platform;
    use embassy_rp::peripherals::PIN_0;
    type Pin = Peri<'static, PIN_0>;
    type C = RpCtx<'static>;
    fn same<T>(_: core::marker::PhantomData<T>, _: core::marker::PhantomData<T>) {}
    let _ = || {
        same(
            core::marker::PhantomData::<<C as Ctx>::Delay>,
            core::marker::PhantomData::<<crate::Rp as Platform>::Delay>,
        );
        same(
            core::marker::PhantomData::<<C as InputCtx<Pin>>::Input>,
            core::marker::PhantomData::<<crate::Rp as Platform>::Input>,
        );
        same(
            core::marker::PhantomData::<<C as OutputCtx<Pin>>::Output>,
            core::marker::PhantomData::<<crate::Rp as Platform>::Output>,
        );
        same(
            core::marker::PhantomData::<<C as PulseCtx<Pin, Pin>>::PulseTimer>,
            core::marker::PhantomData::<<crate::Rp as Platform>::PulseTimer>,
        );
    };
};
