# capek blueprint

This document describes how capek is put together and the order in which it is
being built. It is written for contributors, human or AI. The
[README](README.md) has the short overview. [AGENTS.md](AGENTS.md) has the
workflow and code rules.

The design is not frozen. When a decision changes, update this file in the same
commit as the code that depends on it.

## Contents

1. [Background](#background)
2. [Principles](#principles)
3. [Crates and modules](#crates-and-modules)
4. [Platforms, components and drivers](#platforms-components-and-drivers)
5. [Runtime model](#runtime-model)
6. [Command mutexes](#command-mutexes)
7. [Sensors and triggers](#sensors-and-triggers)
8. [Motion control](#motion-control)
9. [The `robot!` macro](#the-robot-macro)
10. [Link](#link)
11. [Firmware updates](#firmware-updates)
12. [Extending capek](#extending-capek)
13. [Coming from ninja](#coming-from-ninja)
14. [Plan of action](#plan-of-action)
15. [Testing](#testing)
16. [Open points and assumptions](#open-points-and-assumptions)

## Background

capek grew out of [ninja](https://github.com/rurrobotics/ninja), firmware for a
Eurobot robot. Ninja's `master` branch runs on a Pico 2W (RP2350) and its
`hybrid` branch on a Pico W (RP2040). Ninja works well, and its PIO-and-DMA
stepper timing, acceleration profiles, postcard framing and `join`/`select`
strategies carry over into capek. Some things in ninja are hard to reuse:

- **Peripheral plumbing by hand.** The actuator task takes fifteen concrete
  peripheral arguments, and types such as
  `Drivetrain<'d, PIO1, 0, 1, PowerProfile, DMA_CH1, DMA_CH2>` are written out
  manually.
- **Board variants are forks.** The two branches differ only in target, boot
  code, pins and calibration, yet they are maintained separately.
- **One task owns every actuator,** because the link and the strategy both need
  them.
- **A flat `config.rs`** mixes chip setup, robot geometry, calibration and
  network credentials.
- **The protocol is shared through `include!`** between firmware and host.
- **Motion runs from one precomputed delay table per move.** Both wheels replay
  the same table, so the robot can only drive straight or spin. A move cannot
  be paused smoothly, and S-curve profiles are not possible.

capek's goal is that a robot's firmware becomes a short description of what is
wired where, plus the strategy code.

## Principles

- **Thin macros, plain output.** Everything `robot!` generates is public API you
  could write by hand. The macro saves typing; it does not hide behaviour.
- **The macro knows neither the platform nor the components.** `robot!` reads
  only the shape of a block. What a type needs comes from the type itself,
  through `#[capek::block]`, and what a platform needs comes from the
  platform's own setup macro. A component or platform of your own works the
  same as capek's, with nothing to change in `capek-macros`.
- **Components are platform-neutral, drivers are per platform.** You configure
  components such as `Stepper` and `Servo`. Each platform supplies the drivers
  behind them. Switching platform changes pins, the feature flag and the
  target, not the robot's structure or strategy.
- **Components nest.** A `Drivetrain` is built from two `Stepper`s, a `Gripper`
  from a `Servo`.
- **Tasks only where concurrency is real.** Sensors, the link and components
  with a command mutex run as tasks. Everything else is a plain struct.
- **HAL-neutral core.** `capek-core` never depends on a chip HAL, so it builds
  and tests on a PC.
- **`f32` for physics, integers for counts.** The RP2040 has no FPU and the
  RP2350 only has an `f32` FPU. Step counts and timer ticks stay integers so
  nothing drifts.
- **Quantities in public APIs.** Physical values are `Length`, `Angle`, `Speed`
  and so on, never a bare `f32`, so a signature documents its unit.

## Crates and modules

| Crate | Role | Builds on host |
|---|---|---|
| `capek` | The crate users depend on. Re-exports the core, the macros and the selected platform. A feature such as `rp2040` selects the platform. | no |
| `capek-core` | Units, filters, PID, motion, command mutexes, driver traits, the `Platform` contract, components. | yes |
| `capek-rp` | RP2040 and RP2350 platform: drivers, chip setup, resource allocation, USB transport. | no |
| `capek-rp-macros` | The RP setup macro: allocates PIO and DMA resources and binds their interrupts. | yes |
| `capek-macros` | `robot!`, `#[capek::main]` and `#[capek::block]`. Knows no platform and no component. | yes |
| `capek-proto` | Wire types shared by firmware and host controllers. | yes |
| `capek-contrib` | Opt-in utilities that do not belong in the core, each behind a feature. First: OTA firmware updates. No chip HAL. | yes |

Further platforms, such as `capek-stm32` or `capek-esp`, are added as crates of
their own, next to `capek-rp`.

`capek-contrib` follows the same rules as `capek-core`: no chip HAL, and it
builds and tests on the host. `capek` re-exports it as `capek::contrib` when
the matching feature, such as `ota`, is enabled, so generated code still only
names paths under `::capek`.

Target layout of `capek-core`:

```
capek-core/src/
├── units.rs          Length, Angle, Speed, Acceleration, Jerk, UnitExt, Quantity
├── filter.rs         Ema, MovingAverage, Median, Biquad, Kalman, RateLimit, chaining
├── pid.rs            Pid with limits, anti-windup, derivative filtering
├── trigger.rs        Trigger<Q>: Below, Above, Changed, Error, Every; Watcher
├── platform.rs       Platform trait: the contract every platform crate fulfils
├── driver.rs         StepperDriver, ServoDriver, PulseTimer, StepWord
├── command/
│   ├── mod.rs        CommandMutex, Writer, Command, Status
│   └── policy.rs     Policy; PerWriterHold, LastWins, Priority
├── motion/
│   ├── profile/
│   │   ├── mod.rs    Profile, Plan, State
│   │   ├── constant.rs Constant
│   │   ├── trapezoid.rs Trapezoid, FastTrapezoid
│   │   ├── power.rs  Power, FastPower
│   │   ├── sine.rs   Sine
│   │   └── scurve.rs SCurve
│   ├── kinematics.rs Differential, Pose
│   ├── path.rs       Path<N>; Line, Turn
│   ├── route.rs      Waypoint, Route, RoutePath, quintic Hermite segments
│   ├── planner.rs    speed planning along a path
│   ├── stepgen.rs    StepGen
│   └── strategy.rs   StepStrategy: Buffered, Realtime, Precomputed
├── ctx.rs            Ctx, InputCtx, OutputCtx, PulseCtx: what builders take from the platform
├── block.rs          Resolve, Commanded, Sensor: the types robot! reads from a block
├── service.rs        Service: a part that runs as its own task
├── components/
│   ├── stepper.rs    Stepper<D: StepperDriver>
│   ├── servo.rs      Servo<D: ServoDriver>
│   ├── gpio.rs       Button<I, T: DelayNs>, Output<O>
│   ├── hcsr04.rs     Hcsr04<D: PulseTimer>, implements DistanceSensor
│   ├── drivetrain.rs Drivetrain<D, P>
│   ├── linear_axis.rs LinearAxis<S, H>
│   ├── gripper.rs    Gripper<S>
│   └── proximity.rs  Proximity<S: DistanceSensor, F: Filter, T: DelayNs>
└── behavior/         sequence, match clock
```

Target layout of the other crates:

```
capek/src/            facade: platform selection, component aliases, prelude
capek-rp/src/         Rp (impl Platform), RpCtx, chip setup, PioStepDir, PioFourWire,
                      PwmServo, PulseTimer, GPIO, UsbSerial
capek-macros/src/     robot! parser and expansion, #[capek::main], #[capek::block]
capek-rp-macros/src/  the RP setup macro: resource allocation, bind_interrupts!, RpCtx
capek-proto/src/      Envelope, Response, firmware update messages, framing constants
capek-contrib/src/    ota: update Receiver over FirmwareUpdater, TCP server
examples/             one crate with rp2040/rp2350 features and a linker script per
                      chip: stepdir, fourwire; later ninja (RP2350), hybrid (RP2040)
                      and bootloaders for both chips
```

## Platforms, components and drivers

### Two layers

A **component** is what you write in a `robot!` block: `Stepper`, `Servo`,
`Button`, `Hcsr04`, `Drivetrain`, and so on. Components live in
`capek-core`. They hold every piece of logic that does not depend on the
hardware:

- a `Stepper` knows its steps per revolution, microstepping, direction
  inversion, enable handling and position;
- a `Servo` knows its pulse range, the angle that range covers and how long it
  takes to travel;
- an `Hcsr04` ultrasonic sensor knows its trigger pulse, the speed of sound,
  its range and its timeout, and turns an echo time into a distance.

A component is built from its driver and a config struct with defaults, such
as `Stepper::new(driver, StepperConfig { steps_per_rev: 400, ..Default::default() })`.
Required parts are arguments of `new`, so its signature shows what must be
given. Core has no clock, so a component that takes time to finish says how
long instead of waiting: `Servo::set` returns the travel time.

The macro builds a block with a builder instead: one method per field, then
`build`, as `Block::new().steps_per_rev(400).driver(driver).build(&mut ctx)`.
A struct literal cannot work there. A config holding pins is generic over
each pin's type, because PIO pins cannot be erased to `AnyPin`, so
`..Default::default()` cannot fill an unlisted optional pin, and required pins
have no default at all. The builder tracks the fields in its type, so a
missing one fails to compile, and unlisted fields keep their defaults.
`#[capek::block]` generates it from a block function, together with the type
map described under [Parsing rules](#parsing-rules). It is capek's own rather
than a crate such as `bon`, because a generic field needs a default that
applies only when it is left out: `strategy` becomes `Realtime` then, while a
`Buffered` given instead needs no `Default`.

Every builder ends in `build(&mut ctx)`, `ctx` being the platform's context,
such as `RpCtx`. A driver's builder takes its state machine and DMA channel
from it. A core component that makes a platform primitive from its own fields
asks the context through small traits in `capek_core::ctx`, which the
platform implements for its pin types:

| Trait | Gives | Used by |
|---|---|---|
| `Ctx` | the platform's `Delay` | `Button`, `Proximity` |
| `InputCtx<P>` | an input pin with a pull resistor | `Button { pin, pull }` |
| `OutputCtx<P>` | an output pin, starting low | `Output { pin }` |
| `PulseCtx<T, E>` | a pulse timer on a trigger and an echo pin | `Hcsr04 { trig, echo }` |

Plain data, such as a profile, takes the context too and ignores it, so the
macro writes every block the same way.

A **driver** is the hardware primitive behind a component, supplied by the
platform. It is kept as small as possible:

```rust
pub struct StepWord(u32);   // bit 31 = direction, bits 0..=30 = delay in ticks

pub trait StepperDriver {
    const TICK_HZ: u32;
    fn set_enabled(&mut self, on: bool);
    fn free(&mut self) -> usize;                   // queue room, used by Realtime
    async fn push(&mut self, words: &[StepWord]);
    async fn finish(&mut self);                    // every queued step emitted
    fn halt(&mut self) -> u32;                     // hard stop; returns steps not emitted
    fn take_undelivered(&mut self) -> u32;         // words a dropped push never queued; no stop
}

pub trait ServoDriver {
    fn set_pulse(&mut self, width: Duration);
    fn set_enabled(&mut self, on: bool);
}

pub trait PulseTimer {                             // trigger, then time the echo
    async fn measure(&mut self, trigger: Duration, timeout: Duration) -> Option<Duration>;
}
```

A driver is named after what it does, not after a sensor family, so the types
stay honest: `Hcsr04<D: PulseTimer>` is an ultrasonic sensor because of what
`Hcsr04` knows, and the platform only times a pulse. Core never needs a clock.

Simple I/O components use the `embedded-hal` and `embedded-hal-async` pin
traits as their driver interface, so `Button<I: InputPin + Wait>` and
`Output<O: OutputPin>` work with any HAL.

### Stepper drivers

Steppers are wired in two common ways, and every platform supplies a driver
for each:

| Driver | Wiring | Typical hardware |
|---|---|---|
| `StepDir` | a step pin and a direction pin, optionally an enable pin | A4988, DRV8825, TMC22xx in step/dir mode |
| `FourWire` | four coil pins, full-step or half-step sequences | 28BYJ-48 with a ULN2003, an H-bridge on a bipolar motor |

Both consume the same `StepWord` stream, so motion control does not care which
one is fitted. `StepDir` is the default.

### The `Platform` contract

Each platform crate implements one trait, which names its driver for every
component:

```rust
pub trait Platform {
    type StepDir: StepperDriver;
    type FourWire: StepperDriver;
    type Servo: ServoDriver;
    type PulseTimer: PulseTimer;
    type Input: InputPin + Wait;
    type Output: OutputPin;
    type Delay: DelayNs;                           // embedded-hal-async, for waiting on board time
    type UsbSerial: Transport;
}
```

A platform crate that leaves something out fails to compile in its own crate,
so the contract is checked rather than hoped for. `UsbSerial` joins the trait
together with its own trait in M5. The platform's context is not part of it:
the platform's setup macro creates it, builders reach it through the traits
in `capek_core::ctx`, and the facade names its type, as `capek::Ctx`, with
`capek::Peripheral<T>` and `capek::peripherals`, for the types `robot!`
writes.

### Selecting a platform

The `capek` facade contains the only platform `cfg`. It derives the names users
see from the selected platform:

```rust
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub type Selected = capek_rp::Rp;

type P = Selected;
pub type StepDir  = <P as Platform>::StepDir;
pub type FourWire = <P as Platform>::FourWire;
pub type Delay    = <P as Platform>::Delay;

pub type Stepper<D = StepDir>                  = capek_core::Stepper<D>;
pub type Servo<D = <P as Platform>::Servo>     = capek_core::Servo<D>;
pub type Button                                = capek_core::Button<<P as Platform>::Input, Delay>;
pub type Output                                = capek_core::Output<<P as Platform>::Output>;
pub type Hcsr04                                = capek_core::Hcsr04<<P as Platform>::PulseTimer>;
pub type Drivetrain<Pr, D = StepDir, S = Realtime> = capek_core::Drivetrain<D, Pr, S>;  // Pr: the profile
```

- `Stepper` is generic over its driver. Which driver it gets is decided by the
  `driver:` block in `robot!` (see below); in hand-written code it is
  `Stepper<StepDir>`, `Stepper<FourWire>` or `Stepper<my::Tmc2209>`.
- Exactly one platform feature may be enabled; `capek` keeps its compile-time
  check for that.

Every alias is a concrete type, so components owned directly by the robot
struct have nameable types.

### Configuring a component and its parts

A component's own settings sit directly in its block. Every part it is built
from is a nested block: the field name says the part's role, and the block
name says which concrete type fills it. Each nested block fills one of the
component's generic parameters.

```rust
proximity: Proximity { period: 60.ms(), sensor: Hcsr04 { trig: PIN_21, echo: PIN_19 } },
gripper:   Gripper   { open: 50.deg(),  servo:  Servo  { driver: PwmServo { pin: PIN_15 } } },
extension: LinearAxis { stepper: Stepper { .. }, home: Button { pin: PIN_8, pull: Pull::Up } },
```

A part is either another core component, such as the `Hcsr04` in a
`Proximity`, or, in a `driver:` block, a hardware primitive from the platform
crate. A component has a `driver:` slot only where two different primitives
can sit under exactly the same logic:

| Component | `driver:` choices |
|---|---|
| `Stepper` | `StepDir`, `FourWire`, or your own, such as `my::Tmc2209` |
| `Servo` | `PwmServo`, or your own, such as a serial bus servo |

Every other component builds its one obvious primitive from its own fields:
`Button { pin, pull }`, `Output { pin }`, `Hcsr04 { trig, echo }`. The macro
picks the platform's input pin, output pin or `PulseTimer` for it.

The stepper's driver choices look like this:

```rust
left: Stepper {
    steps_per_rev: 400,
    invert: true,
    driver: StepDir { step: PIN_6, dir: PIN_5, en: PIN_10 },
},
conveyor: Stepper {
    steps_per_rev: 2048,
    driver: FourWire { coils: (PIN_2, PIN_3, PIN_4, PIN_5), mode: HalfStep },
},
lift: Stepper {
    steps_per_rev: 200,
    driver: StepDir { step: PIN_7, dir: PIN_8, pio: PIO1, sm: 3 },
},
```

- `StepDir` and `FourWire` are the facade's names for the selected platform's
  drivers. A custom driver is just another block, such as
  `driver: my::Tmc2209 { uart: UART0 }`.
- The macro builds the driver from its block, then passes it to the
  component together with the component's own fields. An unknown field is a
  normal compile error pointing at that field.
- Pins are platform-specific anyway, so drivers may also accept optional
  platform-only fields. On RP these are `pio`, `sm` and `dma`, and they belong
  inside the `driver:` block. When they are left out, the platform allocates
  the resources itself.
- One rule covers every nested block: the macro builds each part before the
  component that contains it, and a part that does not fit its slot is an
  ordinary type error pointing at that block.

### The RP platform

- `PioStepDir` and `PioFourWire` drive steppers through PIO. Words reach the
  PIO through chunked DMA, so the CPU never times a pulse.
- `PwmServo` drives a servo from a hardware PWM slice, with no PIO involved:
  8 slices on the RP2040 and 12 on the RP2350, each with two outputs that
  share one frequency. Every GPIO maps to one fixed slice and output. Servos
  on hardware PWM leave the PIO state machines to the steppers; ninja's
  servos used PIO through `PioPwm`.
- `PulseTimer` triggers and times an echo with `embassy_time`.
- `RpCtx` holds the PIO blocks and DMA channels capek may use, and hands out
  state machines and DMA channels in order, or a specific one when a
  `driver:` block names it. It holds only the subset it is given, as
  `RpCtx::new().pio0(p.PIO0, Irqs).dma(p.DMA_CH0, Irqs)`. Everything left out
  stays in `Peripherals` for plain embassy-rp code, such as async SPI with DMA
  or a PIO program of your own. A whole PIO block is the smallest unit it
  takes. Each state machine comes with the block's shared `Common`, to load
  programs and claim pins, and with the PIO interrupt flag of the same number.
- `PioStepDir` and `PioFourWire` are blocks. An optional pin, such as `en:`,
  is a `GpioPin`, which any pin converts into, so the driver needs no type
  parameter for a pin it may not have; `sm` and `dma` name exact resources,
  and the next free ones are taken otherwise.
- `RpCtx` implements the `capek_core::ctx` traits: `embassy_time::Delay`,
  embassy-rp input and output pins, and `PulseTimer`, the same types `Rp`
  names, so a part a core builder makes from it has the facade's type.
- `RpCtx` binds no interrupts. embassy-rp allows one `bind_interrupts!` per
  interrupt line, and every DMA channel shares `DMA_IRQ_0`, so the firmware's
  single `bind_interrupts!` covers both capek's resources and the user's.
- Each PIO program is loaded once per block, by the first driver that needs
  it.
- The `robot!` macro knows how many state machines and DMA channels each RP
  driver needs and allocates them while it expands, so running out is a
  compile error rather than a panic at boot, and only the blocks and channels
  in use are given to `RpCtx` and bound.
- Chip setup comes from embassy-rp's `rt` feature, which emits the RP2040
  boot loader or the RP2350 image definition. `capek-rp` enables it together
  with the time driver and the critical section implementation.

## Runtime model

A capek robot has three kinds of parts at runtime.

**Owned components** are any components declared without `commands:`. They are
plain fields of the robot argument, and the strategy calls them directly, as
in ninja. Dropping one of their futures halts the hardware immediately. That
is the *hard stop*.

**Commanded components** are declared with `commands: <mutex>`. They run as
their own Embassy task and are driven only through that
[command mutex](#command-mutexes), so the strategy, sensor callbacks and the
link can all control them without sharing ownership.

**Sensors** run as tasks. They publish their latest value and fire
[trigger callbacks](#sensors-and-triggers).

Commanded components, sensors and the link each implement `Service`, the body
of their task: a loop that never ends.

```rust
pub trait Service<T> {                             // T: what it reads and writes, such as its CommandMutex
    async fn run(self, topics: T) -> !;
}
```

The topics are a type parameter rather than an associated type, so one
implementation covers a command mutex with any policy. Embassy tasks cannot be
generic, so the macro writes one concrete task per
service, which only calls `run`. Owned components are not services: the
strategy calls them directly.

```rust
#[capek::main]
async fn main(mut robot: Ninja) {
    robot.extension.home().await;      // owned component: a direct field
    robot.starter.wait_press().await;  // the starter cord, an owned button
    strategy::game(&mut robot).await;
}

async fn game(r: &mut Ninja) {
    join(r.drive.forward(160.mm()), r.extension.extend()).await;
    r.drive.turn((-90).deg()).await;
    r.drive.follow(Route::from_slice(&[
        Waypoint::at(600.mm(), 0.mm()),
        Waypoint::with_slope(900.mm(), 300.mm(), 90.deg()),
    ])).await;
}
```

Whether a component is owned or commanded is a configuration choice. The same
`Drivetrain` works both ways; adding or removing `commands:` is the only
difference.

Shared state between tasks lives in `'static` topics built on `embassy-sync`,
generated by the macro into `mod topics`:

| Topic | Built on | Used for |
|---|---|---|
| `Watch<T, N>` | `embassy_sync::watch::Watch` | latest sensor value |
| `Signal<T>` | `embassy_sync::signal::Signal` | one-shot events |
| `CommandMutex<C, P>` | blocking mutex plus wakers | commands to a component |

## Command mutexes

A command mutex carries commands to one commanded component. It is declared in
the head of `robot!`, passed to the component, and written to by any number of
writers.

```rust
pub struct CommandMutex<C: Command, P: Policy = PerWriterHold>;
pub struct Writer<'a, C, P = PerWriterHold>;      // a writer identity plus the mutex

impl<C, P> Writer<'_, C, P> {
    pub fn send(&self, cmd: C) -> Seq;             // synchronous, usable in callbacks
    pub async fn call(self, cmd: C) -> Outcome;    // send and await completion
}

impl<C, P> CommandMutex<C, P> {                    // used by the component task
    pub async fn next(&self) -> Event<C>;          // Run(seq, cmd), Pause, Resume, Abort
    pub fn done(&self, seq: Seq);                  // the goal ran to its end
    pub fn status(&self) -> Status;
}

pub trait Command { fn class(&self) -> Class; }   // Goal, Hold, Release or Abort
pub trait Policy {
    fn decide(&mut self, writer: WriterId, class: Class) -> Decision; // Reject, Accept, Preempt
    fn holders(&self) -> Holders;
    fn ended(&mut self, writer: WriterId) {}       // the writer's last goal ended
}
```

- `send` never blocks, so a sensor callback can call it.
- `call` sends a command and waits for its `Outcome`: `Completed`, `Aborted`,
  `Replaced` or `Rejected`. Dropping the `call` future aborts that goal, so
  `select` and timeouts still cancel motion across the task boundary. `call`
  takes the writer by value, a copy, so the future borrows only the mutex.
- The component task waits on `next` and reacts to each `Event`. `Run` comes
  only while no goal runs; a goal that replaces a running one arrives as
  `Abort` followed by `Run`. Holds and releases that cancel out before the
  component looks produce no event.
- The policy owns the holds. It decides on every command from the writer and
  the class alone: `Reject`, `Accept`, or for a goal `Preempt`, which replaces
  the running goal instead of waiting for it. An abort drops the running and
  the waiting goal; whether it also clears holds is up to the policy.
- The status anyone can observe is `Idle`, `Running(seq)`, `Held(holders)` or
  `Done(seq, outcome)`.
- Every writer has its own identity, from 0 to 31. The macro assigns one to
  the strategy handle, to each sensor callback and to the link.
- The mutex is built on an `embassy-sync` blocking mutex with a critical
  section, plus wakers for the component and for waiting `call`s.

### Arbitration policies

When several writers share a mutex, the policy decides what happens. It is set
per mutex with `policy:` and defaults to `PerWriterHold`.

| Policy | Behaviour | Good for |
|---|---|---|
| `PerWriterHold` | `Stop` adds that writer's hold. `Start` removes only that writer's hold. Motion runs when no holds remain. A new goal replaces the running one; while held, it is accepted and waits. `Abort` keeps the holds. | Safety stops: the strategy cannot release a hold set by the proximity sensor. |
| `LastWins` | One hold shared by every writer: any `Stop` holds, any `Start` releases. The newest goal replaces the running one. `Abort` keeps the hold. | Components with a single writer. |
| `Priority` | Each writer has a level, 0 by default. The writer of the last accepted goal or hold owns the component, and commands from below its level are rejected. A hold takes over the holds at or below its level; a release drops them, so a higher level can release a lower one's stop. The owner lets go when it releases, or once it has neither a hold nor a goal left. | Layered control, such as safety above link above strategy. |

A custom policy is any type implementing `Policy`. The mutex calls `ended`
when a writer has no goal left, after storing any goal that replaces it, so a
writer replacing its own goal keeps what it owns.

### Drivetrain commands

```rust
pub enum DriveCommand<P> {                      // P: the drivetrain's profile
    Stop,                   // Hold: decelerate and pause, keep the remaining path
    Start,                  // Release: continue the paused move from rest
    Abort,                  // decelerate and drop the move
    Forward(Length),        // negative is backwards
    Turn(Angle),            // in place, positive is counter-clockwise
    Follow(Route),          // waypoints with optional slopes
    SetPose(Pose),          // define the field frame for routes
    SetProfile(P),          // move with this profile from the next move on
}
```

The strategy handle wraps these in methods: `forward`, `backward`, `turn`,
`follow`, `stop`, `start`, `abort`; `backward(d)` sends `Forward(-d)`.
`SetPose` and `SetProfile` are goals like the moves, so each replaces a running
move. A goal that replaces a move runs once the robot has stopped. An owned
`Drivetrain` has the motion methods directly, and dropping one halts both
wheels. Other components get their own enums, for example
`GripperCommand { Open, Close, Angle(Angle) }` and
`LinearAxisCommand { Home, Extend, Retract, MoveTo(Length), Stop, Start, Abort }`.

## Sensors and triggers

A sensor task reads its hardware periodically, filters the reading and checks
its triggers. Publishing the reading to a `Watch`, so the strategy can read
it through the robot, is still open; until then a sensor only checks its
triggers.

```rust
pub enum Trigger<Q> { Below(Q), Above(Q), Changed, Error, Every }
```

- `Below` and `Above` fire once when the value crosses the threshold, not on
  every sample. Using a lower `Below` and a higher `Above` gives hysteresis.
  The first reading counts as a crossing, so an obstacle already there at
  start-up fires `Below`, and a missing reading leaves the thresholds as they
  were.
- `Changed` fires when a reading differs from the previous one, `Every` on
  every reading.
- Each trigger is watched by a `Watcher`, which keeps what it needs between
  readings: `watcher.check(reading)` says whether it fires.
- `Error` fires when the sensor stops returning readings, for example an
  unplugged HC-SR04 that gives no echo. Open space is not an error: with
  nothing in range the HC-SR04 reads the far end of its range, 4 m.
- Callbacks run inside the sensor task. They must be synchronous and short.
  They usually call `send` on a command mutex writer.
- A sensor's service takes each trigger paired with its callback, as
  `[(Trigger, &dyn Fn()); N]`, such as
  `[(Below(60.mm()), &stop), (Above(80.mm()), &start)]`. The pair keeps a
  trigger and its reaction together, so reordering cannot mismatch them.
- Like ninja's, the proximity sensor waits `period` on the platform's `Delay`
  after each reading. Readings that need no smoothing take `NoFilter`, which
  the facade's `Proximity` defaults to.

```rust
proximity: Proximity {
    sensor: Hcsr04 { trig: PIN_21, echo: PIN_19 },
    filter: Ema = Ema::new(0.2),
    period: 60.ms(),
    on: {
        Below(60.mm()) => drive.send(DriveCommand::Stop),
        Above(80.mm()) => drive.send(DriveCommand::Start),
        Error          => drive.send(DriveCommand::Stop),
    },
},
```

`Proximity` is a role: it accepts any component implementing `DistanceSensor`,
so a time-of-flight sensor can replace the HC-SR04 later without touching the
triggers.

## Motion control

Motion is the combination of three independent choices:

- a **profile** decides how fast to move along the path;
- a **path** decides where each axis is at each point along it;
- a **step strategy** decides when step timings are computed.

The time base shared by all axes is time itself, not steps. That is what makes
S-curve profiles and curved routes possible.

### Profiles

A profile plans motion along one coordinate: the distance travelled along the
path.

```rust
pub struct State { pub s: Length, pub v: Speed, pub a: Acceleration }

pub trait Profile: Clone {
    type Plan: Plan;
    fn plan(&self, from: State, distance: Length, end_speed: Speed) -> Self::Plan;
    fn stop(&self, from: State) -> Self::Plan;     // shortest stop the limits allow
    fn set_resolution(&mut self, resolution: Length) {}   // used by Fast profiles
    fn max_speed(&self) -> Speed;
    fn max_accel(&self) -> Acceleration;             // infinite for Constant
    fn scaled(&self, factor: f32) -> Self;           // every limit times factor
    fn reachable(&self, from: Speed, distance: Length) -> Speed;
}

pub trait Plan: Clone {
    fn advance(&mut self, dt: Duration) -> State;
    fn is_done(&self) -> bool;
    fn overshoot(&self) -> Duration;               // time advanced past the end
}
```

Each profile is its own type with only the parameters it needs:

| Profile | Speed change | Computed |
|---|---|---|
| `Constant { speed }` | none: jumps straight to `speed` and stops dead | closed form |
| `Trapezoid { max_speed, accel }` | constant acceleration | closed form |
| `FastTrapezoid::new(max_speed, accel)` | constant acceleration | per-step recurrence |
| `Power { max_speed, accel, p }` | strong at rest, easing into cruise | numeric integration |
| `FastPower::new(max_speed, accel, p)` | strong at rest, easing into cruise | per-step recurrence |
| `Sine { max_speed, accel }` | acceleration rises and falls as a half sine | closed form |
| `SCurve { max_speed, accel, jerk }` | jerk-limited, seven phases | closed form |

- `max_speed` is the cruise speed the profile actually reaches, and `accel`
  is the peak acceleration. Deceleration mirrors acceleration.
- `Constant` suits motors that can start at full speed, such as a 28BYJ-48,
  and tests. It moves at `speed` for the whole distance, ignoring the start
  speed, and its final state reports the requested end speed capped at
  `speed`, so the next plan can pick up from it. `stop()` is immediate.
- `Power` follows ninja's power curve: speed over distance is
  `v = v∞·√(u / (1 + u^(p−1))^(1/(p−1)))` with `u = s·2·accel / v∞²`. It
  starts at full `accel` and eases into cruise; larger `p` eases later and
  more sharply. The curve only approaches `v∞`, so, like ninja, the ramp ends
  at `u = (p + 2) / 2`, and `v∞` is chosen so that this point is `max_speed`.
  Time along the curve has no closed form: with `σ = √u` it stays finite at
  rest, so durations come from Simpson's rule and `advance` integrates `σ`
  with fourth-order Runge-Kutta. A plan that starts above `max_speed` brakes
  at a constant `accel` until it meets the curve.
- `Sine` has no acceleration jumps at the ends of a ramp, without the cost
  of planning an S-curve. A half-sine ramp covers the same distance as a
  constant-acceleration ramp at `2·accel / π`, so it plans like a
  `Trapezoid` at that acceleration. It ignores the acceleration it starts
  from, so replanning mid-ramp makes acceleration jump.
- The `Fast` profiles run David Austin's per-step recurrence, which avoids
  square roots per sample. They step through the curve in distance increments
  of `resolution`, which the parent component sets from its geometry through
  `Profile::set_resolution` (one wheel microstep for a `Drivetrain`); the
  method does nothing on the other profiles. `advance` interpolates between
  increments. The resolution is a private field, so the `Fast` profiles are
  built with `new` and start at 0.1 mm until a parent sets it. `FastPower`
  uses ninja's variant of the recurrence, with a power term, and like `Power`
  brakes at a constant `accel` when it starts above `max_speed`.
- `State` includes acceleration, so `stop()` works from any point, including
  the middle of an S-curve ramp. That is what lets every profile pause and
  replan. `SCurve` is the one profile that starts from that acceleration, so
  it stays continuous through a stop or replan. Its building block is a
  closed-form ramp from any speed and acceleration to a speed at rest in
  acceleration, and the peak speed is found by bisection on ramp distances.
  A starting acceleration beyond `accel`, or a deceleration too strong to
  fade before the speed reaches zero, is clamped. A move too short to bring
  the acceleration to zero ends at its distance still accelerating.
- The speed planner asks the profile what it can do instead of assuming a
  model: `reachable` gives the highest speed reachable over a distance, which
  by symmetry also bounds braking, and `scaled` gives the same profile with
  every limit scaled, used on curves. Each profile answers with the same
  formulas its plans use, so planned junction speeds are always reachable.
- Profiles plan between non-zero speeds, which the route planner needs. The
  recurrences start from the step index that matches the start speed.
- The path coordinate only moves forward: distances and speeds are
  non-negative, and the path decides which way each axis turns.
- A plan always ends exactly at its distance. When the limits do not allow the
  requested end speed within that distance, it ends at the closest speed they
  allow, so a move never overshoots its target.

Ninja's two profiles map to `FastTrapezoid` and `FastPower` with `p` = 3. Ninja's
`max_speed` for its power profile is the asymptote `v∞`, so the same motion
needs `max_speed` set to about 0.96 times ninja's value when `p` is 3.

### Paths

```rust
pub trait Path<const N: usize> {
    fn length(&self) -> Length;
    fn axes(&self, s: Length) -> [Length; N];      // where each axis is at s
    fn end(&self) -> [Length; N] { self.axes(self.length()) }
}
```

`s` runs from zero to `length()`, which is never negative; the path decides
which way each axis moves. For a differential drive:

- `Line(Length)` drives straight; negative is backwards. It moves every axis
  together, so it is a `Path<N>` for any `N` and also serves single axes.
- `Turn::new(Angle, &Differential)` spins in place. It takes the geometry
  because each wheel's distance depends on the track width.
- `Route` follows waypoints.

`Differential` holds the drive geometry: wheel diameter and track width. It
converts between path positions and wheel rotations. Each wheel's `Stepper`
component converts rotations into steps, using its own steps per revolution
and microstepping. `Pose` is the drivetrain's odometry: it integrates the steps
given to the wheels into x, y and heading, and takes off the steps a halt
drops. Routes are expressed in this field frame,
and `SetPose` defines it. Headings are counter-clockwise from the x axis and
wheel pairs are ordered `[left, right]`. Each odometry update is integrated as
an arc of constant curvature, which is exact for lines, turns and circular
arcs whatever the update rate.

The path coordinate `s` is the distance travelled by the robot's centre. For
an in-place turn it is the distance each wheel rolls.

A `Stepper` used on its own, outside a parent component, has its own profile
and strategy and moves by angle. Inside a `Drivetrain` or `LinearAxis`, the
parent drives it.

### Waypoint routes

```rust
pub struct Waypoint { pub x: Length, pub y: Length, pub slope: Option<Angle> }

impl Waypoint {
    pub const fn at(x: Length, y: Length) -> Self;
    pub const fn with_slope(x: Length, y: Length, slope: Angle) -> Self;
}

pub type Route = heapless::Vec<Waypoint, MAX_WAYPOINTS>;   // 16 by default
```

- The slope of a waypoint is the heading the robot should have when it passes
  through it.
- The segment between two waypoints is a quintic Hermite curve whose end
  tangents follow the waypoints' slopes. A missing slope takes the direction
  of the straight line between the two waypoints. A segment with no slope at
  either end is therefore exactly a straight line.
- Curves have zero curvature at both ends, so curvature is continuous at
  every waypoint, between a curve and a straight line as well as between two
  curves. A jump in curvature would be a jump in wheel speed.
- At a waypoint without a slope where the route bends, the robot stops and
  turns in place. A waypoint with a slope is passed smoothly, without stopping.
- A route starts at the current pose. If the first segment does not leave
  along the current heading, the robot turns in place first.
- `RoutePath::new(pose, &route, &drive)` turns a route into a `Path<2>` made
  of turns in place, straight lines and curves. Each curved segment gets a
  small arc-length table: arc length, heading and curvature at 33 points
  along it, by Gauss-Legendre quadrature. Heading is interpolated with a
  cubic Hermite in arc length whose slopes are the curvatures, so curvature
  stays continuous between samples too. Wheel distances follow through
  `Differential::wheels`, so `axes(s)` is a lookup with interpolation.
  `segments()` lists the pieces.

### Speed planning

On a curve the outer wheel moves faster than the centre. The planner keeps
both wheels within the profile's limits:

1. Sample the path and limit the centre speed at each sample to
   `v_wheel_max / (1 + |κ| · track / 2)`, where κ is the curvature.
2. Force the speed to zero at corners.
3. Run a forward pass and a backward pass to find the speed actually reachable
   at each sample, given the profile's acceleration and jerk limits.
4. Let the profile plan each piece between those junction speeds.

In code, `RoutePath::spans(&profile)` cuts the path into `Span`s: one per
straight and turn, and eight per curve. Turns must start and end at rest. On a
curve a wheel rolls `1 ± κ·track / 2` times as far as the centre, and where
curvature changes along the path it gains an extra `v²·|κ′|·track / 2` of
acceleration. With every limit scaled by `f`, both wheels stay within the
profile's speed `V` and acceleration `A` when
`f·(1 + |κ|·track / 2) + f²·V²·|κ′|·track / (2·A) ≤ 1`, so each curve span's
`scale` is the root of that, with the highest `κ` and `κ′` in the span. `plan_speeds` sets each junction to the
lower cruise speed of its two spans, then runs the backward and forward passes
with each span's `profile.scaled(scale).reachable(...)`. Each resulting
`Piece` is planned with `profile.scaled(piece.scale).plan(...)`. A
`Trajectory` runs the pieces back to back as if they were one plan: when a
piece ends partway through a time slice, `Plan::overshoot` says how much of the
slice is left, and the next piece runs for exactly that long, so no time is
lost at the joints.

Profile speed and acceleration limits are therefore real wheel limits, for
straight lines, turns and curves alike. Jerk is not scaled for the change in
curvature, so with `SCurve` a wheel's jerk can exceed the limit on tight
curves.

### Step generation

`StepGen` turns a plan and a path into step timings for every axis. It is
plain code and is tested on the host.

- Every time slice `dt`, 1 ms by default, it advances the plan, maps the path
  position to each axis, and converts that to a position in steps.
- A phase accumulator per axis computes the exact time of each step and emits
  one `StepWord` per step: bit 31 is the direction, bits 0 to 30 are the delay
  since the previous step, in timer ticks.
- A word is emitted only when a step happens, so slow motion simply
  accumulates time across slices.
- Positions are integer steps with carried remainders, so nothing drifts over
  long moves.
- All axes advance by the same `dt`, so they stay synchronised in time on
  curves.
- In code: `StepGen::new(step_lengths, ticks_per_second)` takes the distance
  of one step on each axis and the driver's timer rate, and
  `slice(axes, dt, emit)` emits the words for one slice. A step is made when
  an axis passes the half-step boundary, at the time interpolated within the
  slice. Each delay is measured from the previous step as emitted, after
  rounding to a tick, so rounding never accumulates. `rebase()` starts the
  next move from zero and carries the sub-step remainder.
- A `Trajectory` feeds it the state of the planned pieces slice by slice.

### Step strategies

A step strategy decides when `StepGen` runs relative to the hardware, and how
its words reach the drivers.

| Strategy | Generates | When a command changes the motion | Reaction time | Memory |
|---|---|---|---|---|
| `Realtime` (default for now) | one slice at a time, when the drivers' queues have room | replans from the last slice fed; nothing is taken back | the queue depth, at most 8 words on RP, plus one slice | none |
| `Buffered { horizon }` (about 20 ms) | batches of half the horizon: one is sent while the next is generated | takes back the undelivered words, rewinds `StepGen` to the slice they started in and replans from there | the queue depth plus the rest of one slice | two batches and their checkpoints |
| `Precomputed`, a preset of `Buffered` | the whole move, if it fits one batch, before motion starts | as `Buffered`, with a checkpoint every 10 ms | the queue depth plus up to 10 ms | two batches of `WORDS` words per axis |

Raw ninja-style tables replay through `Stepper::push`, without pausing.

#### The `StepStrategy` trait

The drivetrain keeps planning: the trajectory, the path and what each command
does to the move. The strategy runs the slices and decides when they are
generated and how their words reach the drivers. On a command it stops and
tells the drivetrain the motion state to replan from: the state at the end of
the last slice whose words will all run.

```rust
pub struct Slice<const N: usize> { pub state: State, pub axes: [Length; N], pub dt: Duration }

pub enum Stopped<E> {
    Done,                                          // the source ran out and every word is queued
    Interrupted(E, State),                         // the event, and the state to replan from
}

pub trait StepStrategy<const N: usize> {
    async fn run<D: StepperDriver, E>(
        &mut self,
        stepgen: &mut StepGen<N>,
        steppers: &mut [Stepper<D>; N],
        from: State,                               // where the move stands before the first slice
        next: impl FnMut() -> Option<Slice<N>>,    // advances the trajectory by one slice
        moved: impl FnMut(&[Stepper<D>; N]),       // words were queued or taken back: track the pose
        interrupt: impl Future<Output = E>,        // commands.next(), or pending() when owned
    ) -> Stopped<E>;
}
```

- `Drivetrain<D, P, S: StepStrategy<2> = Realtime>`; `with_strategy` and the
  `strategy:` field of `robot!` set `S`.
- `drive` is a loop around `run`. After every `Interrupted`, it drops the
  trajectory, which may have run ahead, and plans again from the returned
  state: the shortest stop while held or aborted, the rest of the path
  otherwise. The wait while paused at rest stays in the drivetrain.
- A strategy that takes words back rewinds `StepGen` itself, so the
  drivetrain never sees checkpoints.
- The pose is updated through `moved` whenever words are queued or taken
  back, so odometry integrates small steps even on curves, and after a halt.

#### `Realtime`

`StepGen::feed(steppers, axes, dt)` runs one slice and queues its words on
the steppers, returning once every word is queued.

- A move fed slice by slice runs ahead of the motors only by what the
  drivers' queues hold. A stop or a new plan starts from the state of the last
  slice fed, and nothing already queued is taken back.
- All steppers are fed at once, so waiting for room on one axis never starves
  another.
- `feed` yields once per slice, because slow motion makes slices without a
  step that would otherwise never wait.
- A slice holds at most `SLICE_WORDS`, 64, steps per axis. A faster axis needs
  a shorter slice.
- As a strategy it polls `interrupt` between slices and returns the state of
  the last slice fed.

The task has to come back within the queue depth of the fastest axis, 8 steps
on RP, or steps come late. `Buffered` exists for when other tasks cannot
guarantee that.

#### `Buffered`

`Buffered<const WORDS: usize = 64, const CHECKPOINTS: usize = 16> { horizon }`
keeps two batches, A and B. Each holds up to `WORDS` words per axis and up to
`CHECKPOINTS` checkpoints. `Buffered::new(horizon)` takes the default sizes,
which cover a 20 ms horizon at up to 6400 steps per second per axis in about
3 KB with two axes, and a checkpoint at every slice. Other sizes are named, as
in `Buffered::<128, 32> { horizon, checkpoint: Duration::ZERO }`.

1. Generate batch A: run slices from `next` until the batch covers half the
   horizon, or until the next slice or checkpoint would not fit. A slice that
   does not fit starts the next batch, so slices are never split.
2. Start sending A: one push per axis, joined and pinned, so the DMA feeds
   every FIFO from RAM while the CPU is free.
3. Generate batch B while A is sent, polling A's push between slices. The RP
   drivers convert words 32 at a time before the DMA sees them, so the DMA
   runs at most 32 words ahead of the last poll.
4. Wait on `select(&mut push_a, &mut interrupt)`.
   - The push ends: B becomes A, and the loop goes back to step 2. When the
     source is spent and nothing is left to send, `run` returns `Done`.
   - The interrupt fires: see below.

A checkpoint is taken at the start of every slice in a batch and at its end:
the motion state, a copy of `StepGen`, and the words each axis has in the
batch so far. That is about 60 bytes with two axes.

When the interrupt fires:

1. Drop the push. Its DMA stops; the words already in the FIFOs still run.
2. Each axis's `Stepper::take_undelivered` says how many of its batch words
   never reached the queue, so each axis knows how many it delivered.
3. Find the first checkpoint at or after the delivered words on every axis.
4. Push, to completion, each axis's words from its delivered count up to that
   checkpoint. They are still in batch A.
5. Restore `StepGen` from the checkpoint, drop batch B, and return
   `Interrupted` with the checkpoint's state.

Generating a batch must take less CPU time than sending one lasts. Other tasks
may then hold the executor for up to half the horizon without a step coming
late. On RP, a four-wire driver waits for its queued words before the next
push after a dropped one, to take its phase from the coils, which makes a
short pause at each interruption.

#### `Precomputed`

`Precomputed` is `Buffered<2048, 128>`, built with `Buffered::precomputed()`:
an unlimited horizon and a checkpoint only every 10 ms, so a batch holds as
much of the move as 2048 words per axis allow and the checkpoints stay few.

- A move that fits one batch is generated whole before motion starts and
  costs no CPU while it runs, as in ninja. A longer one continues batch by
  batch, like `Buffered`.
- A command stops it at the next checkpoint, at most 10 ms on. The stop is
  generated then, so the motion may pause while it is computed if the queues
  run dry first.
- Being a preset of `Buffered` keeps one implementation, at the cost of a
  second batch it may never use: about 48 KB with two axes.

### Hardware side on RP

One PIO program serves every step/dir stepper and is loaded once per block.
It pulls a word, sets the direction pin from bit 31 with `out pins, 1`, waits
for the delay and pulses the step pin high for 3 µs. The PIO runs at one cycle
per 1 MHz tick, and the driver subtracts the program's fixed 10 cycles per
step from each delay, so the delay in a word is the whole step period. An end
word, `0xFFFF_FFFF`, raises the state machine's PIO interrupt flag at the end
of a move. Because the direction
travels with each word, a reversal lands on exactly the right pulse. The
four-wire driver turns the same words into coil patterns before they reach its
PIO program: it tracks the motor's phase, puts the next full-step or
half-step pattern in the top 4 bits of each word, and the program writes it to
four consecutive coil pins with `out pins, 4` once the delay has passed. After
a halt the driver reads the coil pins back to resync its phase. Both drivers
share the DMA feeding, end-of-move and halt code.

## The `robot!` macro

```rust
capek::robot! {
    name: Ninja,

    commands {
        drive: DriveCommand,                         // policy: PerWriterHold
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
            strategy: Buffered { horizon: 20.ms() },
        },
        gripper: Gripper {                           // no commands: a direct field of the robot
            servo: Servo {
                min_pulse: 320.us(), max_pulse: 1200.us(),
                driver: PwmServo { pin: PIN_15, period: 1786.us() },
            },
            open: 50.deg(),
            close: 153.deg(),
        },
        extension: LinearAxis {                      // no commands: a direct field of the robot
            stepper: Stepper {
                steps_per_rev: 400,
                driver: StepDir { step: PIN_17, dir: PIN_18, en: PIN_13 },
            },
            home: Button { pin: PIN_8, pull: Pull::Up },
        },
        starter: Button { pin: PIN_16, pull: Pull::Up, debounce: 20.ms() },   // the starter cord
    }

    sensors {
        proximity: Proximity {
            sensor: Hcsr04 { trig: PIN_21, echo: PIN_19 },
            filter: Ema = Ema::new(0.2),
            period: 60.ms(),
            on: {
                Below(60.mm()) => drive.send(DriveCommand::Stop),
                Above(80.mm()) => drive.send(DriveCommand::Start),
                Error          => drive.send(DriveCommand::Stop),
            },
        },
    }

    link: UsbSerial {},
}
```

### Parsing rules

A field value is one of three things, decided by its shape:

- A nested `Type { .. }` block is a part: a child component or, under
  `driver:`, a driver. It is built first and passed to its parent.
- An all-caps identifier such as `PIN_6`, anywhere in a field value, is a
  peripheral and becomes `p.NAME`, so `coils: (PIN_2, PIN_3, PIN_4, PIN_5)` is
  a tuple of four pins. The `pio`, `sm` and `dma` fields of a platform driver
  are read by the platform's setup macro instead.
- Anything else is an ordinary Rust expression.

Driver fields go in the `driver:` block, component fields beside it, as
described in [Configuring a component and its parts](#configuring-a-component-and-its-parts).
Defaults fill in whatever is not listed.

A command mutex is `drive: DriveCommand`, with `PerWriterHold`, or
`drive: DriveCommand { policy: LastWins }`, which builds its policy with
`LastWins::new()`; `policy: Priority = expr` gives any other value. An
all-caps identifier is a peripheral, so a constant of your own is written by
a longer path, such as `self::SPEED`.

`commands: <name>` refers to a mutex from the `commands` block and makes the
component a commanded one. Inside an `on` block, a mutex name refers to a
writer with its own identity.

The types the generated code has to name, for statics and robot fields, come
from the types themselves. Every type usable as a block, whether component,
driver or plain data such as a profile, carries `#[capek::block]` on an impl
block holding its block function, whose parameters are the block's fields.
Next to it the attribute generates a hidden module `__capek_<Type>` with one
`Block` type, a slot per field, each `Unset` or `Set`, which is both:

- the builder: `Block::new()`, a setter per field, then `build(&mut ctx)`.
  `robot!` calls the module's `build(block, &mut ctx)` function, which
  reports a missing field by name;
- a type-level map from the block's field types to the type it builds: a
  marker type per field, impls of `capek_core::block::Fill<Field, T>`, and an
  impl of `capek_core::block::Resolve<C>` with the block function's own
  bounds, such as `Stepper<D>, Stepper<D>, Differential, P, S` giving
  `Drivetrain<D, P, S>`. `C` is the context type, as a `Button` built from it
  is `Button<C::Input, C::Delay>`.

A field marked `#[default(expr)]` may be left out; a generic one names the
default's type as `#[default(Type = expr)]` unless it can be read off the
expression, such as `Realtime`. An `Option` field is `None` unless set, and
`#[into]` lets a setter take anything that converts into the field's type,
such as any pin into an erased one.

`robot!` reaches the module through a hidden macro the attribute exports
under the type's own name, so a `use` of the type, or any re-export of it,
brings it along: `Drivetrain!(Block)`, `Drivetrain!(fields::profile)` and
`Drivetrain!(build)`. Rust gives a macro no way to learn where a type lives,
so the attribute is told once, as `#[capek::block(at = crate::components)]`,
and `__capek_<Type>` has to be reachable there. A facade alias, such as
`capek::StepDir`, re-exports the platform driver's lookup macro under the
alias's name.

`robot!` writes the type of a block as a chain of those setters, in the order
the fields were written, with nested blocks resolved first, and Rust's trait
solver does the rest. For the drivetrain above that gives
`Drivetrain<StepDir, SCurve, Buffered>`, and its mutex gets
`<that as Commanded>::Command`, which is `DriveCommand<SCurve>`. The macro
never learns a parameter order. A parameter with a concrete type, such as
`geometry: Differential`, fills its own slot, and so does an omitted field
whose default type the attribute declares, such as `strategy` defaulting to
`Realtime`. A generic field written as an expression, such as
`profile: fast_profile()`, cannot fill its slot, so the block names its type,
as `profile: SCurve = fast_profile()`. Leaving it out, or mixing types where
the builder needs one, such as two wheels on different drivers, is a compile
error worded by `#[diagnostic::on_unimplemented]` on `Resolve`.

Two more sections hand things to your own code:

- `peripherals { led: PIN_25, spi: SPI0 }` adds raw peripherals as robot
  fields, for plain embassy-rp code.
- `interrupts { DMA_IRQ_0 => dma::InterruptHandler<DMA_CH5>; }` adds lines to
  the firmware's single `bind_interrupts!`, whose struct is `Irqs`. A line
  capek also uses, such as `DMA_IRQ_0`, is merged into capek's.

Platform resources are allocated while the code is generated, so capek takes
and binds only what its drivers use, and running out is a compile error.
`robot!` does not do it: it hands the driver blocks, the names in
`peripherals` and the `interrupts` lines to `::capek::__setup!`, the selected
platform's setup macro, which the facade re-exports. It calls it twice with
the same blocks, and the allocation comes out the same both times:
`__setup! { items Irqs; .. }` at module level writes the
`bind_interrupts!`, and `__setup! { init p, ctx, Irqs; .. }` inside `init`
binds `p`, `ctx` and each driver's name to the driver built from its block. On RP that is a proc
macro in `capek-rp-macros`. It initialises the chip, writes the
`bind_interrupts!` with only the PIO blocks and DMA channels in use plus the
user's lines, and creates the `RpCtx` holding exactly those. It knows its own
drivers: `StepDir` and `FourWire` each take the next free state machine, PIO0
first, and the next free DMA channel, skipping any named in `peripherals` or
in another driver's `pio`, `sm` or `dma` fields. A driver of your own that
needs PIO or DMA names its resources with those fields. A new platform ships
its own setup macro and nothing in `capek-macros` changes.

### Blocks of your own

A component or sensor of your own is used exactly like capek's:

1. Write the type, generic over driver traits or other components as needed.
2. Put `#[capek::block]` on an impl block holding its block function. Its
   parameters are the block's fields, with `#[default(..)]` on optional
   ones; a part such as a stepper is a parameter of that type, and the
   platform primitives it makes come from the `Ctx` traits, through a `ctx`
   parameter. `at = crate::path` names the public module the type is reached
   through; if the impl's module is private, re-export `__capek_<Type>` at
   that path.
3. For a commanded component, define its command enum, implement `Command`
   for it, implement `Commanded` to name it, and implement `Service` reading
   from a `CommandMutex`.
4. For a sensor, implement `Sensor` to name its reading's type, used for its
   triggers and its `Watch`, and implement `Service` over its triggers.
5. Write it in `robot!` by its path, as `arm: my::Arm { servo: Servo { .. } }`
   in `components`, or `line: my::LineSensor { .. }` in `sensors`.

### What it generates

The hand-written expansion in
[`examples/src/bin/expansion.rs`](examples/src/bin/expansion.rs) shows the
output for a full block, and the macro is built to match it.

- `mod topics`: one `static` `CommandMutex` per declared command, built with
  its `const fn new`, and one `Watch` or `Signal` per sensor once sensors
  publish.
- Writer identities: 0 for the robot, which the strategy uses, then one per
  sensor writing to a mutex, shared by its callbacks so that a sensor's
  `Start` releases its own `Stop`. The link takes the next one.
- One call to the platform's setup macro, which writes the `bind_interrupts!`
  for the PIO blocks and DMA channels the drivers use plus the lines of the
  `interrupts` section, initialises the chip and creates the context.
- `init`, a hidden associated function of the robot struct. It runs the
  setup, builds every driver, spawns the tasks and returns the robot. The
  context is dropped at its end: a PIO block keeps running while a driver
  holds one of its state machines.
- The type of every block as a type alias, resolved against `capek::Ctx`
  from the fields whose types are known: peripherals, nested blocks and
  fields written as `Type = expr`.
- One task per sensor, per commanded component and for the link. Every part
  is built in `init`, where the context lives, and the task takes its
  finished component, of its resolved type, and calls `Service::run`.
- Each `on` callback as a closure over the sensor's writer, wrapped so it
  returns `()`.
- The robot struct: owned components as direct fields, a `Writer` for each
  commanded component named after its mutex, and the fields of the
  `peripherals` section.
- No resource check in the output: the setup macro checks while it allocates.
- `RobotCommand`, the link's command enum.
- `#[capek::main]`, which renames your `main`, because Embassy's entry point
  takes that name, and adds the entry point, which builds the robot with
  `init` and hands it to your `main`.

Generated code only names paths under `::capek`, never a platform crate
directly; the expansion still names embassy items until the facade re-exports
them. A pin used twice is a move error from the compiler at its second use.
Firmware still depends on `embassy-executor` itself, to choose its
architecture features, and because Embassy's entry macro names
`::embassy_executor`.

## Link

The link task reads frames from a transport (USB serial first, Wi-Fi later),
decodes them with postcard, and sends the commands to the right mutex with its
own writer identity. The `Transport` trait and the link task are platform-
neutral; each platform supplies its USB serial transport.

The macro generates the command enum from the `commands` block:

```rust
pub enum RobotCommand {
    Drive(DriveCommand),
}
```

The host controller depends on the same types through `capek-proto`, which
replaces ninja's `include!` of the firmware's packet file.

## Firmware updates

A robot can be updated over Wi-Fi without a cable, using
[embassy-boot](https://github.com/embassy-rs/embassy/tree/main/embassy-boot).
The feature is opt-in: it lives in `capek_contrib::ota`, behind the `ota`
feature.

### Flash layout

The flash is split into four partitions, declared in the linker script:

| Partition | Holds |
|---|---|
| `BOOTLOADER` | the embassy-boot bootloader, flashed once by cable |
| `ACTIVE` | the running firmware |
| `DFU` | the incoming image; one page larger than `ACTIVE` |
| `STATE` | the bootloader's swap state |

An update is written into `DFU` while the robot keeps running. After a reset,
the bootloader swaps `DFU` into `ACTIVE` and starts the new firmware. If the
new firmware does not call `mark_booted`, the next reset swaps the old one
back, so a broken image rolls back by itself.

### Receiving an image

```rust
pub enum UpdateMessage<'a> {
    Begin { len: u32 },
    Chunk { offset: u32, bytes: &'a [u8] },
    Finish,
}
```

- `Receiver` is a plain state machine, fed one `UpdateMessage` at a time. It
  writes through embassy-boot's `FirmwareUpdater` into any `NorFlash`, so it
  is tested on the host with a mock flash.
- It rejects chunks that are out of order, an image longer than `DFU`, and a
  `Finish` before every byte has arrived.
- With signing enabled, `Finish` checks the image's ed25519 signature through
  embassy-boot before marking it for the swap. Anyone on the network could
  otherwise flash the robot.
- `serve(stack, receiver, reset)` is the task around it. It listens on a TCP
  port of an `embassy_net::Stack`, decodes `capek-proto` frames into the
  receiver, and after a successful `Finish` marks the update and resets
  through the platform's reset.
- The message types live in `capek-proto`, so the host update tool and the
  firmware share them, as with the link.

### Platform side

On RP, the Pico W and Pico 2W reach Wi-Fi through a cyw43 chip on a PIO SPI
bus, which takes one state machine and one DMA channel from `RpCtx`.
`capek-rp` builds the network stack and supplies, through `embassy-boot-rp`,
the partitions read from the linker script, a `WatchdogFlash` and the reset.
The examples include a ready bootloader for each chip.

### Confirming a boot

When `robot!` contains an `ota:` block, `#[capek::main]` spawns the update
server and calls `mark_booted` once `init` has succeeded. A firmware that
panics before that point rolls back on the next reset.

## Extending capek

| You want to… | Do this |
|---|---|
| Use your own stepper or servo driver | Implement `StepperDriver` or `ServoDriver`, put `#[capek::block]` on its block function, then write `driver: YourDriver { .. }` in `robot!`. |
| Use your own profile, path or filter | Implement `Profile` and `Plan`, `Path<N>`, or `Filter`. |
| Write your own component or sensor | See [Blocks of your own](#blocks-of-your-own). |
| Make a component commandable | Define a command enum that implements `Command`, implement `Commanded` and `Service` reading from a `CommandMutex`. |
| Change arbitration | Implement `Policy` and set `policy: YourPolicy` on the mutex. |
| React to sensor events | Use callbacks in `on`, or implement `Service` and publish your own topics. |
| Skip the macro | Write the topics, tasks and `init` by hand. |
| Add a platform | Create a crate with drivers, an `impl Platform` and its setup macro, then add one feature and one `cfg` line to `capek`. |

## Coming from ninja

| ninja | capek |
|---|---|
| `actuators/stepper.rs` | the `Stepper` component with RP's `PioStepDir` driver |
| `actuators/servo.rs` | the `Servo` component with RP's `PwmServo` driver, on hardware PWM instead of PIO |
| `actuators/drivetrain.rs` | `Drivetrain`, combining two steppers with a profile, path and step strategy |
| `actuators/extension.rs` | `LinearAxis` |
| `actuators/gripper.rs` | `Gripper` |
| `profiles/trapezoid.rs` | `FastTrapezoid` |
| `profiles/power.rs` | `FastPower` with `p` = 3, with `max_speed` as the speed actually reached |
| whole-move delay tables | the `Precomputed` strategy, or `Stepper::push` for raw tables |
| `sensors/ultrasonic.rs` | the `Hcsr04` component, timed by the platform's `PulseTimer` instead of spinning |
| `sensors/proximity.rs` and the aborting `select` | `Proximity` triggers sending `Stop` and `Start`; the move finishes after release |
| `tasks/receiver.rs` and the global signals | the link task and `RobotCommand` |
| `tasks/actuator.rs` | gone: commanded components are tasks, owned ones are fields of the robot |
| `config.rs` | fields in `robot!` |
| `packet.rs` shared with `include!` | `capek-proto` |
| `master` and `hybrid` branches | two example crates differing in pins, calibration and the platform feature |

## Plan of action

Work happens on the `dev` branch, one small commit at a time. Every commit
builds, passes the checks in AGENTS.md, and is approved by the maintainer
before it is made. The messages below are proposals; the list may be refined
as work progresses.

### M0: Scaffold (done)

- [x] `chore: add capek-core and capek-proto crates`
- [x] `ci: add GitHub Actions workflow`
- [x] `docs: describe goals, crates and design in README`
- [x] `docs: add AGENTS.md and CLAUDE.md`

### M1: Core (done)

- [x] `feat(core): add Length and Angle quantities`
- [x] `docs: require rustdoc examples and quantity types`
- [x] `feat(core): add signal filters`
- [x] `feat(core): add PID controller`
- [x] `docs: add blueprint and restructure the design overview`
- [x] `docs: separate driver blocks in robot! configuration`
- [x] `feat(core): add Speed, Acceleration and Jerk quantities`
- [x] `feat(core): add profile traits and Trapezoid profile`
- [x] `feat(core): add Constant profile`
- [x] `feat(core): add FastTrapezoid profile`
- [x] `feat(core): add Power profile`
- [x] `feat(core): add FastPower profile`
- [x] `feat(core): add Sine profile`
- [x] `feat(core): add SCurve profile`
- [x] `feat(core): add differential-drive kinematics and odometry`
- [x] `feat(core): add Path trait with line and turn`
- [x] `feat(core): add waypoint routes with slopes`
- [x] `feat(core): add curvature-aware speed planner`
- [x] `feat(core): make routes curvature-continuous`
- [x] `feat(core): add time-sliced step generator`
- [x] `feat(core): add driver traits and the Platform contract`
- [x] `feat(core): add Stepper and Servo components`
- [x] `feat(core): add button, output and HC-SR04 components`
- [x] `feat(core): add sensor triggers`

### M2: RP platform (done)

- [x] `chore: add capek-rp crate and make capek a facade`
- [x] `feat(rp): add RpCtx, chip setup and resource allocation`
- [x] `feat(rp): add PIO step/dir stepper driver`
- [x] `feat(rp): add PIO four-wire stepper driver`
- [x] `feat(rp): add PWM servo driver and pulse timer`
- [x] `feat(rp): implement Platform for RP`
- [x] `feat: add component aliases for the selected platform`
- [x] `feat(examples): add stepper examples for RP2040 and RP2350`
- [x] `ci: build capek-rp and the examples`

### M3: Commands and components (done)

- [x] `feat(core): add command mutex`
- [x] `feat(core): add arbitration policies`
- [x] `feat(core): add Service trait`
- [x] `feat(core): feed steppers slice by slice`
- [x] `feat(core): add owned drivetrain`
- [x] `feat(core): make the drivetrain commandable`
- [x] `feat(core): add proximity sensor`
- [x] `feat(core): add optional button debouncing`
- [x] `feat(core): report undelivered step words without halting`
- [x] `feat(core): add the StepStrategy trait with Realtime`
- [x] `feat(core): add Buffered step strategy`
- [x] `feat(core): add Precomputed preset of Buffered`

### M4: Macros (done)

- [x] `docs(examples): add hand-written expansion of a robot! block`
- [x] `feat(core): add Ctx traits`
- [x] `feat(rp): implement the Ctx traits for RpCtx`
- [x] `feat(core): add Resolve, Commanded and Sensor traits`
- [x] `feat(macros): add #[capek::block]`
- [x] `feat(core): make components, profiles and strategies blocks`
- [x] `feat(rp): make the stepper drivers blocks`
- [x] `feat(rp): add the setup macro in capek-rp-macros`
- [x] `docs(examples): build the expansion with blocks and the setup macro`
- [x] `feat(macros): parse robot! blocks`
- [x] `feat(macros): generate topics, tasks, init, writers and trigger callbacks`
- [x] `feat(macros): add #[capek::main]`
- [x] `test(macros): add expansion snapshots`
- [x] `test(examples): add a component and a sensor of the user's own`

### M5: Link

- [ ] `feat(proto): add envelope and framing`
- [ ] `feat(core): add transport trait and link task`
- [ ] `feat(rp): add USB CDC transport`
- [ ] `feat(macros): generate RobotCommand`
- [ ] `feat(proto): add host controller example`

### M6: Wi-Fi and OTA updates

- [ ] `chore: add capek-contrib crate`
- [ ] `feat(proto): add firmware update messages`
- [ ] `feat(contrib): add firmware update receiver`
- [ ] `feat(contrib): verify signed firmware images`
- [ ] `feat(rp): add cyw43 Wi-Fi and network stack`
- [ ] `feat(contrib): serve firmware updates over TCP`
- [ ] `feat(rp): add flash partitions and reset for updates`
- [ ] `feat(examples): add bootloaders for RP2040 and RP2350`
- [ ] `feat(macros): add ota block to robot!`
- [ ] `feat(proto): add host update tool example`

### M7: Port ninja

- [ ] `feat(core): add sequence and match clock behaviours`
- [ ] `feat(examples): port ninja to capek`
- [ ] `feat(examples): port hybrid to capek`

### Later

- A second platform crate, to prove that switching is seamless.
- The `Gripper` component, a servo with open and close angles. Like ninja's,
  `open` and `close` should return once the servo has moved and then stop its
  pulses, which needs a way for core to wait on board time. `Servo` and
  `PwmServo` get their builders with it; a `PwmServo` block names only its
  pin, so the macro's platform table supplies the PWM slice and channel.
- The `LinearAxis` component, a stepper axis with a home switch, like ninja's
  extension: `home`, `extend`, `retract` and `move_to` a position along the
  axis.
- `PioServo`, a PIO servo driver for pins whose PWM slice is already taken or
  needs a different period.
- Following routes in reverse.
- Blending separate commands without stopping between them.
- The command link over Wi-Fi, on the network stack from M6.
- DC motors with encoders and a PID velocity loop.
- IMU and other I2C sensors.
- A `cargo-generate` project template.

## Testing

Host tests, run with `cargo test -p capek-core`:

- **Profiles:** limits are never exceeded, speed is continuous (except for
  `Constant`), `Sine` and `SCurve` acceleration is continuous, `SCurve` jerk
  stays bounded, `stop()` reaches rest from every phase, and each `Fast`
  profile stays within a few percent of its exact counterpart.
  `FastTrapezoid` and `FastPower` reproduce ninja's delay tables within
  tolerance.
- **Routes:** segments without slopes are exact straight lines, slopes give
  matching tangents at joints, corners stop and turn, and arc-length tables
  match numeric integration.
- **Planner:** no wheel exceeds its limits on tight curves, and corner speed is
  zero.
- **Step generation:** per-axis step totals are exact, wheel ratios on curves
  are right, long moves do not drift, and direction changes land on the right
  word.
- **Components with mock drivers:** `Stepper` converts rotations to steps with
  microstepping and inversion, and `Servo` maps angles to pulses.
- **Command mutexes:** the strategy's `Start` cannot release a hold set by the
  proximity sensor, goals wait while held, dropping `call` aborts, and the
  other policies behave as documented.
- **Strategies:** `Buffered` rewinds and replans correctly, and all three
  strategies end at the same position.
- **Drivetrain with mock drivers:** stopping mid-route and starting again
  completes the whole route, and odometry ends at the last waypoint.
- **Update receiver with a mock flash:** a full image lands in `DFU` byte for
  byte, out-of-order chunks, oversized images and early `Finish` are rejected,
  and an image with a bad signature is never marked for the swap.

CI runs formatting, clippy with warnings as errors, the tests, and cross-builds
for `thumbv6m-none-eabi` and `thumbv8m.main-none-eabihf`.

On hardware: block the ultrasonic sensor in the middle of a straight move and
in the middle of a curved route. The robot should decelerate, wait, resume and
still end on its mark. Compare the end positions of the three strategies, and
run the same strategy with a step/dir and a four-wire stepper.

For updates: push an image over Wi-Fi and confirm the robot comes back on the
new firmware, then push one that never calls `mark_booted` and confirm it rolls
back after the next reset.

## Open points and assumptions

- 1 ms slices and a 20 ms `Buffered` horizon should be fine on the RP2040 at up
  to about 2000 steps per second per axis. This is to be measured on hardware.
- A 1 MHz tick gives a 31-bit delay range of about 35 minutes per step.
- `Precomputed` needs `max_steps × 4 bytes × axes` of RAM and is opt-in.
- A commanded drivetrain's pose stays inside its task. How the strategy reads
  it, for example from a `Watch` the drivetrain publishes to, is still open,
  together with sensors publishing their readings; `Sensor::Value` already
  names a reading's type for that.
- A possible way for `Buffered` and `Precomputed` to change the motion is to
  edit words in place instead of taking them back. A DMA channel reads each
  word from RAM only when the PIO FIFO has room, so a word overwritten before
  the DMA reaches it goes out with its new value. Ninja's whole-move table was
  the DMA's source in this way, although ninja never edited it.
  - Only words past the DMA's read position can change. The words it has
    read, up to 8 in the FIFO and the one the PIO is running are committed.
  - The channel's `READ_ADDR` or `TRANS_COUNT` register shows that position
    while it runs. The DMA can take the next word between the check and the
    write, so an edit needs a margin of a few words and must land before the
    DMA gets there.
  - A transfer's length is fixed when it starts. Shortening a move means
    aborting the transfer after its new end word; lengthening it means a
    second transfer. A capek word carries its own direction, so an edit can
    reverse an axis.
  - It needs a new DMA path in `capek-rp`. `dma_push` borrows the buffer as
    `&[u32]` for the whole transfer, so writing to it meanwhile is undefined
    behaviour; the channel has to be set up from a raw pointer, and the buffer
    written with volatile writes. The RP drivers also convert words into a
    32-word chunk buffer before the DMA sees them, so edits would have to
    reach that buffer or skip the conversion.
  - In return, `StepperDriver` would not need a method that reports
    undelivered words.
- Erasing PIO state machine types inside the RP drivers costs one `match` per
  DMA chunk of 32 words; the DMA channel is already erased by embassy-rp. The
  cost is to be measured on hardware.
- The blocks in this document write durations as `20.ms()` and `320.us()`,
  but `UnitExt` has no such methods; the expansion writes
  `Duration::from_millis(20)`. Whether `UnitExt` gains `ms` and `us`
  returning `core::time::Duration` is still open.
- The embassy-boot and embassy-boot-rp releases must pair with embassy-rp
  0.10, and their shared dependencies go in `[workspace.dependencies]`.
  Whether embassy-boot-rp supports the RP2350 is to be confirmed in M6.
- Whether the update flash joins the `Platform` contract or stays an RP-side
  helper is to be settled in M6.
- Wi-Fi credentials most likely go in a `wifi:` block in `robot!`. This is to
  be settled in M6.
- `DFU` must hold a full image, so updates roughly halve the flash available
  to the firmware. This is to be checked against the 2 MB and 4 MB boards.
