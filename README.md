# capek

A small robotics framework for [Embassy](https://embassy.dev), written in Rust.

capek grew out of the [ninja](https://github.com/rurrobotics/ninja) Eurobot robot
firmware. Its goal is to make a robot's firmware a short description of *what is
wired where*, plus the strategy code. Peripheral plumbing, task setup and motion
control come from the framework.

> **Status:** early development. The workspace layout exists; the core
> library is being written. Nothing here is usable on a robot yet. The
> sections below describe the intended design. The [Roadmap](#roadmap)
> lists which parts exist.

## Goals

- **Multiple boards.** RP2040 and RP2350 first. Each platform is its own crate,
  selected with a feature on `capek`. Switching platform changes pins and the
  feature flag, not the robot's structure or strategy.
- **Plug and play.** A `robot!` block maps pins to drivers and drivers to
  components. The macro generates the setup code.
- **Easy to override.** Every driver, component and motion profile is a plain
  type behind a trait. Your own types slot in the same way the built-in ones do.
- **Little abstraction in user code.** Strategies are ordinary `async fn`s that
  call methods on components and combine them with `join` and `select`.
- **Smooth, interruptible motion.** S-curve profiles, curved routes through
  waypoints, and moves that can be paused by a sensor and still finish.

## Crates

| Crate | Purpose | Builds on host |
|---|---|---|
| `capek` | The crate you depend on. Re-exports everything; a feature such as `rp2040` selects the platform. | no |
| `capek-core` | Components, motion control, filters, command mutexes, driver traits. No chip HAL. | yes |
| `capek-rp` | RP2040/RP2350 platform: the drivers behind the components. | no |
| `capek-macros` | `robot!` and `#[capek::main]`. | yes |
| `capek-proto` | Wire types shared by the firmware and host-side controllers. | yes |
| `capek-contrib` | Opt-in utilities that do not belong in the core, such as OTA firmware updates. No chip HAL. | yes |

`capek-core` is deliberately free of any chip HAL. Motion math, filters and
components can be unit-tested on a PC, and a new chip family only needs a new
platform crate.

## Design

The full architecture and the commit-by-commit plan of action are in
[BLUEPRINT.md](BLUEPRINT.md). This section is the short version.

### Architecture

Your firmware talks only to `capek`. `capek` re-exports the hardware-free
core and picks the platform crate for the selected chip. The core defines
the driver traits, and the platform crate implements them on the hardware.
Dashed parts are planned.

```mermaid
flowchart TB
    subgraph app["Your firmware"]
        robot["robot! block<br/>what is wired where"]
        strategy["strategy<br/>async fns calling components"]
    end

    subgraph macros["capek-macros"]
        gen["robot!, capek::main and capek::block<br/>generate types, tasks, topics and init"]
    end

    subgraph rpmacros["capek-rp-macros"]
        setup["setup macro<br/>allocates PIO and DMA, binds interrupts"]
    end

    subgraph facade["capek"]
        alias["platform selection<br/>component aliases: Stepper, Servo,<br/>Button, Output, Hcsr04, Drivetrain, Proximity"]
    end

    subgraph core_crate["capek-core: no chip HAL, tested on the host"]
        comps["components<br/>Stepper, Servo, Button, Output, Hcsr04,<br/>Drivetrain, Proximity"]
        later["Gripper"]
        motion["motion<br/>profiles, paths, waypoint routes,<br/>speed planner, StepGen"]
        support["units, filters, PID, triggers"]
        traits["driver traits<br/>StepperDriver, ServoDriver, PulseTimer,<br/>embedded-hal pins"]
        platform["Platform trait<br/>one driver per kind of component"]
    end

    subgraph rp["capek-rp"]
        rpimpl["Rp: Platform"]
        drivers["PioStepDir, PioFourWire,<br/>PwmServo, PulseTimer"]
        ctx["RpCtx<br/>PIO blocks and DMA channels"]
    end

    hal["embassy-rp<br/>PIO, DMA, PWM, GPIO, timers"]
    chip[("RP2040 / RP2350")]

    proto["capek-proto<br/>wire types"]
    host["host controller"]
    contrib["capek-contrib<br/>OTA updates"]

    robot --> gen
    gen -->|expands to code using| alias
    gen -->|hands drivers to| setup
    strategy --> alias
    alias -->|re-exports| comps
    alias -->|selects| rpimpl
    alias -.->|ota feature| contrib
    motion -->|StepWord stream| comps
    support --> comps
    later --> comps
    comps --> traits
    platform --> traits
    rpimpl -->|implements| platform
    rpimpl --> drivers
    drivers -->|implement| traits
    drivers --> ctx
    drivers --> hal
    ctx --> hal
    hal --> chip
    rp -.->|link over USB or Wi-Fi| proto
    proto -.- host

    classDef planned stroke-dasharray: 5 5
    class later,proto,host,contrib planned
```

### Components and drivers

- A **component** is what you write in a `robot!` block: `Stepper`, `Servo`,
  `Button`, `Hcsr04`, and mechanisms built from them, such as a
  `Drivetrain` from two `Stepper`s or a `Gripper` from a `Servo`. Components
  are platform-neutral and hold the logic that does not depend on hardware,
  such as steps per revolution or servo calibration.
- A **driver** is the hardware primitive behind a component, supplied by the
  selected platform. On RP, a `Stepper` is driven through PIO and DMA.
- In a `robot!` block every part of a component is a nested block, named by
  its role: `sensor: Hcsr04 { .. }`, `servo: Servo { .. }`. Where the hardware
  primitive is a real choice it sits in a `driver:` block: steppers come in two
  wirings, `StepDir` and `FourWire`, servos run on hardware PWM, and
  `driver: YourDriver { .. }` plugs in your own.
- Each platform crate implements one `Platform` trait naming its drivers, so
  the compiler checks that a platform is complete.

### Runtime model

There are three kinds of parts at runtime:

- **Owned components** are declared without a command mutex. They are direct
  fields of the robot your `main` receives, and your strategy calls them
  directly. Dropping a motion future stops the motor immediately.
- **Commanded components** run as their own task. They are driven through a
  **command mutex** declared at the top of the `robot!` block. The strategy, a
  sensor and the communication link can all send commands to the same mutex.
- **Sensors** run as tasks. They publish their latest reading and fire
  **trigger callbacks**, for example when a distance drops below a threshold.

```rust
async fn game(r: &mut Ninja) {
    join(r.drive.forward(160.mm()), r.gripper.open()).await;
    r.drive.turn((-90).deg()).await;
    r.drive.follow(Route::from_slice(&[
        Waypoint::at(600.mm(), 0.mm()),                     // straight segment
        Waypoint::with_slope(900.mm(), 300.mm(), 90.deg()), // smooth curve into a heading
    ])).await;
}
```

Commands are enums with fields, such as `Stop`, `Start`, `Forward(Length)` or
`Follow(Route)`. How competing writers are resolved is configurable per mutex.
The default gives every writer its own hold: if the proximity sensor sends
`Stop`, the robot decelerates and waits, and only the proximity sensor's
`Start` lets it continue. The interrupted move then finishes its full
distance.

### Motion control

Motion is split into three independent choices:

- **Profile:** how speed changes along the path. `Trapezoid`, `Power` (eases
  into cruise) and `Sine` (smooth acceleration), with `FastTrapezoid` and
  `FastPower` as cheap per-step versions; `SCurve` limits jerk for the
  smoothest motion, and `Constant` skips ramps entirely.
- **Path:** where each wheel should be. Straight moves, in-place turns, and
  routes through **waypoints**. A segment between waypoints is straight,
  unless the waypoints carry a slope (a heading), in which case the robot
  follows a smooth curve through them. Speed is limited automatically on tight
  curves, so neither wheel exceeds its limits.
- **Step strategy:** when step timings are computed.

| Strategy | How it works |
|---|---|
| `Realtime` (default) | Computes each step just before the hardware needs it. |
| `Buffered` | Generates a short window ahead and discards the unsent part when a command changes the motion. |
| `Precomputed` | Computes the whole move before it starts. |

Step timings are streamed to the hardware. The RP backend uses PIO and DMA,
so pulse timing never depends on the CPU, and both wheels stay synchronised
in time even on curves.

The motion stack, from describing a move to the step pins. The path and the
profile are planned once per move; the rest runs once per 1 ms slice.

```mermaid
flowchart TB
    drivetrain["Drivetrain<br/>forward, turn, follow"]
    strategy["step strategy<br/>Buffered, Realtime or Precomputed"]

    subgraph describe["Describe the move"]
        path["path<br/>Line, Turn, or a RoutePath<br/>through waypoints"]
        profile["profile<br/>Trapezoid, Power, Sine, SCurve,<br/>Constant, FastTrapezoid, FastPower"]
    end

    subgraph plan["Plan, once per move"]
        spans["spans<br/>curves get scaled limits so<br/>neither wheel goes too fast"]
        speeds["plan_speeds<br/>junction speeds from a backward<br/>and a forward pass"]
    end

    subgraph run["Run, once per 1 ms slice"]
        trajectory["Trajectory.advance<br/>distance s and speed v along the path"]
        axes["path.axes<br/>position of every wheel at s"]
        stepgen["StepGen.feed<br/>one StepWord per step:<br/>direction and delay in ticks"]
    end

    subgraph hw["Hardware side"]
        stepper["Stepper component<br/>flips inverted motors, counts position"]
        driver["StepperDriver<br/>PioStepDir or PioFourWire"]
        dma["DMA, 32 words per chunk<br/>into an 8-word PIO FIFO"]
        pio["PIO program, 1 MHz<br/>step pulse or coil pattern"]
    end

    pins(["STEP and DIR pins, or four coil pins"])

    drivetrain --> describe
    strategy -->|decides when it runs| run
    path --> spans
    profile --> speeds
    spans --> speeds
    speeds -->|pieces| trajectory
    trajectory --> axes
    axes --> stepgen
    stepgen -->|StepWords| stepper
    stepper --> driver
    driver --> dma
    dma --> pio
    pio --> pins
```

### The `robot!` block

```rust
capek::robot! {
    name: Ninja,

    commands {
        drive: DriveCommand,
    }

    components {
        drivetrain: Drivetrain {
            commands: drive,                   // commanded: runs as its own task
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
        },
        starter: Button { pin: PIN_16, debounce: Duration::from_millis(20) },   // owned: a field
    }

    sensors {
        proximity: Proximity {
            sensor: Hcsr04 { trig: PIN_21, echo: PIN_19 },
            filter: Ema = Ema::new(0.2),
            period: Duration::from_millis(60),
            on: {
                Below(60.mm()) => drive.send(DriveCommand::Stop),
                Above(80.mm()) => drive.send(DriveCommand::Start),
            },
        },
    }
}

#[capek::main]
async fn main(mut robot: Ninja) {
    robot.starter.wait_press().await.unwrap();
    robot.drive.forward(500.mm()).await;
    robot.drive.turn(90.deg()).await;
}
```

Uppercase identifiers such as `PIN_6` are peripherals. Nested `Type { .. }`
blocks are parts: child components, or drivers under `driver:`. A generic
field written as an expression names its type, as `filter: Ema = ..`.
Everything else is an ordinary Rust expression. Platform resources such as
PIO state machines are allocated at compile time, and only the interrupts in
use are bound. Everything the macro generates is public API, so you can also
write the setup by hand: [`examples/src/bin/expansion.rs`](examples/src/bin/expansion.rs)
shows it written out.

A component or sensor of your own works the same way: put
`#[capek::block(at = crate::path)]` on an impl holding its block function,
and use it in `robot!` by name, as [`examples/src/bin/own.rs`](examples/src/bin/own.rs)
does. `robot!` knows neither capek's components nor the platform, so nothing
in capek changes for it.

## Roadmap

- [x] **M0** Workspace scaffold and CI
- [x] **M1** `capek-core`: units, filters, PID, profiles, waypoint routes, step generation, platform contract, base components, triggers
- [x] **M2** RP platform crate: step/dir and four-wire steppers, servos, GPIO
- [x] **M3** Command mutexes, step strategies and components
- [x] **M4** `robot!`, `#[capek::main]` and blocks of your own
- [ ] **M5** Link: transport trait, USB serial, `capek-proto`
- [ ] **M6** Wi-Fi and OTA updates: `capek-contrib`, embassy-boot
- [ ] **M7** Port ninja to capek

## Development

```sh
# Host tests for the hardware-independent crates
cargo test -p capek-core -p capek-proto -p capek-macros -p capek-rp-macros

# Type-check the chip crate
cargo check -p capek --features rp2040 --target thumbv6m-none-eabi
cargo check -p capek --features rp2350 --target thumbv8m.main-none-eabihf

# Flash an example through a debug probe with probe-rs: stepdir, fourwire,
# robot, own or expansion
cd examples
cargo rp2040 stepdir
cargo rp2350 stepdir
```

## AI usage

capek is developed with the help of an AI coding assistant, implementing a
human-designed architecture on top of the [ninja](https://github.com/rurrobotics/ninja)
firmware. Every commit is reviewed and approved by a maintainer before it lands.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE).
