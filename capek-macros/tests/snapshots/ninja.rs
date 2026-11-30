#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_drivetrain_left_driver = <<<<StepDir!(
    Block
) as ::capek::block::Fill<
    StepDir!(fields::step),
    ::capek::Peripheral<::capek::peripherals::PIN_6>,
>>::Out as ::capek::block::Fill<
    StepDir!(fields::dir),
    ::capek::Peripheral<::capek::peripherals::PIN_5>,
>>::Out as ::capek::block::Fill<
    StepDir!(fields::en),
    ::capek::Peripheral<::capek::peripherals::PIN_10>,
>>::Out as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_drivetrain_left = <<Stepper!(
    Block
) as ::capek::block::Fill<
    Stepper!(fields::driver),
    __capek_Ninja_drivetrain_left_driver,
>>::Out as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_drivetrain_right_driver = <<<<StepDir!(
    Block
) as ::capek::block::Fill<
    StepDir!(fields::step),
    ::capek::Peripheral<::capek::peripherals::PIN_27>,
>>::Out as ::capek::block::Fill<
    StepDir!(fields::dir),
    ::capek::Peripheral<::capek::peripherals::PIN_28>,
>>::Out as ::capek::block::Fill<
    StepDir!(fields::en),
    ::capek::Peripheral<::capek::peripherals::PIN_12>,
>>::Out as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_drivetrain_right = <<Stepper!(
    Block
) as ::capek::block::Fill<
    Stepper!(fields::driver),
    __capek_Ninja_drivetrain_right_driver,
>>::Out as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_drivetrain_profile = <SCurve!(
    Block
) as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_drivetrain_strategy = <Buffered!(
    Block
) as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_drivetrain = <<<<<Drivetrain!(
    Block
) as ::capek::block::Fill<
    Drivetrain!(fields::left),
    __capek_Ninja_drivetrain_left,
>>::Out as ::capek::block::Fill<
    Drivetrain!(fields::right),
    __capek_Ninja_drivetrain_right,
>>::Out as ::capek::block::Fill<
    Drivetrain!(fields::profile),
    __capek_Ninja_drivetrain_profile,
>>::Out as ::capek::block::Fill<
    Drivetrain!(fields::strategy),
    __capek_Ninja_drivetrain_strategy,
>>::Out as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_starter = <<Button!(
    Block
) as ::capek::block::Fill<
    Button!(fields::pin),
    ::capek::Peripheral<::capek::peripherals::PIN_16>,
>>::Out as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_proximity_sensor = <<<Hcsr04!(
    Block
) as ::capek::block::Fill<
    Hcsr04!(fields::trig),
    ::capek::Peripheral<::capek::peripherals::PIN_21>,
>>::Out as ::capek::block::Fill<
    Hcsr04!(fields::echo),
    ::capek::Peripheral<::capek::peripherals::PIN_19>,
>>::Out as ::capek::block::Resolve<::capek::Ctx>>::Out;
#[allow(non_camel_case_types, clippy::type_complexity)]
#[doc(hidden)]
type __capek_Ninja_proximity = <<<Proximity!(
    Block
) as ::capek::block::Fill<
    Proximity!(fields::sensor),
    __capek_Ninja_proximity_sensor,
>>::Out as ::capek::block::Fill<
    Proximity!(fields::filter),
    Ema,
>>::Out as ::capek::block::Resolve<::capek::Ctx>>::Out;
///The command mutexes of `Ninja`.
#[doc(hidden)]
#[allow(non_snake_case)]
mod __capek_Ninja_topics {
    #[allow(unused_imports)]
    use super::*;
    ///The `drive` command mutex.
    pub static DRIVE: ::capek::command::CommandMutex<
        <__capek_Ninja_drivetrain as ::capek::block::Commanded>::Command,
        ::capek::command::policy::PerWriterHold,
    > = ::capek::command::CommandMutex::new(
        ::capek::command::policy::PerWriterHold::new(),
    );
}
::capek::__setup! {
    items Irqs; drivers[drivetrain_left_driver = StepDir { step : p.PIN_6, dir : p.PIN_5,
    en : p.PIN_10 }, drivetrain_right_driver = StepDir { step : p.PIN_27, dir : p.PIN_28,
    en : p.PIN_12 }]; reserved[PIN_25]; interrupts {}
}
///The robot declared by `robot!`: owned components, a writer per commanded component and raw peripherals.
pub struct Ninja {
    ///Commands the component on the `drive` mutex.
    pub drive: ::capek::command::Writer<
        'static,
        <__capek_Ninja_drivetrain as ::capek::block::Commanded>::Command,
        ::capek::command::policy::PerWriterHold,
    >,
    ///The `starter` component.
    pub starter: __capek_Ninja_starter,
    ///The `PIN_25` peripheral, for your own code.
    pub led: ::capek::Peripheral<::capek::peripherals::PIN_25>,
}
impl Ninja {
    /// Sets up the chip, builds every part, spawns the tasks and
    /// returns the robot. Called once by `#[capek::main]`.
    #[doc(hidden)]
    pub fn init(spawner: ::embassy_executor::Spawner) -> Self {
        ::capek::__setup! {
            init p, ctx, Irqs; drivers[drivetrain_left_driver = StepDir { step : p.PIN_6,
            dir : p.PIN_5, en : p.PIN_10 }, drivetrain_right_driver = StepDir { step : p
            .PIN_27, dir : p.PIN_28, en : p.PIN_12 }]; reserved[PIN_25];
        }
        let drivetrain_left: __capek_Ninja_drivetrain_left = Stepper!(
            build
        )(
            <Stepper!(Block)>::new().steps_per_rev(400).driver(drivetrain_left_driver),
            &mut ctx,
        );
        let drivetrain_right: __capek_Ninja_drivetrain_right = Stepper!(
            build
        )(
            <Stepper!(Block)>::new()
                .steps_per_rev(400)
                .invert(true)
                .driver(drivetrain_right_driver),
            &mut ctx,
        );
        let drivetrain_profile: __capek_Ninja_drivetrain_profile = SCurve!(
            build
        )(
            <SCurve!(Block)>::new()
                .max_speed(400.mm_per_s())
                .accel(1200.mm_per_s2())
                .jerk(8000.mm_per_s3()),
            &mut ctx,
        );
        let drivetrain_strategy: __capek_Ninja_drivetrain_strategy = Buffered!(
            build
        )(<Buffered!(Block)>::new().horizon(Duration::from_millis(20)), &mut ctx);
        let drivetrain: __capek_Ninja_drivetrain = Drivetrain!(
            build
        )(
            <Drivetrain!(Block)>::new()
                .left(drivetrain_left)
                .right(drivetrain_right)
                .geometry(Differential::new(56.mm(), 159.mm()))
                .profile(drivetrain_profile)
                .strategy(drivetrain_strategy),
            &mut ctx,
        );
        let starter: __capek_Ninja_starter = Button!(
            build
        )(
            <Button!(Block)>::new().pin(p.PIN_16).debounce(Duration::from_millis(20)),
            &mut ctx,
        );
        let proximity_sensor: __capek_Ninja_proximity_sensor = Hcsr04!(
            build
        )(<Hcsr04!(Block)>::new().trig(p.PIN_21).echo(p.PIN_19), &mut ctx);
        let proximity: __capek_Ninja_proximity = Proximity!(
            build
        )(
            <Proximity!(Block)>::new()
                .sensor(proximity_sensor)
                .filter(Ema::new(0.2))
                .period(Duration::from_millis(60)),
            &mut ctx,
        );
        spawner.spawn(__capek_ninja_task_drivetrain(drivetrain).unwrap());
        spawner.spawn(__capek_ninja_task_proximity(proximity).unwrap());
        Self {
            drive: __capek_Ninja_topics::DRIVE
                .writer(::capek::command::WriterId::new(0)),
            starter,
            led: p.PIN_25,
        }
    }
}
#[::embassy_executor::task]
async fn __capek_ninja_task_drivetrain(part: __capek_Ninja_drivetrain) -> ! {
    ::capek::service::Service::run(part, &__capek_Ninja_topics::DRIVE).await
}
#[::embassy_executor::task]
async fn __capek_ninja_task_proximity(part: __capek_Ninja_proximity) -> ! {
    #[allow(unused_imports)]
    use ::capek::trigger::Trigger::*;
    let drive: ::capek::command::Writer<
        'static,
        <__capek_Ninja_drivetrain as ::capek::block::Commanded>::Command,
        ::capek::command::policy::PerWriterHold,
    > = __capek_Ninja_topics::DRIVE.writer(::capek::command::WriterId::new(1u8));
    let on_0 = || {
        drive.send(DriveCommand::Stop);
    };
    let on_1 = || {
        drive.send(DriveCommand::Start);
    };
    let on_2 = || {
        drive.send(DriveCommand::Stop);
    };
    let on: [(::capek::trigger::Trigger<_>, &dyn Fn()); 3usize] = [
        (Below(60.mm()), &on_0 as &dyn Fn()),
        (Above(80.mm()), &on_1 as &dyn Fn()),
        (Error, &on_2 as &dyn Fn()),
    ];
    ::capek::service::Service::run(part, on).await
}
