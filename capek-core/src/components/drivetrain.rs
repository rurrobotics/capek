//! A differential drivetrain, owned or commanded.
//!
//! # Examples
//!
//! Drive an owned drivetrain forward, turn left in place, and read the pose:
//!
//! ```
//! use capek_core::components::{Drivetrain, Stepper, StepperConfig};
//! # use capek_core::driver::{StepWord, StepperDriver};
//! # struct Driver;
//! # impl StepperDriver for Driver {
//! #     const TICK_HZ: u32 = 1_000_000;
//! #     fn set_enabled(&mut self, _on: bool) {}
//! #     fn free(&mut self) -> usize { 8 }
//! #     async fn push(&mut self, _words: &[StepWord]) {}
//! #     async fn finish(&mut self) {}
//! #     fn halt(&mut self) -> u32 { 0 }
//! #     fn take_undelivered(&mut self) -> u32 { 0 }
//! # }
//! use capek_core::motion::kinematics::Differential;
//! use capek_core::motion::profile::Trapezoid;
//! use capek_core::units::UnitExt;
//! use embassy_futures::block_on;
//!
//! let wheel = StepperConfig { steps_per_rev: 400, ..Default::default() };
//! let mut drive = Drivetrain::new(
//!     Stepper::new(Driver, wheel),
//!     Stepper::new(Driver, StepperConfig { invert: true, ..wheel }),
//!     Differential::new(56.mm(), 159.mm()),
//!     Trapezoid { max_speed: 400.mm_per_s(), accel: 1200.mm_per_s2() },
//! );
//!
//! block_on(drive.forward(300.mm()));
//! block_on(drive.turn(90.deg()));
//! let pose = drive.pose();
//! assert!((pose.x - 300.mm()).abs() < 0.5.mm());
//! assert!((pose.heading - 90.deg()).abs() < 0.5.deg());
//! ```

use crate::block::Commanded;
use crate::command::policy::Policy;
use crate::command::{Class, Command, CommandMutex, Event, Outcome, Seq, Status, Writer};
use crate::components::Stepper;
use crate::driver::StepperDriver;
use crate::motion::kinematics::{Differential, Pose};
use crate::motion::path::{Line, Path, Turn};
use crate::motion::planner::{MAX_SPANS, Span, Trajectory, plan_speeds};
use crate::motion::profile::{Profile, State};
use crate::motion::route::{Route, RoutePath};
use crate::motion::stepgen::StepGen;
use crate::motion::strategy::{Realtime, Slice, StepStrategy, Stopped};
use crate::service::Service;
use crate::units::{Angle, Length, Speed};
use core::time::Duration;
use embassy_futures::join::join;
use heapless::Vec;

/// The time slice a drivetrain plans and feeds its wheels in.
const SLICE: Duration = Duration::from_millis(1);

/// Two stepper wheels on one axle, moved along paths with a profile.
///
/// Wheels are ordered `[left, right]`, and a wheel mounted mirrored is
/// inverted in its own [`StepperConfig`](crate::components::StepperConfig).
/// Each move plans its speeds with the profile and hands its slices to the
/// step strategy `S`, [`Realtime`] unless
/// [`with_strategy`](Self::with_strategy) names another. The pose is tracked
/// from the steps the wheels are given.
///
/// Owned, its methods move it, and dropping a move's future halts both
/// wheels at once, the hard stop, taking the steps that were never made off
/// the pose. Commanded, it runs as a [`Service`] driven by
/// [`DriveCommand`]s, and a hold decelerates and pauses it along its path.
///
/// See the [module documentation](self) for an example.
#[derive(Debug)]
pub struct Drivetrain<D: StepperDriver, P: Profile, S: StepStrategy<2> = Realtime> {
    wheels: [Stepper<D>; 2],
    geometry: Differential,
    profile: P,
    /// One step of the finer wheel, for profiles computed per step.
    resolution: Length,
    stepgen: StepGen<2>,
    pose: Pose,
    /// Wheel steps already counted into the pose.
    counted: [i32; 2],
    strategy: S,
}

impl<D: StepperDriver, P: Profile> Drivetrain<D, P> {
    /// A drivetrain at the field origin.
    ///
    /// The profile's resolution is set to one step of the finer wheel, for
    /// the profiles computed per step.
    pub fn new(
        left: Stepper<D>,
        right: Stepper<D>,
        geometry: Differential,
        mut profile: P,
    ) -> Self {
        let wheels = [left, right];
        let step = wheels
            .each_ref()
            .map(|wheel| geometry.wheel_distance(wheel.step_angle()));
        let resolution = Length::mm(step[0].as_mm().min(step[1].as_mm()));
        profile.set_resolution(resolution);
        Self {
            counted: wheels.each_ref().map(|wheel| wheel.steps()),
            wheels,
            geometry,
            profile,
            resolution,
            stepgen: StepGen::new(step, D::TICK_HZ),
            pose: Pose::ORIGIN,
            strategy: Realtime,
        }
    }
}

impl<D: StepperDriver, P: Profile, S: StepStrategy<2>> Drivetrain<D, P, S> {
    /// The same drivetrain with `strategy` deciding when step timings are
    /// computed.
    pub fn with_strategy<T: StepStrategy<2>>(self, strategy: T) -> Drivetrain<D, P, T> {
        Drivetrain {
            wheels: self.wheels,
            geometry: self.geometry,
            profile: self.profile,
            resolution: self.resolution,
            stepgen: self.stepgen,
            pose: self.pose,
            counted: self.counted,
            strategy,
        }
    }

    /// Where the robot is on the field.
    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Declares the robot to be at `pose`, defining the field frame that
    /// routes are given in.
    pub fn set_pose(&mut self, pose: Pose) {
        self.pose = pose;
    }

    /// Moves with `profile` from the next move on.
    pub fn set_profile(&mut self, mut profile: P) {
        profile.set_resolution(self.resolution);
        self.profile = profile;
    }

    /// Drives straight by `distance`; negative is backwards.
    pub async fn forward(&mut self, distance: Length) {
        let path = Line(distance);
        self.drive_owned(&path, &[Span::new(Path::<2>::length(&path))])
            .await;
    }

    /// Drives straight backwards by `distance`.
    pub async fn backward(&mut self, distance: Length) {
        self.forward(-distance).await;
    }

    /// Turns in place by `angle`; positive is counter-clockwise.
    pub async fn turn(&mut self, angle: Angle) {
        let path = Turn::new(angle, &self.geometry);
        self.drive_owned(&path, &[Span::new(path.length())]).await;
    }

    /// Drives through the waypoints of `route`, given in the field frame,
    /// from the current pose.
    pub async fn follow(&mut self, route: &Route) {
        let path = RoutePath::new(self.pose, route, &self.geometry);
        let spans = path.spans(&self.profile);
        self.drive_owned(&path, &spans).await;
    }

    /// Releases both wheels' coils. The next move powers them again.
    pub fn disable(&mut self) {
        for wheel in &mut self.wheels {
            wheel.disable();
        }
    }

    /// Runs `path`, cut into `spans`, from rest to rest, with no commands.
    async fn drive_owned(&mut self, path: &impl Path<2>, spans: &[Span]) {
        self.drive(path, spans, None::<&CommandMutex<DriveCommand<P>>>)
            .await;
    }

    /// Runs `path`, cut into `spans`, from rest to rest, reacting to the
    /// events of `commands` between slices. Returns a goal that came while
    /// the move was being aborted, to run next.
    ///
    /// A move starts paused while the drivetrain is held, as a goal that came
    /// during an abort can be.
    async fn drive<Po: Policy>(
        &mut self,
        path: &impl Path<2>,
        spans: &[Span],
        commands: Option<&CommandMutex<DriveCommand<P>, Po>>,
    ) -> Option<(Seq, DriveCommand<P>)> {
        let mut trajectory = replan(&self.profile, spans, State::REST);
        let mut held = commands.is_some_and(|c| matches!(c.status(), Status::Held(_)));
        let mut aborted = false;
        let mut next = None;
        if held {
            trajectory.stop();
        }
        self.stepgen.rebase();
        let guard = HaltOnDrop(self);
        let this = &mut *guard.0;
        for wheel in &mut this.wheels {
            wheel.enable();
        }
        loop {
            let from = trajectory.state();
            let slices = || {
                (!trajectory.is_done()).then(|| {
                    let state = trajectory.advance(SLICE);
                    let axes = path.axes(state.s);
                    Slice {
                        state,
                        axes,
                        dt: SLICE,
                    }
                })
            };
            let (pose, counted, geometry) = (&mut this.pose, &mut this.counted, &this.geometry);
            let interrupt = async move {
                match commands {
                    Some(commands) => commands.next().await,
                    None => core::future::pending().await,
                }
            };
            let stopped = this
                .strategy
                .run(
                    &mut this.stepgen,
                    &mut this.wheels,
                    from,
                    slices,
                    |wheels| track(pose, counted, geometry, wheels),
                    interrupt,
                )
                .await;
            let (event, state) = match stopped {
                Stopped::Interrupted(event, state) => (event, state),
                Stopped::Done => {
                    let [left, right] = &mut this.wheels;
                    join(left.finish(), right.finish()).await;
                    match commands {
                        // Paused at rest along the path: wait for what comes next.
                        Some(commands) if held && !aborted => {
                            (commands.next().await, trajectory.state())
                        }
                        _ => break,
                    }
                }
            };
            // Holds are tracked through an abort too: the goal that replaces
            // the move starts from them.
            match event {
                Event::Pause => held = true,
                Event::Resume => held = false,
                Event::Abort => aborted = true,
                // Only after an abort: a goal replacing this move.
                Event::Run(seq, command) => next = Some((seq, command)),
            }
            // The strategy may have taken words back: plan again from where
            // the delivered ones end.
            trajectory = replan(&this.profile, spans, state);
            if held || aborted {
                trajectory.stop();
            }
        }
        core::mem::forget(guard);
        next
    }

    /// Adds the steps the wheels were given since the last update to the
    /// pose.
    fn track(&mut self) {
        track(
            &mut self.pose,
            &mut self.counted,
            &self.geometry,
            &self.wheels,
        );
    }
}

/// Adds the steps `wheels` were given since `counted` to `pose`.
fn track<D: StepperDriver>(
    pose: &mut Pose,
    counted: &mut [i32; 2],
    geometry: &Differential,
    wheels: &[Stepper<D>; 2],
) {
    let steps = wheels.each_ref().map(|wheel| wheel.steps());
    let [left, right] = [0, 1].map(|k| {
        let rotation = wheels[k].angle_of(steps[k] - counted[k]);
        geometry.wheel_distance(rotation)
    });
    *pose = geometry.odometry(*pose, left, right);
    *counted = steps;
}

/// The rest of `spans` from `state`, planned to end at rest.
fn replan<P: Profile>(profile: &P, spans: &[Span], state: State) -> Trajectory<P> {
    let rest = remaining(spans, state.s);
    let pieces = plan_speeds(profile, &rest, state.v, Speed::ZERO);
    Trajectory::new(profile.clone(), pieces, state)
}

/// The part of `spans` after `s`.
fn remaining(spans: &[Span], s: Length) -> Vec<Span, MAX_SPANS> {
    let mut rest = Vec::new();
    let mut start = Length::ZERO;
    for span in spans {
        let end = start + span.length;
        if end > s {
            let length = if start < s { end - s } else { span.length };
            // Never full: there are no more spans than `spans` has.
            let _ = rest.push(Span { length, ..*span });
        }
        start = end;
    }
    rest
}

/// What a commanded [`Drivetrain`] is told to do. `P` is its profile.
///
/// [`Writer`]s of a drivetrain's [`CommandMutex`] have a method for each
/// command, such as [`forward`](Writer::forward).
#[derive(Debug, Clone)]
// There is no heap to box the route in; it travels inside the command.
#[allow(clippy::large_enum_variant)]
pub enum DriveCommand<P> {
    /// A hold: decelerate along the path and pause, keeping the rest of the
    /// move.
    Stop,
    /// A release: continue the paused move.
    Start,
    /// Decelerate along the path and drop the move.
    Abort,
    /// Drive straight; negative is backwards.
    Forward(Length),
    /// Turn in place; positive is counter-clockwise.
    Turn(Angle),
    /// Drive through waypoints given in the field frame.
    Follow(Route),
    /// Declare the robot to be at this pose. Like every goal, it replaces a
    /// running move.
    SetPose(Pose),
    /// Move with this profile from the next move on. Like every goal, it
    /// replaces a running move.
    SetProfile(P),
}

impl<P> Command for DriveCommand<P> {
    fn class(&self) -> Class {
        match self {
            Self::Stop => Class::Hold,
            Self::Start => Class::Release,
            Self::Abort => Class::Abort,
            _ => Class::Goal,
        }
    }
}

impl<P, Po: Policy> Writer<'_, DriveCommand<P>, Po> {
    /// Drives straight by `distance`, negative backwards, and waits for the
    /// outcome.
    pub async fn forward(self, distance: Length) -> Outcome {
        self.call(DriveCommand::Forward(distance)).await
    }

    /// Drives straight backwards by `distance` and waits for the outcome.
    pub async fn backward(self, distance: Length) -> Outcome {
        self.forward(-distance).await
    }

    /// Turns in place by `angle`, positive counter-clockwise, and waits for
    /// the outcome.
    pub async fn turn(self, angle: Angle) -> Outcome {
        self.call(DriveCommand::Turn(angle)).await
    }

    /// Drives through the waypoints of `route` and waits for the outcome.
    pub async fn follow(self, route: Route) -> Outcome {
        self.call(DriveCommand::Follow(route)).await
    }

    /// Holds the drivetrain: it decelerates and pauses until released.
    pub fn stop(&self) {
        self.send(DriveCommand::Stop);
    }

    /// Releases this writer's hold.
    pub fn start(&self) {
        self.send(DriveCommand::Start);
    }

    /// Decelerates and drops the move.
    pub fn abort(&self) {
        self.send(DriveCommand::Abort);
    }
}

impl<D: StepperDriver, P: Profile, S: StepStrategy<2>> Commanded for Drivetrain<D, P, S> {
    type Command = DriveCommand<P>;
}

impl<D, P, S, Po> Service<&CommandMutex<DriveCommand<P>, Po>> for Drivetrain<D, P, S>
where
    D: StepperDriver,
    P: Profile,
    S: StepStrategy<2>,
    Po: Policy,
{
    async fn run(mut self, commands: &CommandMutex<DriveCommand<P>, Po>) -> ! {
        let mut next = None;
        loop {
            let (seq, command) = match next.take() {
                Some(goal) => goal,
                None => match commands.next().await {
                    Event::Run(seq, command) => (seq, command),
                    // Holds, releases and aborts mean nothing between moves.
                    _ => continue,
                },
            };
            next = match command {
                DriveCommand::Forward(distance) => {
                    let path = Line(distance);
                    let spans = [Span::new(Path::<2>::length(&path))];
                    self.drive(&path, &spans, Some(commands)).await
                }
                DriveCommand::Turn(angle) => {
                    let path = Turn::new(angle, &self.geometry);
                    self.drive(&path, &[Span::new(path.length())], Some(commands))
                        .await
                }
                DriveCommand::Follow(route) => {
                    let path = RoutePath::new(self.pose, &route, &self.geometry);
                    let spans = path.spans(&self.profile);
                    self.drive(&path, &spans, Some(commands)).await
                }
                DriveCommand::SetPose(pose) => {
                    self.set_pose(pose);
                    None
                }
                DriveCommand::SetProfile(profile) => {
                    self.set_profile(profile);
                    None
                }
                // Never goals.
                DriveCommand::Stop | DriveCommand::Start | DriveCommand::Abort => None,
            };
            // Does nothing for a move that was aborted meanwhile.
            commands.done(seq);
        }
    }
}

/// Halts both wheels when a move is dropped, and takes the steps they never
/// made off the pose.
struct HaltOnDrop<'a, D: StepperDriver, P: Profile, S: StepStrategy<2>>(
    &'a mut Drivetrain<D, P, S>,
);

impl<D: StepperDriver, P: Profile, S: StepStrategy<2>> Drop for HaltOnDrop<'_, D, P, S> {
    fn drop(&mut self) {
        for wheel in &mut self.0.wheels {
            wheel.halt();
        }
        self.0.track();
    }
}

#[capek_macros::block(at = crate::components, crate = crate)]
impl<D: StepperDriver, P: Profile> Drivetrain<D, P> {
    fn block<S: StepStrategy<2>>(
        left: Stepper<D>,
        right: Stepper<D>,
        geometry: Differential,
        profile: P,
        #[default(Realtime)] strategy: S,
    ) -> Drivetrain<D, P, S> {
        Drivetrain::new(left, right, geometry, profile).with_strategy(strategy)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::components::StepperConfig;
    use crate::driver::StepWord;
    use crate::mock::MockStepper;
    use crate::motion::profile::Trapezoid;
    use crate::motion::route::Waypoint;
    use crate::units::UnitExt;
    use embassy_futures::block_on;

    const WHEEL: StepperConfig = StepperConfig {
        steps_per_rev: 400,
        microsteps: 1,
        invert: false,
    };

    fn geometry() -> Differential {
        Differential::new(56.mm(), 159.mm())
    }

    fn profile() -> Trapezoid {
        Trapezoid {
            max_speed: 400.mm_per_s(),
            accel: 1200.mm_per_s2(),
        }
    }

    fn drivetrain() -> Drivetrain<MockStepper, Trapezoid> {
        let right = StepperConfig {
            invert: true,
            ..WHEEL
        };
        Drivetrain::new(
            Stepper::new(MockStepper::default(), WHEEL),
            Stepper::new(MockStepper::default(), right),
            geometry(),
            profile(),
        )
    }

    #[test]
    fn forward_moves_both_wheels_and_the_pose() {
        let mut drive = drivetrain();
        block_on(drive.forward(100.mm()));
        // 0.44 mm per step: 227 steps is the closest to 100 mm.
        assert_eq!(drive.wheels.each_ref().map(|w| w.steps()), [227, 227]);
        let pose = drive.pose();
        assert!((pose.x - 100.mm()).abs() < 0.3.mm(), "{pose:?}");
        assert_eq!(pose.heading, 0.deg());
        assert!(drive.wheels.iter().all(|w| w.position() != 0.deg()));
    }

    #[test]
    fn backward_and_turn() {
        let mut drive = drivetrain();
        block_on(drive.turn(90.deg()));
        block_on(drive.backward(100.mm()));
        let pose = drive.pose();
        assert!((pose.heading - 90.deg()).abs() < 0.3.deg(), "{pose:?}");
        assert!((pose.y + 100.mm()).abs() < 0.6.mm(), "{pose:?}");
        assert!(pose.x.abs() < 0.6.mm(), "{pose:?}");
    }

    #[test]
    fn follow_ends_at_the_last_waypoint() {
        let mut drive = drivetrain();
        drive.set_pose(Pose::new(100.mm(), 0.mm(), 0.deg()));
        let route = Route::from_slice(&[
            Waypoint::with_slope(400.mm(), 0.mm(), 0.deg()),
            Waypoint::with_slope(700.mm(), 300.mm(), 90.deg()),
            Waypoint::at(700.mm(), 600.mm()),
        ])
        .unwrap();
        block_on(drive.follow(&route));
        let pose = drive.pose();
        assert!((pose.x - 700.mm()).abs() < 2.mm(), "{pose:?}");
        assert!((pose.y - 600.mm()).abs() < 2.mm(), "{pose:?}");
        assert!((pose.heading - 90.deg()).abs() < 0.5.deg(), "{pose:?}");
    }

    /// Takes every word at once and counts its halts.
    struct CountsHalts(std::rc::Rc<core::cell::Cell<u32>>);

    impl StepperDriver for CountsHalts {
        const TICK_HZ: u32 = 1_000_000;
        fn set_enabled(&mut self, _on: bool) {}
        fn free(&mut self) -> usize {
            8
        }
        async fn push(&mut self, _words: &[StepWord]) {}
        async fn finish(&mut self) {}
        fn halt(&mut self) -> u32 {
            self.0.set(self.0.get() + 1);
            0
        }
        fn take_undelivered(&mut self) -> u32 {
            0
        }
    }

    #[test]
    fn dropping_a_move_halts_both_wheels() {
        let halts = std::rc::Rc::default();
        let wheel = || Stepper::new(CountsHalts(std::rc::Rc::clone(&halts)), WHEEL);
        let mut drive = Drivetrain::new(wheel(), wheel(), geometry(), profile());
        // The move yields after its first slice; dropping it there halts.
        assert!(embassy_futures::poll_once(drive.forward(100.mm())).is_pending());
        assert_eq!(halts.get(), 2);
        // A move that runs to its end halts nothing.
        block_on(drive.forward(100.mm()));
        assert_eq!(halts.get(), 2);
    }

    /// Takes every word at once and keeps the net steps it was given.
    struct Counts(std::rc::Rc<core::cell::Cell<i32>>);

    impl StepperDriver for Counts {
        const TICK_HZ: u32 = 1_000_000;
        fn set_enabled(&mut self, _on: bool) {}
        fn free(&mut self) -> usize {
            usize::MAX
        }
        async fn push(&mut self, words: &[StepWord]) {
            for w in words {
                self.0.set(self.0.get() + if w.forward() { 1 } else { -1 });
            }
        }
        async fn finish(&mut self) {}
        fn halt(&mut self) -> u32 {
            0
        }
        fn take_undelivered(&mut self) -> u32 {
            0
        }
    }

    type Steps = [std::rc::Rc<core::cell::Cell<i32>>; 2];

    fn counted() -> (Drivetrain<Counts, Trapezoid>, Steps) {
        let steps: Steps = Default::default();
        let wheel = |k: usize| Stepper::new(Counts(std::rc::Rc::clone(&steps[k])), WHEEL);
        let drive = Drivetrain::new(wheel(0), wheel(1), geometry(), profile());
        (drive, steps)
    }

    fn net(steps: &Steps) -> [i32; 2] {
        steps.each_ref().map(|s| s.get())
    }

    fn route() -> Route {
        Route::from_slice(&[
            Waypoint::with_slope(300.mm(), 0.mm(), 0.deg()),
            Waypoint::with_slope(600.mm(), 300.mm(), 90.deg()),
            Waypoint::at(600.mm(), 600.mm()),
        ])
        .unwrap()
    }

    /// Runs `drive` as a service next to `strategy` until the strategy ends.
    fn serve<T, S: StepStrategy<2>>(
        drive: Drivetrain<Counts, Trapezoid, S>,
        commands: &CommandMutex<DriveCommand<Trapezoid>>,
        strategy: impl core::future::Future<Output = T>,
    ) -> T {
        use embassy_futures::select::{Either, select};
        match block_on(select(drive.run(commands), strategy)) {
            Either::First(never) => never,
            Either::Second(out) => out,
        }
    }

    /// Lets a served drivetrain run `n` slices.
    async fn slices(n: usize) {
        for _ in 0..n {
            embassy_futures::yield_now().await;
        }
    }

    /// The wheel steps of the whole route, driven without a stop.
    fn whole_route() -> [i32; 2] {
        let (mut owned, steps) = counted();
        block_on(owned.follow(&route()));
        net(&steps)
    }

    #[test]
    fn a_hold_pauses_a_route_and_a_release_finishes_it() {
        use crate::command::WriterId;
        use crate::command::policy::PerWriterHold;
        use embassy_futures::join::join;

        let whole = whole_route();
        let (drive, steps) = counted();
        let commands = CommandMutex::new(PerWriterHold::new());
        let strategy = commands.writer(WriterId::new(0));
        let sensor = commands.writer(WriterId::new(1));
        let outcome = serve(drive, &commands, async {
            let (outcome, ()) = join(strategy.follow(route()), async {
                slices(300).await;
                sensor.stop();
                // Long enough to decelerate; then nothing moves.
                slices(1000).await;
                let paused = net(&steps);
                slices(100).await;
                assert_eq!(net(&steps), paused);
                assert_ne!(paused, whole);
                // The strategy cannot release the sensor's hold.
                strategy.start();
                slices(100).await;
                assert_eq!(net(&steps), paused);
                sensor.start();
            })
            .await;
            outcome
        });
        assert_eq!(outcome, Outcome::Completed);
        assert_eq!(net(&steps), whole);
    }

    #[test]
    fn a_hold_and_release_finish_a_route_with_buffered_steps() {
        use crate::command::WriterId;
        use crate::command::policy::PerWriterHold;
        use crate::motion::strategy::Buffered;
        use embassy_futures::join::join;

        let whole = whole_route();
        let (drive, steps) = counted();
        let drive = drive.with_strategy(Buffered::new(Duration::from_millis(20)));
        let commands = CommandMutex::new(PerWriterHold::new());
        let strategy = commands.writer(WriterId::new(0));
        let sensor = commands.writer(WriterId::new(1));
        // A buffered drivetrain yields once per batch of 10 slices.
        let (outcome, ()) = serve(drive, &commands, async {
            join(strategy.follow(route()), async {
                slices(30).await;
                sensor.stop();
                slices(100).await;
                let paused = net(&steps);
                slices(10).await;
                assert_eq!(net(&steps), paused);
                assert_ne!(paused, whole);
                sensor.start();
            })
            .await
        });
        assert_eq!(outcome, Outcome::Completed);
        assert_eq!(net(&steps), whole);
    }

    #[test]
    fn a_new_goal_replaces_a_move_after_it_stops() {
        use crate::command::WriterId;
        use crate::command::policy::PerWriterHold;
        use embassy_futures::join::join;

        let (drive, steps) = counted();
        let commands = CommandMutex::new(PerWriterHold::new());
        let strategy = commands.writer(WriterId::new(0));
        let outcomes = serve(drive, &commands, async {
            join(strategy.forward(1.m()), async {
                slices(300).await;
                strategy.forward(100.mm()).await
            })
            .await
        });
        assert_eq!(outcomes, (Outcome::Replaced, Outcome::Completed));
        // 1 m would be 2274 steps: the first move stopped short, then 227
        // steps of the second followed.
        let [left, right] = net(&steps);
        assert_eq!(left, right);
        assert!(227 < left && left < 2274, "{left}");
    }

    #[test]
    fn a_release_while_braking_still_finishes_the_route() {
        use crate::command::WriterId;
        use crate::command::policy::PerWriterHold;
        use embassy_futures::join::join;

        let whole = whole_route();
        let (drive, steps) = counted();
        let commands = CommandMutex::new(PerWriterHold::new());
        let strategy = commands.writer(WriterId::new(0));
        let sensor = commands.writer(WriterId::new(1));
        let (outcome, ()) = serve(drive, &commands, async {
            join(strategy.follow(route()), async {
                slices(300).await;
                sensor.stop();
                // Braking from 360 mm/s takes 300 ms: still moving.
                slices(50).await;
                sensor.start();
            })
            .await
        });
        assert_eq!(outcome, Outcome::Completed);
        assert_eq!(net(&steps), whole);
    }

    #[test]
    fn a_hold_while_braking_for_a_new_goal_keeps_it_waiting() {
        use crate::command::WriterId;
        use crate::command::policy::PerWriterHold;
        use embassy_futures::join::join;

        let (drive, steps) = counted();
        let commands = CommandMutex::new(PerWriterHold::new());
        let strategy = commands.writer(WriterId::new(0));
        let sensor = commands.writer(WriterId::new(1));
        let (first, (second, held)) = serve(drive, &commands, async {
            join(strategy.forward(1.m()), async {
                slices(300).await;
                // The new goal arrives first, then the hold while braking.
                join(strategy.forward(100.mm()), async {
                    slices(10).await;
                    sensor.stop();
                    // Long enough to stop and to have run the new goal.
                    slices(1000).await;
                    let held = net(&steps);
                    sensor.start();
                    held
                })
                .await
            })
            .await
        });
        assert_eq!((first, second), (Outcome::Replaced, Outcome::Completed));
        // The 100 mm, 227 or 228 steps by the carried remainder, came only
        // after the release.
        let moved = net(&steps)[0] - held[0];
        assert!((227..=228).contains(&moved), "{moved}");
    }
}
