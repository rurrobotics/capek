//! A differential drivetrain.
//!
//! # Examples
//!
//! Drive forward, turn left in place, and read the pose:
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

use crate::components::Stepper;
use crate::driver::StepperDriver;
use crate::motion::kinematics::{Differential, Pose};
use crate::motion::path::{Line, Path, Turn};
use crate::motion::planner::{Span, Trajectory, plan_speeds};
use crate::motion::profile::{Profile, State};
use crate::motion::route::{Route, RoutePath};
use crate::motion::stepgen::StepGen;
use crate::units::{Angle, Length, Speed};
use core::time::Duration;
use embassy_futures::join::join;

/// The time slice a drivetrain plans and feeds its wheels in.
const SLICE: Duration = Duration::from_millis(1);

/// Two stepper wheels on one axle, moved along paths with a profile.
///
/// Wheels are ordered `[left, right]`, and a wheel mounted mirrored is
/// inverted in its own [`StepperConfig`](crate::components::StepperConfig).
/// Each move plans its speeds with the profile and feeds the wheels slice by
/// slice. The pose is tracked from the steps the wheels are given.
///
/// Dropping a move's future halts both wheels at once, the hard stop, and
/// takes the steps that were never made off the pose.
///
/// See the [module documentation](self) for an example.
#[derive(Debug)]
pub struct Drivetrain<D: StepperDriver, P: Profile> {
    wheels: [Stepper<D>; 2],
    geometry: Differential,
    profile: P,
    stepgen: StepGen<2>,
    pose: Pose,
    /// Wheel steps already counted into the pose.
    counted: [i32; 2],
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
        profile.set_resolution(Length::mm(step[0].as_mm().min(step[1].as_mm())));
        Self {
            counted: wheels.each_ref().map(|wheel| wheel.steps()),
            wheels,
            geometry,
            profile,
            stepgen: StepGen::new(step, D::TICK_HZ),
            pose: Pose::ORIGIN,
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

    /// Drives straight by `distance`; negative is backwards.
    pub async fn forward(&mut self, distance: Length) {
        let path = Line(distance);
        self.drive(&path, &[Span::new(Path::<2>::length(&path))])
            .await;
    }

    /// Drives straight backwards by `distance`.
    pub async fn backward(&mut self, distance: Length) {
        self.forward(-distance).await;
    }

    /// Turns in place by `angle`; positive is counter-clockwise.
    pub async fn turn(&mut self, angle: Angle) {
        let path = Turn::new(angle, &self.geometry);
        self.drive(&path, &[Span::new(path.length())]).await;
    }

    /// Drives through the waypoints of `route`, given in the field frame,
    /// from the current pose.
    pub async fn follow(&mut self, route: &Route) {
        let path = RoutePath::new(self.pose, route, &self.geometry);
        let spans = path.spans(&self.profile);
        self.drive(&path, &spans).await;
    }

    /// Releases both wheels' coils. The next move powers them again.
    pub fn disable(&mut self) {
        for wheel in &mut self.wheels {
            wheel.disable();
        }
    }

    /// Runs `path`, cut into `spans`, from rest to rest.
    async fn drive(&mut self, path: &impl Path<2>, spans: &[Span]) {
        let pieces = plan_speeds(&self.profile, spans, Speed::ZERO, Speed::ZERO);
        let mut trajectory = Trajectory::new(self.profile.clone(), pieces, State::REST);
        self.stepgen.rebase();
        let guard = HaltOnDrop(self);
        let this = &mut *guard.0;
        for wheel in &mut this.wheels {
            wheel.enable();
        }
        while !trajectory.is_done() {
            let state = trajectory.advance(SLICE);
            this.stepgen
                .feed(&mut this.wheels, path.axes(state.s), SLICE)
                .await;
            this.track();
        }
        let [left, right] = &mut this.wheels;
        join(left.finish(), right.finish()).await;
        core::mem::forget(guard);
    }

    /// Adds the steps the wheels were given since the last update to the
    /// pose.
    fn track(&mut self) {
        let steps = self.wheels.each_ref().map(|wheel| wheel.steps());
        let [left, right] = [0, 1].map(|k| {
            let rotation = self.wheels[k].angle_of(steps[k] - self.counted[k]);
            self.geometry.wheel_distance(rotation)
        });
        self.pose = self.geometry.odometry(self.pose, left, right);
        self.counted = steps;
    }
}

/// Halts both wheels when a move is dropped, and takes the steps they never
/// made off the pose.
struct HaltOnDrop<'a, D: StepperDriver, P: Profile>(&'a mut Drivetrain<D, P>);

impl<D: StepperDriver, P: Profile> Drop for HaltOnDrop<'_, D, P> {
    fn drop(&mut self) {
        for wheel in &mut self.0.wheels {
            wheel.halt();
        }
        self.0.track();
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
}
