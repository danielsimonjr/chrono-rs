// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Chrono vehicle inputs and path following, ported from
//! `src/chrono_vehicle/driver/{ChDataDriver,ChPathFollowerDriver}.cpp` and
//! `src/chrono_vehicle/utils/{ChSpeedController,ChSteeringController}.cpp`.

use crate::{
    controller::{PathSteering, SteeringController, SteeringSample},
    curve::BezierCurve,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};

mod acc;
mod ai;
mod human;
pub use acc::{AccDriver, AdaptiveSpeedController};
pub use ai::AiDriver;
pub use human::{HumanDriver, HumanOutput};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriverInputs {
    /// Normalized steering between -1 and 1, positive to the left.
    pub steering: f64,
    pub throttle: f64,
    pub brake: f64,
    pub clutch: f64,
}

impl DriverInputs {
    fn valid(self) -> bool {
        (-1.0..=1.0).contains(&self.steering)
            && [self.throttle, self.brake, self.clutch]
                .into_iter()
                .all(|v| (0.0..=1.0).contains(&v))
    }
}

/// Time series of normalized driver commands. Values outside the recorded
/// interval are held at the nearest endpoint.
#[derive(Clone, Debug)]
pub struct DataDriver {
    samples: Vec<(f64, DriverInputs)>,
}

impl DataDriver {
    /// Sort the data by time, keeping the given order of rows with equal
    /// times, which form a step. Rejects empty sets and invalid inputs.
    pub fn new(mut samples: Vec<(f64, DriverInputs)>) -> Option<Self> {
        if samples.is_empty() || samples.iter().any(|(t, u)| !t.is_finite() || !u.valid()) {
            return None;
        }
        samples.sort_by(|a, b| a.0.total_cmp(&b.0));
        Some(Self { samples })
    }

    /// Read whitespace-separated time, steering, throttle, brake and optional clutch.
    pub fn parse(text: &str) -> Option<Self> {
        let mut samples = Vec::new();
        for line in text.lines().filter(|line| !line.trim().is_empty()) {
            let mut words = line.split_whitespace();
            let time = words.next()?.parse().ok()?;
            let controls = DriverInputs {
                steering: words.next()?.parse().ok()?,
                throttle: words.next()?.parse().ok()?,
                brake: words.next()?.parse().ok()?,
                clutch: words.next().unwrap_or("0").parse().ok()?,
            };
            if words.next().is_some() {
                return None;
            }
            samples.push((time, controls));
        }
        Self::new(samples)
    }

    /// ChDataDriver::Synchronize: hold the end rows, otherwise interpolate
    /// toward the first row at or after `time` (std::lower_bound), so a
    /// repeated time reads the row before the step.
    pub fn sample(&self, time: f64) -> Option<DriverInputs> {
        if !time.is_finite() {
            return None;
        }
        let (first, last) = (self.samples.first()?, self.samples.last()?);
        if time <= first.0 {
            return Some(first.1);
        }
        if time >= last.0 {
            return Some(last.1);
        }
        let i = self.samples.partition_point(|&(t, _)| t < time);
        let (t0, a) = self.samples[i - 1];
        let (t1, b) = self.samples[i];
        let fraction = (time - t0) / (t1 - t0);
        let lerp = |x: f64, y: f64| x + fraction * (y - x);
        Some(DriverInputs {
            steering: lerp(a.steering, b.steering),
            throttle: lerp(a.throttle, b.throttle),
            brake: lerp(a.brake, b.brake),
            clutch: lerp(a.clutch, b.clutch),
        })
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Pid {
    previous: f64,
    integral: f64,
}

impl Pid {
    // Backward difference and trapezoidal integration as in both Chrono controllers.
    fn advance(&mut self, error: f64, dt: f64, [kp, ki, kd]: [f64; 3]) -> Option<f64> {
        let derivative = (error - self.previous) / dt;
        self.integral += (error + self.previous) * dt * 0.5;
        self.previous = error;
        let output = kp * error + ki * self.integral + kd * derivative;
        output.is_finite().then(|| output.clamp(-1., 1.))
    }
}

/// Planar ChPathFollowerDriver: a [ClosedLoopDriver] with
/// ChPathSteeringControllerPID and ChSpeedControllerPID, driven from a
/// position, a yaw angle and a forward speed. The elapsed time starts at zero
/// and the path tracker is seeded from the first pose, as the C++ constructor
/// seeds it from the vehicle reference frame.
#[derive(Clone, Debug)]
pub struct PathFollower {
    driver: Box<ClosedLoopDriver>,
    time: f64,
    seeded: bool,
}

impl PathFollower {
    /// Gains are [Kp, Ki, Kd]. The generic vehicle files use a 5 m lookahead
    /// with [0.5, 0, 0] for steering and [0.4, 0, 0] for speed.
    pub fn new(
        path: BezierCurve,
        target_speed: f64,
        lookahead: f64,
        steering_gains: [f64; 3],
        speed_gains: [f64; 3],
    ) -> Option<Self> {
        if !lookahead.is_finite() || lookahead <= 0. {
            return None;
        }
        let steering = PathSteering::new(path, lookahead, steering_gains, false)?;
        Some(Self {
            driver: Box::new(ClosedLoopDriver::new(
                steering,
                target_speed,
                speed_gains,
                0.,
                0.,
            )?),
            time: 0.,
            seeded: false,
        })
    }

    /// Clear PID history, the pedal state and path tracking, and restart
    /// elapsed time at zero. The next pose reseeds the tracker.
    pub fn reset(&mut self) {
        self.driver.throttle = 0.;
        self.driver.speed = Pid::default();
        self.time = 0.;
        self.seeded = false;
    }

    pub fn set_target_speed(&mut self, speed: f64) -> bool {
        self.driver.set_target_speed(speed)
    }

    /// Initial full-brake interval followed by a linear throttle and steering ramp.
    /// Both durations are in seconds and default to zero.
    pub fn set_startup(&mut self, hold: f64, ramp: f64) -> bool {
        if !hold.is_finite()
            || !ramp.is_finite()
            || hold < 0.
            || ramp < 0.
            || !(hold + ramp).is_finite()
        {
            return false;
        }
        self.driver.hold = hold;
        self.driver.ramp = ramp;
        true
    }

    /// Advance by dt seconds. Yaw is measured counterclockwise from +X in
    /// radians and forward speed in m/s. Invalid steps leave history unchanged.
    pub fn advance(
        &mut self,
        position: Vec3,
        yaw: f64,
        forward_speed: f64,
        dt: f64,
    ) -> Option<DriverInputs> {
        if !position.is_finite()
            || !yaw.is_finite()
            || !forward_speed.is_finite()
            || dt <= 0.
            || !(self.time + dt).is_finite()
        {
            return None;
        }
        let frame = Frame::new(position, Quat::from_axis_angle(Vec3::Z, yaw));
        let (sin, cos) = yaw.sin_cos();
        let reference = MovingFrame {
            velocity: Vec3::new(cos, sin, 0.) * forward_speed,
            ..MovingFrame::from(frame)
        };
        let mut driver = self.driver.clone();
        if !self.seeded {
            driver.reset(frame)?;
        }
        let feedback = driver.control(reference, forward_speed, self.time, dt)?;
        self.driver = driver;
        self.time += dt;
        self.seeded = true;
        Some(feedback.inputs)
    }
}

fn startup(time: f64, hold: f64, ramp: f64) -> f64 {
    if ramp > 0. {
        ((time - hold) / ramp).min(1.)
    } else {
        1.
    }
}

fn pedals(
    target_speed: f64,
    previous_throttle: f64,
    speed: f64,
    steering: f64,
    alpha: f64,
    threshold: f64,
) -> DriverInputs {
    // ChClosedLoopDriver first reduces throttle when the previous command
    // exceeded the threshold, 0.2 by default. Only the next low-throttle step
    // can engage the brakes.
    let (throttle, brake) = if target_speed * speed > 0. {
        (speed.abs(), 0.)
    } else if previous_throttle > threshold {
        (1.0 - speed.abs(), 0.)
    } else {
        (0., speed.abs())
    };
    DriverInputs {
        steering: steering * alpha,
        throttle: throttle * alpha,
        brake,
        clutch: 0.,
    }
}

/// Feedback computed from the incoming chassis reference frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriverFeedback {
    pub inputs: DriverInputs,
    /// Velocity of the reference point along the vehicle's local +X (m/s).
    pub forward_speed: f64,
    /// Pre-ramp steering diagnostics, absent during the initial brake hold.
    pub tracking: Option<SteeringSample>,
}

/// Full-frame ChClosedLoopDriver with ChSpeedControllerPID and any one of the
/// path steering controllers (PID, XT, SR, Stanley or pure pursuit). The
/// caller supplies absolute simulation
/// time and a moving chassis reference frame, e.g. via
/// [crate::chassis::Chassis::reference_moving_frame]. Keep the controller
/// alongside the simulation when restoring a vehicle checkpoint.
#[derive(Clone, Debug)]
pub struct ClosedLoopDriver {
    steering: SteeringController,
    speed: Pid,
    speed_gains: [f64; 3],
    target_speed: f64,
    throttle: f64,
    hold: f64,
    throttle_threshold: f64,
    ramp: f64,
}

impl ClosedLoopDriver {
    /// Specify target speed in m/s, P/I/D gains and hold/ramp times in seconds.
    pub fn new(
        steering: impl Into<SteeringController>,
        target_speed: f64,
        speed_gains: [f64; 3],
        hold: f64,
        ramp: f64,
    ) -> Option<Self> {
        if !target_speed.is_finite()
            || !speed_gains.into_iter().all(f64::is_finite)
            || hold < 0.
            || ramp < 0.
            || !(hold + ramp).is_finite()
        {
            return None;
        }
        Some(Self {
            steering: steering.into(),
            speed: Pid::default(),
            speed_gains,
            target_speed,
            throttle: 0.,
            hold,
            throttle_threshold: 0.2,
            ramp,
        })
    }

    /// Throttle above which a slow-down reduces the throttle rather than braking.
    pub fn set_throttle_threshold(&mut self, threshold: f64) -> bool {
        if !threshold.is_finite() {
            return false;
        }
        self.throttle_threshold = threshold;
        true
    }

    pub fn set_target_speed(&mut self, target_speed: f64) -> bool {
        if !target_speed.is_finite() {
            return false;
        }
        self.target_speed = target_speed;
        true
    }

    /// Reseed the path tracker and both PID histories. Chrono retains the
    /// previous pedal command and uses the vehicle clock for startup timing.
    pub fn reset(&mut self, reference: Frame) -> Option<()> {
        if (reference.rotation.norm() - 1.).abs() > 1e-9 {
            return None;
        }
        self.steering.reset(reference)?;
        self.speed = Pid::default();
        Some(())
    }

    /// Evaluate one control step. Use the reference-origin velocity in world
    /// axes, including rotation about the center of mass. Rejected samples
    /// leave both control loops unchanged.
    pub fn advance(
        &mut self,
        reference: MovingFrame,
        time: f64,
        dt: f64,
    ) -> Option<DriverFeedback> {
        let q = reference.frame.rotation;
        if !reference.is_finite()
            || (q.norm() - 1.).abs() > 1e-9
            || time < 0.
            || dt <= 0.
            || !(time + dt).is_finite()
        {
            return None;
        }
        let forward_speed = reference.velocity.dot(q.normalized().rotate(Vec3::X));
        if !forward_speed.is_finite() {
            return None;
        }
        self.control(reference, forward_speed, time, dt)
    }

    // ChClosedLoopDriver::Advance after the speed measurement.
    fn control(
        &mut self,
        reference: MovingFrame,
        forward_speed: f64,
        time: f64,
        dt: f64,
    ) -> Option<DriverFeedback> {
        if time < self.hold {
            self.throttle = 0.;
            return Some(DriverFeedback {
                forward_speed,
                inputs: DriverInputs {
                    brake: 1.,
                    ..DriverInputs::default()
                },
                tracking: None,
            });
        }
        let mut speed = self.speed;
        let command = speed.advance(self.target_speed - forward_speed, dt, self.speed_gains)?;
        let tracking = self.steering.advance(reference, time, dt)?;
        let inputs = pedals(
            self.target_speed,
            self.throttle,
            command,
            tracking.steering,
            startup(time, self.hold, self.ramp),
            self.throttle_threshold,
        );
        self.speed = speed;
        self.throttle = inputs.throttle;
        Some(DriverFeedback {
            inputs,
            forward_speed,
            tracking: Some(tracking),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn path() -> BezierCurve {
        BezierCurve::new(vec![-Vec3::X * 50., Vec3::X * 50.], false).unwrap()
    }

    fn follower() -> PathFollower {
        PathFollower::new(path(), 10., 5., [0.5, 0., 0.], [0.4, 0., 0.]).unwrap()
    }

    // The full-frame driver that control-drivers.csv replays against
    // ChPathFollowerDriver, with the same path and gains.
    fn closed_loop() -> ClosedLoopDriver {
        let steering = PathSteering::new(path(), 5., [0.5, 0., 0.], false).unwrap();
        ClosedLoopDriver::new(steering, 10., [0.4, 0., 0.], 0., 0.).unwrap()
    }

    fn reference_step(
        driver: &mut ClosedLoopDriver,
        position: Vec3,
        speed: f64,
        time: f64,
        dt: f64,
        reset: bool,
    ) -> DriverInputs {
        let frame = Frame::new(position, Quat::IDENTITY);
        if reset {
            driver.reset(frame).unwrap();
        }
        let moving = MovingFrame {
            velocity: Vec3::X * speed,
            ..MovingFrame::from(frame)
        };
        driver.advance(moving, time, dt).unwrap().inputs
    }

    #[test]
    fn error_beyond_the_open_end_includes_the_along_track_distance() {
        // ChPathSteeringControllerPID::OnAdvance: sentinel (56, 0.001), target
        // at the end knot (50, 0), error -hypot(6, 0.001), Kp 0.5, clamped.
        let mut d = follower();
        let command = d.advance(Vec3::new(51., 0.001, 0.), 0., 6., 0.01).unwrap();
        assert_eq!(command.steering, -1.);
        // ChPathSteeringControllerPID with Kp 0.1, reset and advanced at the
        // same pose. Its bisection stops at x = 49.9993896484375.
        let mut d = PathFollower::new(path(), 10., 5., [0.1, 0., 0.], [0.4, 0., 0.]).unwrap();
        let command = d.advance(Vec3::new(51., 0.001, 0.), 0., 6., 0.01).unwrap();
        assert!((command.steering + 0.600_061_043_488_735_7).abs() < 1e-11);
    }

    #[test]
    fn recorded_maneuver() {
        let data = DataDriver::parse(include_str!(
            "../../data/vehicle/generic/driver/Sample_Maneuver.txt"
        ))
        .unwrap();
        assert_eq!(data.sample(-1.).unwrap(), DriverInputs::default());
        assert_eq!(
            data.sample(4.).unwrap(),
            DriverInputs {
                steering: 0.25,
                throttle: 0.45,
                ..DriverInputs::default()
            }
        );
        assert_eq!(data.sample(10.).unwrap().brake, 1.);
    }

    #[test]
    fn unsorted_times_and_optional_clutch() {
        let data = DataDriver::parse("2 1 0 1 1\n\n0 -1 1 0").unwrap();
        assert_eq!(
            data.sample(1.).unwrap(),
            DriverInputs {
                steering: 0.,
                throttle: 0.5,
                brake: 0.5,
                clutch: 0.5
            }
        );
        assert!(DataDriver::parse("0 0 0 0\n0 1 1 0\n0 0 1 1").is_some());
        assert!(DataDriver::parse("0 0 NaN 1").is_none());
        assert!(DataDriver::parse("").is_none());
    }

    #[test]
    fn repeated_times_are_steps_as_in_cpp() {
        // ChDataDriver (sorted) on these rows, read after Synchronize(t):
        // steering, throttle and braking.
        let data = DataDriver::parse("0 0 0.1 0\n1 0 0.3 0\n1 0.5 1 0\n2 0 0 0.7").unwrap();
        for (t, expected) in [
            (-1., [0., 0.1, 0.]),
            (0., [0., 0.1, 0.]),
            (0.5, [0., 0.2, 0.]),
            (1., [0., 0.3, 0.]),
            (1.5, [0.25, 0.5, 0.35]),
            (2., [0., 0., 0.7]),
            (3., [0., 0., 0.7]),
        ] {
            let u = data.sample(t).unwrap();
            assert_eq!([u.steering, u.throttle, u.brake], expected, "{t}");
        }
    }

    #[test]
    fn pid_uses_backward_differences_and_trapezoids() {
        let mut pid = Pid::default();
        let gains = [0.1, 0.2, 0.05];
        let first = pid.advance(1., 0.5, gains).unwrap();
        let second = pid.advance(0.5, 0.5, gains).unwrap();
        assert!((first - 0.25).abs() < 1e-14);
        assert!((second - 0.125).abs() < 1e-14);
    }

    #[test]
    fn left_positive_and_throttle_brake_transition() {
        let mut driver = follower();
        let mut reference = closed_loop();
        let u = driver.advance(-Vec3::Y, 0., 5., 0.1).unwrap();
        assert_eq!(
            u,
            reference_step(&mut reference, -Vec3::Y, 5., 0., 0.1, true)
        );
        // Chrono's bisection stops within 1e-5 of the foot of the perpendicular.
        assert!((u.steering - 0.5).abs() < 1e-6 && u.steering > 0.5);
        assert_eq!((u.throttle, u.brake), (1., 0.));
        let u = driver.advance(Vec3::Y, 0., 13., 0.1).unwrap();
        assert_eq!(
            u,
            reference_step(&mut reference, Vec3::Y, 13., 0.1, 0.1, false)
        );
        assert!((u.steering + 0.5).abs() < 1e-6 && u.steering < -0.5);
        assert_eq!((u.throttle, u.brake), (0., 0.));
        let u = driver
            .advance(Vec3::ZERO, std::f64::consts::FRAC_PI_4, 13., 0.1)
            .unwrap();
        assert_eq!((u.steering, u.throttle, u.brake), (-1., 0., 1.));
        // Straight beyond the path end has zero signed steering error.
        assert_eq!(
            driver
                .advance(Vec3::X * 60., 0., 10., 0.1)
                .unwrap()
                .steering,
            0.
        );
    }

    #[test]
    fn startup_reset_and_invalid_step_rollback() {
        let mut driver = follower();
        assert!(driver.set_startup(0.5, 1.));
        let step = |d: &mut PathFollower| d.advance(-Vec3::Y, 0., 0., 0.5).unwrap();
        assert_eq!(step(&mut driver).brake, 1.);
        assert_eq!(step(&mut driver).throttle, 0.);
        let mut checkpoint = driver.clone();
        assert!(driver.advance(Vec3::ZERO, 0., f64::NAN, 0.5).is_none());
        let half = step(&mut driver);
        assert_eq!(half, step(&mut checkpoint));
        assert_eq!(half.throttle, 0.5);
        let mut reference = closed_loop();
        reference.hold = 0.5;
        reference.ramp = 1.;
        reference_step(&mut reference, -Vec3::Y, 0., 0., 0.5, true);
        reference_step(&mut reference, -Vec3::Y, 0., 0.5, 0.5, false);
        assert_eq!(
            half,
            reference_step(&mut reference, -Vec3::Y, 0., 1., 0.5, false)
        );
        assert_eq!(step(&mut driver).throttle, 1.);
        driver.reset();
        assert_eq!(step(&mut driver).brake, 1.);
    }
}
