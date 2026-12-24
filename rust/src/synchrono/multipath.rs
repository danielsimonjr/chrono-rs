// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChMultiplePathSteeringController of SynChrono: a PID steering controller
//! with one Bezier path tracker per lane, which tracks the path of the
//! current lane and can switch lanes or take more paths at any time.
//!
//! The PID error is shared by all lanes, as in C++: switching lanes keeps the
//! integral and the last error, so the derivative sees the jump to the new
//! path. Z is vertical and vehicle-local X is forward. Lengths are in metres,
//! times in seconds.
//!
//! The compiled C++ `Reset` dereferences a null path (the base class is
//! built with `ChSteeringController(nullptr)` and resets its own tracker
//! before `OnReset` resets the per-lane ones), so every C++ reset, including
//! the one in the ChMultiPathFollowerACCDriver constructor, crashes.
//! [`MultiPathSteering::reset`] does the documented reset: the sentinel,
//! errors and every lane tracker.
use crate::{
    controller::SteeringSample,
    curve::BezierCurve,
    math::{Frame, Vec3},
};

/// ChMultiplePathSteeringController. Gains and the look-ahead distance start
/// at zero, as in C++.
#[derive(Debug, Clone)]
pub struct MultiPathSteering {
    paths: Vec<BezierCurve>,
    segments: Vec<usize>,
    lane: usize,
    lookahead: f64,
    gains: [f64; 3],
    rear: bool,
    last_error: f64,
    integral: f64,
    derivative: f64,
}

impl MultiPathSteering {
    /// `None` for no path or a lane outside the paths (C++ indexes the
    /// tracker list without a check).
    pub fn new(paths: Vec<BezierCurve>, lane: usize) -> Option<Self> {
        if lane >= paths.len() {
            return None;
        }
        Some(Self {
            segments: vec![0; paths.len()],
            paths,
            lane,
            lookahead: 0.,
            gains: [0.; 3],
            rear: false,
            last_error: 0.,
            integral: 0.,
            derivative: 0.,
        })
    }

    /// SetGains: proportional, integral and derivative gains. False and no
    /// change for a non-finite gain.
    pub fn set_gains(&mut self, kp: f64, ki: f64, kd: f64) -> bool {
        let ok = [kp, ki, kd].iter().all(|g| g.is_finite());
        if ok {
            self.gains = [kp, ki, kd];
        }
        ok
    }

    /// SetLookAheadDistance in metres (signed). False and no change when not finite.
    pub fn set_look_ahead_distance(&mut self, distance: f64) -> bool {
        let ok = distance.is_finite();
        if ok {
            self.lookahead = distance;
        }
        ok
    }

    /// SetRearSteering: negate the output.
    pub fn set_rear_steering(&mut self, rear: bool) {
        self.rear = rear;
    }

    /// changePath. False and no change for a lane outside the paths.
    pub fn change_path(&mut self, lane: usize) -> bool {
        let ok = lane < self.paths.len();
        if ok {
            self.lane = lane;
        }
        ok
    }

    /// addPath: the index of the new path. Its tracker starts on segment
    /// zero until the next reset, as in C++.
    pub fn add_path(&mut self, path: BezierCurve) -> usize {
        self.paths.push(path);
        self.segments.push(0);
        self.paths.len() - 1
    }

    /// GetPath.
    pub fn paths(&self) -> &[BezierCurve] {
        &self.paths
    }

    pub fn lane(&self) -> usize {
        self.lane
    }

    /// The tracked segment of each lane.
    pub fn tracked_segments(&self) -> &[usize] {
        &self.segments
    }

    /// The last error (m), its integral (m s) and derivative (m/s).
    pub fn errors(&self) -> [f64; 3] {
        [self.last_error, self.integral, self.derivative]
    }

    fn sentinel(&self, pose: Frame) -> Option<Vec3> {
        let norm = pose.rotation.norm();
        if !norm.is_finite() || norm < f64::MIN_POSITIVE {
            return None;
        }
        let p = pose.position + pose.rotation.normalized().rotate(Vec3::X * self.lookahead);
        p.is_finite().then_some(p)
    }

    /// Reset: clear the errors and seed every lane tracker from the sentinel.
    /// `None` and no change for an invalid pose.
    pub fn reset(&mut self, pose: Frame) -> Option<()> {
        let p = self.sentinel(pose)?;
        let segments = self
            .paths
            .iter()
            .map(|path| path.seed_segment(p))
            .collect::<Option<Vec<_>>>()?;
        self.segments = segments;
        self.last_error = 0.;
        self.integral = 0.;
        self.derivative = 0.;
        Some(())
    }

    /// Advance by a positive step in seconds: the steering value of the PID
    /// on the path of the current lane, before clamping (in `raw`) and
    /// clamped to [-1, 1] (in `steering`, as the driver applies it). `None`
    /// and no change for an invalid step, pose or overflow.
    pub fn advance(&mut self, pose: Frame, step: f64) -> Option<SteeringSample> {
        if !step.is_finite() || step <= 0. {
            return None;
        }
        let sentinel = self.sentinel(pose)?;
        let (hit, _) = self.paths[self.lane].track_segment(self.segments[self.lane], sentinel)?;
        let target = hit.position;
        let offset = target - sentinel;
        let side = (sentinel - pose.position).cross(target - pose.position).z;
        if !side.is_finite() {
            return None;
        }
        let error = if side == 0. {
            0.
        } else {
            crate::math::hypot(offset.x, offset.y).copysign(side)
        };
        let derivative = (error - self.last_error) / step;
        let integral = self.integral + (error + self.last_error) * step / 2.;
        let [kp, ki, kd] = self.gains;
        let raw = kp * error + ki * integral + kd * derivative;
        if !raw.is_finite() {
            return None;
        }
        let raw = if self.rear { -raw } else { raw };
        self.segments[self.lane] = hit.segment;
        self.last_error = error;
        self.integral = integral;
        self.derivative = derivative;
        Some(SteeringSample {
            sentinel,
            target,
            error,
            raw,
            steering: raw.clamp(-1., 1.),
        })
    }
}

/// ChMultiPathFollowerACCDriver: the adaptive speed controller of
/// ChPathFollowerACCDriver with a [MultiPathSteering] in place of the
/// one-path steering controller, so the vehicle can change lanes. Speeds
/// are in m/s, distances in metres and times in seconds.
///
/// The C++ constructor calls `Reset`, which crashes (see the module notes),
/// so no compiled driver exists to compare with; this driver does the
/// documented reset. The speed controller is
/// [driver::AdaptiveSpeedController](crate::driver::AdaptiveSpeedController)
/// with its documented distance scaling.
#[derive(Debug, Clone)]
pub struct MultiPathAccDriver {
    steering: MultiPathSteering,
    speed: crate::driver::AdaptiveSpeedController,
    path_name: String,
    target_speed: f64,
    time_gap: f64,
    min_distance: f64,
    distance: f64,
    throttle_threshold: f64,
    inputs: crate::driver::DriverInputs,
    /// Time of the data log of the speed controller in s: the sum of the
    /// advanced steps, which is the vehicle time of the C++ code when the
    /// driver advances with the system from t = 0.
    time: f64,
}

impl MultiPathAccDriver {
    /// The constructor: the controllers are reset at the vehicle reference
    /// frame, as `Create` does. `None` for a non-finite value, a time gap that
    /// is not positive, a path name that POV-Ray cannot declare or a frame
    /// the controllers refuse.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        steering: MultiPathSteering,
        speed: crate::driver::AdaptiveSpeedController,
        path_name: &str,
        target_speed: f64,
        time_gap: f64,
        min_distance: f64,
        distance: f64,
        reference: &crate::kinematics::MovingFrame,
    ) -> Option<Self> {
        let identifier = path_name
            .chars()
            .next()
            .is_some_and(|c| c.is_ascii_alphabetic() || c == '_')
            && path_name
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '_');
        if !identifier {
            return None;
        }
        let mut driver = Self {
            steering,
            speed,
            path_name: path_name.to_owned(),
            target_speed: 0.,
            time_gap: 1.,
            min_distance: 0.,
            distance: 0.,
            throttle_threshold: 0.2,
            time: 0.,
            inputs: Default::default(),
        };
        let ok = driver.set_desired_speed(target_speed)
            && driver.set_desired_following_time(time_gap)
            && driver.set_desired_following_min_distance(min_distance)
            && driver.set_current_distance(distance);
        (ok && driver.reset(reference).is_some()).then_some(driver)
    }

    /// SetDesiredSpeed. False and no change for a non-finite speed.
    pub fn set_desired_speed(&mut self, speed: f64) -> bool {
        speed.is_finite() && {
            self.target_speed = speed;
            true
        }
    }

    /// SetDesiredFollowingTime: a positive time gap.
    pub fn set_desired_following_time(&mut self, time_gap: f64) -> bool {
        (time_gap.is_finite() && time_gap > 0.) && {
            self.time_gap = time_gap;
            true
        }
    }

    /// SetDesiredFollowingMinDistance.
    pub fn set_desired_following_min_distance(&mut self, distance: f64) -> bool {
        distance.is_finite() && {
            self.min_distance = distance;
            true
        }
    }

    /// SetCurrentDistance: the distance to the vehicle ahead, set at each step.
    pub fn set_current_distance(&mut self, distance: f64) -> bool {
        distance.is_finite() && {
            self.distance = distance;
            true
        }
    }

    /// SetThreshholdThrottle: the throttle above which a slow-down reduces the
    /// throttle instead of braking (0.2 at first).
    pub fn set_threshold_throttle(&mut self, threshold: f64) -> bool {
        threshold.is_finite() && {
            self.throttle_threshold = threshold;
            true
        }
    }

    /// The desired speed, time gap, minimum distance, current distance and
    /// throttle threshold.
    pub fn settings(&self) -> [f64; 5] {
        [
            self.target_speed,
            self.time_gap,
            self.min_distance,
            self.distance,
            self.throttle_threshold,
        ]
    }

    /// GetSteeringController.
    pub fn steering_controller(&mut self) -> &mut MultiPathSteering {
        &mut self.steering
    }

    /// GetSpeedController.
    pub fn speed_controller(&mut self) -> &mut crate::driver::AdaptiveSpeedController {
        &mut self.speed
    }

    /// GetPath of the steering controller.
    pub fn paths(&self) -> &[BezierCurve] {
        self.steering.paths()
    }

    /// changePath.
    pub fn change_path(&mut self, lane: usize) -> bool {
        self.steering.change_path(lane)
    }

    /// addPath: the index of the new path.
    pub fn add_path(&mut self, path: BezierCurve) -> usize {
        self.steering.add_path(path)
    }

    /// Reset: both controllers at the vehicle reference frame. The inputs are
    /// kept. `None` and no change for a frame either controller refuses.
    pub fn reset(&mut self, reference: &crate::kinematics::MovingFrame) -> Option<()> {
        let (mut steering, mut speed) = (self.steering.clone(), self.speed.clone());
        speed.reset(reference)?;
        steering.reset(reference.frame)?;
        (self.steering, self.speed) = (steering, speed);
        Some(())
    }

    /// The steering, throttle and braking of the last `advance`.
    pub fn inputs(&self) -> crate::driver::DriverInputs {
        self.inputs
    }

    /// Advance by a positive step: the speed output, clamped to [-1, 1],
    /// gives the throttle when positive; when negative it lowers the
    /// throttle while the previous throttle is above the threshold and
    /// brakes otherwise. The steering is that of the steering controller,
    /// clamped. `None` and no change for a refused step or frame.
    pub fn advance(
        &mut self,
        reference: &crate::kinematics::MovingFrame,
        step: f64,
    ) -> Option<crate::driver::DriverInputs> {
        let (mut steering, mut speed) = (self.steering.clone(), self.speed.clone());
        let out = speed
            .advance(
                reference,
                self.target_speed,
                self.time_gap,
                self.min_distance,
                self.distance,
                self.time,
                step,
            )?
            .clamp(-1., 1.);
        let sample = steering.advance(reference.frame, step)?;
        let (throttle, brake) = if out > 0. {
            (out, 0.)
        } else if self.inputs.throttle > self.throttle_threshold {
            (1. + out, 0.)
        } else {
            (0., -out)
        };
        self.inputs = crate::driver::DriverInputs {
            steering: sample.steering,
            throttle,
            brake,
            clutch: 0.,
        };
        (self.steering, self.speed) = (steering, speed);
        self.time += step;
        Some(self.inputs)
    }

    /// ExportPathPovray: the POV-Ray include text of each path, declared with
    /// the path name, radius 0.04 m and colour (0.8, 0.5, 0). The C++ code
    /// writes every path to the same file name, so only the last one is
    /// kept: `compiled_quirks` gives that one text alone.
    pub fn export_path_povray(&self, compiled_quirks: bool) -> Option<Vec<String>> {
        let color = crate::color::Color::new(0.8, 0.5, 0.);
        let paths = self.steering.paths();
        let paths = if compiled_quirks {
            &paths[paths.len() - 1..]
        } else {
            paths
        };
        paths
            .iter()
            .map(|path| {
                crate::chrono_io::utils::write_curve_povray(path, &self.path_name, 0.04, color)
            })
            .collect()
    }
}
