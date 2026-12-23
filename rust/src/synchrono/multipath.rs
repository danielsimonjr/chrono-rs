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
