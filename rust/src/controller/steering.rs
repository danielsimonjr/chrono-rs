//! ChPathSteeringControllerPID with the ChBezierCurveTracker defaults.
//! Z is vertical and vehicle-local X is forward.
use crate::{
    curve::BezierCurve,
    math::{Frame, Vec3},
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteeringSample {
    pub sentinel: Vec3,
    pub target: Vec3,
    /// Signed horizontal tracking error in metres.
    pub error: f64,
    /// PID output including the rear-steering sign.
    pub raw: f64,
    /// Driver command saturated to `[-1,1]`, before any startup ramp.
    pub steering: f64,
}

/// Standalone steering loop. The path search follows at most one adjacent
/// segment per update. Reset when teleporting to a distant part of the path.
#[derive(Debug, Clone)]
pub struct PathSteering {
    path: BezierCurve,
    lookahead: f64,
    gains: [f64; 3],
    rear: bool,
    segment: usize,
    last_error: f64,
    integral: f64,
}

impl PathSteering {
    /// Pass a signed lookahead in metres and gains in P, I, D order.
    /// As in Chrono the tracker starts on segment zero until reset.
    pub fn new(path: BezierCurve, lookahead: f64, gains: [f64; 3], rear: bool) -> Option<Self> {
        if !lookahead.is_finite() || !gains.into_iter().all(f64::is_finite) {
            return None;
        }
        Some(Self {
            path,
            lookahead,
            gains,
            rear,
            segment: 0,
            last_error: 0.,
            integral: 0.,
        })
    }

    /// Read `Gains` (`Kp`, `Ki`, `Kd`) and `Lookahead Distance`, as the file
    /// constructor of `ChPathSteeringControllerPID` does.
    pub fn from_json(text: &str, path: BezierCurve, rear: bool) -> Option<Self> {
        let root = crate::vehicle_json::Object::parse_tabulated(text)?;
        let g = root.object("Gains")?;
        Self::new(
            path,
            root.number("Lookahead Distance")?,
            [g.number("Kp")?, g.number("Ki")?, g.number("Kd")?],
            rear,
        )
    }

    /// Zero-based search interval. It starts at zero, reset seeds it from
    /// the nearest knot and each successful advance selects the target interval.
    pub fn path(&self) -> &BezierCurve {
        &self.path
    }

    /// `SetGains` in P, I, D order. Non-finite gains are rejected.
    pub fn set_gains(&mut self, kp: f64, ki: f64, kd: f64) -> bool {
        let gains = [kp, ki, kd];
        let valid = gains.into_iter().all(f64::is_finite);
        if valid {
            self.gains = gains;
        }
        valid
    }

    /// `SetLookAheadDistance` in metres (signed).
    pub fn set_look_ahead_distance(&mut self, distance: f64) -> bool {
        if distance.is_finite() {
            self.lookahead = distance;
        }
        distance.is_finite()
    }

    pub fn tracked_segment(&self) -> usize {
        self.segment
    }

    fn sentinel(&self, pose: Frame) -> Option<Vec3> {
        let norm = pose.rotation.norm();
        if !norm.is_finite() || norm < f64::MIN_POSITIVE {
            return None;
        }
        let p = pose.position + pose.rotation.normalized().rotate(Vec3::X * self.lookahead);
        p.is_finite().then_some(p)
    }

    /// Clear the integrator and error history. Seed the tracker at the
    /// nearest knot, moving left when the sentinel lies between knots.
    pub fn reset(&mut self, pose: Frame) -> Option<()> {
        let p = self.sentinel(pose)?;
        self.segment = self.path.seed_segment(p)?;
        self.last_error = 0.;
        self.integral = 0.;
        Some(())
    }

    /// One positive step in seconds. Invalid or overflowing updates leave
    /// the controller and current tracked segment unchanged.
    pub fn advance(&mut self, pose: Frame, dt: f64) -> Option<SteeringSample> {
        if !dt.is_finite() || dt <= 0. {
            return None;
        }
        let sentinel = self.sentinel(pose)?;
        let (hit, _) = self.path.track_segment(self.segment, sentinel)?;
        let (segment, target) = (hit.segment, hit.position);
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
        let derivative = (error - self.last_error) / dt;
        let integral = self.integral + (error + self.last_error) * dt * 0.5;
        let [kp, ki, kd] = self.gains;
        let raw = kp * error + ki * integral + kd * derivative;
        if !raw.is_finite() {
            return None;
        }
        let raw = if self.rear { -raw } else { raw };
        self.segment = segment;
        self.last_error = error;
        self.integral = integral;
        Some(SteeringSample {
            sentinel,
            target,
            error,
            raw,
            steering: raw.clamp(-1., 1.),
        })
    }
}
