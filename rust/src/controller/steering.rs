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

const TOL: f64 = 1e-5;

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

    /// Zero-based search interval. It starts at zero, reset seeds it from
    /// the nearest knot and each successful advance selects the target interval.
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
        let n = self.path.segment_count();
        let knot = |i: usize| {
            if i == n {
                self.path.segment_points(n - 1)[3]
            } else {
                self.path.segment_points(i)[0]
            }
        };
        let mut best = f64::INFINITY;
        let mut segment = 0;
        for i in 0..=n {
            let d = (knot(i) - p).norm_squared();
            if !d.is_finite() {
                return None;
            }
            if d < best {
                best = d;
                segment = i;
            }
        }
        if segment == n || (segment > 0 && (knot(segment) - p).dot(knot(segment - 1) - p) < 0.) {
            segment -= 1;
        }
        self.segment = segment;
        self.last_error = 0.;
        self.integral = 0.;
        Some(())
    }

    // Chrono brackets with 20 samples, then compares distances on both
    // sides of each midpoint. Its final parameter and endpoint handling
    // differ from the analytic refinement in BezierCurve::track_from.
    fn project(&self, i: usize, p: Vec3) -> Option<(f64, Vec3)> {
        let [a, b, c, d] = self.path.segment_points(i);
        let eval = |t: f64| {
            let u = 1. - t;
            let (u2, t2) = (u * u, t * t);
            a * (u * u2) + b * (3. * t * u2) + c * (3. * t2 * u) + d * (t * t2)
        };
        let dist = |t: f64| {
            let r = (eval(t) - p).norm_squared();
            r.is_finite().then_some(r)
        };
        let mut best = f64::INFINITY;
        let mut j = 0;
        for k in 0..=20 {
            let r = dist(f64::from(k) * 0.05)?;
            if r < best {
                best = r;
                j = k;
            }
        }
        let mut lo = (f64::from(j - 1) * 0.05).max(0.);
        let mut hi = (f64::from(j + 1) * 0.05).min(1.);
        let mut t = 0.;
        while hi - lo > TOL {
            t = (lo + hi) * 0.5;
            if dist(t - TOL)? < dist(t + TOL)? {
                hi = t;
            } else {
                lo = t;
            }
        }
        Some((t, eval(t)))
    }

    fn closest(&self, p: Vec3) -> Option<(usize, Vec3)> {
        let i = self.segment;
        let (t, target) = self.project(i, p)?;
        let n = self.path.segment_count();
        let adjacent = if t < TOL && (i > 0 || self.path.is_closed()) {
            (i + n - 1) % n
        } else if t > 1. - TOL && (i + 1 < n || self.path.is_closed()) {
            (i + 1) % n
        } else {
            return Some((i, target));
        };
        let (_, other) = self.project(adjacent, p)?;
        if (other - p).norm_squared() < (target - p).norm_squared() {
            Some((adjacent, other))
        } else {
            Some((i, target))
        }
    }

    /// One positive step in seconds. Invalid or overflowing updates leave
    /// the controller and current tracked segment unchanged.
    pub fn advance(&mut self, pose: Frame, dt: f64) -> Option<SteeringSample> {
        if !dt.is_finite() || dt <= 0. {
            return None;
        }
        let sentinel = self.sentinel(pose)?;
        let (segment, target) = self.closest(sentinel)?;
        let offset = target - sentinel;
        let side = (sentinel - pose.position).cross(target - pose.position).z;
        if !side.is_finite() {
            return None;
        }
        let error = if side == 0. {
            0.
        } else {
            offset.x.hypot(offset.y).copysign(side)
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
