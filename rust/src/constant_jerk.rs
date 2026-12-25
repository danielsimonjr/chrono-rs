//! Seven-phase scalar motion from Chrono's ChFunctionConstJerk.
use crate::functions::Sample;

/// Acceleration, cruise and deceleration with piecewise constant jerk.
/// Positive limits refer to the direction of travel. Samples use world signs.
/// The default is the zero profile of ChFunctionConstJerk(): every value 0.
#[derive(Clone, Copy, Debug)]
pub struct ConstantJerk {
    sign: f64,
    boundary: [f64; 4],
    times: [f64; 6],
    limits: [f64; 3],
    reached: [f64; 3],
}

impl Default for ConstantJerk {
    fn default() -> Self {
        Self {
            sign: 1.,
            boundary: [0.; 4],
            times: [0.; 6],
            limits: [0.; 3],
            reached: [0.; 3],
        }
    }
}

impl ConstantJerk {
    pub fn function_type(&self) -> crate::function_law::FunctionType {
        crate::function_law::FunctionType::ConstJerk
    }

    /// GetDisplacement: `|q1 - q0|`, the travel in the direction of motion.
    pub fn displacement(&self) -> f64 {
        self.boundary[1] - self.boundary[0]
    }

    /// GetBoundaryConditions: q0, q1, v0 and v1 times the travel sign, as
    /// the C++ class stores them.
    pub fn boundary_conditions(&self) -> [f64; 4] {
        self.boundary
    }
    /// Symmetric profile with prescribed total, acceleration and jerk times.
    /// Requires `0 < 2*tj <= ta <= duration/2`. Chrono computes peak speed
    /// from displacement alone here, so nonzero endpoint velocities can
    /// cause discontinuities. Use [Self::limited] for continuous motion.
    pub fn prescribed(
        q0: f64,
        q1: f64,
        v0: f64,
        v1: f64,
        duration: f64,
        ta: f64,
        tj: f64,
    ) -> Option<Self> {
        if !(tj > 0. && 2. * tj <= ta && 2. * ta <= duration) {
            return None;
        }
        let sign = if q1 > q0 { 1. } else { -1. };
        let speed = (q1 - q0).abs() / (duration - ta);
        let acceleration = speed / (ta - tj);
        let jerk = acceleration / tj;
        Self {
            sign,
            boundary: [q0, q1, v0, v1].map(|v| sign * v),
            times: [duration, ta, duration - ta - ta, ta, tj, tj],
            limits: [speed, acceleration, jerk],
            reached: [speed, acceleration, -acceleration],
        }
        .checked()
    }

    /// Plan a motion under positive speed, acceleration and jerk limits.
    /// Returns None for infeasible inputs or overlapping jerk phases, where
    /// Chrono's general no-cruise construction leaves refinement unfinished.
    pub fn limited(
        q0: f64,
        q1: f64,
        v0: f64,
        v1: f64,
        vmax: f64,
        amax: f64,
        jmax: f64,
    ) -> Option<Self> {
        let limits = [vmax, amax, jmax];
        let sign = if q1 > q0 { 1. } else { -1. };
        let boundary = [q0, q1, v0, v1].map(|v| sign * v);
        let [start, end, u, v] = boundary;
        let h = end - start;
        if !limits.iter().all(|&x| x.is_finite() && x > 0.)
            || !h.is_finite()
            || u.abs() > vmax
            || v.abs() > vmax
        {
            return None;
        }
        let transition = |dv: f64| {
            if dv * jmax < amax * amax {
                let tj = (dv / jmax).sqrt();
                (2. * tj, tj)
            } else {
                let tj = amax / jmax;
                (tj + dv / amax, tj)
            }
        };
        let (mut ta, mut j1) = transition(vmax - u);
        let (mut td, mut j2) = transition(vmax - v);
        let mut tv;
        if u == 0. && v == 0. {
            tv = h / vmax - ta;
            if tv <= 0. {
                tv = 0.;
                if h >= 2. * (amax * amax * amax) / (jmax * jmax) {
                    j1 = amax / jmax;
                    ta = 0.5 * j1 + (0.25 * j1 * j1 + h / amax).sqrt();
                } else {
                    j1 = (h / (2. * jmax)).cbrt();
                    ta = 2. * j1;
                }
                td = ta;
                j2 = j1;
            }
        } else {
            let (minimum, _) = transition((v - u).abs());
            if h <= 0.5 * (u + v) * minimum {
                return None;
            }
            tv = h / vmax - 0.5 * ta * (1. + u / vmax) - 0.5 * td * (1. + v / vmax);
            if tv <= 0. {
                tv = 0.;
                j1 = amax / jmax;
                j2 = j1;
                let delta = amax * amax * amax * amax / (jmax * jmax)
                    + 2. * (u * u + v * v)
                    + amax * (4. * h - 2. * amax / jmax * (u + v));
                let root = delta.sqrt();
                ta = (amax * amax / jmax - 2. * u + root) / (2. * amax);
                td = (amax * amax / jmax - 2. * v + root) / (2. * amax);
            }
        }
        let acceleration = jmax * j1;
        Self {
            sign,
            boundary,
            limits,
            times: [ta + tv + td, ta, tv, td, j1, j2],
            reached: [u + (ta - j1) * acceleration, acceleration, -jmax * j2],
        }
        .checked()
    }

    /// The profile of the numbers that ChFunctionConstJerk stores: the travel sign (1 or
    /// -1), [Self::boundary_conditions], [Self::limits], [Self::times] and
    /// [Self::reached]. The numbers are finite, the times not negative and each jerk ramp
    /// fits twice in its phase; None otherwise.
    pub fn from_stored(
        sign: i32,
        boundary: [f64; 4],
        limits: [f64; 3],
        times: [f64; 6],
        reached: [f64; 3],
    ) -> Option<Self> {
        matches!(sign, 1 | -1).then_some(())?;
        Self {
            sign: sign.into(),
            boundary,
            times,
            limits,
            reached,
        }
        .checked()
    }

    /// The travel sign: 1 for q1 > q0 and the default profile, else -1.
    pub fn sign(&self) -> i32 {
        if self.sign < 0. {
            -1
        } else {
            1
        }
    }

    fn checked(self) -> Option<Self> {
        let [_, ta, _, td, j1, j2] = self.times;
        (self
            .boundary
            .iter()
            .chain(&self.limits)
            .chain(&self.reached)
            .all(|x| x.is_finite())
            && self.times.iter().all(|&x| x.is_finite() && x >= 0.)
            && ta >= 2. * j1
            && td >= 2. * j2)
            .then_some(self)
    }

    pub fn duration(&self) -> f64 {
        self.times[0]
    }
    /// Total, acceleration, cruise, deceleration and the two jerk ramp times.
    pub fn times(&self) -> [f64; 6] {
        self.times
    }
    /// Imposed speed, acceleration and jerk magnitudes.
    pub fn limits(&self) -> [f64; 3] {
        self.limits
    }
    /// Peak velocity, acceleration and signed deceleration in travel coordinates.
    pub fn reached(&self) -> [f64; 3] {
        self.reached
    }

    /// Position, velocity, acceleration and jerk. Following ChFunctionConstJerk,
    /// times outside `[0, duration)`, including negative times, give the end state.
    pub fn sample(&self, x: f64) -> Sample {
        if !x.is_finite() {
            return [f64::NAN; 4];
        }
        let [q0, q1, v0, v1] = self.boundary;
        let [t, ta, tv, td, j1, j2] = self.times;
        let [speed, acc, dec] = self.reached;
        let j = self.limits[2];
        let end = [q1, v1, 0., 0.];
        let s = if x < 0. || x >= t {
            end
        } else if x < j1 {
            [
                q0 + v0 * x + j * x * x * x / 6.,
                v0 + j * x * x / 2.,
                j * x,
                j,
            ]
        } else if x < ta - j1 {
            [
                q0 + v0 * x + acc / 6. * (3. * x * x - 3. * j1 * x + j1 * j1),
                v0 + acc * (x - j1 / 2.),
                acc,
                0.,
            ]
        } else if x < ta {
            let d = ta - x;
            [
                q0 + (speed + v0) * ta / 2. - speed * d + j * d * d * d / 6.,
                speed - j * d * d / 2.,
                j * d,
                -j,
            ]
        } else if x < ta + tv {
            [
                q0 + (speed + v0) * ta / 2. + speed * (x - ta),
                speed,
                0.,
                0.,
            ]
        } else if x < t - td {
            // Chrono falls through to the end state for rounding gaps.
            end
        } else if x < t - td + j2 {
            let d = x - t + td;
            [
                q1 - (speed + v1) * td / 2. + speed * d - j * d * d * d / 6.,
                speed - j * d * d / 2.,
                -j * d,
                -j,
            ]
        } else if x < t - j2 {
            let d = x - t + td;
            [
                q1 - (speed + v1) * td / 2.
                    + speed * d
                    + dec / 6. * (3. * d * d - 3. * j2 * d + j2 * j2),
                speed + dec * (d - j2 / 2.),
                dec,
                0.,
            ]
        } else {
            let d = t - x;
            [
                q1 - v1 * d - j * d * d * d / 6.,
                v1 + j * d * d / 2.,
                -j * d,
                j,
            ]
        };
        s.map(|v| v * self.sign)
    }
}
