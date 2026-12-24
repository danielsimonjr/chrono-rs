//! Spherical quadrangle interpolation following Chrono's ChFunctionRotationSQUAD.
use crate::{
    bspline::uniform_knots,
    math::Quat,
    rotation_spline::{from_rot_vec, rot_vec, RotationSample},
};

/// Interpolate signed unit quaternions at strictly increasing knot values.
/// The sign of each control affects the path; no shortest-arc flip is applied.
#[derive(Clone, Debug, PartialEq)]
pub struct Squad {
    controls: Vec<Quat>,
    knots: Vec<f64>,
    closed: bool,
}

// Match ChQuaternion::Cross evaluation order. The nested interpolation
// magnifies rounding near antipodal pairs, especially in the second difference.
pub(crate) fn product(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

fn slerp(a: Quat, b: Quat, t: f64) -> Quat {
    product(a, from_rot_vec(rot_vec(product(a.conjugate(), b)) * t))
}

fn quadrangle(prev: Quat, q: Quat, next: Quat) -> Quat {
    let inverse = q.conjugate();
    let delta = rot_vec(product(inverse, next)) + rot_vec(product(inverse, prev));
    product(q, from_rot_vec(delta * -0.25))
}

impl Default for Squad {
    /// ChFunctionRotationSQUAD(): two identity rotations.
    fn default() -> Self {
        Self::new(vec![Quat::IDENTITY; 2], None, false)
            .expect("two identity controls form a valid path")
    }
}

impl Squad {
    /// Accept 2 to 1,000,000 rotations including the extra wrapped control
    /// for closed paths. The norm tolerance is 1e-10. Provide one knot per
    /// input control or use uniform spacing. Uniform spacing also works for
    /// two and three controls, where Chrono requires explicit knots.
    /// Closing replaces the knot sequence with uniform knots on `[0, 1]`.
    pub fn new(mut rotations: Vec<Quat>, knots: Option<Vec<f64>>, closed: bool) -> Option<Self> {
        let n = rotations.len();
        if n < 2
            || n + usize::from(closed) > 1_000_000
            || !rotations
                .iter()
                .all(|q| q.is_finite() && (q.norm() - 1.).abs() <= 1e-10)
        {
            return None;
        }
        if let Some(k) = &knots {
            if k.len() != n || !(k[n - 1] - k[0]).is_finite() || !k.windows(2).all(|w| w[0] < w[1])
            {
                return None;
            }
        }
        if closed {
            rotations.push(rotations[0]);
        }
        // One uniform knot per control: ComputeKnotUniform with degree 0.
        let knots = match knots.filter(|_| !closed) {
            Some(knots) => knots,
            None => uniform_knots(rotations.len() - 1, 0, false, [0., 1.])?,
        };
        Some(Self {
            controls: rotations,
            knots,
            closed,
        })
    }

    /// ComputeKnotUfromU: `U (k[n-1] - k[0]) + k[0]`, without clamping.
    pub fn knot_u_from_u(&self, u: f64) -> Option<f64> {
        let k = &self.knots;
        let v = u * (k[k.len() - 1] - k[0]) + k[0];
        v.is_finite().then_some(v)
    }

    /// ComputeUfromKnotU: `(u - k[0]) / (k[n-1] - k[0])`.
    pub fn u_from_knot_u(&self, u: f64) -> Option<f64> {
        let k = &self.knots;
        let v = (u - k[0]) / (k[k.len() - 1] - k[0]);
        v.is_finite().then_some(v)
    }

    /// Rotations: the controls, with the wrapped first control of a closed path.
    pub fn rotations(&self) -> &[Quat] {
        &self.controls
    }

    /// Knots: one per control.
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// GetOrder: 3, the degree of the cubic that SQUAD matches. The C++
    /// class never sets its order, so GetOrder there reads an indeterminate
    /// value.
    pub fn order(&self) -> usize {
        3
    }

    /// GetClosed.
    pub fn closed(&self) -> bool {
        self.closed
    }

    /// Map normalized s to the full knot domain, choosing the right span
    /// at interior knots. Open paths extrapolate; closed paths use the
    /// signed remainder s % 1, including for negative s.
    pub fn orientation(&self, s: f64) -> Option<Quat> {
        let last = self.controls.len() - 1;
        let k = &self.knots;
        let s = if self.closed { s % 1. } else { s };
        let u = self.knot_u_from_u(s)?;
        let i = k[1..last].partition_point(|&x| x <= u);
        let t = (u - k[i]) / (k[i + 1] - k[i]);
        let q = &self.controls;
        let prev = if i > 0 {
            q[i - 1]
        } else if self.closed {
            q[last - 1]
        } else {
            q[0]
        };
        let next = if i + 1 < last {
            q[i + 2]
        } else if self.closed {
            q[1]
        } else {
            q[last]
        };
        let a = quadrangle(prev, q[i], q[i + 1]);
        let b = quadrangle(q[i], q[i + 1], next);
        let value = slerp(slerp(q[i], q[i + 1], t), slerp(a, b, t), 2. * t * (1. - t));
        value.is_finite().then_some(value)
    }

    /// Evaluate the orientation and local rates with s(t) = t.
    pub fn evaluate(&self, t: f64) -> Option<RotationSample> {
        self.evaluate_with(t, |x| x)
    }

    /// Evaluate a custom time-to-path function at t and t ± 1e-4.
    /// Sign discontinuities may produce large finite-difference rates.
    pub fn evaluate_with(&self, t: f64, space: impl Fn(f64) -> f64) -> Option<RotationSample> {
        if !t.is_finite() {
            return None;
        }
        self.sample(
            space(t - RotationSample::H),
            space(t),
            space(t + RotationSample::H),
        )
    }

    pub(crate) fn sample(&self, before: f64, now: f64, after: f64) -> Option<RotationSample> {
        RotationSample::from_neighbors(
            self.orientation(before)?,
            self.orientation(now)?,
            self.orientation(after)?,
        )
    }
}
