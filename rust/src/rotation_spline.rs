//! Cumulative quaternion B-splines following Chrono's ChFunctionRotationBSpline.
use crate::{
    bspline::Basis,
    math::{Quat, Vec3},
};

/// Signed orientation and local angular derivatives (radians per unit time).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotationSample {
    pub rotation: Quat,
    pub angular_velocity: Vec3,
    pub angular_acceleration: Vec3,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RotationSpline {
    basis: Basis,
    controls: Vec<Quat>,
    closed: bool,
}

// ChQuaternion::GetRotVec preserves the signed path, including rotations
// longer than pi. At either scalar pole Chrono uses the small-vector branch.
pub(crate) fn rot_vec(q: Quat) -> Vec3 {
    let v = q.vector();
    let s2 = v.norm_squared();
    let k = if s2 > 1e-30 {
        let s = s2.sqrt();
        2. * s.atan2(q.w) / s
    } else {
        2.
    };
    v * k
}

pub(crate) fn from_rot_vec(axis: Vec3) -> Quat {
    from_rot_vec_with(axis, f64::sin_cos)
}

pub(crate) fn from_rot_vec_with(axis: Vec3, sin_cos: fn(f64) -> (f64, f64)) -> Quat {
    let theta2 = axis.norm_squared();
    let (w, scale) = if theta2 > 1e-30 {
        let theta = theta2.sqrt();
        let (s, c) = sin_cos(theta * 0.5);
        (c, s / theta)
    } else {
        (1., 0.5)
    };
    let a = axis * scale;
    Quat::new(w, a.x, a.y, a.z)
}

fn power(q: Quat, weight: f64) -> Quat {
    from_rot_vec(rot_vec(q) * weight)
}

impl Default for RotationSpline {
    /// ChFunctionRotationBSpline(): degree 1 through two identity rotations.
    fn default() -> Self {
        Self::new(1, vec![Quat::IDENTITY; 2], None, false)
            .expect("two identity controls form a valid curve")
    }
}

impl RotationSpline {
    /// Use degree 1–128 and unit control rotations (norm tolerance 1e-10).
    /// Signs matter. Closing replaces valid input knots with uniform knots
    /// and wraps the first degree controls. At most one million controls
    /// including the wrapped copies are supported.
    pub fn new(
        degree: usize,
        mut rotations: Vec<Quat>,
        knots: Option<Vec<f64>>,
        closed: bool,
    ) -> Option<Self> {
        if !rotations
            .iter()
            .all(|q| q.is_finite() && (q.norm() - 1.).abs() <= 1e-10)
        {
            return None;
        }
        let basis = Basis::for_curve(degree, &mut rotations, knots, closed)?;
        Some(Self {
            basis,
            controls: rotations,
            closed,
        })
    }

    /// ComputeKnotUfromU: map the normalized U to the knot domain
    /// `[k[p], k[n - 1 - p]]`, without clamping.
    pub fn knot_u_from_u(&self, u: f64) -> Option<f64> {
        self.basis.knot_from_u(u)
    }

    /// ComputeUfromKnotU: the inverse of [Self::knot_u_from_u].
    pub fn u_from_knot_u(&self, u: f64) -> Option<f64> {
        self.basis.u_from_knot(u)
    }

    /// Rotations: the control rotations, with the wrapped copies of a closed curve.
    pub fn rotations(&self) -> &[Quat] {
        &self.controls
    }

    /// Knots: the full knot vector.
    pub fn knots(&self) -> &[f64] {
        self.basis.knots()
    }

    /// GetOrder: the degree p.
    pub fn order(&self) -> usize {
        self.basis.degree()
    }

    /// GetClosed.
    pub fn closed(&self) -> bool {
        self.closed
    }

    /// Signed rotation at normalized path coordinate s. Open curves extend
    /// the end polynomials. Closed curves use the signed remainder s % 1.
    pub fn orientation(&self, s: f64) -> Option<Quat> {
        let u = self.basis.curve_parameter(s, self.closed)?;
        let (start, rows) = self.basis.evaluate(u, 0)?;
        let weights = &rows[0];
        let controls = &self.controls[start..start + weights.len()];
        // Kim & Kim's cumulative basis: each relative rotation is raised
        // to the sum of the remaining weights and applied in order.
        let mut cumulative = weights.iter().sum::<f64>();
        let mut q = power(controls[0], cumulative);
        for (pair, weight) in controls.windows(2).zip(weights) {
            cumulative -= weight;
            q = q * power(pair[0].conjugate() * pair[1], cumulative);
        }
        q.is_finite().then_some(q)
    }

    /// Evaluate with the default unit ramp s(t) = t.
    pub fn evaluate(&self, t: f64) -> Option<RotationSample> {
        self.evaluate_with(t, |x| x)
    }

    /// Evaluate with a custom time-to-path function. ChFunctionRotation
    /// uses a forward velocity and a central acceleration with step 1e-4.
    /// Only velocity aligns quaternion signs, so acceleration can spike at
    /// a sign discontinuity even when both controls describe the same pose.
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
        let a = self.orientation(before)?;
        let q = self.orientation(now)?;
        let b = self.orientation(after)?;
        RotationSample::from_neighbors(a, q, b)
    }
}

impl RotationSample {
    pub(crate) const H: f64 = 1e-4;

    /// ChFunctionRotation finite differences for samples at t−H, t, t+H.
    pub(crate) fn from_neighbors(a: Quat, q: Quat, b: Quat) -> Option<Self> {
        let sign = if q.w * b.w + q.vector().dot(b.vector()) < 0. {
            -1.
        } else {
            1.
        };
        // Gl(q) times a quaternion derivative is twice the vector part
        // of the derivative expressed in q's frame.
        let local = |w, v: Vec3, scale| {
            let d = Quat::new(w * scale, v.x * scale, v.y * scale, v.z * scale);
            (q.conjugate() * d).vector() * 2.
        };
        let angular_velocity = local(
            sign * b.w - q.w,
            b.vector() * sign - q.vector(),
            Self::H.recip(),
        );
        let angular_acceleration = local(
            a.w - 2. * q.w + b.w,
            a.vector() - q.vector() * 2. + b.vector(),
            (Self::H * Self::H).recip(),
        );
        (angular_velocity.is_finite() && angular_acceleration.is_finite()).then_some(
            RotationSample {
                rotation: q,
                angular_velocity,
                angular_acceleration,
            },
        )
    }
}
