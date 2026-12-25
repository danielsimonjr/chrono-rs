//! Online floating-frame evaluation for a reduced component. Adapted from
//! ChFfrfBody::Evaluate and ChFfrfRotation.h (Project Chrono, BSD-3-Clause).
//! All matrices are row-major. The offline reduction and time integrator
//! are separate from this instantaneous mass, force and constraint map.
pub mod body;
pub mod component;
pub mod dtoa;
pub mod nastran;
pub mod reduction;
pub mod surface;

use crate::dense::dot;
use crate::{
    dense,
    math::{Quat, Vec3},
};

/// Reference invariants from ChFfrfReducedModel. For n elastic coordinates,
/// the generalized local speed has d = 6+n components. The boundary block
/// precedes the modal tail in the elastic vector.
pub struct Model<'a> {
    pub boundary: &'a [Vec3],
    /// One reference rotation per xyzrot node, or empty for xyz nodes.
    pub rotations: &'a [Quat],
    /// Kbar and optional Rbar (each n by n). Empty damping means zero.
    pub stiffness: &'a [f64],
    pub damping: &'a [f64],
    /// Mean axes, n by 6.
    pub gamma: &'a [f64],
    /// Reference inertia, d by d.
    pub m0: &'a [f64],
    /// 3n by d and 3n by 3n shape integrals.
    pub c: &'a [f64],
    pub h: &'a [f64],
}

#[derive(Debug, Clone)]
pub struct Evaluation {
    pub elastic_rate: Vec<f64>,
    pub convective: Vec<f64>,
    /// Deformed inertia in the local frame, then in solver coordinates.
    pub local_mass: Vec<f64>,
    pub mass: Vec<f64>,
    pub force: Vec<f64>,
    /// Six normalized mean-axis constraints and their derivatives.
    pub constraint: [f64; 6],
    pub constraint_rate: [f64; 6],
    pub jacobian: Vec<f64>,
    /// `B`: the (6 + n) square map from solver speeds to `z`, row-major, and `z` = B speed (frame-basis translation
    /// and angular velocity, then the elastic rates).
    pub map: Vec<f64>,
    pub z: Vec<f64>,
}

/// The kinematics of a trial: the map to frame-basis speeds, its convective terms and the speeds `z`.
#[derive(Clone, Debug)]
pub(crate) struct Kinematics {
    norms: [f64; 6],
    map: Vec<f64>,
    convective: Vec<f64>,
    z: Vec<f64>,
}

fn vec3(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}
fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn product(a: &[f64], x: &[f64]) -> Vec<f64> {
    a.chunks_exact(x.len()).map(|row| dot(row, x)).collect()
}

fn block(b: &mut [f64], d: usize, i: usize, j: usize, f: impl Fn(Vec3) -> Vec3) {
    for (col, u) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
        for (row, x) in xyz(f(u)).into_iter().enumerate() {
            b[(i + row) * d + j + col] = x;
        }
    }
}

/// `ffrf_rotation::Skew` (ChFfrfRotation.h): the cross-product matrix of `a`, row-major.
pub fn skew(a: Vec3) -> [[f64; 3]; 3] {
    [[0., -a.z, a.y], [a.z, 0., -a.x], [-a.y, a.x, 0.]]
}

/// `ffrf_rotation::LeftCoefficients`: `a` and `b` of the inverse SO(3) left Jacobian
/// `J_l(theta)^-1 = I - [theta]/2 + a [theta]^2`, with `da = b theta . dtheta`. Series below `|theta|^2 = 0.01`. The
/// closed form is singular at `|theta| = 2 pi`; `None` for non-finite input or results.
pub fn left_coefficients(theta: Vec3) -> Option<(f64, f64)> {
    let u = theta.dot(theta);
    let (a, b) = if u < 0.01 {
        (
            1. / 12. + u / 720. + u * u / 30240. + u * u * u / 1209600.,
            1. / 360. + u / 7560. + u * u / 201600.,
        )
    } else {
        let t = u.sqrt();
        let cot = 1. / (t / 2.).tan();
        (
            (1. - t * cot / 2.) / u,
            (t * cot / 2. + u * (1. + cot * cot) / 4. - 2.) / (u * u),
        )
    };
    (a.is_finite() && b.is_finite()).then_some((a, b))
}

/// `ffrf_rotation::InverseLeft`: `I - [theta]/2 + a [theta]^2`, row-major.
pub fn inverse_left(theta: Vec3) -> Option<[[f64; 3]; 3]> {
    let (a, _) = left_coefficients(theta)?;
    let s = skew(theta);
    Some(std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let square = s[i][0] * s[0][j] + s[i][1] * s[1][j] + s[i][2] * s[2][j];
            f64::from(u8::from(i == j)) - 0.5 * s[i][j] + a * square
        })
    }))
}

/// `ffrf_tolerances::MeasuredLimit`: the text ` (measured, limit limit)` of a failed tolerance check. Both values are in
/// `std::scientific` notation with six digits, because the manipulator stays set on the stream.
pub fn measured_limit(measured: f64, limit: f64) -> String {
    format!(
        " ({}, limit {})",
        crate::cxx_text::scientific_point(measured, 6),
        crate::cxx_text::scientific_point(limit, 6)
    )
}

/// `ffrf_tolerances::ScaleOperator`: each entry `(row, column, value)` of a sparse operator times
/// `inverse_scale[row] * inverse_scale[column]` (that product first, as compiled), in place. The reduction uses it
/// to compare rotational and translational rows in one unit (rotations divided by a reference length). `false` and no
/// change when an index lies outside `inverse_scale`.
pub fn scale_operator(entries: &mut [(usize, usize, f64)], inverse_scale: &[f64]) -> bool {
    if entries
        .iter()
        .any(|&(r, c, _)| r >= inverse_scale.len() || c >= inverse_scale.len())
    {
        return false;
    }
    for (r, c, v) in entries.iter_mut() {
        *v *= inverse_scale[*r] * inverse_scale[*c];
    }
    true
}

impl Model<'_> {
    // B maps boundary, frame and mode velocities into the frame basis
    // [v, omega, qdot]. The extra convective term is Bdot times speed.
    fn map(&self, rt: Quat, q: &[f64], s: &[f64], width: usize) -> Option<(Vec<f64>, Vec<f64>)> {
        let d = s.len();
        let m = self.boundary.len() * width;
        let mut b = vec![0.; d * d];
        let mut conv = vec![0.; d];
        let v = rt.rotate(vec3(&s[m..]));
        let w = vec3(&s[m + 3..]);
        conv[..3].copy_from_slice(&xyz(-w.cross(v)));
        block(&mut b, d, 0, m, |u| rt.rotate(u));
        block(&mut b, d, 3, m + 3, |u| u);
        for i in 6 + m..d {
            b[i * d + i] = 1.;
        }
        for (k, &p) in self.boundary.iter().enumerate() {
            let i = k * width;
            let a = p + vec3(&q[i..]);
            let rel = rt.rotate(vec3(&s[i..]) - vec3(&s[m..]));
            let rate = rel - w.cross(a);
            block(&mut b, d, 6 + i, i, |u| rt.rotate(u));
            block(&mut b, d, 6 + i, m, |u| -rt.rotate(u));
            block(&mut b, d, 6 + i, m + 3, |u| a.cross(u));
            conv[6 + i..9 + i].copy_from_slice(&xyz(rate.cross(w) - w.cross(rel)));
            if width == 6 {
                let t = vec3(&q[i + 3..]);
                // ChFfrfBody rejects a nodal rotation of pi or more before it evaluates the left Jacobian.
                if t.norm() >= std::f64::consts::PI - 1e-6 {
                    return None;
                }
                let (ca, cb) = left_coefficients(t)?;
                let relative = Quat::from_axis_angle(t, t.norm()) * self.rotations[k].normalized();
                let l = |x| x - t.cross(x) * 0.5 + t.cross(t.cross(x)) * ca;
                let u = relative.rotate(vec3(&s[i + 3..]));
                let h = u - w;
                let direction = l(h);
                let derivative = -direction.cross(h) * 0.5
                    + (direction.cross(t.cross(h)) + t.cross(direction.cross(h))) * ca
                    + t.cross(t.cross(h)) * (cb * t.dot(direction));
                block(&mut b, d, 9 + i, i + 3, |x| l(relative.rotate(x)));
                block(&mut b, d, 9 + i, m + 3, |x| -l(x));
                conv[9 + i..12 + i].copy_from_slice(&xyz(derivative - l(w.cross(u))));
            }
        }
        Some((b, conv))
    }

    // With A = q tensor I3, P = C + H A in its three rotation columns.
    // Accumulate A^T C, A^T H A and Adot^T P directly by 3-row blocks.
    fn inertia(&self, q: &[f64], z: &[f64], gravity: Vec3) -> (Vec<f64>, Vec<f64>) {
        let n = q.len();
        let d = z.len();
        let rate = &z[6..];
        let w = vec3(&z[3..]);
        let mut p = self.c.to_vec();
        let mut inertia = self.m0.to_vec();
        let mut pdot = vec![0.; 3 * d];
        for (k, (&x, &v)) in q.iter().zip(rate).enumerate() {
            for i in 0..3 {
                let row = 3 * k + i;
                for j in 0..3 {
                    let ha: f64 = q
                        .iter()
                        .enumerate()
                        .map(|(l, q)| self.h[row * 3 * n + 3 * l + j] * q)
                        .sum();
                    p[row * d + 3 + j] += ha;
                    inertia[(3 + i) * d + 3 + j] += x * ha;
                }
                for j in 0..d {
                    let value = x * self.c[row * d + j];
                    inertia[(3 + i) * d + j] += value;
                    inertia[j * d + 3 + i] += value;
                    pdot[i * d + j] += v * p[row * d + j];
                }
            }
        }
        let mom = product(&inertia, z);
        let momentum = vec3(&mom);
        let mass = (self.m0[0] + self.m0[d + 1] + self.m0[2 * d + 2]) / 3.;
        let mut first = Vec3::new(self.m0[5 * d + 1], self.m0[3 * d + 2], self.m0[4 * d]);
        let mut force = vec![0.; d];
        for (j, f) in force.iter_mut().enumerate() {
            *f = -w.dot(Vec3::new(pdot[j], pdot[d + j], pdot[2 * d + j]));
        }
        for k in 0..n {
            let r = k * n..(k + 1) * n;
            let elastic = dot(&self.stiffness[r.clone()], q);
            let loss = if self.damping.is_empty() {
                0.
            } else {
                dot(&self.damping[r], rate)
            };
            let translation = Vec3::new(self.m0[6 + k], self.m0[d + 6 + k], self.m0[2 * d + 6 + k]);
            first += translation * q[k];
            let pz = vec3(&product(&p[3 * k * d..3 * (k + 1) * d], z));
            force[6 + k] += w.dot(pz) - elastic - loss + translation.dot(gravity);
        }
        let linear = gravity * mass - w.cross(momentum);
        let angular = first.cross(gravity)
            - vec3(&product(&pdot, z))
            - w.cross(vec3(&mom[3..]))
            - vec3(z).cross(momentum);
        for (f, x) in force
            .iter_mut()
            .zip(xyz(linear).into_iter().chain(xyz(angular)))
        {
            *f += x;
        }
        (inertia, force)
    }

    /// Validate layout, normalized mean axes, symmetric operators and
    /// reference inertia without requiring a trial state.
    pub fn validate(&self) -> Option<()> {
        self.axis_norms(self.stiffness.len().isqrt()).map(|_| ())
    }

    fn axis_norms(&self, n: usize) -> Option<[f64; 6]> {
        if !(6..=dense::MAX_DOF / 3).contains(&n) {
            return None;
        }
        let d = n + 6;
        let width = if self.rotations.is_empty() { 3 } else { 6 };
        if self.boundary.is_empty()
            || (width == 3 && self.boundary.len() < 3)
            || self.boundary.len() > n / width
            || (width == 6 && self.rotations.len() != self.boundary.len())
            || self.gamma.len() != n * 6
            || self.c.len() != 3 * n * d
            || !self.boundary.iter().all(|p| p.is_finite())
            || !self
                .rotations
                .iter()
                .all(|r| r.is_finite() && (r.norm() - 1.).abs() <= 1e-10)
            || !self.c.iter().chain(self.gamma).all(|v| v.is_finite())
            || dense::validate(self.stiffness).ok()? != n
            || (!self.damping.is_empty() && self.damping.len() != n * n)
            || dense::validate(self.m0).ok()? != d
            || dense::validate(self.h).ok()? != 3 * n
        {
            return None;
        }
        // Reference mass and squared radius of gyration about the mass center.
        let m = (self.m0[0] + self.m0[d + 1] + self.m0[2 * d + 2]) / 3.;
        let mut trace = 0.;
        for i in 0..3 {
            trace += self.m0[(3 + i) * d + 3 + i];
            for j in 3..6 {
                trace -= self.m0[i * d + j].powi(2) / m;
            }
        }
        let r2 = trace / m;
        if !(m > 0. && m.is_finite() && r2 > 0. && r2.is_finite()) {
            return None;
        }
        // Rigid motion is also represented in the boundary basis, so
        // the full M0 can legitimately have six null directions. Check
        // the rigid and elastic principal blocks separately.
        for (offset, count) in [(0, 6), (6, n)] {
            let mut block = Vec::with_capacity(count * count);
            for row in offset..offset + count {
                let start = row * d + offset;
                block.extend_from_slice(&self.m0[start..start + count]);
            }
            dense::Cholesky::new(&block).ok()?;
        }
        if !self.damping.is_empty() {
            // ChFfrfBody checks Rbar after scaling the rotation and modal
            // coordinates by the radius of gyration and mass respectively.
            let mut scale = vec![1.; n];
            let nb = width * self.boundary.len();
            if width == 6 {
                for node in scale[..nb].as_chunks_mut::<6>().0 {
                    node[3..].fill(1. / r2.sqrt());
                }
            }
            scale[nb..].fill(m.sqrt());
            let mut norm = 0_f64;
            let mut skew = 0_f64;
            for (i, &x) in scale.iter().enumerate() {
                for (j, &y) in scale.iter().enumerate() {
                    let v = x * self.damping[i * n + j] * y;
                    norm = crate::math::hypot(norm, v);
                    skew = crate::math::hypot(skew, v - y * self.damping[j * n + i] * x);
                }
            }
            if !norm.is_finite() || !skew.is_finite() || skew > 1e-12 * norm {
                return None;
            }
        }
        let mut norms = [0.; 6];
        let mut axes: Vec<Vec<f64>> = Vec::with_capacity(6);
        for (i, out) in norms.iter_mut().enumerate() {
            let norm = self
                .gamma
                .iter()
                .skip(i)
                .step_by(6)
                .fold(0_f64, |s, v| crate::math::hypot(s, *v));
            if norm == 0. || !norm.is_finite() {
                return None;
            }
            // Check independence without changing the original normalized
            // mean-axis rows or the associated reaction units.
            let mut axis: Vec<_> = self
                .gamma
                .as_chunks::<6>()
                .0
                .iter()
                .map(|v| v[i] / norm)
                .collect();
            for _ in 0..2 {
                for prev in &axes {
                    let overlap = dot(prev, &axis);
                    for (a, p) in axis.iter_mut().zip(prev) {
                        *a -= overlap * p;
                    }
                }
            }
            let length = dot(&axis, &axis).sqrt();
            if length <= 6. * f64::EPSILON {
                return None;
            }
            for v in &mut axis {
                *v /= length;
            }
            axes.push(axis);
            *out = norm;
        }
        Some(norms)
    }

    /// Evaluate a trial, including states off the mean-axis constraints.
    /// Rotation maps frame to world. Gravity and translational velocities are
    /// world vectors, angular velocities use the respective local axes.
    /// Speed order: boundary node speeds, six frame speeds, modal rates.
    /// Up to 85 elastic coordinates. Supply consistent reference invariants
    /// from one reduction. This checks dimensions and finiteness, not physical
    /// realizability of the supplied reduction.
    pub fn evaluate(
        &self,
        rotation: Quat,
        gravity: Vec3,
        q: &[f64],
        speed: &[f64],
    ) -> Option<Evaluation> {
        if !gravity.is_finite() {
            return None;
        }
        let kinematics = self.kinematics(rotation, q, speed)?;
        let loads = self.loads(&kinematics, rotation, gravity, q);
        self.project(kinematics, loads, q, speed)
    }

    /// The first part of [`Self::evaluate`]: checks the model and the trial and maps its speeds.
    pub(crate) fn kinematics(
        &self,
        rotation: Quat,
        q: &[f64],
        speed: &[f64],
    ) -> Option<Kinematics> {
        let n = q.len();
        let norms = self.axis_norms(n)?;
        let width = if self.rotations.is_empty() { 3 } else { 6 };
        let d = n + 6;
        if speed.len() != d
            || !rotation.is_finite()
            || (rotation.norm() - 1.).abs() > 1e-10
            || !q.iter().chain(speed).all(|x| x.is_finite())
        {
            return None;
        }
        let rt = rotation.normalized().conjugate();
        let (map, convective) = self.map(rt, q, speed, width)?;
        let z = product(&map, speed);
        Some(Kinematics {
            norms,
            map,
            convective,
            z,
        })
    }

    /// The second part: the inertia and the forces in the frame basis.
    pub(crate) fn loads(
        &self,
        kinematics: &Kinematics,
        rotation: Quat,
        gravity: Vec3,
        q: &[f64],
    ) -> (Vec<f64>, Vec<f64>) {
        let gravity = rotation.normalized().conjugate().rotate(gravity);
        self.inertia(q, &kinematics.z, gravity)
    }

    /// The last part: inertia, forces and mean-axis constraints in solver coordinates.
    pub(crate) fn project(
        &self,
        kinematics: Kinematics,
        (local_mass, mut rhs): (Vec<f64>, Vec<f64>),
        q: &[f64],
        speed: &[f64],
    ) -> Option<Evaluation> {
        let Kinematics {
            norms,
            map: b,
            convective,
            z,
        } = kinematics;
        let d = speed.len();
        for (f, a) in rhs.iter_mut().zip(product(&local_mass, &convective)) {
            *f -= a;
        }
        let mut force = vec![0.; d];
        let mut mass = vec![0.; d * d];
        let mut column = vec![0.; d];
        // B is sparse. Project the inertia column by column.
        for j in 0..d {
            column.fill(0.);
            for i in 0..d {
                let bij = b[i * d + j];
                if bij != 0. {
                    force[j] += bij * rhs[i];
                    for (out, x) in column.iter_mut().zip(&local_mass[i * d..]) {
                        *out += bij * x;
                    }
                }
            }
            for (i, &x) in column.iter().enumerate() {
                if x != 0. {
                    for (out, v) in mass[j * d..(j + 1) * d].iter_mut().zip(&b[i * d..]) {
                        *out += x * v;
                    }
                }
            }
        }
        let mut constraint = [0.; 6];
        let mut constraint_rate = [0.; 6];
        let mut jacobian = vec![0.; 6 * d];
        for (i, norm) in norms.into_iter().enumerate() {
            let row = &mut jacobian[i * d..(i + 1) * d];
            for (k, x) in q.iter().enumerate() {
                let a = self.gamma[6 * k + i] / norm;
                constraint[i] += a * x;
                for (j, v) in row.iter_mut().zip(&b[(6 + k) * d..]) {
                    *j += a * v;
                }
            }
            constraint_rate[i] = dot(row, speed);
        }
        if !local_mass
            .iter()
            .chain(&mass)
            .chain(&force)
            .chain(&z)
            .chain(&convective)
            .chain(&constraint)
            .chain(&constraint_rate)
            .chain(&jacobian)
            .all(|x| x.is_finite())
        {
            return None;
        }
        Some(Evaluation {
            elastic_rate: z[6..].to_vec(),
            convective,
            local_mass,
            mass,
            force,
            constraint,
            constraint_rate,
            jacobian,
            map: b,
            z,
        })
    }
}
