// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Composite mass properties from `src/chrono/physics/ChMassProperties.cpp`.

use crate::{
    math::{Frame, Quat, Vec3},
    physics::Body,
};

pub type Tensor = [[f64; 3]; 3];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProperties {
    pub mass: f64,
    /// World coordinates of the center of mass.
    pub com: Vec3,
    /// Inertia about the center of mass, expressed in world axes.
    pub inertia: Tensor,
}

impl Default for MassProperties {
    /// `ChMassProperties()`: no mass and the center of mass at the origin. The compiled constructor leaves the tensor
    /// uninitialized; here it is zero.
    fn default() -> Self {
        Self {
            mass: 0.,
            com: Vec3::ZERO,
            inertia: [[0.; 3]; 3],
        }
    }
}

/// One solid or void in the assembly reference frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Component {
    /// The component's centroidal frame relative to the assembly.
    pub frame: Frame,
    /// Positive material mass, including for a void.
    pub mass: f64,
    /// Symmetric positive-definite tensor at the centroid in component axes.
    /// Off-diagonal elements are signed matrix entries.
    pub inertia: Tensor,
    pub is_void: bool,
}

/// Combine rotated local tensors, subtracting components marked as voids.
/// Rotations must be finite and nonzero and are normalized before use.
/// Reject nonpositive net mass or a non-positive-definite resulting tensor.
/// Geometric containment of voids is the caller's responsibility.
pub fn from_components(components: &[Component]) -> Option<MassProperties> {
    let properties = combine(components.iter().copied())?;
    valid_inertia(&properties.inertia).then_some(properties)
}

/// Combine all bodies, including fixed ones, as a single rigid assembly.
pub fn aggregate(bodies: &[Body]) -> Option<MassProperties> {
    with_voids(bodies, &[])
}

/// Subtract void components from solids, as in CompositeInertia::AddComponent.
/// Each void describes the material removed, including its positive mass.
/// The caller is responsible for geometric containment and non-overlap.
pub fn with_voids(solids: &[Body], voids: &[Body]) -> Option<MassProperties> {
    let component = |b: &Body, is_void| {
        let Vec3 { x, y, z } = b.inertia;
        Component {
            frame: Frame {
                position: b.position,
                rotation: b.orientation,
            },
            mass: b.mass(),
            inertia: [[x, 0., 0.], [0., y, 0.], [0., 0., z]],
            is_void,
        }
    };
    combine(
        solids
            .iter()
            .filter(|b| !b.is_removed())
            .map(|b| component(b, false))
            .chain(voids.iter().map(|b| component(b, true))),
    )
}

fn valid_inertia(a: &Tensor) -> bool {
    if a[0][1] != a[1][0] || a[0][2] != a[2][0] || a[1][2] != a[2][1] {
        return false;
    }
    if [a[0][1], a[0][2], a[1][2]] == [0.; 3] {
        return (0..3).all(|i| a[i][i].is_finite() && a[i][i] > 0.);
    }
    crate::dense::Cholesky::new(a.as_flattened()).is_ok()
}

// Parallel-axis shift m (|d|² I - d dᵀ).
/// `CompositeInertia::InertiaShiftMatrix` scaled by the mass: the parallel axis
/// term of a point mass at offset `d`.
pub(crate) fn shift(mass: f64, d: Vec3) -> Tensor {
    let Vec3 { x, y, z } = d;
    [
        [y * y + z * z, -x * y, -x * z],
        [-x * y, x * x + z * z, -y * z],
        [-x * z, -y * z, x * x + y * y],
    ]
    .map(|row| row.map(|v| v * mass))
}

fn combine(components: impl Iterator<Item = Component> + Clone) -> Option<MassProperties> {
    // Compute offsets relative to the first component to preserve precision
    // when the assembly is far from the world origin.
    let origin = components.clone().next()?.frame.position;
    let mut mass = 0.;
    let mut first_moment = Vec3::ZERO;
    for part in components.clone() {
        if !part.mass.is_finite() || part.mass <= 0. {
            return None;
        }
        let m = if part.is_void { -part.mass } else { part.mass };
        mass += m;
        first_moment += (part.frame.position - origin) * m;
    }
    if !mass.is_finite() || mass <= 0.0 {
        return None;
    }
    let offset = first_moment / mass;
    let com = origin + offset;
    if !com.is_finite() {
        return None;
    }

    let mut inertia = [[0.; 3]; 3];
    for part in components {
        let local = part.inertia;
        let length = part.frame.rotation.norm();
        if !length.is_finite() || length < f64::MIN_POSITIVE || !valid_inertia(&local) {
            return None;
        }
        let rotation = part.frame.rotation.normalized();
        let d = (part.frame.position - origin) - offset;
        let mut tensor = shift(part.mass, d);
        // Expand R J Rᵀ in outer products of the three rotated basis vectors.
        // Keep the diagonal terms in their original accumulation order.
        let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| {
            let v = rotation.rotate(axis);
            [v.x, v.y, v.z]
        });
        for (k, u) in axes.iter().enumerate() {
            for i in 0..3 {
                for j in 0..=i {
                    tensor[i][j] += local[k][k] * (u[i] * u[j]);
                }
            }
            for (l, v) in axes[..k].iter().enumerate() {
                let product = local[k][l];
                if product != 0. {
                    for i in 0..3 {
                        for j in 0..=i {
                            tensor[i][j] += product * (u[i] * v[j] + v[i] * u[j]);
                        }
                    }
                }
            }
        }
        let sign = if part.is_void { -1. } else { 1. };
        for i in 0..3 {
            for j in 0..=i {
                inertia[i][j] += sign * tensor[i][j];
                inertia[j][i] = inertia[i][j];
            }
        }
    }
    inertia
        .iter()
        .flatten()
        .all(|x| x.is_finite())
        .then_some(MassProperties { mass, com, inertia })
}

impl MassProperties {
    /// Inertia about a point in the same frame as the center of mass.
    /// The origin gives CompositeInertia::GetInertiaReference.
    pub fn inertia_about(&self, point: Vec3) -> Option<Tensor> {
        if !self.mass.is_finite() || self.mass <= 0. || !valid_inertia(&self.inertia) {
            return None;
        }
        let mut result = self.inertia;
        for (entry, delta) in result
            .iter_mut()
            .flatten()
            .zip(shift(self.mass, self.com - point).into_iter().flatten())
        {
            *entry += delta;
            if !entry.is_finite() {
                return None;
            }
        }
        Some(result)
    }

    /// Create a dynamic body at the center of mass, at rest. A diagonal
    /// tensor retains the supplied axis order. Otherwise the body's local
    /// axes are the principal directions in ascending order of inertia.
    pub fn principal_body(&self) -> Option<Body> {
        let mut body = Body::new(self.mass, self.com).ok()?;
        let a = &self.inertia;
        if [a[0][1], a[0][2], a[1][0], a[1][2], a[2][0], a[2][1]] == [0.; 6] {
            body.inertia = Vec3::new(a[0][0], a[1][1], a[2][2]);
        } else {
            // Check definiteness before diagonalization: roundoff can
            // turn a zero principal moment into a tiny positive value.
            crate::dense::Cholesky::new(a.as_flattened()).ok()?;
            let (moments, axes) = self.principal()?;
            let [x, y, z] = [0, 1, 2].map(|j| Vec3::new(axes[0][j], axes[1][j], axes[2][j]));
            body.orientation = Quat::from_axes(x, y, z);
            body.inertia = moments;
        }
        body.validate().ok()?;
        Some(body)
    }

    /// Ascending principal moments and a right-handed orthonormal basis
    /// whose columns are their directions. Repeated moments admit many bases.
    /// Uses symmetric Jacobi rotations in place of Eigen's self-adjoint solver.
    pub fn principal(&self) -> Option<(Vec3, Tensor)> {
        let a = self.inertia;
        if a[0][1] != a[1][0] || a[0][2] != a[2][0] || a[1][2] != a[2][1] {
            return None;
        }
        let ([x, y, z], axes) = crate::eigen3::symmetric_eigen(a)?;
        Some((Vec3::new(x, y, z), axes))
    }
}

/// `CompositeInertia::InertiaShiftMatrix`: `|v|² I - v vᵀ`, the
/// parallel-axis term per unit mass.
pub fn inertia_shift_matrix(v: Vec3) -> Tensor {
    shift(1., v)
}

/// The symmetric tensor of the `ChMassProperties` constructor that takes a
/// diagonal and the signed products XY, XZ and YZ.
pub fn symmetric_tensor(diagonal: Vec3, products: Vec3) -> Tensor {
    crate::mbd_matrix::Matrix33::symmetric(diagonal, products).0
}

fn finite(t: &Tensor) -> bool {
    t.iter().flatten().all(|x| x.is_finite())
}

/// `ChInertiaUtils::RotateInertia`: `R J Rᵀ`. Like the C++, `R` may be any
/// finite matrix; non-finite input or output is rejected.
pub fn rotate_inertia(inertia: &Tensor, rotation: &Tensor) -> Option<Tensor> {
    use crate::mbd_matrix::Matrix;
    if !finite(inertia) || !finite(rotation) {
        return None;
    }
    let r = Matrix(*rotation);
    let out = (r * Matrix(*inertia) * r.transpose()).0;
    finite(&out).then_some(out)
}

/// `ChInertiaUtils::TranslateInertia`: add the Huygens-Steiner term of a
/// mass at `dist` from the centroid to the upper triangle, written with
/// `|d|² - x²` on the diagonal as in Chrono, then mirror the upper triangle.
/// A negative mass, which removes a centroidal term, is accepted as in C++.
pub fn translate_inertia(inertia: &Tensor, dist: Vec3, mass: f64) -> Option<Tensor> {
    if !finite(inertia) || !dist.is_finite() || !mass.is_finite() {
        return None;
    }
    let mut out = *inertia;
    let length2 = dist.norm_squared();
    out[0][0] += mass * (length2 - dist.x * dist.x);
    out[1][1] += mass * (length2 - dist.y * dist.y);
    out[2][2] += mass * (length2 - dist.z * dist.z);
    out[0][1] += mass * (-dist.x * dist.y);
    out[0][2] += mass * (-dist.x * dist.z);
    out[1][2] += mass * (-dist.y * dist.z);
    out[1][0] = out[0][1];
    out[2][0] = out[0][2];
    out[2][1] = out[1][2];
    finite(&out).then_some(out)
}

/// Largest cluster that `inertia_from_cluster` accepts.
pub const MAX_CLUSTER: usize = 100_000;

/// `ChInertiaUtils::InertiaFromCluster`: total mass, barycenter and the
/// tensor about the barycenter in absolute axes, from bodies at absolute
/// positions with absolute rotation matrices and centroidal tensors in
/// body axes. The barycenter is accumulated one body at a time as in
/// Chrono. The slices must have equal lengths between 1 and
/// [MAX_CLUSTER], where the C++ asserts only on two of them, and every
/// mass must be positive: a zero first mass makes the C++ divide zero by
/// zero.
pub fn inertia_from_cluster(
    positions: &[Vec3],
    rotations: &[Tensor],
    local: &[Tensor],
    masses: &[f64],
) -> Option<MassProperties> {
    let n = positions.len();
    if !(1..=MAX_CLUSTER).contains(&n)
        || rotations.len() != n
        || local.len() != n
        || masses.len() != n
        || masses.iter().any(|m| !m.is_finite() || *m <= 0.)
    {
        return None;
    }
    let mut mass = 0.;
    let mut com = Vec3::ZERO;
    for (&p, &m) in positions.iter().zip(masses) {
        com = (com * mass + p * m) / (mass + m);
        mass += m;
    }
    if !com.is_finite() || !mass.is_finite() {
        return None;
    }
    let mut inertia = [[0.; 3]; 3];
    for i in 0..n {
        let absolute = rotate_inertia(&local[i], &rotations[i])?;
        let part = translate_inertia(&absolute, positions[i] - com, masses[i])?;
        for (total, add) in inertia.iter_mut().flatten().zip(part.iter().flatten()) {
            *total += add;
        }
    }
    finite(&inertia).then_some(MassProperties { mass, com, inertia })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn diagonal(p: MassProperties, mass: f64, center: Vec3, d: Vec3) {
        assert!((p.mass - mass).abs() < 1e-7);
        assert!((p.com - center).norm() < 1e-12);
        let expected = [[d.x, 0., 0.], [0., d.y, 0.], [0., 0., d.z]];
        for (a, b) in p
            .inertia
            .into_iter()
            .flatten()
            .zip(expected.into_iter().flatten())
        {
            assert!((a - b).abs() < 1e-7, "{a} vs {b}");
        }
    }

    // Adapted from src/tests/unit_tests/physics/utest_CH_composite_inertia.cpp.
    #[test]
    fn hemispheres() {
        let r = 1.5_f64;
        let m = 2. * PI * 50. * r.powi(3) / 3.;
        let center = Vec3::Z * 2.;
        let offset = Vec3::Z * (3. * r / 8.);
        let mut top = Body::new(m, center + offset).unwrap();
        top.inertia = Vec3::new(83. / 320., 83. / 320., 0.4) * (m * r * r);
        let mut bottom = top.clone();
        bottom.position = center - offset;
        bottom.orientation = Quat::from_axis_angle(Vec3::X, PI);
        diagonal(
            aggregate(&[top, bottom]).unwrap(),
            2. * m,
            center,
            Vec3::new(1., 1., 1.) * (0.8 * m * r * r),
        );
    }

    #[test]
    fn boxes() {
        let center = Vec3::new(1., 2., 3.);
        let mut parts = Vec::new();
        let side = Vec3::new(4. / 5., 8. / 3., 6.);
        let m = 100. * side.x * side.y * side.z;
        for i in 0..5 {
            for j in 0..3 {
                for k in 0..2 {
                    let d = Vec3::new(
                        (i as f64 - 2.) * side.x,
                        (j as f64 - 1.) * side.y,
                        (k as f64 - 0.5) * side.z,
                    );
                    parts.push(Body::cuboid(m, center + d, side).unwrap());
                }
            }
        }
        let whole = Body::cuboid(38400., center, Vec3::new(4., 8., 12.)).unwrap();
        diagonal(
            aggregate(&parts).unwrap(),
            whole.mass(),
            center,
            whole.inertia,
        );
    }

    #[test]
    fn hollow_sphere() {
        let sphere = |r: f64| {
            let mut b = Body::new(4. * PI * 50. * r.powi(3) / 3., Vec3::ZERO).unwrap();
            b.inertia *= 0.4 * b.mass() * r * r;
            b
        };
        let (r, s) = (2.3_f64, 2.1_f64);
        let m = 4. * PI * 50. * (r.powi(3) - s.powi(3)) / 3.;
        let j = 0.4 * m * (r.powi(5) - s.powi(5)) / (r.powi(3) - s.powi(3));
        diagonal(
            with_voids(&[sphere(r)], &[sphere(s)]).unwrap(),
            m,
            Vec3::ZERO,
            Vec3::new(j, j, j),
        );
        assert!(with_voids(&[sphere(s)], &[sphere(r)]).is_none());
    }

    #[test]
    fn diagonal_body_preserves_axis_order_and_center() {
        let p = MassProperties {
            mass: 12.,
            com: Vec3::new(2., 3., 4.),
            inertia: [[4., 0., 0.], [0., 2., 0.], [0., 0., 3.]],
        };
        let b = p.principal_body().unwrap();
        assert!(!b.fixed);
        assert_eq!(b.mass(), p.mass);
        assert_eq!(b.position, p.com);
        assert_eq!(b.orientation, Quat::IDENTITY);
        assert_eq!(b.inertia, Vec3::new(4., 2., 3.));
    }

    #[test]
    fn principal_body_reproduces_the_tensor_with_an_offset_void() {
        let mut solid = Body::cuboid(12., Vec3::Y, Vec3::new(2., 3., 4.)).unwrap();
        solid.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.7);
        let hole =
            Body::cuboid(0.125, Vec3::new(0.1, 1.2, -0.3), Vec3::new(0.5, 0.5, 0.5)).unwrap();
        let p = with_voids(&[solid], &[hole]).unwrap();
        let body = p.principal_body().unwrap();
        let recovered = aggregate(&[body]).unwrap();
        assert_eq!(recovered.mass, p.mass);
        assert_eq!(recovered.com, p.com);
        for (a, b) in recovered
            .inertia
            .as_flattened()
            .iter()
            .zip(p.inertia.as_flattened())
        {
            assert!((a - b).abs() < 1e-12, "{a} vs {b}");
        }
    }

    #[test]
    fn invalid_mass_properties_cannot_form_a_dynamic_body() {
        let p = MassProperties {
            mass: 1.,
            com: Vec3::ZERO,
            inertia: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        };
        for mass in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(MassProperties { mass, ..p }.principal_body().is_none());
        }
        assert!(MassProperties {
            com: Vec3::new(0., f64::NAN, 0.),
            ..p
        }
        .principal_body()
        .is_none());
        for (i, j, value) in [
            (0, 0, 0.),
            (1, 1, -1.),
            (2, 2, f64::INFINITY),
            (2, 0, 0.1),
            (0, 1, f64::NAN),
        ] {
            let mut bad = p;
            bad.inertia[i][j] = value;
            assert!(bad.principal_body().is_none());
        }
        for off_diagonal in [1., 2.] {
            let mut bad = p;
            bad.inertia[0][1] = off_diagonal;
            bad.inertia[1][0] = off_diagonal;
            assert!(bad.principal_body().is_none());
        }
    }

    #[test]
    fn rotated_principal_axes() {
        let mut b = Body::new(1., Vec3::X * 1e12).unwrap();
        b.inertia = Vec3::new(4., 2., 3.);
        b.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.), 1.1);
        let (moments, axes) = aggregate(&[b.clone()]).unwrap().principal().unwrap();
        assert!((moments - Vec3::new(2., 3., 4.)).norm() < 1e-12);
        let [x, y, z] = [0, 1, 2].map(|i| Vec3::new(axes[0][i], axes[1][i], axes[2][i]));
        for (v, u) in [(x, Vec3::Y), (y, Vec3::Z), (z, Vec3::X)] {
            assert!((v.dot(b.orientation.rotate(u)).abs() - 1.).abs() < 1e-12);
        }
        assert!((x.cross(y) - z).norm() < 1e-12);
    }

    #[test]
    fn signed_off_diagonals_and_invalid_inputs() {
        let d = Vec3::new(1., 2., -3.);
        let mut b = Body::new(1., d).unwrap();
        let p = aggregate(&[b.clone(), Body::new(1., -d).unwrap()]).unwrap();
        assert_eq!(p.inertia, [[28., -4., 6.], [-4., 22., 12.], [6., 12., 12.]]);
        assert!(aggregate(&[]).is_none());
        b.inertia.x = f64::NAN;
        assert!(aggregate(&[b]).is_none());
    }
}
