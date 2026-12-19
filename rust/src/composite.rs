// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Composite mass properties from `src/chrono/physics/ChMassProperties.cpp`.

use crate::{
    math::{Quat, Vec3},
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

/// Combine all bodies, including fixed ones, as a single rigid assembly.
pub fn aggregate(bodies: &[Body]) -> Option<MassProperties> {
    with_voids(bodies, &[])
}

/// Subtract void components from solids, as in CompositeInertia::AddComponent.
/// Each void describes the material removed, including its positive mass.
/// The caller is responsible for geometric containment and non-overlap.
pub fn with_voids(solids: &[Body], voids: &[Body]) -> Option<MassProperties> {
    let components = solids
        .iter()
        .map(|b| (b, 1.0))
        .chain(voids.iter().map(|b| (b, -1.0)));
    // Compute offsets relative to the first component to preserve precision
    // when the assembly is far from the world origin.
    let origin = solids.first()?.position;
    let mut mass = 0.;
    let mut first_moment = Vec3::ZERO;
    for (b, sign) in components.clone() {
        let m = sign * b.mass();
        mass += m;
        first_moment += (b.position - origin) * m;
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
    for (b, sign) in components {
        let local = b.inertia;
        let length = b.orientation.norm();
        if !local.is_finite()
            || local.x <= 0.
            || local.y <= 0.
            || local.z <= 0.
            || !length.is_finite()
            || length < f64::MIN_POSITIVE
        {
            return None;
        }
        let rotation = b.orientation.normalized();
        let d = (b.position - origin) - offset;
        let (x, y, z) = (d.x, d.y, d.z);
        // Parallel-axis shift m (|d|² I - d dᵀ).
        let shift = [
            [y * y + z * z, -x * y, -x * z],
            [-x * y, x * x + z * z, -y * z],
            [-x * z, -y * z, x * x + y * y],
        ];
        // R diag(J) Rᵀ is a sum of weighted outer products of the local axes.
        let mut tensor = shift.map(|row| row.map(|v| v * b.mass()));
        for (axis, moment) in [(Vec3::X, local.x), (Vec3::Y, local.y), (Vec3::Z, local.z)] {
            let u = rotation.rotate(axis);
            let v = [u.x, u.y, u.z];
            for i in 0..3 {
                for j in 0..=i {
                    tensor[i][j] += moment * (v[i] * v[j]);
                }
            }
        }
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
        let mut a = self.inertia;
        if !a.iter().flatten().all(|x| x.is_finite())
            || a[0][1] != a[1][0]
            || a[0][2] != a[2][0]
            || a[1][2] != a[2][1]
        {
            return None;
        }
        let mut axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let scale = a.iter().flatten().fold(0_f64, |s, x| s.max(x.abs()));
        if scale == 0. {
            return Some((Vec3::ZERO, axes));
        }
        a = a.map(|row| row.map(|x| x / scale));
        for _ in 0..32 {
            let mut pair = (0, 1);
            for (i, j) in [(0, 2), (1, 2)] {
                if a[i][j].abs() > a[pair.0][pair.1].abs() {
                    pair = (i, j);
                }
            }
            let (p, q) = pair;
            if a[p][q].abs() <= 4.0 * f64::EPSILON {
                break;
            }
            let (s, c) = (0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p])).sin_cos();
            // Form Gᵀ A G and accumulate the same rotation in the basis.
            let rotate = |v: &mut [f64; 3]| {
                let (x, y) = (v[p], v[q]);
                v[p] = c * x - s * y;
                v[q] = s * x + c * y;
            };
            for row in a.iter_mut().chain(&mut axes) {
                rotate(row);
            }
            for i in 0..3 {
                let (x, y) = (a[p][i], a[q][i]);
                a[p][i] = c * x - s * y;
                a[q][i] = s * x + c * y;
            }
            a[p][q] = 0.;
            a[q][p] = 0.;
        }
        // Sort by moments. Negate one column after each swap to preserve handedness.
        let mut moments = [a[0][0], a[1][1], a[2][2]];
        for (i, j) in [(0, 1), (1, 2), (0, 1)] {
            if moments[i] > moments[j] {
                moments.swap(i, j);
                for row in &mut axes {
                    row.swap(i, j);
                    row[i] = -row[i];
                }
            }
        }
        let values = Vec3::new(moments[0], moments[1], moments[2]) * scale;
        values.is_finite().then_some((values, axes))
    }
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
