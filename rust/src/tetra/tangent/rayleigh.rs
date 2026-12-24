//! Damping forces from ChElementTetraCorot_4::ComputeInternalForces.
use super::{polar_rotation, spin, spin_inverse, to_local, to_world, Error, Tetra, Vec3};
use crate::tetra::Rayleigh;

impl Tetra {
    /// Return the damping forces alone and their weighted negative derivative
    /// `−kx ∂F/∂x − cv ∂F/∂v` in world XYZ order by node. The mass term uses
    /// lumped nodal mass. The stiffness term rotates the reference stiffness
    /// into the current polar frame. Its position derivative can break symmetry.
    ///
    /// Set both weights to zero for forces alone and a zero matrix.
    pub fn rayleigh_tangent(
        &self,
        positions: [Vec3; 4],
        velocities: [Vec3; 4],
        damping: Rayleigh,
        kx: f64,
        cv: f64,
    ) -> Result<([Vec3; 4], [[f64; 12]; 12]), Error> {
        damping.validate()?;
        if !kx.is_finite()
            || !cv.is_finite()
            || !positions.iter().chain(&velocities).all(|v| v.is_finite())
        {
            return Err(Error::NumericalFailure);
        }
        let mass = damping.alpha * self.nodal_mass();
        let mut forces = velocities.map(|v| v * -mass);
        let mut tangent = [[0.; 12]; 12];
        let diagonal = cv * mass;
        if !diagonal.is_finite() || !forces.iter().all(|f| f.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        for (i, row) in tangent.iter_mut().enumerate() {
            row[i] = diagonal;
        }
        // R Rᵀ cancels in the lumped mass term.
        if damping.beta == 0. {
            return Ok((forces, tangent));
        }

        let gradient = self.gradient(positions);
        let rotation = polar_rotation(gradient)?;
        // internal_forces applies −K in reference coordinates.
        let local = velocities.map(|v| to_local(rotation, v));
        let local_force = self.internal_forces(local);
        for (f, restoring) in forces.iter_mut().zip(local_force) {
            *f += to_world(rotation, restoring) * damping.beta;
            if !f.is_finite() {
                return Err(Error::NumericalFailure);
            }
        }
        if kx == 0. && cv == 0. {
            return Ok((forces, tangent));
        }

        let inverse = if kx == 0. {
            None
        } else {
            Some(spin_inverse(gradient.map(|v| to_local(rotation, v)))?)
        };
        for col in 0..12 {
            let node = col / 3;
            let q = to_local(rotation, [Vec3::X, Vec3::Y, Vec3::Z][col % 3]);
            let omega = inverse.map_or(Vec3::ZERO, |inv| spin(inv, self.gradients[node], q) * kx);
            // Differentiate both transformations in R (−K) Rᵀ v.
            // The inner term contributes Rᵀ dv − ω × (Rᵀ v).
            let mut variation = local.map(|v| v.cross(omega));
            variation[node] += q * cv;
            let change = self.internal_forces(variation);
            for i in 0..4 {
                let df = to_world(rotation, change[i] + omega.cross(local_force[i]));
                for (axis, value) in [df.x, df.y, df.z].into_iter().enumerate() {
                    let entry = &mut tangent[3 * i + axis][col];
                    *entry -= damping.beta * value;
                    if !entry.is_finite() {
                        return Err(Error::NumericalFailure);
                    }
                }
            }
        }
        Ok((forces, tangent))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    const UNIT: [Vec3; 4] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    const VELOCITY: [Vec3; 4] = [
        Vec3::new(0.3, -0.9, 0.1),
        Vec3::new(1.1, 2., -0.3),
        Vec3::new(-0.6, 0.25, 0.1),
        Vec3::new(1., -0.5, 0.05),
    ];

    #[test]
    fn reference_force_and_velocity_tangent_match_rayleigh_matrix() {
        let tetra = Tetra::new(UNIT, 48., 120., 0.25).unwrap();
        for beta in [0., 0.04] {
            let damping = Rayleigh { alpha: 0.2, beta };
            let (forces, tangent) = tetra
                .rayleigh_tangent(UNIT, VELOCITY, damping, 0., 1.)
                .unwrap();
            for (i, row) in tangent.iter().enumerate() {
                let mut expected = 0.;
                for (j, &value) in row.iter().enumerate() {
                    let mass = if i == j { 0.4 } else { 0. };
                    let entry = mass + beta * tetra.stiffness()[i][j];
                    assert!((value - entry).abs() < 1e-13);
                    let v = VELOCITY[j / 3];
                    expected -= entry * [v.x, v.y, v.z][j % 3];
                }
                let f = forces[i / 3];
                assert!(([f.x, f.y, f.z][i % 3] - expected).abs() < 1e-13);
            }
        }
    }

    #[test]
    fn weighted_derivative_matches_rotated_deformed_force_differences() {
        let tetra = Tetra::new(UNIT, 48., 230., 0.21).unwrap();
        let r = Quat::from_axis_angle(Vec3::new(1., -2., 3.), 1.4);
        let positions = UNIT.map(|p| {
            r.rotate(Vec3::new(
                p.x + 0.1 * p.y,
                0.8 * p.y + 0.04 * p.z,
                1.05 * p.z,
            )) + Vec3::Y
        });
        let damping = Rayleigh {
            alpha: 0.8,
            beta: 0.07,
        };
        let (kx, cv) = (0.7, 0.3);
        let (forces, tangent) = tetra
            .rayleigh_tangent(positions, VELOCITY, damping, kx, cv)
            .unwrap();
        let (only, zero) = tetra
            .rayleigh_tangent(positions, VELOCITY, damping, 0., 0.)
            .unwrap();
        assert_eq!(only, forces);
        assert_eq!(zero, [[0.; 12]; 12]);
        let mut asymmetry = 0_f64;
        let h = 1e-6;
        for j in 0..12 {
            let axis = [Vec3::X, Vec3::Y, Vec3::Z][j % 3];
            let evaluate = |delta: f64| {
                let mut x = positions;
                let mut v = VELOCITY;
                x[j / 3] += axis * (kx * delta);
                v[j / 3] += axis * (cv * delta);
                tetra.rayleigh_tangent(x, v, damping, 0., 0.).unwrap().0
            };
            let plus = evaluate(h);
            let minus = evaluate(-h);
            for i in 0..12 {
                let df = (minus[i / 3] - plus[i / 3]) / (2. * h);
                let expected = [df.x, df.y, df.z][i % 3];
                assert!(
                    (tangent[i][j] - expected).abs() < 2e-8,
                    "{i},{j}: {} vs {expected}",
                    tangent[i][j]
                );
                asymmetry = asymmetry.max((tangent[i][j] - tangent[j][i]).abs());
            }
        }
        assert!(asymmetry > 0.01);
    }
}
