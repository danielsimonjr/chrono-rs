//! Consistent derivative of the polar-corotated restoring force.
mod plastic;
mod rayleigh;

use super::{polar_rotation, to_local, to_world, Corotated, Error, Tetra, Vec3};

/// For `F = R U` and `dR = R [ω]×`, differentiating the symmetry of U gives
/// (tr(U) I − U) ω = axial(Rᵀ dF − dFᵀ R). Return the rows of the inverse
/// of this three-by-three operator, shared by all twelve variations. A
/// mirrored element has a negative U, for which the operator stays
/// invertible; only a singular operator is rejected.
fn spin_inverse([a, b, c]: [Vec3; 3]) -> Result<[Vec3; 3], Error> {
    let x = Vec3::new(b.y + c.z, -a.y, -a.z);
    let y = Vec3::new(-b.x, a.x + c.z, -b.z);
    let z = Vec3::new(-c.x, -c.y, a.x + b.y);
    let cofactors = [y.cross(z), z.cross(x), x.cross(y)];
    let det = x.dot(cofactors[0]);
    if !det.is_finite() || det == 0. {
        return Err(Error::NumericalFailure);
    }
    Ok(cofactors.map(|v| v / det))
}

// For a unit variation at node i, Rᵀ dF = q grad(N_i)ᵀ.
fn spin(inverse: [Vec3; 3], gradient: Vec3, q: Vec3) -> Vec3 {
    let axial = gradient.cross(q);
    Vec3::new(
        inverse[0].dot(axial),
        inverse[1].dot(axial),
        inverse[2].dot(axial),
    )
}

impl Tetra {
    /// Compute the corotated response and the negative derivative of its
    /// world restoring forces with respect to current vertex positions.
    /// Rows and columns group XYZ by vertex. The symmetric tangent includes
    /// the change in polar rotation and may be indefinite under compression.
    pub fn corotated_tangent(
        &self,
        positions: [Vec3; 4],
    ) -> Result<(Corotated, [[f64; 12]; 12]), Error> {
        let gradient = self.gradient(positions);
        let rotation = polar_rotation(gradient)?;
        let state = self.response(positions, rotation, self.reference)?;
        let stretch = gradient.map(|v| to_local(rotation, v));
        let inverse = spin_inverse(stretch)?;
        let local = positions.map(|p| to_local(rotation, p - positions[0]));
        let mut tangent = [[0.; 12]; 12];

        for col in 0..12 {
            let node = col / 3;
            let axis = [Vec3::X, Vec3::Y, Vec3::Z][col % 3];
            let q = to_local(rotation, axis);
            let omega = spin(inverse, self.gradients[node], q);
            // d(Rᵀ p) = Rᵀ dp − ω × (Rᵀ p). The gradient used by
            // internal_forces cancels the common translation at node zero.
            let mut variation = local.map(|p| p.cross(omega));
            variation[node] += q;
            let change = self.internal_forces(variation);
            let world_spin = to_world(rotation, omega);

            // d(R f) = R df + (R ω) × (R f). Isotropic elastic forces
            // derive from a potential, so mirror its Hessian exactly.
            for (i, &local_change) in change.iter().enumerate().skip(node) {
                let df = to_world(rotation, local_change) + world_spin.cross(state.forces[i]);
                if !df.is_finite() {
                    return Err(Error::NumericalFailure);
                }
                for (axis, value) in [df.x, df.y, df.z].into_iter().enumerate() {
                    let row = 3 * i + axis;
                    if row >= col {
                        tangent[row][col] = -value;
                        tangent[col][row] = -value;
                    }
                }
            }
        }
        Ok((state, tangent))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    const UNIT: [Vec3; 4] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];

    #[test]
    fn undeformed_tangent_equals_reference_stiffness() {
        let element = Tetra::new(UNIT, 1., 100., 0.25).unwrap();
        let (response, k) = element.corotated_tangent(UNIT).unwrap();
        assert_eq!(response.forces, [Vec3::ZERO; 4]);
        assert_eq!(&k, element.stiffness());
    }

    #[test]
    fn rotated_sheared_tangent_matches_all_force_differences() {
        let reference = [
            Vec3::new(0.1, -0.2, 0.3),
            Vec3::Y,
            Vec3::new(1.5, 0.1, 0.2),
            Vec3::new(0.2, 0.4, 1.7),
        ];
        let tetra = Tetra::new(reference, 1., 300., 0.29).unwrap();
        let rotation = Quat::from_axis_angle(Vec3::new(1., 3., -2.), 2.1);
        let positions = reference.map(|p| {
            rotation.rotate(Vec3::new(
                1.1 * p.x + 0.12 * p.y,
                0.96 * p.y - 0.04 * p.z,
                0.9 * p.z + 0.03 * p.x,
            )) + Vec3::new(2., -3., 1.)
        });
        assert_tangent_matches_differences(&tetra, positions);
        // Mirrored in X: the polar factor is a negated reflection and the
        // stretch is negative, yet the spin operator stays invertible.
        assert_tangent_matches_differences(&tetra, positions.map(|p| Vec3::new(-p.x, p.y, p.z)));
    }

    fn assert_tangent_matches_differences(tetra: &Tetra, positions: [Vec3; 4]) {
        // Central differences with step 1e-5 m differ from the tangent by at
        // most 4.8e-9 N/m (rotated) and 1.7e-8 N/m (mirrored) of entries up
        // to 14 N/m: the h² truncation of the differences, not the polar
        // tolerance 1e-6, whose replacement by 1e-15 leaves them unchanged.
        // A step of 1e-6 m raises both to 2e-7 N/m through rounding.
        const TOLERANCE: f64 = 5e-8;
        let (state, k) = tetra.corotated_tangent(positions).unwrap();
        assert_eq!(state.forces, tetra.corotated(positions).unwrap().forces);
        let h = 1e-5;
        for col in 0..12 {
            let mut plus = positions;
            let mut minus = positions;
            let delta = [Vec3::X, Vec3::Y, Vec3::Z][col % 3] * h;
            plus[col / 3] += delta;
            minus[col / 3] -= delta;
            let up = tetra.corotated(plus).unwrap();
            let down = tetra.corotated(minus).unwrap();
            for row in 0..12 {
                let df = (down.forces[row / 3] - up.forces[row / 3]) / (2. * h);
                let expected = [df.x, df.y, df.z][row % 3];
                assert_eq!(k[row][col], k[col][row]);
                assert!(
                    (k[row][col] - expected).abs() < TOLERANCE,
                    "{row},{col}: {} vs {expected}",
                    k[row][col]
                );
            }
        }
    }

    #[test]
    fn singular_orientation_has_no_tangent() {
        let element = Tetra::new(UNIT, 1., 100., 0.25).unwrap();
        let mut positions = UNIT;
        positions.swap(1, 2);
        // Chrono negates the reflection of a swapped element instead of
        // rejecting it.
        assert!(element.corotated_tangent(positions).is_ok());
        positions[3] = positions[2];
        assert_eq!(
            element.corotated_tangent(positions).unwrap_err(),
            Error::Degenerate
        );
    }
}
