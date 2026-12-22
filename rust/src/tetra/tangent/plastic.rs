//! Polar pullback of trial stress and the consistent material tangent.
use super::{
    polar_rotation, spin, spin_inverse, to_local, to_world, Corotated, Error, Tetra, Vec3,
};
use crate::plasticity::{MaterialPoint, State};

type Columns = [Vec3; 3];

fn tensor([xx, yy, zz, xy, yz, xz]: [f64; 6]) -> Columns {
    [
        Vec3::new(xx, xy, xz),
        Vec3::new(xy, yy, yz),
        Vec3::new(xz, yz, zz),
    ]
}

// axial(U Sᵀ − S Uᵀ), also usable for either variation by bilinearity.
fn commutator(u: Columns, s: Columns) -> Vec3 {
    s[0].cross(u[0]) + s[1].cross(u[1]) + s[2].cross(u[2])
}

struct Trial {
    rotation: Columns,
    stretch: Columns,
    inverse: [Vec3; 3],
    stress: Columns,
    skew: Vec3,
    state: State,
    response: Corotated,
}

impl Tetra {
    fn polar_trial(&self, positions: [Vec3; 4], material: &MaterialPoint) -> Result<Trial, Error> {
        let gradient = self.gradient(positions);
        let rotation = polar_rotation(gradient)?;
        let stretch = gradient.map(|v| to_local(rotation, v));
        let displacement = std::array::from_fn(|i| {
            to_local(rotation, positions[i] - positions[0])
                - (self.reference[i] - self.reference[0])
        });
        let state = material.trial(self.strain(displacement))?;
        let stress = tensor(state.stress);

        // Prior plastic strain can make S and U noncoaxial. For P : dF =
        // S : dU, write P = R(S + [p]×). Symmetry of P Fᵀ fixes p through
        // H p = axial(U S − S U), with H = tr(U) I − U.
        let inverse = spin_inverse(stretch)?;
        let skew = to_local(inverse, commutator(stretch, stress));
        let forces = self
            .gradients
            .map(|g| to_world(rotation, to_world(stress, g) + skew.cross(g)) * -self.volume);
        if !forces.iter().all(|f| f.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        let response = Corotated {
            strain: state.elastic,
            stress: state.stress,
            forces,
        };
        Ok(Trial {
            rotation,
            stretch,
            inverse,
            stress,
            skew,
            state,
            response,
        })
    }

    /// Trial response without committing plastic flow. The corotated strain
    /// is elastic, while the material state also records the total strain.
    pub(crate) fn plastic_response(
        &self,
        positions: [Vec3; 4],
        material: &MaterialPoint,
    ) -> Result<(Corotated, State), Error> {
        let trial = self.polar_trial(positions, material)?;
        Ok((trial.response, trial.state))
    }

    /// Trial response and analytical negative derivative of the restoring
    /// forces, holding the previously committed plastic history fixed.
    pub(crate) fn plastic_tangent(
        &self,
        positions: [Vec3; 4],
        material: &MaterialPoint,
    ) -> Result<(Corotated, State, [[f64; 12]; 12]), Error> {
        let Trial {
            rotation,
            stretch,
            inverse,
            stress,
            skew,
            state,
            response,
        } = self.polar_trial(positions, material)?;
        // A nonassociated flow rule gives a nonsymmetric material tangent.
        // Mirror only when the actual constitutive derivative is symmetric.
        let symmetric = state
            .tangent
            .iter()
            .enumerate()
            .all(|(i, row)| (0..i).all(|j| row[j] == state.tangent[j][i]));
        let mut k = [[0.; 12]; 12];
        for col in 0..12 {
            let node = col / 3;
            let g = self.gradients[node];
            let q = to_local(rotation, [Vec3::X, Vec3::Y, Vec3::Z][col % 3]);
            let omega = spin(inverse, g, q);
            // dU = Rᵀ dF − [ω]× U. Convert dU to engineering strain.
            let du = [
                q * g.x - omega.cross(stretch[0]),
                q * g.y - omega.cross(stretch[1]),
                q * g.z - omega.cross(stretch[2]),
            ];
            let [a, b, c] = du;
            let de = [a.x, b.y, c.z, a.y + b.x, b.z + c.y, a.z + c.x];
            let ds = tensor(
                state
                    .tangent
                    .map(|row| row.iter().zip(de).map(|(x, y)| x * y).sum()),
            );

            // Differentiate H p as well as the commutator on the right.
            let dh_p = skew * (a.x + b.y + c.z) - to_world(du, skew);
            let dp = to_local(
                inverse,
                commutator(du, stress) + commutator(stretch, ds) - dh_p,
            );
            let first = if symmetric { node } else { 0 };
            for (i, &grad) in self.gradients.iter().enumerate().skip(first) {
                let local = to_world(stress, grad) + skew.cross(grad);
                let change = omega.cross(local) + to_world(ds, grad) + dp.cross(grad);
                let column = to_world(rotation, change) * self.volume;
                if !column.is_finite() {
                    return Err(Error::NumericalFailure);
                }
                for (axis, value) in [column.x, column.y, column.z].into_iter().enumerate() {
                    let row = 3 * i + axis;
                    if !symmetric || row >= col {
                        k[row][col] = value;
                        if symmetric {
                            k[col][row] = value;
                        }
                    }
                }
            }
        }
        Ok((response, state, k))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::Quat,
        plasticity::{DruckerPrager, VonMises},
    };

    fn fixture() -> (Tetra, MaterialPoint, [Vec3; 4]) {
        let reference = [Vec3::ZERO, Vec3::Y, Vec3::X * 1.3, Vec3::Z * 1.5];
        let element = Tetra::new(reference, 2., 300., 0.24).unwrap();
        let mut material = VonMises::new(300., 0.24, 0.015).unwrap();
        material.update([0.05, -0.02, -0.03, 0., 0., 0.]).unwrap();
        let r = Quat::from_axis_angle(Vec3::new(1., 2., -1.), 1.2);
        let positions = reference.map(|p| {
            r.rotate(Vec3::new(
                1.04 * p.x + 0.08 * p.y,
                0.99 * p.y - 0.04 * p.z,
                0.97 * p.z + 0.01 * p.x,
            )) + Vec3::new(0.25, -1., 0.5)
        });
        (element, material.into(), positions)
    }

    #[test]
    fn nonproportional_flow_balances_force_and_torque() {
        let (element, material, positions) = fixture();
        let (response, state) = element.plastic_response(positions, &material).unwrap();
        assert!(state.dissipated > material.state().dissipated);
        assert_eq!(response.strain, state.elastic);
        assert_eq!(response.stress, state.stress);
        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        for (p, f) in positions.into_iter().zip(response.forces) {
            force += f;
            torque += p.cross(f);
        }
        // The polar factor stops at Chrono's relative step 1e-6, so its
        // orthogonality, and with it the torque balance, holds to about
        // 1e-12 of the force scale rather than to the last digit.
        let scale = response.forces.iter().map(|f| f.norm()).fold(0., f64::max);
        assert!(force.norm() < 1e-13);
        assert!(torque.norm() < 1e-12 * scale, "{torque:?} {scale}");
    }

    #[test]
    fn nonassociated_cone_preserves_both_triangles_of_the_world_tangent() {
        let (element, _, positions) = fixture();
        let mut material =
            MaterialPoint::from(DruckerPrager::new(300., 0.24, 2., 0.15, 0.04).unwrap());
        material.update([0.05, -0.02, -0.03, 0., 0., 0.]).unwrap();
        let (_, state, k) = element.plastic_tangent(positions, &material).unwrap();
        assert!(state.dissipated > material.state().dissipated);
        let mut asymmetry = 0_f64;
        let h = 1e-6;
        for col in 0..12 {
            let sample = |delta| {
                let mut x = positions;
                x[col / 3] += [Vec3::X, Vec3::Y, Vec3::Z][col % 3] * delta;
                element.plastic_response(x, &material).unwrap().0.forces
            };
            let plus = sample(h);
            let minus = sample(-h);
            for row in 0..12 {
                let df = (minus[row / 3] - plus[row / 3]) / (2. * h);
                let expected = [df.x, df.y, df.z][row % 3];
                assert!(
                    (k[row][col] - expected).abs() < 1e-7,
                    "{row},{col}: {} vs {expected}",
                    k[row][col]
                );
                asymmetry = asymmetry.max((k[row][col] - k[col][row]).abs());
            }
        }
        assert!(asymmetry > 1e-3);
    }

    #[test]
    fn virtual_work_and_consistent_tangent_after_yield() {
        let (element, material, positions) = fixture();
        let (response, state, k) = element.plastic_tangent(positions, &material).unwrap();
        let (plain, plain_state) = element.plastic_response(positions, &material).unwrap();
        assert_eq!(plain.forces, response.forces);
        assert_eq!(state, plain_state);
        let h = 1e-6;
        let energy = |s: State| element.volume() * (s.elastic_energy + s.dissipated);
        for col in 0..12 {
            let sample = |delta| {
                let mut x = positions;
                x[col / 3] += [Vec3::X, Vec3::Y, Vec3::Z][col % 3] * delta;
                element.plastic_response(x, &material).unwrap()
            };
            let (plus, up) = sample(h);
            let (minus, down) = sample(-h);
            let force = response.forces[col / 3];
            let work = (energy(down) - energy(up)) / (2. * h);
            assert!((work - [force.x, force.y, force.z][col % 3]).abs() < 1e-8);
            for row in 0..12 {
                let diff = (minus.forces[row / 3] - plus.forces[row / 3]) / (2. * h);
                let expected = [diff.x, diff.y, diff.z][row % 3];
                assert_eq!(k[row][col], k[col][row]);
                assert!(
                    (k[row][col] - expected).abs() < 1e-7,
                    "{row},{col}: {} vs {expected}",
                    k[row][col]
                );
            }
        }
    }
}
