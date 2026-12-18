//! Current-configuration axial force and exact Newton tangent for 3D bars.
use crate::{
    fea::{Bar, BarState, Mesh, Node},
    linear::LinearError,
    math::Vec3,
};
use LinearError::{InvalidInput, NumericalBreakdown};

#[derive(Clone, Debug)]
pub(super) struct Truss {
    nodes: Vec<Node>,
    bars: Vec<Bar>,
    gravity: Vec3,
    // First translation index of each free node. Supports have no equations.
    offsets: Vec<Option<usize>>,
    dofs: usize,
}

fn xyz(a: Vec3) -> [f64; 3] {
    [a.x, a.y, a.z]
}

impl Truss {
    pub(super) fn new(mesh: &Mesh) -> Result<Self, LinearError> {
        let mut dofs = 0;
        let mut offsets = Vec::with_capacity(mesh.nodes.len());
        for node in &mesh.nodes {
            if !node.load.is_finite() || !node.reference.is_finite() {
                return Err(InvalidInput);
            }
            offsets.push((!node.fixed).then_some(dofs));
            if !node.fixed {
                dofs += 3;
            }
        }
        Ok(Self {
            nodes: mesh.nodes.clone(),
            bars: mesh.bars.clone(),
            gravity: mesh.gravity,
            offsets,
            dofs,
        })
    }

    fn configuration(&self, x: &[f64], v: &[f64]) -> Result<Vec<Node>, LinearError> {
        if x.len() != self.dofs || v.len() != self.dofs {
            return Err(InvalidInput);
        }
        let mut nodes = self.nodes.clone();
        for (node, &offset) in nodes.iter_mut().zip(&self.offsets) {
            if let Some(i) = offset {
                node.position = node.reference + Vec3::new(x[i], x[i + 1], x[i + 2]);
                node.velocity = Vec3::new(v[i], v[i + 1], v[i + 2]);
                if !node.position.is_finite() || !node.velocity.is_finite() {
                    return Err(NumericalBreakdown);
                }
            }
        }
        Ok(nodes)
    }

    pub(super) fn bar(&self, index: usize, x: &[f64], v: &[f64]) -> Result<BarState, LinearError> {
        let bar = self.bars.get(index).ok_or(InvalidInput)?;
        let nodes = self.configuration(x, v)?;
        let (_, state) = bar.evaluate(&nodes).map_err(|_| NumericalBreakdown)?;
        Ok(state)
    }

    pub(super) fn evaluate(
        &self,
        x: &[f64],
        v: &[f64],
        load: &[f64],
        kx: f64,
        cv: f64,
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        let n = self.dofs;
        if load.len() != n {
            return Err(InvalidInput);
        }
        let nodes = self.configuration(x, v)?;
        let mut force = load.to_vec();
        let mut tangent = vec![0.; n * n];
        for (node, &offset) in nodes.iter().zip(&self.offsets) {
            let Some(i) = offset else {
                continue;
            };
            let applied = node.load + node.mass * self.gravity;
            for (j, value) in xyz(applied).into_iter().enumerate() {
                force[i + j] += value;
                tangent[(i + j) * n + i + j] = node.mass;
            }
        }
        for bar in &self.bars {
            let (axis, state) = bar.evaluate(&nodes).map_err(|_| NumericalBreakdown)?;
            let ends = [(self.offsets[bar.a], 1.), (self.offsets[bar.b], -1.)];
            let block = bar_tangent(
                bar,
                axis,
                &state,
                nodes[bar.b].velocity - nodes[bar.a].velocity,
                kx,
                cv,
            );
            for (row, sign) in ends {
                let Some(row) = row else {
                    continue;
                };
                for (i, value) in xyz(axis * state.force).into_iter().enumerate() {
                    force[row + i] += sign * value;
                    for (column, other) in ends {
                        let Some(column) = column else {
                            continue;
                        };
                        for (j, &entry) in block[i].iter().enumerate() {
                            tangent[(row + i) * n + column + j] += sign * other * entry;
                        }
                    }
                }
            }
        }
        if force.iter().chain(&tangent).any(|f| !f.is_finite()) {
            return Err(NumericalBreakdown);
        }
        Ok((force, tangent))
    }
}

// Variation of the unit axis n is P δr / L, where P = I - n nᵀ.
// Differentiating the axial speed n·v produces n (P v)ᵀ, so the
// displacement derivative of the viscous force need not be symmetric.
fn bar_tangent(
    bar: &Bar,
    axis: Vec3,
    state: &BarState,
    velocity: Vec3,
    kx: f64,
    cv: f64,
) -> [[f64; 3]; 3] {
    let transverse = xyz(velocity - axis * axis.dot(velocity));
    let n = xyz(axis);
    let axial = kx * bar.stiffness + cv * bar.damping;
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let nn = n[i] * n[j];
            let projection = f64::from(i == j) - nn;
            let geometric = state.force * projection + bar.damping * n[i] * transverse[j];
            axial * nn + kx * geometric / state.length
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rigid_rotation_preserves_length_and_creates_no_viscous_force() {
        let mut mesh = Mesh::default();
        mesh.add_node(Vec3::ZERO, true).unwrap();
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_bar(0, 1, 1., 4., 100., 0.1).unwrap();
        let truss = Truss::new(&mesh).unwrap();
        // Rotate a unit bar from X to Y. A velocity along -X is now
        // purely transverse, although parallel to its reference axis.
        let x = [-1., 1., 0.];
        let v = [-2., 0., 0.];
        let state = truss.bar(0, &x, &v).unwrap();
        assert_eq!(state.length, 1.);
        assert_eq!(state.force, 0.);
        assert_eq!(state.strain, 0.);
        let (force, tangent) = truss.evaluate(&x, &v, &[0.; 3], 1., 0.5).unwrap();
        assert_eq!(force, [0.; 3]);
        // 2 kg, 100 N/m, 10 N s/m. A change in x rotates the axis
        // and changes the axial speed by -2 per unit displacement.
        assert_eq!(tangent, [2., 0., 0., -20., 107., 0., 0., 0., 2.]);
        assert!(matches!(
            truss.bar(0, &[-1., 0., 0.], &v),
            Err(NumericalBreakdown)
        ));
        assert!(matches!(truss.bar(1, &x, &v), Err(InvalidInput)));
    }

    #[test]
    fn persistent_and_transient_loads_include_gravity_only_for_free_nodes() {
        let mut mesh = Mesh::new(-10. * Vec3::Z);
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_node(Vec3::ZERO, true).unwrap();
        mesh.add_node(Vec3::Y, false).unwrap();
        mesh.add_bar(0, 1, 1., 4., 100., 0.).unwrap();
        mesh.add_bar(1, 2, 1., 6., 100., 0.).unwrap();
        mesh.set_load(0, 2. * Vec3::X).unwrap();
        mesh.set_load(1, 100. * Vec3::Z).unwrap();
        mesh.set_load(2, -5. * Vec3::Y).unwrap();
        let truss = Truss::new(&mesh).unwrap();
        let (force, mass) = truss
            .evaluate(&[0.; 6], &[0.; 6], &[1.; 6], 0., 0.)
            .unwrap();
        assert_eq!(force, [3., 1., -19., 1., -4., -29.]);
        for (i, &entry) in mass.iter().enumerate() {
            let expected = if i % 7 != 0 {
                0.
            } else if i < 21 {
                2.
            } else {
                3.
            };
            assert_eq!(entry, expected);
        }
    }

    #[test]
    fn deformed_damped_truss_tangent_matches_all_residual_columns() {
        let mut mesh = Mesh::default();
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_node(Vec3::ZERO, true).unwrap();
        mesh.add_node(Vec3::Y, false).unwrap();
        mesh.add_bar(1, 0, 1., 4., 120., 0.03).unwrap();
        mesh.add_bar(0, 2, 1., 3., 80., 0.12).unwrap();
        let truss = Truss::new(&mesh).unwrap();
        let x = [0.12, -0.21, 0.13, 0.15, -0.07, 0.22];
        let v = [0.4, 1.5, -0.3, 0.17, 0.19, -1.2];
        let (kx, cv) = (0.37, 0.81);
        let (_, jac) = truss.evaluate(&x, &v, &[0.; 6], kx, cv).unwrap();
        assert!((jac[1] - jac[6]).abs() > 1e-3);
        for j in 0..6 {
            let residual = |h: f64| {
                let mut u = x;
                let mut w = v;
                u[j] += kx * h;
                w[j] += cv * h;
                let (force, _) = truss.evaluate(&u, &w, &[0.; 6], 0., 0.).unwrap();
                let mut r: Vec<_> = force.iter().map(|f| -f).collect();
                r[j] += h * mesh.node(if j < 3 { 0 } else { 2 }).unwrap().mass;
                r
            };
            let h = 1e-5;
            let plus = residual(h);
            let minus = residual(-h);
            for i in 0..6 {
                let estimate = (plus[i] - minus[i]) / (2. * h);
                assert!(
                    (jac[6 * i + j] - estimate).abs() < 1e-7,
                    "row {i} column {j}"
                );
            }
        }
    }
}
