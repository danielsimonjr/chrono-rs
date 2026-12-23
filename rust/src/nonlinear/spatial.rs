//! Current-configuration forces and Newton tangents for bars and tetrahedra.
use crate::{
    fea::{Bar, BarState, Mesh, Node, Solid},
    linear::LinearError,
    math::Vec3,
    plasticity::MaterialPoint,
    tetra::{Corotated, Rayleigh},
};
use LinearError::{InvalidInput, NumericalBreakdown};

#[derive(Clone, Debug)]
pub(super) struct SpatialMesh {
    nodes: Vec<Node>,
    bars: Vec<Bar>,
    solids: Vec<(Solid, Rayleigh)>,
    weights: Vec<Vec3>,
    // First translation index of each free node. Supports have no equations.
    offsets: Vec<Option<usize>>,
    dofs: usize,
}

fn xyz(a: Vec3) -> [f64; 3] {
    [a.x, a.y, a.z]
}

impl SpatialMesh {
    #[cfg(test)]
    pub(super) fn new(mesh: &Mesh) -> Result<Self, LinearError> {
        Self::with_damping(mesh, &[])
    }

    pub(super) fn with_damping(mesh: &Mesh, damping: &[Rayleigh]) -> Result<Self, LinearError> {
        if !damping.is_empty() && damping.len() != mesh.solids.len() {
            return Err(InvalidInput);
        }
        for law in damping {
            law.validate().map_err(|_| InvalidInput)?;
        }
        let solids = mesh
            .solids
            .iter()
            .cloned()
            .enumerate()
            .map(|(i, mut solid)| {
                // Relaxation changes nodal references but leaves the linear
                // mesh's cached element stiffness intact.
                let reference = solid.ids.map(|id| mesh.nodes[id].reference);
                solid.element = solid.element.rebased(reference).map_err(|_| InvalidInput)?;
                Ok((solid, damping.get(i).copied().unwrap_or_default()))
            })
            .collect::<Result<Vec<_>, LinearError>>()?;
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
            solids,
            weights: (0..mesh.nodes.len())
                .map(|id| mesh.gravity_force(id))
                .collect(),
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

    pub(super) fn solid(
        &self,
        index: usize,
        x: &[f64],
        v: &[f64],
    ) -> Result<Corotated, LinearError> {
        let (solid, _) = self.solids.get(index).ok_or(InvalidInput)?;
        let nodes = self.configuration(x, v)?;
        solid
            .element
            .corotated(solid.ids.map(|id| nodes[id].position))
            .map_err(|_| NumericalBreakdown)
    }

    pub(super) fn solid_material(
        &self,
        index: usize,
        x: &[f64],
        v: &[f64],
        material: &MaterialPoint,
    ) -> Result<Corotated, LinearError> {
        let (solid, _) = self.solids.get(index).ok_or(InvalidInput)?;
        let nodes = self.configuration(x, v)?;
        let positions = solid.ids.map(|id| nodes[id].position);
        solid
            .element
            .plastic_response(positions, material)
            .map(|(state, _)| state)
            .map_err(|_| NumericalBreakdown)
    }

    /// Insert the accepted endpoint strain into the caller's staged history.
    /// All Newton evaluations preceding this update read the same old state.
    pub(super) fn commit_material(
        &self,
        x: &[f64],
        v: &[f64],
        history: &mut [Option<Box<MaterialPoint>>],
    ) -> Result<(), LinearError> {
        if history.is_empty() {
            return Ok(());
        }
        if history.len() != self.solids.len() {
            return Err(InvalidInput);
        }
        let nodes = self.configuration(x, v)?;
        for ((solid, _), entry) in self.solids.iter().zip(history) {
            let Some(material) = entry else {
                continue;
            };
            let positions = solid.ids.map(|id| nodes[id].position);
            let state = solid
                .element
                .corotated(positions)
                .map_err(|_| NumericalBreakdown)?;
            material
                .update(state.strain)
                .map_err(|_| NumericalBreakdown)?;
        }
        Ok(())
    }

    pub(super) fn damping_forces(
        &self,
        index: usize,
        x: &[f64],
        v: &[f64],
    ) -> Result<[Vec3; 4], LinearError> {
        let (solid, law) = self.solids.get(index).ok_or(InvalidInput)?;
        let nodes = self.configuration(x, v)?;
        if *law == Rayleigh::default() {
            return Ok([Vec3::ZERO; 4]);
        }
        let positions = solid.ids.map(|id| nodes[id].position);
        let velocities = solid.ids.map(|id| nodes[id].velocity);
        let (force, _) = solid
            .element
            .rayleigh_tangent(positions, velocities, *law, 0., 0.)
            .map_err(|_| NumericalBreakdown)?;
        Ok(force)
    }

    #[cfg(test)]
    pub(super) fn evaluate(
        &self,
        x: &[f64],
        v: &[f64],
        load: &[f64],
        kx: f64,
        cv: f64,
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        self.evaluate_material(x, v, load, kx, cv, &[])
    }

    pub(super) fn evaluate_material(
        &self,
        x: &[f64],
        v: &[f64],
        load: &[f64],
        kx: f64,
        cv: f64,
        history: &[Option<Box<MaterialPoint>>],
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        let n = self.dofs;
        if load.len() != n || (!history.is_empty() && history.len() != self.solids.len()) {
            return Err(InvalidInput);
        }
        let nodes = self.configuration(x, v)?;
        let mut force = load.to_vec();
        let mut tangent = vec![0.; n * n];
        for ((node, &offset), &weight) in nodes.iter().zip(&self.offsets).zip(&self.weights) {
            let Some(i) = offset else {
                continue;
            };
            let applied = node.load + weight;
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
        for (index, (solid, law)) in self.solids.iter().enumerate() {
            let positions = solid.ids.map(|id| nodes[id].position);
            let offsets = solid.ids.map(|id| self.offsets[id]);
            let mut scatter = |block: &[[f64; 12]; 12], scale: f64| {
                for (a, &row) in offsets.iter().enumerate() {
                    let Some(row) = row else {
                        continue;
                    };
                    for (b, &column) in offsets.iter().enumerate() {
                        let Some(column) = column else {
                            continue;
                        };
                        for i in 0..3 {
                            for j in 0..3 {
                                tangent[(row + i) * n + column + j] +=
                                    scale * block[3 * a + i][3 * b + j];
                            }
                        }
                    }
                }
            };
            let material = history.get(index).and_then(Option::as_deref);
            let element = &solid.element;
            let mut forces = if kx == 0. {
                let state = match material {
                    Some(m) => element
                        .plastic_response(positions, m)
                        .map(|(state, _)| state),
                    None => element.corotated(positions),
                }
                .map_err(|_| NumericalBreakdown)?;
                state.forces
            } else {
                let (state, block) = match material {
                    Some(m) => element
                        .plastic_tangent(positions, m)
                        .map(|(state, _, block)| (state, block)),
                    None => element.corotated_tangent(positions),
                }
                .map_err(|_| NumericalBreakdown)?;
                scatter(&block, kx);
                state.forces
            };
            if *law != Rayleigh::default() {
                let velocities = solid.ids.map(|id| nodes[id].velocity);
                let (viscous, block) = solid
                    .element
                    .rayleigh_tangent(positions, velocities, *law, kx, cv)
                    .map_err(|_| NumericalBreakdown)?;
                for (force, extra) in forces.iter_mut().zip(viscous) {
                    *force += extra;
                }
                // The damping block already includes both integration weights.
                if kx != 0. || cv != 0. {
                    scatter(&block, 1.);
                }
            }
            for (offset, local) in offsets.into_iter().zip(forces) {
                if let Some(row) = offset {
                    for (j, value) in xyz(local).into_iter().enumerate() {
                        force[row + j] += value;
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
    use crate::plasticity::{DruckerPrager, VonMises};

    #[test]
    fn relaxed_snapshot_uses_nodal_references_and_preserves_mass() {
        let mut mesh = Mesh::default();
        for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            mesh.add_node(point, false).unwrap();
        }
        mesh.add_tetra([0, 1, 2, 3], 24., 100., 0.25).unwrap();
        let before = SpatialMesh::new(&mesh).unwrap();
        let stretched = Vec3::new(2., 1., 0.);
        mesh.set_position(1, stretched).unwrap();
        mesh.relax().unwrap();
        let relaxed = SpatialMesh::new(&mesh).unwrap();
        let state = relaxed.solid(0, &[0.; 12], &[0.; 12]).unwrap();
        assert!(state.stress.iter().all(|s| s.abs() < 1e-12));
        assert!(state.forces.iter().all(|f| f.norm() < 1e-12));

        // Twice the reference volume, same mass and elastic moduli.
        let expected =
            crate::tetra::Tetra::new([Vec3::ZERO, stretched, Vec3::Y, Vec3::Z], 12., 100., 0.25)
                .unwrap();
        let element = &relaxed.solids[0].0.element;
        assert_eq!(element.mass(), expected.mass());
        assert_eq!(element.volume(), expected.volume());
        assert_eq!(element.stiffness(), expected.stiffness());
        assert_ne!(element.stiffness(), before.solids[0].0.element.stiffness());
        assert_eq!(
            mesh.solids[0].element.stiffness(),
            before.solids[0].0.element.stiffness()
        );

        // Subsequent motion is elastic until the next relaxation.
        mesh.set_position(1, stretched + 0.125 * Vec3::X).unwrap();
        let moved = crate::nonlinear::Network::from_mesh(&mesh, Default::default()).unwrap();
        assert!(moved.solid_state(0).unwrap().stress[0] > 0.);
    }

    #[test]
    fn rigid_rotation_preserves_length_and_creates_no_viscous_force() {
        let mut mesh = Mesh::default();
        mesh.add_node(Vec3::ZERO, true).unwrap();
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_bar(0, 1, 1., 4., 100., 0.1).unwrap();
        let truss = SpatialMesh::new(&mesh).unwrap();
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
        mesh.use_lumped_gravity(); // The expected loads include the weight of the bar mass.
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_node(Vec3::ZERO, true).unwrap();
        mesh.add_node(Vec3::Y, false).unwrap();
        mesh.add_bar(0, 1, 1., 4., 100., 0.).unwrap();
        mesh.add_bar(1, 2, 1., 6., 100., 0.).unwrap();
        mesh.set_load(0, 2. * Vec3::X).unwrap();
        mesh.set_load(1, 100. * Vec3::Z).unwrap();
        mesh.set_load(2, -5. * Vec3::Y).unwrap();
        let truss = SpatialMesh::new(&mesh).unwrap();
        let (force, mass) = truss
            .evaluate(&[0.; 6], &[0.; 6], &[1.; 6], 0., 0.)
            .unwrap();
        assert_eq!(force, [3., 1., -19., 1., -4., -29.]);
        mesh.set_automatic_gravity(true);
        let automatic = SpatialMesh::new(&mesh).unwrap();
        mesh.use_lumped_gravity();
        let (force, inertia) = automatic
            .evaluate(&[0.; 6], &[0.; 6], &[1.; 6], 0., 0.)
            .unwrap();
        assert_eq!(force, [3., 1., 1., 1., -4., 1.]);
        assert_eq!(inertia, mass);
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
    fn rotated_translated_tetrahedron_has_no_stress_or_restoring_force() {
        let mut mesh = Mesh::default();
        for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            mesh.add_node(point, false).unwrap();
        }
        mesh.add_tetra([0, 1, 2, 3], 24., 100., 0.25).unwrap();
        let model = SpatialMesh::new(&mesh).unwrap();
        // A quarter turn about Z followed by a common translation (2,3,4).
        let x = [2., 3., 4., 1., 4., 4., 1., 2., 4., 2., 3., 4.];
        let state = model.solid(0, &x, &[0.; 12]).unwrap();
        assert_eq!(state.stress, [0.; 6]);
        let (force, mass) = model.evaluate(&x, &[0.; 12], &[0.; 12], 0., 0.).unwrap();
        assert_eq!(force, [0.; 12]);
        for (i, value) in mass.into_iter().enumerate() {
            assert_eq!(value, f64::from(i % 13 == 0));
        }
        assert!(matches!(model.solid(1, &x, &[0.; 12]), Err(InvalidInput)));
        // ChElementTetraCorot_4 negates the reflection of an inverted
        // element, which then pushes back; a flat element still fails.
        let mut inverted = x;
        inverted[11] -= 2.;
        assert!(model.solid(0, &inverted, &[0.; 12]).is_ok());
        inverted[11] += 1.;
        assert!(matches!(
            model.solid(0, &inverted, &[0.; 12]),
            Err(NumericalBreakdown)
        ));
    }

    #[test]
    fn deformed_damped_truss_tangent_matches_all_residual_columns() {
        check_tangent(None, false);
    }

    #[test]
    fn mixed_bar_and_solid_tangent_matches_all_residual_columns() {
        check_tangent(Some(Rayleigh::default()), false);
    }

    #[test]
    fn damped_mixed_tangent_matches_all_residual_columns() {
        let law = Rayleigh {
            alpha: 0.6,
            beta: 0.12,
        };
        check_tangent(Some(law), false);
        check_tangent(Some(law), true);
    }

    #[test]
    fn trial_loading_is_reversible_until_material_commit() {
        let mut mesh = Mesh::default();
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            mesh.add_node(p, p != Vec3::X).unwrap();
        }
        mesh.add_tetra([0, 1, 2, 3], 24., 100., 0.25).unwrap();
        let model = SpatialMesh::new(&mesh).unwrap();
        let initial = VonMises::new(100., 0.25, 0.01).unwrap();
        let mut history = [Some(Box::new(MaterialPoint::from(initial.clone())))];
        let x = [0.03, 0., 0.];
        let zero = [0.; 3];
        let (trial, _) = model
            .evaluate_material(&x, &zero, &zero, 1., 0., &history)
            .unwrap();
        // Elastic stress 3.6 Pa drops to 38/15 Pa after radial return.
        // The free node's shape gradient is along X, volume is 1/6.
        assert!((trial[0] + 38. / 90.).abs() < 1e-12);
        let (elastic, _) = model
            .evaluate_material(&x, &zero, &zero, 1., 0., &[None])
            .unwrap();
        assert!((elastic[0] + 0.6).abs() < 1e-12);
        let query = model
            .solid_material(0, &x, &zero, history[0].as_ref().unwrap())
            .unwrap();
        assert!((query.stress[0] - 38. / 15.).abs() < 1e-12);
        assert_eq!(history[0].as_ref().unwrap().state(), initial.state());
        model.commit_material(&x, &zero, &mut history).unwrap();
        let material = history[0].as_ref().unwrap();
        assert!(material.state().dissipated > 0.);
        // Unload by 0.005 along the elastic slope, preserving the plastic set.
        let unloaded = model
            .solid_material(0, &[0.025, 0., 0.], &zero, material)
            .unwrap();
        assert!((unloaded.stress[0] - (38. / 15. - 0.6)).abs() < 1e-12);
        assert!(matches!(
            model.commit_material(&x, &zero, &mut [None, None]),
            Err(InvalidInput)
        ));
        assert!(matches!(
            model.evaluate_material(&x, &zero, &zero, 0., 0., &[None, None]),
            Err(InvalidInput)
        ));
    }

    #[test]
    fn hydrostatic_tension_only_yields_the_pressure_sensitive_solid() {
        let mut mesh = Mesh::default();
        mesh.add_node(Vec3::ZERO, true).unwrap();
        let mut x = Vec::new();
        for point in [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Z] {
            mesh.add_node(point, false).unwrap();
            x.extend(xyz(0.02 * point));
        }
        mesh.add_tetra([0, 1, 2, 3], 24., 1200., 0.25).unwrap();
        mesh.add_tetra([0, 2, 1, 4], 24., 1200., 0.25).unwrap();
        let model = SpatialMesh::new(&mesh).unwrap();
        let mut history = [
            Some(Box::new(MaterialPoint::from(
                VonMises::new(1200., 0.25, 0.01).unwrap(),
            ))),
            Some(Box::new(MaterialPoint::from(
                DruckerPrager::new(1200., 0.25, 12., 0.2, 0.1).unwrap(),
            ))),
        ];
        let zero = [0.; 12];
        let (force, _) = model
            .evaluate_material(&x, &zero, &zero, 1., 0., &history)
            .unwrap();
        // Both tetrahedra see 2% isotropic expansion. The first retains
        // 3 K * 0.02 = 48 Pa, the second reaches the 20 Pa tensile apex.
        // Each Z tip receives one sixth of the corresponding normal stress.
        assert!((force[8] + 48. / 6.).abs() < 1e-12);
        assert!((force[11] - 20. / 6.).abs() < 1e-12);
        model.commit_material(&x, &zero, &mut history).unwrap();
        assert_eq!(history[0].as_ref().unwrap().state().dissipated, 0.);
        assert!(history[1].as_ref().unwrap().state().dissipated > 0.);
        let unloaded = model
            .solid_material(1, &zero, &zero, history[1].as_ref().unwrap())
            .unwrap();
        assert!((unloaded.stress[0] + 28.).abs() < 1e-10);
    }

    #[test]
    fn per_solid_damping_is_separate_from_elastic_response() {
        let mut mesh = Mesh::default();
        for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Z] {
            mesh.add_node(point, false).unwrap();
        }
        mesh.add_tetra([0, 1, 2, 3], 24., 100., 0.25).unwrap();
        mesh.add_tetra([0, 2, 1, 4], 24., 100., 0.25).unwrap();
        let zero = Rayleigh::default();
        let law = Rayleigh {
            alpha: 2.,
            beta: 0.1,
        };
        assert!(matches!(
            SpatialMesh::with_damping(&mesh, &[law]),
            Err(InvalidInput)
        ));
        assert!(matches!(
            SpatialMesh::with_damping(&mesh, &[zero, Rayleigh { alpha: -1., ..law }]),
            Err(InvalidInput)
        ));
        let model = SpatialMesh::with_damping(&mesh, &[zero, law]).unwrap();
        let x = [0.; 15];
        let v = [1., 0., 0.].repeat(5);
        // Uniform translation excites only mass damping, with 1 kg per
        // corner of the second solid. Shared nodes receive this force once.
        assert_eq!(model.solid(1, &x, &v).unwrap().forces, [Vec3::ZERO; 4]);
        assert_eq!(model.damping_forces(0, &x, &v).unwrap(), [Vec3::ZERO; 4]);
        for force in model.damping_forces(1, &x, &v).unwrap() {
            assert!((force + 2. * Vec3::X).norm() < 1e-12);
        }
        let (force, _) = model.evaluate(&x, &v, &x, 0., 0.).unwrap();
        for (id, f) in force.as_chunks::<3>().0.iter().enumerate() {
            let expected = if id == 3 { 0. } else { -2. };
            assert!((Vec3::new(f[0], f[1], f[2]) - expected * Vec3::X).norm() < 1e-12);
        }
    }

    fn check_tangent(damping: Option<Rayleigh>, plastic: bool) {
        let mut mesh = Mesh::default();
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_node(Vec3::ZERO, true).unwrap();
        mesh.add_node(Vec3::Y, false).unwrap();
        mesh.add_bar(1, 0, 1., 4., 120., 0.03).unwrap();
        mesh.add_bar(0, 2, 1., 3., 80., 0.12).unwrap();
        if damping.is_some() {
            mesh.add_node(Vec3::Z, true).unwrap();
            mesh.add_tetra([1, 0, 2, 3], 24., 90., 0.3).unwrap();
        }
        let truss = SpatialMesh::with_damping(&mesh, damping.as_slice()).unwrap();
        let x = [0.12, -0.21, 0.13, 0.15, -0.07, 0.22];
        let v = [0.4, 1.5, -0.3, 0.17, 0.19, -1.2];
        let (kx, cv) = (0.37, 0.81);
        let history = if plastic {
            // Yield in uniaxial extension before changing the loading axes.
            let mut history = vec![Some(Box::new(MaterialPoint::from(
                VonMises::new(90., 0.3, 0.01).unwrap(),
            )))];
            truss
                .commit_material(&[0.04, 0., 0., 0., 0., 0.], &[0.; 6], &mut history)
                .unwrap();
            history
        } else {
            Vec::new()
        };
        let (_, jac) = truss
            .evaluate_material(&x, &v, &[0.; 6], kx, cv, &history)
            .unwrap();
        assert!((jac[1] - jac[6]).abs() > 1e-3);
        for j in 0..6 {
            let residual = |h: f64| {
                let mut u = x;
                let mut w = v;
                u[j] += kx * h;
                w[j] += cv * h;
                let (force, _) = truss
                    .evaluate_material(&u, &w, &[0.; 6], 0., 0., &history)
                    .unwrap();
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
