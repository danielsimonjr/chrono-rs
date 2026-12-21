//! Static and linearized implicit analysis of mixed bar and tetrahedral meshes.
mod body;
pub use body::StaticBody;
mod dynamics;
mod smooth;
pub use dynamics::DynamicBody;
pub use smooth::{SmcForces, SmcSurface};
mod equilibrium;
mod incremental;
mod rheonomic;
#[cfg(target_arch = "wasm32")]
pub(crate) use rheonomic::RheonomicRun;
pub use rheonomic::{AutomaticReport, NodeMotion, RheonomicReport, RheonomicSettings};
mod static_analysis;
#[cfg(target_arch = "wasm32")]
pub(crate) use incremental::IncrementalRun;
pub use incremental::{IncrementStatus, IncrementalReport, IncrementalSettings};
pub use static_analysis::{StaticAnalysis, StaticReport, StaticTolerance};
mod face;
mod frame;
use crate::{
    fea::{Error, Mesh, Node},
    linear::{CsrMatrix, LinearError},
    math::Vec3,
};
pub use face::FaceLink;
pub use frame::FrameLink;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AnalysisError {
    Mesh(Error),
    Solve(LinearError),
}
impl From<Error> for AnalysisError {
    fn from(e: Error) -> Self {
        Self::Mesh(e)
    }
}
impl From<LinearError> for AnalysisError {
    fn from(e: LinearError) -> Self {
        Self::Solve(e)
    }
}

fn assemble<const N: usize>(
    entries: &mut Vec<(usize, usize, f64)>,
    bases: &[Option<usize>],
    ids: &[usize],
    h: &[[f64; N]; N],
    scale: f64,
    supports: &[Node],
    rhs: &mut [f64],
) {
    let global = |i: usize| bases[ids[i / 3]].map(|base| base + i % 3);
    for (i, row) in h.iter().enumerate() {
        let Some(r) = global(i) else { continue };
        for (j, &value) in row.iter().enumerate() {
            if value == 0. {
                continue;
            }
            if let Some(c) = global(j) {
                entries.push((r, c, scale * value));
            } else if !supports.is_empty() {
                // Static equilibrium: K_ff u_f = F_f - K_fc u_c.
                // Implicit steps account for stored support speeds in the force.
                let node = &supports[ids[j / 3]];
                let u = node.position - node.reference;
                rhs[r] -= value * [u.x, u.y, u.z][j % 3];
            }
        }
    }
}

struct Assembly {
    bases: Vec<Option<usize>>,
    rhs: Vec<f64>,
    entries: Vec<(usize, usize, f64)>,
    tolerance: f64,
}

impl Mesh {
    /// Linear small-displacement solve from the reference geometry. The supports
    /// must remove all rigid and mechanism modes. Fixed nodes retain their
    /// current positions. Clears velocities, preserving time.
    pub fn solve_static(&mut self) -> Result<(), AnalysisError> {
        let mut reference = self.clone();
        for n in &mut reference.nodes {
            n.position = n.reference;
            n.velocity = Vec3::ZERO;
        }
        reference.analyze(None, &self.nodes, false, &[])?;
        self.nodes = reference.nodes;
        Ok(())
    }

    /// Linearized implicit Euler with free-node damping evaluated at the new velocity.
    /// Requires a positive definite tangent.
    pub fn step_implicit(&mut self, dt: f64) -> Result<(), AnalysisError> {
        self.implicit_step(dt, false, &[])
    }

    /// Match ChTimestepperEulerImplicitLinearized by including the incoming
    /// bar and tetrahedron damping forces in the residual as well as the damping tangent.
    pub fn step_chrono_implicit(&mut self, dt: f64) -> Result<(), AnalysisError> {
        self.implicit_step(dt, true, &[])
    }

    fn implicit_step(
        &mut self,
        dt: f64,
        incoming_damping: bool,
        loads: &[Vec3],
    ) -> Result<(), AnalysisError> {
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::InvalidStep.into());
        }
        self.analyze(Some(dt), &[], incoming_damping, loads)?;
        self.time = time;
        Ok(())
    }

    fn analyze(
        &mut self,
        step: Option<f64>,
        supports: &[Node],
        incoming_damping: bool,
        loads: &[Vec3],
    ) -> Result<(), AnalysisError> {
        let Assembly {
            bases,
            rhs,
            entries,
            tolerance,
        } = self.assemble_system(step, supports, incoming_damping, loads)?;
        let x = if rhs.is_empty() && !self.nodes.is_empty() {
            Vec::new()
        } else {
            let matrix = CsrMatrix::from_triplets(rhs.len(), entries)?;
            matrix.solve(&rhs, tolerance, 2 * rhs.len() + 10)?
        };
        self.accept_solution(step, supports, bases, &x, &[])
    }

    fn assemble_system(
        &self,
        step: Option<f64>,
        supports: &[Node],
        incoming_damping: bool,
        loads: &[Vec3],
    ) -> Result<Assembly, AnalysisError> {
        if !self.gravity.is_finite() {
            return Err(Error::NonFinite.into());
        }
        let mut rhs = Vec::new();
        let mut bases = Vec::new();
        for (id, n) in self.nodes.iter().enumerate() {
            if n.fixed {
                bases.push(None);
                continue;
            }
            if n.mass <= 0.0 {
                return Err(Error::MasslessNode.into());
            }
            bases.push(Some(rhs.len()));
            let f = n.load + self.gravity_force(id);
            let r = step.map_or(f, |dt| n.velocity * n.mass + f * dt);
            rhs.extend([r.x, r.y, r.z]);
        }
        let mut entries = Vec::new();
        // Assemble the lumped mass once per free node across all element types.
        if step.is_some() {
            for (node, base) in self.nodes.iter().zip(&bases) {
                if let Some(start) = base {
                    for j in *start..*start + 3 {
                        entries.push((j, j, node.mass));
                    }
                }
            }
        }
        // Unequal gravitational and inertial masses can accumulate impulse
        // error over repeated steps even in free fall.
        let mut tolerance = if step.is_some() && self.automatic_gravity() == Some(true) {
            1e-13
        } else {
            1e-11
        };
        for solid in &self.solids {
            let frozen;
            let mut stiffness = solid.element.stiffness();
            let mut scale = step.map_or(1., |dt| dt * dt);
            if let Some(dt) = step {
                let mut forces = if self.corotated() {
                    let positions = solid.ids.map(|i| self.nodes[i].position);
                    let reference = solid.ids.map(|i| self.nodes[i].reference);
                    let (state, matrix) = solid
                        .element
                        .frozen_response(positions, reference)
                        .map_err(|_| Error::InvalidTetra)?;
                    frozen = matrix;
                    stiffness = &frozen;
                    state.forces
                } else {
                    solid
                        .element
                        .internal_forces(solid.displacement(&self.nodes))
                };
                let damping = solid.damping;
                if damping.alpha != 0. || damping.beta != 0. {
                    // Limit accumulated velocity error from successive damped solves.
                    tolerance = 1e-13;
                    let viscous =
                        solid.damping_forces(&self.nodes, self.corotated(), !incoming_damping)?;
                    for (force, drag) in forces.iter_mut().zip(viscous) {
                        *force += drag;
                    }
                    // Freeze the incoming rotation for both K and beta K.
                    // Only this tetrahedron's lumped mass contributes to alpha M.
                    scale += dt * damping.beta;
                    if damping.alpha != 0. {
                        let diagonal = dt * damping.alpha * solid.element.nodal_mass();
                        for base in solid.ids.into_iter().filter_map(|id| bases[id]) {
                            for j in base..base + 3 {
                                entries.push((j, j, diagonal));
                            }
                        }
                    }
                }
                for (id, force) in solid.ids.into_iter().zip(forces) {
                    if let Some(base) = bases[id] {
                        for (j, v) in [force.x, force.y, force.z].into_iter().enumerate() {
                            rhs[base + j] += dt * v;
                        }
                    }
                }
            }
            assemble(
                &mut entries,
                &bases,
                &solid.ids,
                stiffness,
                scale,
                supports,
                &mut rhs,
            );
        }
        for (id, bar) in self.bars.iter().enumerate() {
            let h = if let Some(dt) = step {
                let (axis, state) = bar.evaluate(&self.nodes)?;
                // A fixed endpoint has no unknown velocity in the matrix.
                // Its retained speed still contributes to the damping force.
                let impulse = if incoming_damping {
                    axis * (dt * state.force)
                } else {
                    let held = |i: usize| {
                        let node = &self.nodes[i];
                        if node.fixed {
                            node.velocity
                        } else {
                            Vec3::ZERO
                        }
                    };
                    let viscous = bar.damping * axis.dot(held(bar.b) - held(bar.a));
                    axis * (dt * bar.stiffness * (state.length - bar.force_rest) + dt * viscous)
                };
                for (node, sign) in [(bar.a, 1.), (bar.b, -1.)] {
                    if let Some(base) = bases[node] {
                        for (j, value) in [impulse.x, impulse.y, impulse.z].into_iter().enumerate()
                        {
                            rhs[base + j] += sign * value;
                        }
                    }
                }
                self.krm(id, dt * dt, dt, 0.)?
            } else {
                self.krm(id, 1., 0., 0.)?
            };
            assemble(
                &mut entries,
                &bases,
                &[bar.a, bar.b],
                &h,
                1.,
                supports,
                &mut rhs,
            );
        }
        if let Some(dt) = step {
            for (base, load) in bases.iter().zip(loads) {
                if let Some(i) = *base {
                    rhs[i] += dt * load.x;
                    rhs[i + 1] += dt * load.y;
                    rhs[i + 2] += dt * load.z;
                }
            }
        }
        Ok(Assembly {
            bases,
            rhs,
            entries,
            tolerance,
        })
    }

    fn accept_solution(
        &mut self,
        step: Option<f64>,
        supports: &[Node],
        bases: Vec<Option<usize>>,
        x: &[f64],
        faces: &[FaceLink],
    ) -> Result<(), AnalysisError> {
        let mut next = self.nodes.clone();
        for (id, (n, base)) in next.iter_mut().zip(bases).enumerate() {
            let Some(i) = base else {
                if let Some(support) = supports.get(id) {
                    n.position = support.position;
                }
                continue;
            };
            let value = Vec3::new(x[i], x[i + 1], x[i + 2]);
            if let Some(dt) = step {
                n.velocity = value;
                n.position += value * dt;
            } else {
                n.position += value;
            }
            if !n.position.is_finite() || !n.velocity.is_finite() {
                return Err(Error::NonFinite.into());
            }
        }
        for bar in &self.bars {
            bar.evaluate(&next)?;
        }
        if step.is_some() {
            self.validate_corotated(&next)?;
        }
        for face in faces {
            face.evaluate_nodes(&next)?;
        }
        self.nodes = next;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn static_tripod_and_restart() {
        let mut m = Mesh::default();
        let i = m.add_node(Vec3::ZERO, false).unwrap();
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let a = m.add_node(-axis, true).unwrap();
            m.add_bar(i, a, 0.01, 1000., 1e6, 0.).unwrap();
        }
        let load = Vec3::new(1., 2., 3.);
        m.set_load(i, load).unwrap();
        for _ in 0..2 {
            m.solve_static().unwrap();
            assert!((m.node(i).unwrap().position - load / 10000.).norm() < 1e-14);
        }
    }

    #[test]
    fn displaced_tripod_uses_reference_bar_directions() {
        let mut mesh = Mesh::default();
        let tip = mesh.add_node(Vec3::ZERO, false).unwrap();
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let anchor = mesh.add_node(-axis, false).unwrap();
            mesh.add_bar(tip, anchor, 1., 2., 128., 0.).unwrap();
        }
        // A transverse displacement of the X support must not rotate
        // its linear stiffness into Y. No bar is strained at step start.
        mesh.set_velocity(1, Vec3::new(1., 2., 0.)).unwrap();
        mesh.step(1. / 128.).unwrap();
        for id in 1..=3 {
            mesh.set_fixed(id, true).unwrap();
        }
        mesh.set_load(tip, Vec3::Z).unwrap();
        for _ in 0..2 {
            mesh.solve_static().unwrap();
            assert_eq!(
                mesh.node(1).unwrap().position,
                Vec3::new(-127., 2., 0.) / 128.
            );
            assert!(
                (mesh.node(tip).unwrap().position - Vec3::new(1., 0., 1.) / 128.).norm() < 1e-13
            );
        }
    }

    #[test]
    fn translated_tetra_supports_and_fully_pinned_steps() {
        let mut mesh = Mesh::default();
        let points = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        for p in points {
            mesh.add_node(p, false).unwrap();
        }
        mesh.add_tetra([0, 1, 2, 3], 24., 128., 0.25).unwrap();
        let translation = Vec3::new(1., -2., 3.) / 128.;
        for id in 0..3 {
            mesh.set_velocity(id, translation * 128.).unwrap();
        }
        mesh.step(1. / 128.).unwrap();
        for id in 0..3 {
            mesh.set_fixed(id, true).unwrap();
        }
        mesh.solve_static().unwrap();
        for (i, reference) in points.iter().enumerate() {
            assert!((mesh.node(i).unwrap().position - *reference - translation).norm() < 1e-13);
        }
        assert!(mesh
            .tetra_stress(0)
            .unwrap()
            .iter()
            .all(|s| s.abs() < 1e-11));
        mesh.set_fixed(3, true).unwrap();
        mesh.set_load(0, Vec3::Y).unwrap();
        let positions = std::array::from_fn::<_, 4, _>(|i| mesh.node(i).unwrap().position);
        mesh.solve_static().unwrap();
        assert_eq!(mesh.time(), 1. / 128.);
        mesh.step_implicit(1. / 128.).unwrap();
        assert_eq!(mesh.time(), 2. / 128.);
        for (i, p) in positions.into_iter().enumerate() {
            assert_eq!(mesh.node(i).unwrap().position, p);
            assert_eq!(mesh.node(i).unwrap().velocity, Vec3::ZERO);
        }
    }

    #[test]
    fn tetra_implicit_damping_uses_element_mass_and_retained_support_speed() {
        for corotated in [false, true] {
            let mut mesh = Mesh::default();
            for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
                mesh.add_node(p, false).unwrap();
            }
            mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
            mesh.solids[0].damping = crate::tetra::Rayleigh {
                alpha: 2.,
                beta: 0.25,
            };
            mesh.set_point_mass(1, 2.).unwrap();
            mesh.set_corotated(corotated);
            let axis = if corotated {
                mesh.set_positions(&[(1, Vec3::Y), (2, -Vec3::X)]).unwrap();
                Vec3::Y
            } else {
                Vec3::X
            };
            // Translate the entire support face to avoid exciting shear.
            for i in [0, 2, 3] {
                mesh.set_velocity(i, axis).unwrap();
            }
            mesh.set_velocity(1, axis * 2.).unwrap();
            for i in [0, 2, 3] {
                mesh.set_fixed_preserving_velocity(i, true).unwrap();
            }

            // Axial K = 16, D = 2 × 1 + 0.25 × 16 = 6.
            // M + hD + h²K = 3 + 0.75 + 0.25 = 4. Both modes include
            // the support's +4 N. Chrono also includes −6 × 2 N at node 1.
            let mut chrono = mesh.clone();
            mesh.step_implicit(0.125).unwrap();
            chrono.step_chrono_implicit(0.125).unwrap();
            assert!((mesh.node(1).unwrap().velocity - axis * (6.5 / 4.)).norm() < 1e-12);
            assert!((chrono.node(1).unwrap().velocity - axis * (5. / 4.)).norm() < 1e-12);
        }
    }

    #[test]
    fn implicit_mass_damping_and_stiffness() {
        let mut m = Mesh::default();
        m.add_node(Vec3::ZERO, true).unwrap();
        m.add_node(Vec3::X, false).unwrap();
        m.add_bar(0, 1, 1., 2., 100., 0.1).unwrap();
        m.set_load(1, Vec3::X * 3.).unwrap();
        m.step_implicit(0.1).unwrap();
        // M + hC + h²K = 1 + 1 + 1
        assert!((m.node(1).unwrap().velocity.x - 0.1).abs() < 1e-14);
        m.step_implicit(0.1).unwrap();
        assert!((m.node(1).unwrap().position.x - 1.02).abs() < 1e-14);
        // The transverse directions have no static restraint.
        assert!(m.solve_static().is_err());
        assert_eq!(m.time(), 0.2);
        assert_eq!(m.node(1).unwrap().position.x, 1.02);
    }
}
