//! Planar nonlinear ANCF dynamics for the Chrono 11 cable wrapper.
//! Constraints use the incoming body frame and the current moment arm,
//! following ChLinkNodeFrame and ChLinkNodeSlopeFrame.
use super::Model;
use crate::{
    beam::ancf::{Element, Rules, Section, State},
    linear::CsrMatrix,
    math::{Quat, Vec3},
};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug)]
pub struct BodyState {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub omega_y: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Reaction {
    /// NODE_FRAME reaction on the node in the incoming attachment axes.
    pub local_force: Vec3,
    /// NODESLOPE_FRAME reaction torque on the node, evaluated after the step.
    pub torque_y: f64,
}

struct System {
    rhs: Vec<f64>,
    entries: Vec<(usize, usize, f64)>,
}

impl System {
    // [H Jᵀ; J 0] [v_new; -dt*lambda] = [M*v_old + dt*F; -C/dt].
    fn couple(&mut self, row: usize, col: usize, value: f64) {
        self.entries.extend([(row, col, value), (col, row, value)]);
    }
    fn solve(self) -> Option<Vec<f64>> {
        let n = self.rhs.len();
        CsrMatrix::from_triplets(n, self.entries)
            .ok()?
            .factor_lu_with_limit(n * n)
            .ok()?
            .solve(&self.rhs)
            .ok()
    }
}

/// Nonlinear cable and support motion from the same input subset as [Model].
/// Axial and transverse motion in XZ and body rotation about Y are coupled.
/// The MINRES settings identify supported YAML input. Each step uses a
/// pivoted sparse LU solve instead of reproducing iterative stopping rules.
pub struct Motion {
    model: Model,
    elements: Vec<(usize, Element)>,
    rules: Rules,
    bodies: Vec<BodyState>,
    offsets: Vec<Option<usize>>,
    dofs: usize,
    nodes: Vec<State>,
    reactions: Vec<Reaction>,
    time: f64,
}

impl Motion {
    /// Start at rest. Only straight horizontal ANCF cables, centered rigid
    /// supports, vertical gravity and +X slope links are accepted.
    pub fn parse(scene: &str, catalog: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::from_model(Model::parse(scene, catalog)?)
    }

    pub(crate) fn from_model(model: Model) -> Option<Self> {
        let nodes = model
            .nodes
            .iter()
            .map(|n| State {
                position: n.position,
                slope: Vec3::X,
                ..State::default()
            })
            .collect::<Vec<_>>();
        let rules = Rules::new()?;
        let mut elements = vec![];
        for c in &model.cables {
            let section = Section {
                density: c.density,
                young: c.young,
                diameter: c.diameter,
                damping: 0.,
            };
            for i in c.first_node..c.first_node + c.elements {
                elements.push((i, Element::at_rest(section, &nodes[i..], &rules)?));
            }
        }
        let mut dofs = 4 * nodes.len();
        let mut bodies = Vec::new();
        let mut offsets = Vec::new();
        for b in &model.bodies {
            bodies.push(BodyState {
                position: b.position,
                rotation: Quat::IDENTITY,
                velocity: Vec3::ZERO,
                omega_y: 0.,
            });
            offsets.push(if b.fixed {
                None
            } else {
                dofs += 3;
                Some(dofs - 3)
            });
        }
        let reactions = vec![Reaction::default(); nodes.len()];
        Some(Self {
            model,
            elements,
            rules,
            bodies,
            offsets,
            dofs,
            nodes,
            reactions,
            time: 0.,
        })
    }

    /// Immutable topology and initial response, separate from live states.
    pub fn model(&self) -> &Model {
        &self.model
    }
    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn bodies(&self) -> &[BodyState] {
        &self.bodies
    }
    pub fn nodes(&self) -> &[State] {
        &self.nodes
    }
    /// Link loads in the same order as [Self::nodes], zero when unattached.
    pub fn reactions(&self) -> &[Reaction] {
        &self.reactions
    }

    fn assemble(&self, loads: &[Vec3]) -> Option<System> {
        let dt = self.model.timestep;
        let g = Vec3::Z * self.model.gravity_z;
        let mut system = System {
            rhs: vec![0.; self.dofs],
            entries: vec![],
        };
        for (i, f) in loads.iter().enumerate() {
            system.rhs[4 * i] = dt * f.x;
            system.rhs[4 * i + 1] = dt * f.z;
        }
        // The planar restriction retains position_xz, slope_xz at each node.
        const XZ: [usize; 8] = [0, 2, 3, 5, 6, 8, 9, 11];
        for &(e, ref element) in &self.elements {
            let equation = element.equation(&self.nodes[e..], &self.rules, dt, g)?;
            for (i, &r) in XZ.iter().enumerate() {
                system.rhs[4 * e + i] += equation.rhs[r / 3][r % 3];
                for (j, &c) in XZ.iter().enumerate() {
                    system
                        .entries
                        .push((4 * e + i, 4 * e + j, equation.tangent[r][c]));
                }
            }
        }
        for (i, &index) in self.offsets.iter().enumerate() {
            let Some(k) = index else { continue };
            let b = self.bodies[i];
            let mass = self.model.bodies[i].mass;
            let inertia = self.model.bodies[i].inertia_y;
            system
                .entries
                .extend([(k, k, mass), (k + 1, k + 1, mass), (k + 2, k + 2, inertia)]);
            system.rhs[k] = mass * b.velocity.x;
            system.rhs[k + 1] = mass * (b.velocity.z + dt * g.z);
            system.rhs[k + 2] = inertia * b.omega_y;
        }
        for (i, n) in self.model.nodes.iter().enumerate() {
            if let Some(id) = n.position_body {
                let body = self.bodies[id];
                let arm = body
                    .rotation
                    .conjugate()
                    .rotate(self.nodes[i].position - body.position);
                let target = n.position - self.model.bodies[id].position;
                for (axis, j, angular) in [(Vec3::X, 0, -arm.z), (Vec3::Z, 2, arm.x)] {
                    let row = system.rhs.len();
                    system.rhs.push((target[j] - arm[j]) / dt);
                    let world = body.rotation.rotate(axis);
                    system.couple(row, 4 * i, world.x);
                    system.couple(row, 4 * i + 1, world.z);
                    if let Some(k) = self.offsets[id] {
                        system.couple(row, k, -world.x);
                        system.couple(row, k + 1, -world.z);
                        system.couple(row, k + 2, angular);
                    }
                }
            }
            if let Some(id) = n.slope_body {
                // Only the transverse component of the local slope must vanish.
                let rotation = self.bodies[id].rotation;
                let local = rotation.conjugate().rotate(self.nodes[i].slope);
                let world = rotation.rotate(Vec3::Z);
                let row = system.rhs.len();
                system.rhs.push(-local.z / dt);
                system.couple(row, 4 * i + 2, world.x);
                system.couple(row, 4 * i + 3, world.z);
                if let Some(k) = self.offsets[id] {
                    system.couple(row, k + 2, local.x);
                }
            }
        }
        Some(system)
    }

    /// Advance one YAML time step, optionally with a world XZ force per
    /// node. Failures leave all poses, velocities and reactions unchanged.
    pub fn step(&mut self, loads: &[Vec3]) -> Option<()> {
        let dt = self.model.timestep;
        let time = self.time + dt;
        if !time.is_finite()
            || time <= self.time
            || (!loads.is_empty() && loads.len() != self.nodes.len())
            || loads.iter().any(|f| !f.is_finite() || f.y != 0.)
        {
            return None;
        }
        let solution = self.assemble(loads)?.solve()?;
        let velocity = |i| Vec3::new(solution[i], 0., solution[i + 1]);
        let mut bodies = self.bodies.clone();
        for (body, &offset) in bodies.iter_mut().zip(&self.offsets) {
            if let Some(k) = offset {
                body.velocity = velocity(k);
                body.omega_y = solution[k + 2];
                body.position += body.velocity * dt;
                body.rotation = body.rotation * Quat::from_axis_angle(Vec3::Y, dt * body.omega_y);
                if !body.position.is_finite() || !body.rotation.is_finite() {
                    return None;
                }
            }
        }
        let mut nodes = self.nodes.clone();
        let mut reactions = self.reactions.clone();
        let mut k = self.dofs;
        for (i, node) in nodes.iter_mut().enumerate() {
            node.velocity = velocity(4 * i);
            node.slope_rate = velocity(4 * i + 2);
            node.position += node.velocity * dt;
            node.slope += node.slope_rate * dt;
            if !node.position.is_finite() || !node.slope.norm_squared().is_normal() {
                return None;
            }
            let link = &self.model.nodes[i];
            if let Some(id) = link.position_body {
                let force = -velocity(k) / dt;
                reactions[i].local_force = force;
                node.reaction = self.bodies[id].rotation.rotate(force);
                k += 2;
            }
            if let Some(id) = link.slope_body {
                let lambda = -solution[k] / dt;
                node.slope_reaction = self.bodies[id].rotation.rotate(Vec3::Z * lambda);
                let slope = bodies[id].rotation.conjugate().rotate(node.slope);
                reactions[i].torque_y = -slope.x * lambda;
                k += 1;
            }
            if !node.reaction.is_finite()
                || !node.slope_reaction.is_finite()
                || !reactions[i].torque_y.is_finite()
            {
                return None;
            }
        }
        for &(e, ref element) in &self.elements {
            element.validate(&nodes[e..], &self.rules)?;
        }
        self.nodes = nodes;
        self.reactions = reactions;
        self.bodies = bodies;
        self.time = time;
        Some(())
    }
}
