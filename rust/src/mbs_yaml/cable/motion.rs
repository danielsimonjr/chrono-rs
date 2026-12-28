//! Nonlinear ANCF dynamics for the Chrono 11 cable wrapper.
//! Constraints use the incoming body frame and the current moment arm,
//! following ChLinkNodeFrame and ChLinkNodeSlopeFrame.
use super::{Geometry, Model};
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

/// Nonlinear cable and support motion. The MINRES settings identify
/// supported YAML input. Each step uses pivoted sparse LU instead of
/// reproducing iterative stopping rules.
pub struct Motion {
    model: Model,
    geometry: Geometry,
    spin: Vec<Vec3>,
    torques: Vec<Vec3>,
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
        let (model, geometry) = Model::read(scene, catalog, false)?;
        Self::from_model(model, geometry)
    }

    /// Spatial cables with arbitrary straight initial directions and
    /// gravity, translated centers of mass and principal inertia tensors.
    /// Rigid frames initially align with world axes. Each slope link must
    /// align with its beam. The solver retains all six DOFs per free body
    /// and per node, with two constraints per slope link.
    pub fn parse_spatial(scene: &str, catalog: &BTreeMap<&str, &str>) -> Option<Self> {
        let (model, geometry) = Model::read(scene, catalog, true)?;
        Self::from_model(model, geometry)
    }

    pub(crate) fn from_model(model: Model, geometry: Geometry) -> Option<Self> {
        let nodes = model
            .nodes
            .iter()
            .zip(&geometry.slopes)
            .map(|(n, &slope)| State {
                position: n.position,
                slope,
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
        let mut dofs = 6 * nodes.len();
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
                dofs += 6;
                Some(dofs - 6)
            });
        }
        let reactions = vec![Reaction::default(); nodes.len()];
        Some(Self {
            spin: vec![Vec3::ZERO; bodies.len()],
            torques: vec![Vec3::ZERO; nodes.len()],
            model,
            geometry,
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

    /// Gravity in world coordinates.
    pub fn gravity(&self) -> Vec3 {
        self.geometry.gravity
    }

    /// Body-local angular velocity.
    pub fn local_spin(&self) -> &[Vec3] {
        &self.spin
    }

    /// Torque on each linked node in the updated slope attachment frame.
    /// Zero when unattached.
    pub fn local_torques(&self) -> &[Vec3] {
        &self.torques
    }

    /// Principal inertias in body order.
    pub fn inertias(&self) -> &[Vec3] {
        &self.geometry.inertia
    }

    /// Immutable topology. In spatial mode this contains COM positions
    /// and zero initial rates, without the planar first-step prediction.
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
        let g = self.geometry.gravity;
        let mut system = System {
            rhs: vec![0.; self.dofs],
            entries: vec![],
        };
        for (i, f) in loads.iter().enumerate() {
            for axis in 0..3 {
                system.rhs[6 * i + axis] = dt * f[axis];
            }
        }
        for &(e, ref element) in &self.elements {
            let equation = element.equation(&self.nodes[e..], &self.rules, dt, g)?;
            for (i, row) in equation.tangent.iter().enumerate() {
                system.rhs[6 * e + i] += equation.rhs[i / 3][i % 3];
                for (j, &value) in row.iter().enumerate() {
                    system.entries.push((6 * e + i, 6 * e + j, value));
                }
            }
        }
        for (i, &index) in self.offsets.iter().enumerate() {
            let Some(k) = index else { continue };
            let mass = self.model.bodies[i].mass;
            let inertia = self.geometry.inertia[i];
            let spin = self.spin[i];
            let momentum = inertia.component_mul(spin);
            // ChBody loads the negative gyroscopic torque in local axes.
            let angular = momentum - spin.cross(momentum) * dt;
            let linear = (self.bodies[i].velocity + g * dt) * mass;
            for j in 0..3 {
                system
                    .entries
                    .extend([(k + j, k + j, mass), (k + j + 3, k + j + 3, inertia[j])]);
                system.rhs[k + j] = linear[j];
                system.rhs[k + j + 3] = angular[j];
            }
        }
        for (i, n) in self.model.nodes.iter().enumerate() {
            if let Some(id) = n.position_body {
                let body = self.bodies[id];
                let arm = body
                    .rotation
                    .conjugate()
                    .rotate(self.nodes[i].position - body.position);
                let target = n.position - self.model.bodies[id].position;
                for (j, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                    let row = system.rhs.len();
                    system.rhs.push((target[j] - arm[j]) / dt);
                    let world = body.rotation.rotate(axis);
                    let angular = axis.cross(arm);
                    for a in 0..3 {
                        system.couple(row, 6 * i + a, world[a]);
                        if let Some(k) = self.offsets[id] {
                            system.couple(row, k + a, -world[a]);
                            system.couple(row, k + a + 3, angular[a]);
                        }
                    }
                }
            }
            if let Some(id) = n.slope_body {
                // The local slope can stretch along X in the link frame.
                let rotation = self.bodies[id].rotation;
                let local = rotation.conjugate().rotate(self.nodes[i].slope);
                for &axis in &self.geometry.axes[i][1..] {
                    let world = rotation.rotate(axis);
                    let angular = axis.cross(local);
                    let row = system.rhs.len();
                    system.rhs.push(-axis.dot(local) / dt);
                    for a in 0..3 {
                        system.couple(row, 6 * i + 3 + a, world[a]);
                        if let Some(k) = self.offsets[id] {
                            system.couple(row, k + 3 + a, angular[a]);
                        }
                    }
                }
            }
        }
        for &[a, b] in &self.geometry.pairs {
            let gap = self.nodes[a].position - self.nodes[b].position;
            for j in 0..3 {
                let row = system.rhs.len();
                system.rhs.push(-gap[j] / dt);
                system.couple(row, 6 * a + j, 1.);
                system.couple(row, 6 * b + j, -1.);
            }
        }
        Some(system)
    }

    /// Advance one YAML time step. Supply either an empty slice or one
    /// world force per node. Planar profiles require XZ forces. Failures
    /// leave all poses, velocities and reactions unchanged.
    pub fn step(&mut self, loads: &[Vec3]) -> Option<()> {
        let dt = self.model.timestep;
        let time = self.time + dt;
        if !time.is_finite()
            || time <= self.time
            || (!loads.is_empty() && loads.len() != self.nodes.len())
            || loads
                .iter()
                .any(|f| !f.is_finite() || (!self.geometry.spatial && f.y != 0.))
        {
            return None;
        }
        let solution = self.assemble(loads)?.solve()?;
        let triple = |i| Vec3::new(solution[i], solution[i + 1], solution[i + 2]);
        let mut bodies = self.bodies.clone();
        let mut spin = self.spin.clone();
        for (i, body) in bodies.iter_mut().enumerate() {
            if let Some(k) = self.offsets[i] {
                body.velocity = triple(k);
                spin[i] = triple(k + 3);
                body.position += body.velocity * dt;
                body.rotation = body.rotation * Quat::from_rotation_vector(spin[i] * dt)?;
                body.omega_y = body.rotation.rotate(spin[i]).y;
                if !body.position.is_finite()
                    || !body.rotation.is_finite()
                    || !body.omega_y.is_finite()
                {
                    return None;
                }
            }
        }
        let mut nodes = self.nodes.clone();
        let mut reactions = self.reactions.clone();
        let mut torques = self.torques.clone();
        let mut k = self.dofs;
        for (i, node) in nodes.iter_mut().enumerate() {
            node.velocity = triple(6 * i);
            node.slope_rate = triple(6 * i + 3);
            node.position += node.velocity * dt;
            node.slope += node.slope_rate * dt;
            if !node.position.is_finite() || !node.slope.norm_squared().is_normal() {
                return None;
            }
            node.reaction = Vec3::ZERO;
            let link = &self.model.nodes[i];
            if let Some(id) = link.position_body {
                let force = -triple(k) / dt;
                reactions[i].local_force = force;
                node.reaction = self.bodies[id].rotation.rotate(force);
                k += 3;
            }
            if let Some(id) = link.slope_body {
                let [x, y, z] = self.geometry.axes[i];
                let local = -(y * solution[k] + z * solution[k + 1]) / dt;
                node.slope_reaction = self.bodies[id].rotation.rotate(local);
                // GetReactionOnNode uses the current slope and orientation
                // with the two previously solved multipliers.
                let slope = bodies[id].rotation.conjugate().rotate(node.slope);
                let moment = slope.cross(local);
                torques[i] = Vec3::new(x.dot(moment), y.dot(moment), z.dot(moment));
                reactions[i].torque_y = torques[i].y;
                k += 2;
            }
            if !node.reaction.is_finite()
                || !node.slope_reaction.is_finite()
                || !torques[i].is_finite()
            {
                return None;
            }
        }
        for &[a, b] in &self.geometry.pairs {
            let force = -triple(k) / dt;
            nodes[a].reaction += force;
            nodes[b].reaction -= force;
            k += 3;
            if !nodes[a].reaction.is_finite() || !nodes[b].reaction.is_finite() {
                return None;
            }
        }
        for &(e, ref element) in &self.elements {
            element.validate(&nodes[e..], &self.rules)?;
        }
        self.nodes = nodes;
        self.reactions = reactions;
        self.bodies = bodies;
        self.spin = spin;
        self.torques = torques;
        self.time = time;
        Some(())
    }
}
