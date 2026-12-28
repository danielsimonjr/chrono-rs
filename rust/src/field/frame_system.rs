//! ChLinkFieldFrame in a coupled implicit Euler step. One model owns the
//! displacement field and optionally a temperature field. The rigid frames
//! and the field share one constrained mechanical solve.

use super::fe_model::FieldModel;
use super::frame_link::FieldFrameLink;
use super::model::{
    euler_implicit, DeformationModel, Error, Implicit, NewtonReport, MAX_FACTOR_ENTRIES, MAX_NODES,
};
use super::node_field::{FieldKind, NodeField};
use super::thermal_model::{ThermalModel, ThermoDeformationModel};
use crate::constrained_hht::ImplicitSettings;
use crate::linear::CsrMatrix;
use crate::math::{Coordsys, Frame, Quat, Vec3};

/// A body with principal axes at its center of mass. Positions, velocities,
/// and forces are in world coordinates. Spin, moments of inertia and applied
/// torques use the body's principal axes. Loads persist until replaced.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameBody {
    pub pose: Frame,
    pub velocity: Vec3,
    pub spin: Vec3,
    pub mass: f64,
    pub inertia: Vec3,
    pub fixed: bool,
    pub force: Vec3,
    pub torque: Vec3,
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

impl FrameBody {
    fn valid(&self) -> bool {
        self.pose.position.is_finite()
            && (self.pose.rotation.norm() - 1.).abs() <= 1e-12
            && self.velocity.is_finite()
            && self.spin.is_finite()
            && self.mass.is_finite()
            && self.mass > 0.
            && self.inertia.is_finite()
            && xyz(self.inertia).into_iter().all(|j| j > 0.)
            && self.force.is_finite()
            && self.torque.is_finite()
    }

    fn diagonal(&self) -> [f64; 6] {
        [
            self.mass,
            self.mass,
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
        ]
    }
}

/// A displacement or thermo-deformation field linked to rigid bodies.
/// The bodies interact with the field through bilateral constraints only.
#[derive(Clone, Debug)]
pub struct LinkedField<M> {
    model: M,
    bodies: Vec<FrameBody>,
    links: Vec<FieldFrameLink>,
    start_rotations: Vec<Quat>,
    // Rows of Cq over free mechanical coordinates, nodes then moving bodies.
    rows: Vec<Vec<(usize, f64)>>,
}

impl<M> LinkedField<M> {
    pub fn new(model: M) -> Self {
        Self {
            model,
            bodies: Vec::new(),
            links: Vec::new(),
            start_rotations: Vec::new(),
            rows: Vec::new(),
        }
    }

    pub fn model(&self) -> &M {
        &self.model
    }
    pub fn bodies(&self) -> &[FrameBody] {
        &self.bodies
    }
    pub fn links(&self) -> &[FieldFrameLink] {
        &self.links
    }

    pub fn add_body(&mut self, body: FrameBody) -> Result<usize, Error> {
        if !body.valid() || self.bodies.len() >= MAX_NODES {
            return Err(Error::InvalidInput);
        }
        self.bodies.push(body);
        Ok(self.bodies.len() - 1)
    }

    /// Replace the persistent force in world axes and torque in local axes.
    pub fn set_body_load(&mut self, id: usize, force: Vec3, torque: Vec3) -> Result<(), Error> {
        let body = self.bodies.get_mut(id).ok_or(Error::InvalidInput)?;
        if !force.is_finite() || !torque.is_finite() {
            return Err(Error::InvalidInput);
        }
        body.force = force;
        body.torque = torque;
        Ok(())
    }

    /// Constraint violation in link coordinates (m).
    pub fn violation(&self, id: usize) -> Option<Vec3>
    where
        M: FieldModel,
    {
        let link = self.links.get(id)?;
        let body = self.bodies[link.constrained_body()].pose;
        let field = self.displacement().ok()?;
        Some(vector(&link.constraint_violation(&field, body).ok()?))
    }

    /// Moment of the body's reaction about its mass center in world axes (N m).
    pub fn reaction_moment(&self, id: usize) -> Option<Vec3> {
        let link = self.links.get(id)?;
        let body = self.bodies[link.constrained_body()].pose;
        let at = link.frame_node_abs(body).ok()?;
        Some((at.position - body.position).cross(at.rotation.rotate(link.reaction_on_body())))
    }

    fn body_dofs(&self) -> usize {
        self.bodies.iter().filter(|b| !b.fixed).count() * 6
    }
}

impl<M: FieldModel> LinkedField<M> {
    pub(crate) fn displacement(&self) -> Result<NodeField, Error> {
        let index = self
            .model
            .field_kinds()
            .iter()
            .position(|k| *k == FieldKind::Displacement3D)
            .ok_or(Error::InvalidInput)?;
        self.model.field(index).ok_or(Error::InvalidInput)
    }

    /// Add three bilateral rows at a node. The optional attachment frame is
    /// in body coordinates. By default it starts at the node with body axes.
    pub fn attach(
        &mut self,
        node: usize,
        body: usize,
        local: Option<Coordsys>,
    ) -> Result<usize, Error> {
        let b = self.bodies.get(body).ok_or(Error::InvalidInput)?;
        let field = self.displacement()?;
        let d = field.node_data(node).ok_or(Error::InvalidInput)?;
        if self.links.len() >= MAX_NODES
            || (d.is_fixed() && b.fixed)
            || self
                .links
                .iter()
                .any(|l| l.node() == node && l.constrained_body() == body)
        {
            return Err(Error::InvalidInput);
        }
        let mut link = FieldFrameLink::new(&field, node, b.pose, None)
            .map_err(|_| Error::InvalidInput)?
            .with_body(body);
        if let Some(at) = local {
            if (at.rotation.norm() - 1.).abs() > 1e-12 || !at.rotation.is_finite() {
                return Err(Error::InvalidInput);
            }
            link.set_attach_reference_in_body_coords(at)
                .map_err(|_| Error::InvalidInput)?;
        }
        self.links.push(link);
        Ok(self.links.len() - 1)
    }
}

// The two physics blocks share temperatures at each iterate. As in
// ChFEModelThermoDeformation the tangent has no thermal cross blocks.
pub(crate) trait Coupled: Implicit + FieldModel {
    fn mechanics(&self) -> &DeformationModel;
    fn heat_mut(&mut self) -> Option<&mut ThermalModel>;
}

impl Coupled for DeformationModel {
    fn mechanics(&self) -> &DeformationModel {
        self
    }
    fn heat_mut(&mut self) -> Option<&mut ThermalModel> {
        None
    }
}

impl Coupled for ThermoDeformationModel {
    fn mechanics(&self) -> &DeformationModel {
        ThermoDeformationModel::mechanics(self)
    }
    fn heat_mut(&mut self) -> Option<&mut ThermalModel> {
        Some(&mut self.heat)
    }
}

impl LinkedField<DeformationModel> {
    /// Advance the field and all attached bodies together. A failed solve
    /// preserves both their states and the previous reactions.
    pub fn step_euler_implicit(
        &mut self,
        dt: f64,
        settings: ImplicitSettings,
    ) -> Result<NewtonReport, Error> {
        euler_implicit(self, dt, settings)
    }
}

impl LinkedField<ThermoDeformationModel> {
    /// Advance the coupled fields and all attached bodies together.
    pub fn step_euler_implicit(
        &mut self,
        dt: f64,
        settings: ImplicitSettings,
    ) -> Result<NewtonReport, Error> {
        euler_implicit(self, dt, settings)
    }
}

impl<M: Coupled> Implicit for LinkedField<M> {
    fn gather(&self) -> (Vec<f64>, Vec<f64>) {
        let (mut x, mut v) = self.model.gather();
        for b in self.bodies.iter().filter(|b| !b.fixed) {
            x.extend(xyz(b.pose.position));
            // Rotation increments relative to the start of this step.
            x.extend([0.; 3]);
            v.extend(xyz(b.velocity));
            v.extend(xyz(b.spin));
        }
        (x, v)
    }

    fn begin_step(&mut self) {
        self.model.begin_step();
        self.start_rotations = self.bodies.iter().map(|b| b.pose.rotation).collect();
        for link in &mut self.links {
            link.state_scatter_reactions(0, &[0.; 3])
                .expect("three finite components");
        }
    }

    fn scatter(&mut self, x: &[f64], v: &[f64]) {
        let mut offset = v.len() - self.body_dofs();
        self.model.scatter(&x[..offset], &v[..offset]);
        for (b, &q) in self.bodies.iter_mut().zip(&self.start_rotations) {
            if b.fixed {
                continue;
            }
            let delta = vector(&x[offset + 3..]);
            b.pose = Frame::new(
                vector(&x[offset..]),
                (q * Quat::from_axis_angle(delta, delta.norm())).normalized(),
            );
            b.velocity = vector(&v[offset..]);
            b.spin = vector(&v[offset + 3..]);
            offset += 6;
        }
    }

    fn newton_residual(&mut self, dt: f64, w: &[f64]) -> Result<Vec<f64>, Error> {
        let (node_offset, size) = self.model.mechanics().offsets();
        let field_dofs = w.len() - self.body_dofs();
        let heat = field_dofs - size;
        let mut rhs = self.model.newton_residual(dt, &w[..field_dofs])?;
        let mut body_offset = Vec::with_capacity(self.bodies.len());
        for b in &self.bodies {
            if !b.valid() {
                return Err(Error::InvalidInput);
            }
            body_offset.push((!b.fixed).then_some(rhs.len() - heat));
            if b.fixed {
                continue;
            }
            let iw = Vec3::new(
                b.inertia.x * b.spin.x,
                b.inertia.y * b.spin.y,
                b.inertia.z * b.spin.z,
            );
            let torque = b.torque - b.spin.cross(iw);
            let loads = xyz(b.force).into_iter().chain(xyz(torque));
            for (m, f) in b.diagonal().into_iter().zip(loads) {
                rhs.push(m * w[rhs.len()] + dt * f);
            }
        }

        self.rows.clear();
        let field = self.displacement()?;
        for link in &mut self.links {
            let id = link.constrained_body();
            let pose = self.bodies[id].pose;
            let c = link
                .constraint_violation(&field, pose)
                .map_err(|_| Error::InvalidInput)?;
            // ChSystem loads Cqᵀ λ with the preceding correction's rows,
            // then updates the Jacobians for StateSolveCorrection.
            let mut reaction = [0.; 9];
            link.load_residual_cql(0, 3, 0, &mut reaction, &xyz(link.reaction_on_node()), dt)
                .map_err(|_| Error::SolveFailed)?;
            for (offset, load) in [
                (node_offset[link.node()], &reaction[..3]),
                (body_offset[id], &reaction[3..]),
            ] {
                if let Some(o) = offset {
                    for (r, f) in rhs[heat + o..].iter_mut().zip(load) {
                        *r += f;
                    }
                }
            }
            let (node, translation, rotation) = link
                .load_constraint_jacobians(&field, pose)
                .map_err(|_| Error::InvalidInput)?;
            for i in 0..3 {
                let mut row = Vec::with_capacity(9);
                if let Some(o) = node_offset[link.node()] {
                    row.extend(node[i].into_iter().enumerate().map(|(k, a)| (o + k, a)));
                }
                if let Some(o) = body_offset[id] {
                    row.extend(
                        translation[i]
                            .into_iter()
                            .chain(rotation[i])
                            .enumerate()
                            .map(|(k, a)| (o + k, a)),
                    );
                }
                // ChTimestepperEulerImplicit checks |C| and |R| at the iterate.
                self.rows.push(row);
                rhs.push(c[i]);
            }
        }
        if !rhs.iter().all(|v| v.is_finite()) {
            return Err(Error::SolveFailed);
        }
        Ok(rhs)
    }

    fn newton_solve(&mut self, dt: f64, rhs: &[f64]) -> Result<Vec<f64>, Error> {
        let m = self.model.mechanics();
        let (offsets, n) = m.offsets();
        let h = m.assemble(&offsets, n, dt * dt, dt, 1.)?;
        let free = n + self.body_dofs();
        let size = free + self.rows.len();
        let (thermal, mechanical) = rhs.split_at(rhs.len() - size);
        let mut delta = if thermal.is_empty() {
            Vec::new()
        } else {
            self.model
                .heat_mut()
                .ok_or(Error::InvalidInput)?
                .newton_solve(dt, thermal)?
        };
        let mut border: Vec<_> = self
            .bodies
            .iter()
            .filter(|b| !b.fixed)
            .flat_map(FrameBody::diagonal)
            .enumerate()
            .map(|(i, x)| (n + i, n + i, x))
            .collect();
        for (k, row) in self.rows.iter().enumerate() {
            for &(j, a) in row {
                border.push((free + k, j, a));
                border.push((j, free + k, a));
            }
        }
        // [ H  Cqᵀ ] [ Δv     ] = [ R     ]
        // [ Cq  0  ] [ −dt Δλ ]   [ −C/dt ]
        let matrix = CsrMatrix::bordered(size, &[(0, &h)], border, MAX_FACTOR_ENTRIES)
            .map_err(|_| Error::SolveFailed)?;
        let mut r = mechanical.to_vec();
        for c in &mut r[free..] {
            *c = -*c / dt;
        }
        let solved = DeformationModel::solve(&matrix, &r)?;
        delta.extend_from_slice(&solved[..free]);
        for (link, dl) in self.links.iter_mut().zip(solved[free..].as_chunks::<3>().0) {
            let next = link.reaction_on_node() - vector(dl) / dt;
            link.state_scatter_reactions(0, &xyz(next))
                .map_err(|_| Error::SolveFailed)?;
        }
        Ok(delta)
    }

    fn time(&self) -> f64 {
        self.model.time()
    }
    fn set_time(&mut self, time: f64) {
        self.model.set_time(time);
    }
    fn end_step(&mut self) -> Result<(), Error> {
        if !self.bodies.iter().all(FrameBody::valid) {
            return Err(Error::SolveFailed);
        }
        self.model.end_step()?;
        for l in &mut self.links {
            l.update(self.model.time())
                .map_err(|_| Error::InvalidInput)?;
        }
        Ok(())
    }
}
