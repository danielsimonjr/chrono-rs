// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The time step of `ChSystemMulticoreNSC` (ChSystemMulticore.cpp,
//! ChSystemMulticoreNSC.cpp and ChIterativeSolverMulticoreNSC.cpp): `Setup`,
//! `UpdateRigidBodies` with `ChBody::VariablesFbLoadForces` and
//! `VariablesQbLoadSpeed`, the multicore collision system
//! ([`CollisionSystem`]) and `ReportContacts` with the composite material of
//! `ChContactContainerMulticoreNSC::AddContact`, the rows of
//! `ChConstraintRigidRigid` ([`RigidRigid`]), the NORMAL, SLIDING and
//! SPINNING stages of `RunTimeStep` with `SetR`, `ComputeImpulses`, and the
//! scatter of `AdvanceDynamics` with `ChBody::VariablesQbIncrementPosition`
//! and `VariablesQbSetSpeed`.
//!
//! Bodies are plain `ChBody` objects posed at their centers of mass, one
//! thread. A body keeps its quaternion derivative as `ChFrameMoving` does,
//! and its angular velocity is read back through Gl, so a replay follows the
//! compiled rounding. Units are SI: kg, m, s, N; linear velocities in the
//! world frame (m/s), angular velocities in the body frame (rad/s) unless a
//! name says otherwise. The rows of `ChLinkLock` links are computed at the
//! start of each step ([`SystemNsc::add_link`], [`super::links`]); other
//! bilateral rows enter as inputs ([`SystemNsc::set_bilaterals`]).

use super::constraints::{
    BilateralRow, Body as RowBody, NodeInput, RigidRigid, ShaftColumns, MAX_BODIES,
};
use super::contacts::{AddContactCallback, AddedContact, ContactContainer, ContactHooks};
use super::force_network::{network, ContactLoad, ForceNetwork, NetworkBodies, NetworkOptions};
use super::links::{link_rows, LinkLock, MAX_LINKS};
use super::loads::{BodyLoads, ShaftLoad};
use super::particles::{particle_neighbors, ParticleContainer, ParticleNeighbors};
use super::settings::{CollisionMeasures, MeasuresContainer, Settings, SolverSettings, SolverType};
use super::shafts::{MotorVariable, Shaft, ShaftLink, ShaftSet};
use super::smc;
use super::solver::{Outcome, RhsUpdate, SolverMemory};
use super::step_timers::{self as phase, run_now, Phases, RunControl, TimedStep};
use super::{Contact, Mode};
use crate::collision::system::{
    BodyState, CollisionOutcome, CollisionSystem, ModelShape, RigidContact, ShapeInstance,
};
use crate::loads::BodyLoad;
use crate::math::{hypot, Quat, Vec3};
use crate::physics::contact_material::{
    CompositeNsc, CompositeSmc, CompositionStrategy, ContactMaterialNsc, ContactMaterialSmc,
};
use std::sync::Arc;

type Matrix3 = [[f64; 3]; 3];

/// `ChCollisionModel` family group and mask of a new model.
const FAMILY: i16 = 1;
const MASK: i16 = 0x7fff;

// ChQuaternion::Cross, in its operation order.
fn cross_q(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

fn half(q: Quat) -> Quat {
    Quat::new(q.w * 0.5, q.x * 0.5, q.y * 0.5, q.z * 0.5)
}

// ChMatrix33 times ChVector3, row by row from the left.
fn mat_vec(m: &Matrix3, v: Vec3) -> Vec3 {
    let row = |r: &[f64; 3]| r[0] * v.x + r[1] * v.y + r[2] * v.z;
    Vec3::new(row(&m[0]), row(&m[1]), row(&m[2]))
}

fn unit(q: Quat) -> bool {
    let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    q.is_finite() && (n - 1.).abs() <= 1e-9
}

/// A rigid body of the multicore system (`ChBody` with
/// `ChVariablesBodyOwnMass`).
#[derive(Clone, Debug, PartialEq)]
pub struct RigidBody {
    mass: f64,
    inertia: Matrix3,
    inverse_inertia: Matrix3,
    position: Vec3,
    rotation: Quat,
    velocity: Vec3,
    rotation_dt: Quat,
    fixed: bool,
    collide: bool,
}

impl RigidBody {
    /// A body at rest: mass in kg, the moments (`SetInertiaXX`) and products
    /// (`SetInertiaXY`: xy, xz, yz) of inertia in the body frame in kg m²,
    /// the center of mass in m and a unit orientation. The inverse inertia
    /// is Eigen's 3 × 3 inverse, as `ChVariablesBodyOwnMass::SetBodyInertia`
    /// forms it. `None` for a nonpositive or non-finite mass, a singular or
    /// non-finite inertia, or a rotation that is not a unit quaternion.
    pub fn new(
        mass: f64,
        moments: Vec3,
        products: Vec3,
        position: Vec3,
        rotation: Quat,
    ) -> Option<Self> {
        let inertia = [
            [moments.x, products.x, products.y],
            [products.x, moments.y, products.z],
            [products.y, products.z, moments.z],
        ];
        if !(mass.is_finite() && mass > 0. && mass.recip().is_finite())
            || !moments.is_finite()
            || !products.is_finite()
            || !position.is_finite()
            || !unit(rotation)
        {
            return None;
        }
        let inverse_inertia = crate::field::stress::inverse(&inertia)?;
        Some(Self {
            mass,
            inertia,
            inverse_inertia,
            position,
            rotation,
            velocity: Vec3::ZERO,
            rotation_dt: Quat::new(0., 0., 0., 0.),
            fixed: false,
            collide: true,
        })
    }

    /// `SetPos` and `SetRot`: the center of mass in m and a unit orientation.
    /// As `ChBody::SetRot`, the stored quaternion derivative is kept, so a
    /// prescribed angular velocity is set after the pose. Returns false and
    /// keeps the pose for a non-finite position or a rotation that is not a
    /// unit quaternion.
    pub fn set_pose(&mut self, position: Vec3, rotation: Quat) -> bool {
        let ok = position.is_finite() && unit(rotation);
        if ok {
            self.position = position;
            self.rotation = rotation;
        }
        ok
    }

    /// `SetPosDt` in m/s. Returns false and keeps the velocity if it is not
    /// finite.
    pub fn set_velocity(&mut self, v: Vec3) -> bool {
        let ok = v.is_finite();
        if ok {
            self.velocity = v;
        }
        ok
    }

    /// `SetAngVelParent`: the quaternion derivative ½ (0, ω) q of an angular
    /// velocity in the world frame (rad/s). False for a non-finite value.
    pub fn set_angular_velocity_parent(&mut self, w: Vec3) -> bool {
        let ok = w.is_finite();
        if ok {
            self.rotation_dt = half(cross_q(Quat::new(0., w.x, w.y, w.z), self.rotation));
        }
        ok
    }

    /// `SetAngVelLocal`: the quaternion derivative ½ q (0, ω) of an angular
    /// velocity in the body frame (rad/s). False for a non-finite value.
    pub fn set_angular_velocity_local(&mut self, w: Vec3) -> bool {
        let ok = w.is_finite();
        if ok {
            self.rotation_dt = half(cross_q(self.rotation, Quat::new(0., w.x, w.y, w.z)));
        }
        ok
    }

    /// `SetRotDt`: the quaternion derivative itself, 1/s. False for a
    /// non-finite value.
    pub fn set_rotation_dt(&mut self, q: Quat) -> bool {
        let ok = q.is_finite();
        if ok {
            self.rotation_dt = q;
        }
        ok
    }

    /// `SetPos`: the center of mass, m. False, with the position
    /// unchanged, for a non-finite value.
    pub fn set_position(&mut self, p: Vec3) -> bool {
        let ok = p.is_finite();
        if ok {
            self.position = p;
        }
        ok
    }

    /// `SetRot`: the orientation as given, not normalized. False, with the
    /// rotation unchanged, for a non-finite value or a norm outside 0.5 to
    /// 1.5. A step refuses a body whose squared norm is more than 1e-9 from
    /// 1, so a caller normalizes a rotation read with few digits.
    pub fn set_rotation(&mut self, q: Quat) -> bool {
        let n = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        let ok = q.is_finite() && n > 0.5 && n < 1.5;
        if ok {
            self.rotation = q;
        }
        ok
    }

    /// `SetFixed`: a fixed body is inactive, with zero inverse mass.
    pub fn set_fixed(&mut self, fixed: bool) {
        self.fixed = fixed;
    }

    /// `EnableCollision`.
    pub fn enable_collision(&mut self, collide: bool) {
        self.collide = collide;
    }

    pub fn mass(&self) -> f64 {
        self.mass
    }
    pub fn fixed(&self) -> bool {
        self.fixed
    }
    /// Center of mass, m.
    pub fn position(&self) -> Vec3 {
        self.position
    }
    /// Orientation, as stored (not normalized after a step).
    pub fn rotation(&self) -> Quat {
        self.rotation
    }
    /// Linear velocity, m/s.
    pub fn velocity(&self) -> Vec3 {
        self.velocity
    }
    /// `GetAngVelLocal`: Gl(q) applied to the quaternion derivative, rad/s.
    pub fn angular_velocity_local(&self) -> Vec3 {
        crate::mbd_matrix::gl_times_q(self.rotation, self.rotation_dt)
    }
    /// `GetAngVelParent`: Gw(q) applied to the quaternion derivative, rad/s.
    pub fn angular_velocity_parent(&self) -> Vec3 {
        let (q, d) = (self.rotation, self.rotation_dt);
        let (e0, e1, e2, e3) = (2. * q.w, 2. * q.x, 2. * q.y, 2. * q.z);
        Vec3::new(
            -e1 * d.w + e0 * d.x + -e3 * d.y + e2 * d.z,
            -e2 * d.w + e3 * d.x + e0 * d.y + -e1 * d.z,
            -e3 * d.w + -e2 * d.x + e1 * d.y + e0 * d.z,
        )
    }
    /// `GetRotDt`, 1/s.
    pub fn rotation_dt(&self) -> Quat {
        self.rotation_dt
    }
    /// `GetInvInertia`, 1/(kg m²).
    pub fn inverse_inertia(&self) -> Matrix3 {
        self.inverse_inertia
    }
}

/// Counters of one step: the rigid contacts that the collision system
/// reported, the iterations of all stages (the size of `maxd_hist`, as
/// `GetSolver()->GetIterations()` reads it) and the residual of the last
/// solve (`measures.solver.residual`, kept from an earlier step when no
/// solve ran).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepReport {
    pub contacts: usize,
    pub iterations: usize,
    pub residual: f64,
}

/// Contacts of the 3-DOF container in one step: with rigid shapes and
/// between two particles (each pair once; a fluid has none).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContainerCounts {
    pub rigid_contacts: usize,
    pub pairs: usize,
    /// Entries of all neighbour lists, each particle itself included
    /// (`num_particle_contacts`).
    pub neighbors: usize,
}

/// What the last step left in the data manager: the contacts, the impulses
/// and the rows they act on.
#[derive(Clone, Debug)]
struct StepData {
    contacts: Vec<RigidContact>,
    materials: Vec<Contact>,
    rows: RigidRigid,
    gamma: Vec<f64>,
    step: f64,
    // Entries of the neighbour lists of the particles.
    neighbors: usize,
    // The velocities of the solve (`host_data.v`).
    velocity: Vec<f64>,
    // The impulses of the applied forces on the bodies (`host_data.hf`).
    applied: Vec<f64>,
    // The right-hand side of the last stage (`host_data.R`) and the layout.
    stage_rhs: Vec<f64>,
    mode: Mode,
    // The centers of the shapes in the collision run.
    shape_position: Vec<Vec3>,
}

/// `ChSystemMulticoreNSC` with its `ChCollisionSystemChronoMulticore` and
/// `ChContactContainerMulticoreNSC`.
///
/// ChSettings.h documents `solver.solver_type` as the solver that will be
/// used, but the compiled step runs the solver object that
/// `ChangeSolverType` created last (APGD from the constructor of
/// ChIterativeSolverMulticore, ChIterativeSolverMulticore.cpp:49): setting
/// the field alone changes nothing. With `compiled_quirks` false the step
/// runs `solver_type` of the settings; with true it runs the solver of the
/// last [`SystemNsc::change_solver_type`], as compiled.
///
/// With `update_rhs`, the compiled APGD calls `UpdateR` through the
/// `rigid_rigid` pointer of the solver object, which nothing sets
/// (ChSolverMulticore.cpp:34 leaves it NULL; ChSolverMulticoreAPGD.cpp:34
/// dereferences it), so the step crashes after its first APGD iteration
/// that does not stop. With `compiled_quirks` false the step runs the
/// documented update with the constraints of the data manager; with true
/// an APGD step with `update_rhs` is refused.
#[derive(Clone, Debug)]
pub struct SystemNsc {
    compiled_quirks: bool,
    // The solver object of ChIterativeSolverMulticoreNSC.
    kind: SolverType,
    bodies: Vec<RigidBody>,
    // Material of each stored collision shape, in storage order.
    materials: Vec<ContactMaterialNsc>,
    collision: CollisionSystem,
    solver: SolverSettings,
    gravity: Vec3,
    time: f64,
    measures: MeasuresContainer,
    hooks: ContactHooks<ContactMaterialNsc>,
    contact_limit: usize,
    // The link constraints of the system descriptor for the next steps.
    bilaterals: Vec<BilateralRow>,
    // The ChLinkLock links whose rows each step computes first.
    links: Vec<LinkLock>,
    // Step lengths, lambda_max and the power vector between solves.
    memory: SolverMemory,
    last: Option<StepData>,
    // The 3-DOF container of Add3DOFContainer.
    particles: Option<ParticleContainer>,
    // The shafts, their items and the motor variables.
    shafts: ShaftSet,
    // The body loads of a ChLoadContainer.
    loads: BodyLoads,
    // system_timer, its clock and the thread counts.
    control: RunControl,
}

impl Default for SystemNsc {
    fn default() -> Self {
        Self::new()
    }
}

impl SystemNsc {
    /// An empty system with the defaults of `ChSystemMulticoreNSC`: the
    /// solver settings of ChSettings.h, gravity (0, 0, -9.81) of `ChSystem`
    /// and the collision settings of `collision_settings` (envelope 0, a
    /// 10 × 10 × 10 grid, the hybrid narrowphase), which `PreProcess` copies
    /// into the collision system.
    pub fn new() -> Self {
        Self::with_quirks(false)
    }

    /// [`Self::new`] with the choice of the solver described on
    /// [`SystemNsc`] and the inverse inertia of a fixed shaft
    /// ([`ShaftSet::inverse_inertia`]); the collision system keeps its
    /// documented behavior.
    pub fn with_quirks(compiled_quirks: bool) -> Self {
        let mut collision = CollisionSystem::new(false);
        collision.set_envelope(0.).expect("zero envelope");
        Self {
            compiled_quirks,
            kind: SolverType::Apgd,
            bodies: Vec::new(),
            materials: Vec::new(),
            collision,
            solver: SolverSettings::default(),
            gravity: Vec3::new(0., 0., -9.81),
            time: 0.,
            measures: MeasuresContainer::default(),
            hooks: ContactHooks::default(),
            contact_limit: super::solver::MAX_CONTACTS,
            bilaterals: Vec::new(),
            links: Vec::new(),
            memory: SolverMemory::default(),
            last: None,
            particles: None,
            shafts: ShaftSet::default(),
            loads: BodyLoads::default(),
            control: RunControl::new(false),
        }
    }

    /// `GetSettings`: the solver settings, the step size and the gravity of
    /// the last `Setup`, with the defaults of [`Settings`] before the first
    /// step (`gravity` is that of the system here, zero in C++ until
    /// `Setup`).
    pub fn settings(&self) -> Settings {
        let g = self.gravity;
        Settings {
            solver: self.solver,
            step_size: self
                .last
                .as_ref()
                .map_or(Settings::default().step_size, |d| d.step),
            gravity: [g.x, g.y, g.z],
            smooth_contact: false,
        }
    }

    /// The choice of [`Self::with_quirks`].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `measures` of the data manager after the last step.
    pub fn measures(&self) -> &MeasuresContainer {
        &self.measures
    }

    /// `ChIterativeSolverMulticore::GetResidual`: the residual of the last
    /// iteration of the last step that solved a constraint, 0 without one.
    pub fn solver_residual(&self) -> f64 {
        self.measures.solver.last_residual()
    }

    /// `SetMaterialCompositionStrategy`: the laws that combine the materials
    /// of two shapes in the next steps.
    pub fn set_material_composition_strategy(
        &mut self,
        strategy: impl CompositionStrategy + Send + Sync + 'static,
    ) {
        self.hooks.set_strategy(Arc::new(strategy));
    }

    /// `RegisterAddContactCallback`: `callback` may change the composite
    /// material of every contact that the collision system reports in the
    /// next steps; `None` removes it. The contact it receives holds the
    /// points in the world frame, as `ChCollisionInfo` documents; the
    /// compiled call adds the position of each body to its point
    /// (ChContactContainerMulticoreNSC.cpp:149), which `compiled_quirks`
    /// gives. A composite value that is negative or not finite refuses the
    /// step.
    pub fn register_add_contact_callback(
        &mut self,
        callback: Option<AddContactCallback<CompositeNsc>>,
    ) {
        self.hooks.callback = callback;
    }

    /// `SetContactContainer`: the callback of `container` replaces that of
    /// the present one. False, with nothing changed, for the container of a
    /// smooth-contact system, which C++ ignores without a message. Contacts
    /// added for the next step belong to the system and stay.
    ///
    /// Every C++ container registers its callback in the data manager of
    /// the system (ChContactContainerMulticore.h:44). So with
    /// `compiled_quirks` the callback of an ignored container replaces the
    /// old one, and a container without a callback leaves the old one.
    pub fn set_contact_container(&mut self, container: ContactContainer) -> bool {
        let (callback, own) = match container {
            ContactContainer::Nsc(callback) => (callback, true),
            ContactContainer::Smc(callback) => (callback.map(AddContactCallback::foreign), false),
        };
        if self.compiled_quirks {
            self.hooks.callback = callback.or(self.hooks.callback.take());
        } else if own {
            self.hooks.callback = callback;
        }
        own
    }

    /// `GetAddContactCallback`.
    pub fn add_contact_callback(&self) -> Option<&AddContactCallback<CompositeNsc>> {
        self.hooks.callback.as_ref()
    }

    /// `AddContact` for the next step only: a contact of the caller, after
    /// those of the collision system, as a custom collision callback adds
    /// it. It counts unless both bodies are inactive, with the lower body index first. With
    /// `materials` it is `AddContact(cinfo, mat1, mat2)`; without them
    /// `AddContact(cinfo)`, which takes the materials of the two shapes
    /// here: the compiled overload stores no composite material, so that
    /// the step reads past the material arrays. The callback of
    /// [`Self::register_add_contact_callback`] does not see it. False, with
    /// nothing added, for bodies out of range or equal, shapes that are not
    /// on the bodies when `materials` is `None`, an invalid material, a
    /// normal that is not a unit vector, a value that is not finite, an
    /// effective radius not above zero or more than
    /// [`super::contacts::MAX_ADDED_CONTACTS`] contacts.
    pub fn add_contact(&mut self, contact: AddedContact<ContactMaterialNsc>) -> bool {
        self.hooks
            .add(contact, self.bodies.len(), self.collision.shapes())
    }

    /// The number of contacts that wait for the next step.
    pub fn added_contacts(&self) -> usize {
        self.hooks.added.len()
    }

    /// Remove the contacts that wait for the next step. A refused step keeps
    /// them, so a list that passes the contact limit refuses every step until
    /// it is cleared.
    pub fn clear_added_contacts(&mut self) {
        self.hooks.added.clear();
    }

    /// The contacts that the collision system reports at the current poses
    /// with their composite materials, before the callback of
    /// [`Self::register_add_contact_callback`] and without the contacts of
    /// [`Self::add_contact`]. `None` as a step refuses its collision passes.
    pub fn candidate_contacts(&self) -> Option<Vec<(RigidContact, CompositeNsc)>> {
        let (_, _, states) = load(&self.bodies, self.gravity, 1.);
        let bounds = match self.particles.as_ref().filter(|p| !p.is_empty()) {
            Some(p) => {
                let n = particle_neighbors(p.positions(), p.settings())?;
                Some((n.min, n.max))
            }
            None => None,
        };
        let outcome = self.collision.run_bounded(&states, bounds)?;
        self.hooks.candidates(outcome.contacts, &self.materials)
    }

    /// `GetBodyAppliedForce` and `GetBodyAppliedTorque` of every body in the
    /// last step: six values per body, the applied force in the world frame
    /// (N) and the torque in the body frame (N·m) with the gyroscopic term,
    /// without the contact and constraint forces. Zero before a step and for
    /// a body added since.
    pub fn applied_forces(&self) -> Vec<f64> {
        let (hf, h) = self
            .last
            .as_ref()
            .map_or((&[][..], 1.), |d| (&d.applied, d.step));
        applied_forces(hf, h, self.bodies.len())
    }

    /// `CalculateConstraintViolation`: `Cq v + b` of every bilateral row of
    /// the last step at its new velocities (m/s, rad/s); the largest
    /// magnitude is the value that C++ returns. The rows are those that the
    /// step solved.
    pub fn constraint_violation(&self) -> Vec<f64> {
        self.last
            .as_ref()
            .map_or(Vec::new(), |d| d.rows.bilateral_residuals(&d.velocity))
    }

    /// `GetNumContacts`: the rigid contacts, the rigid-particle contacts and
    /// the neighbour entries of the particles of the last step, each
    /// particle itself included, as C++ adds them.
    pub fn contact_count(&self) -> usize {
        let c = self.container_counts().unwrap_or_default();
        self.contacts().len() + c.rigid_contacts + c.neighbors
    }

    /// The right-hand side of the last stage of the last step
    /// (`host_data.R`, one value per constraint); empty before a step and
    /// when no stage ran.
    pub fn stage_rhs(&self) -> &[f64] {
        self.last.as_ref().map_or(&[], |d| &d.stage_rhs)
    }

    /// The layout of the rows of the last step (`solver_mode`).
    pub fn last_mode(&self) -> Option<Mode> {
        self.last.as_ref().map(|d| d.mode)
    }

    /// The force network of the last step (`UpdateNetwork` of
    /// ChMulticoreVisualizationVSG): the contacts with a normal force past
    /// the threshold as half-segments from each body or shape center to the
    /// contact point. Body centers are the current ones and shape centers
    /// those of the collision run, as in C++. `None` for invalid options.
    pub fn force_network(&self, options: &NetworkOptions) -> Option<ForceNetwork> {
        let reports = self.report_contacts()?;
        let (contacts, materials, shapes): (&[_], &[_], &[_]) = match &self.last {
            Some(d) => (&d.contacts, &d.materials, &d.shape_position),
            None => (&[], &[], &[]),
        };
        let loads: Vec<ContactLoad> = contacts
            .iter()
            .zip(materials)
            .zip(&reports)
            .map(|((c, m), r)| ContactLoad {
                contact: *c,
                normal: r.force.x,
                tangential: hypot(r.force.y, r.force.z),
                friction: m.friction[0],
                displacement: 0.,
            })
            .collect();
        network(
            options,
            &loads,
            &network_bodies(&self.bodies, &self.collision, shapes)?,
        )
    }

    /// The velocity of every column after the last solve (`host_data.v`):
    /// six per body, one per shaft and motor, three per sorted particle.
    pub fn velocities(&self) -> &[f64] {
        self.last.as_ref().map_or(&[], |d| &d.velocity)
    }

    /// `Add3DOFContainer` with a `ChParticleContainer`: the particles take
    /// part in every later step (see [`super::particles`]), replacing an
    /// earlier container.
    pub fn set_particles(&mut self, container: ParticleContainer) {
        self.particles = Some(container);
    }

    /// The particle container, if any.
    pub fn particles(&self) -> Option<&ParticleContainer> {
        self.particles.as_ref()
    }

    /// The installed container for editing between steps: `SetPos` and
    /// `SetPosDt` ([`ParticleContainer::set_position`],
    /// [`ParticleContainer::set_velocity`]) act on the next step.
    pub fn particles_mut(&mut self) -> Option<&mut ParticleContainer> {
        self.particles.as_mut()
    }

    /// The counts of the container in the last step
    /// (`num_rigid_particle_contacts` and `num_particle_contacts` of the
    /// collision data and the particle pairs of `ChParticleContainer`); zero before the first step and after
    /// a change of container or bodies, as [`Self::particle_contact_forces`].
    /// `None` without a container.
    pub fn container_counts(&self) -> Option<ContainerCounts> {
        self.particles.as_ref()?;
        Some(
            self.last_nodes()
                .map_or_else(ContainerCounts::default, |(d, ..)| {
                    let n = d.rows.problem().nodes();
                    ContainerCounts {
                        rigid_contacts: n.boundary.len(),
                        pairs: n.pairs,
                        neighbors: d.neighbors,
                    }
                }),
        )
    }

    /// `AddBody` with the collision model of the body: each shape with its
    /// contact material (family 1, mask 0x7fff). Returns the body index, or
    /// `None` with nothing added for more than [`MAX_BODIES`] bodies or a shape or
    /// material that the collision system or `ChContactMaterialNSC` rejects.
    pub fn add_body(
        &mut self,
        body: RigidBody,
        shapes: &[(ShapeInstance, ContactMaterialNsc)],
    ) -> Option<usize> {
        let index = self.bodies.len();
        if index >= MAX_BODIES || shapes.iter().any(|(_, m)| !m.valid()) {
            return None;
        }
        let (collision, materials) = add_shapes(
            &self.collision,
            &self.materials,
            index,
            (FAMILY, MASK),
            shapes,
        )?;
        self.collision = collision;
        self.materials = materials;
        self.bodies.push(body);
        Some(index)
    }

    /// The bodies, indexed as `ChBody::GetIndex`.
    pub fn bodies(&self) -> &[RigidBody] {
        &self.bodies
    }

    /// `AddShaft` (see [`super::shafts`]): the shaft index, or `None` with
    /// nothing added as [`ShaftSet::add_shaft`] refuses.
    pub fn add_shaft(&mut self, shaft: Shaft) -> Option<usize> {
        self.shafts.add_shaft(shaft)
    }

    /// Replace the state of shaft `index` between steps, as
    /// [`ShaftSet::set_shaft`].
    pub fn set_shaft(&mut self, index: usize, shaft: Shaft) -> bool {
        self.shafts.set_shaft(index, shaft)
    }

    /// The shafts, their items, the motor variables and the item reactions
    /// of the last step.
    pub fn shafts(&self) -> &ShaftSet {
        &self.shafts
    }

    /// `Add` of a shaft item on existing shafts and bodies: its index, or
    /// `None` with nothing added.
    pub fn add_shaft_link(&mut self, link: ShaftLink) -> Option<usize> {
        self.shafts.add_link(link, self.bodies.len())
    }

    /// `Add` of an item that applies torques to shafts, as
    /// [`ShaftSet::add_load`].
    pub fn add_shaft_load(&mut self, load: ShaftLoad) -> Option<usize> {
        self.shafts.add_load(load)
    }

    /// `Add` of a load to the `ChLoadContainer` of the system, as
    /// [`BodyLoads::add`]. `ChSystemMulticore` ignores the loads of a
    /// container, as a step does with `compiled_quirks`.
    pub fn add_body_load(&mut self, load: BodyLoad) -> Option<usize> {
        self.loads.add(load, &self.bodies)
    }

    /// `AddLink` of a motor with one variable (its column only; the rows
    /// of the motor link enter through `set_bilaterals`).
    pub fn add_motor(&mut self, motor: MotorVariable) -> Option<usize> {
        self.shafts.add_motor(motor)
    }

    /// The speed of motor `index` in the next step, as
    /// [`ShaftSet::set_motor_speed`].
    pub fn set_motor_speed(&mut self, index: usize, speed: f64) -> bool {
        self.shafts.set_motor_speed(index, speed)
    }

    /// The body `index` for editing between steps.
    pub fn body_mut(&mut self, index: usize) -> Option<&mut RigidBody> {
        self.bodies.get_mut(index)
    }

    /// The collision system, for its envelope, grid and narrowphase
    /// (`collision_settings`).
    pub fn collision_mut(&mut self) -> &mut CollisionSystem {
        &mut self.collision
    }

    /// Move the triangle shapes of body `body` before the next step: the
    /// vertices of each, relative to the body frame, in the order the body
    /// added them, as `ChVehicleCosimTerrainNodeGranularOMP::UpdateMeshProxy`
    /// writes them into `shape_data.triangle_rigid` (the body pose and
    /// velocity are set with [`Self::body_mut`]). False, with nothing
    /// changed, as [`CollisionSystem::set_body_triangles`] refuses.
    pub fn set_body_triangles(&mut self, body: usize, triangles: &[[Vec3; 3]]) -> bool {
        self.collision.set_body_triangles(body, triangles)
    }

    /// `GetSettings()->solver`. `Setup` overwrites `tol_speed` with
    /// step × tolerance at each step.
    pub fn solver_settings(&self) -> &SolverSettings {
        &self.solver
    }

    /// Replace the solver settings. The step refuses the settings that the
    /// solvers refuse (see [`super::solver`]).
    pub fn set_solver_settings(&mut self, settings: SolverSettings) {
        if !self.compiled_quirks && settings.solver_type != self.solver.solver_type {
            self.memory.reset_power_vector();
        }
        self.solver = settings;
    }

    /// The step lengths, `lambda_max` and the vector of the power iteration
    /// that the measures and the solver object keep between steps.
    pub fn solver_memory(&self) -> &SolverMemory {
        &self.memory
    }

    /// `ChangeSolverType`: the solver of the step and `solver_type` of the
    /// settings. The new solver object starts its power iteration from
    /// ones. ChIterativeSolverMulticoreNSC.cpp:371-397 creates no solver
    /// for CONJUGATE_GRADIENT, MINIMUM_RESIDUAL and the values without a
    /// solver class ([`SolverType::has_solver`]) and keeps the pointer it
    /// deleted. False, with the system unchanged, for a type without a
    /// solver class. [`SolverType::ConjugateGradient`] and
    /// [`SolverType::MinRes`] select ChSolverMulticoreCG and
    /// ChSolverMulticoreMinRes, as a C++ caller that sets the solver object
    /// itself gets them, also with `compiled_quirks`.
    pub fn change_solver_type(&mut self, kind: SolverType) -> bool {
        if !kind.has_solver() {
            return false;
        }
        self.kind = kind;
        self.solver.solver_type = kind;
        self.memory.reset_power_vector();
        true
    }

    /// Largest number of rigid contacts that a step accepts, at most and by
    /// default [`super::solver::MAX_CONTACTS`]. A step with more contacts is
    /// refused. False, with the limit unchanged, above the default.
    pub fn set_contact_limit(&mut self, limit: usize) -> bool {
        let ok = limit <= super::solver::MAX_CONTACTS;
        if ok {
            self.contact_limit = limit;
        }
        ok
    }

    /// The active link constraints of the system descriptor, as
    /// `UpdateLinks` injects them (`Update`, `ConstraintsBiLoad_C` with
    /// 1/step, `bilateral_clamp_speed` and `clamp_bilaterals`,
    /// `ConstraintsBiLoad_Ct`, `LoadConstraintJacobians`), in descriptor
    /// order: every step solves them with the contacts, so a caller with
    /// joints sets the rows of the current state before each step. False,
    /// with the rows unchanged, for more than
    /// [`super::constraints::MAX_BILATERALS`] rows, a body index out of
    /// range, a row on one body or a non-finite value.
    pub fn set_bilaterals(&mut self, rows: &[BilateralRow]) -> bool {
        let ok = bilaterals_valid(rows, self.bodies.len());
        if ok {
            self.bilaterals = rows.to_vec();
        }
        ok
    }

    /// The bilateral rows of the next step.
    pub fn bilaterals(&self) -> &[BilateralRow] {
        &self.bilaterals
    }

    /// `AddLink` of a [`LinkLock`]: every step computes its rows from the
    /// poses at the start of the step (`UpdateLinks`), ahead of the rows of
    /// [`Self::set_bilaterals`]. Returns the link index, or `None` with
    /// nothing added for a body index out of range or more than
    /// [`MAX_LINKS`] links.
    pub fn add_link(&mut self, link: LinkLock) -> Option<usize> {
        add_link(&mut self.links, link, self.bodies.len())
    }

    /// The links of the system, in the order of `AddLink`.
    pub fn links(&self) -> &[LinkLock] {
        &self.links
    }

    /// The rows that the links and [`Self::set_bilaterals`] give a step of
    /// `dt` from the current poses, in descriptor order. `None` for an
    /// invalid step or a non-finite row.
    pub fn bilateral_rows(&self, dt: f64) -> Option<Vec<BilateralRow>> {
        step_rows(
            &self.links,
            &self.bilaterals,
            &self.bodies,
            &self.solver,
            dt,
        )
    }

    /// `SetGravitationalAcceleration`, m/s². False for a non-finite value.
    pub fn set_gravity(&mut self, g: Vec3) -> bool {
        let ok = g.is_finite();
        if ok {
            self.gravity = g;
        }
        ok
    }

    /// Simulation time, s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// The rigid contacts of the last step (`cd_data`), in the order of the
    /// collision system.
    pub fn contacts(&self) -> &[RigidContact] {
        self.last.as_ref().map_or(&[], |d| &d.contacts)
    }

    /// The composite material of each contact of the last step
    /// (`fric_rigid_rigid`, `coh_rigid_rigid`, `compliance_rigid_rigid`).
    pub fn contact_materials(&self) -> &[Contact] {
        self.last.as_ref().map_or(&[], |d| &d.materials)
    }

    /// The impulses of the last step (`host_data.gamma`), in the packed
    /// layout of [`super`], N·s.
    pub fn impulses(&self) -> &[f64] {
        self.last.as_ref().map_or(&[], |d| &d.gamma)
    }

    /// The rows of the last step (`host_data` `D_T`, `M_invD`, `E` and the
    /// row layout), whose [`RigidRigid::problem`] is the Schur problem the
    /// step solved; `None` before the first step.
    pub fn last_rows(&self) -> Option<&RigidRigid> {
        self.last.as_ref().map(|d| &d.rows)
    }

    /// The Lagrange multipliers of the bilateral rows of the last step, as
    /// `SetLagrangeMultiplier` stores them in the constraints, N·s.
    pub fn bilateral_impulses(&self) -> &[f64] {
        self.last.as_ref().map_or(&[], |d| {
            let p = d.rows.problem();
            &d.gamma[p.unilaterals()..p.unilaterals() + p.bilaterals()]
        })
    }

    /// `CalculateContactForces`: six values per body, the contact force in
    /// the world frame (N) and the contact torque in the body frame (N·m),
    /// as `GetBodyContactForce` and `GetBodyContactTorque` read them. Zero
    /// before the first step and without contacts.
    pub fn contact_forces(&self) -> Option<Vec<f64>> {
        match &self.last {
            Some(d) if !d.contacts.is_empty() => d.rows.contact_forces(&d.gamma, d.step),
            _ => Some(vec![0.; 6 * self.bodies.len()]),
        }
    }

    // The 3-DOF rows of the last step: the step data, the first container
    // row, the body count and the particle count of that step. `None`
    // before the first step and when the bodies, the particle count or the
    // kind of the container changed since (the rows then belong to another
    // system).
    fn last_nodes(&self) -> Option<(&StepData, usize, usize, usize)> {
        let d = self.last.as_ref()?;
        let problem = d.rows.problem();
        let np = problem.nodes().particles;
        let nb = d.rows.body_columns() / 6;
        let current = self.particles.as_ref().map_or(0, ParticleContainer::len);
        // Only a fluid has rows without a projection.
        let fluid = self.particles.as_ref()?.fluid_settings().is_some();
        let same_kind = np == 0 || fluid == (problem.nodes().free > 0);
        let offset = 6 * self.bodies.len() + self.shafts.columns();
        (nb == self.bodies.len()
            && np == current
            && same_kind
            && d.rows.particle_offset() == offset)
            .then(|| (d, problem.unilaterals() + problem.bilaterals(), nb, np))
    }

    /// `Ch3DOFContainer::CalculateContactForces` of the particle or fluid
    /// container after the last step (`contact_forces`): `D γ / h` over
    /// the rigid-particle normal rows, plus the same over their tangent
    /// rows when `contact_mu` is not zero, one value per velocity column of
    /// that step (six per body: force in the world frame in N, torque in
    /// the body frame in N·m; one per shaft and motor; then three per
    /// particle). Zero without
    /// rigid-particle contacts, before the first step and after a change
    /// of the bodies or of the particle count; `None` without a container.
    pub fn particle_contact_forces(&self) -> Option<Vec<f64>> {
        let c = self.particles.as_ref()?;
        let columns = 6 * self.bodies.len() + self.shafts.columns() + 3 * c.len();
        let Some((d, start, _, _)) = self.last_nodes() else {
            return Some(vec![0.; columns]);
        };
        let nodes = d.rows.problem().nodes();
        let nfc = nodes.boundary.len();
        if nfc == 0 {
            return Some(vec![0.; d.rows.m_inv_rows()]);
        }
        let mut out = d.rows.column_forces(&d.gamma, d.step, start..start + nfc)?;
        if nodes.boundary_friction {
            let tangent = start + nfc..start + 3 * nfc;
            let t = d.rows.column_forces(&d.gamma, d.step, tangent)?;
            out.iter_mut().zip(t).for_each(|(a, b)| *a += b);
        }
        Some(out)
    }

    /// `Ch3DOFContainer::GetBodyContactForce` and `GetBodyContactTorque`
    /// of body `body` from [`Self::particle_contact_forces`]: the force of
    /// the particles on the body (N, world frame) and its torque (N·m,
    /// body frame). `None` without a container or for a body that the
    /// last step did not hold.
    pub fn particle_body_contact(&self, body: usize) -> Option<(Vec3, Vec3)> {
        let f = self.particle_contact_forces()?;
        let at = |k: usize| Vec3::new(f[k], f[k + 1], f[k + 2]);
        (body < self.bodies.len()).then(|| (at(6 * body), at(6 * body + 3)))
    }

    // The particle columns of `D γ / h` over `count` container rows from
    // `offset`, one vector per sorted particle; zero before the first step.
    fn particle_forces(&self, offset: usize, count: usize) -> Option<Vec<Vec3>> {
        let c = self.particles.as_ref()?;
        let Some((d, start, _, np)) = self.last_nodes() else {
            return Some(vec![Vec3::ZERO; c.len()]);
        };
        let rows = start + offset..start + offset + count;
        let f = d.rows.column_forces(&d.gamma, d.step, rows)?;
        let p = &f[d.rows.particle_offset()..];
        Some(
            (0..np)
                .map(|i| Vec3::new(p[3 * i], p[3 * i + 1], p[3 * i + 2]))
                .collect(),
        )
    }

    /// `ChFluidContainer::GetFluidForce`: the force of the density rows on
    /// every sorted particle after the last step, `D γ / h` over those rows
    /// with the artificial pressure of `PostSolve` in their impulses, N.
    /// `None` without a fluid container.
    pub fn fluid_forces(&self) -> Option<Vec<Vec3>> {
        self.particles.as_ref()?.fluid_settings()?;
        let (boundary, np) = match self.last_nodes() {
            Some((d, ..)) => {
                let n = d.rows.problem().nodes();
                let width = if n.boundary_friction { 3 } else { 1 };
                (width * n.boundary.len(), n.particles)
            }
            None => (0, 0),
        };
        self.particle_forces(boundary, np)
    }

    /// `ChParticleContainer::GetPressureForce`: the force of the normal
    /// particle-particle rows on every sorted particle after the last step,
    /// `D γ / h` over those rows, N. `None` without a particle container
    /// (a fluid has no such rows).
    pub fn pressure_forces(&self) -> Option<Vec<Vec3>> {
        let c = self.particles.as_ref()?;
        if c.fluid_settings().is_some() {
            return None;
        }
        let (boundary, pairs) = match self.last_nodes() {
            Some((d, ..)) => {
                let n = d.rows.problem().nodes();
                let width = if n.boundary_friction { 3 } else { 1 };
                (width * n.boundary.len(), n.pairs)
            }
            None => (0, 0),
        };
        self.particle_forces(boundary, pairs)
    }

    /// `ReportAllContacts` after the last step: the force is (normal,
    /// u, v) of the impulses divided by the step, the torque the spinning
    /// and rolling impulses so divided, as far as the layout of the last
    /// stage that ran (`local_solver_mode`) reaches; the rest is zero.
    pub fn report_contacts(&self) -> Option<Vec<ContactReport>> {
        let Some(d) = &self.last else {
            return Some(Vec::new());
        };
        let nc = d.contacts.len();
        // local_solver_mode can name a wider layout than the impulses of
        // the last step hold (a step whose stages all had zero iterations
        // keeps the mode of an earlier step); ChContactContainerMulticore.cpp
        // then reads past gamma_u. Here the layout of the step bounds it.
        let stored = d.rows.problem().unilaterals() / nc.max(1);
        let mut mode = self.solver.local_solver_mode;
        if mode.width() > stored {
            mode = [Mode::Sliding, Mode::Normal]
                .into_iter()
                .find(|m| m.width() <= stored)
                .unwrap_or(Mode::Normal);
        }
        let g = |i: usize| d.gamma[i] / d.step;
        d.contacts
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let mut force = Vec3::new(g(i), 0., 0.);
                let mut torque = Vec3::ZERO;
                if mode != Mode::Normal {
                    force = Vec3::new(g(i), g(nc + 2 * i), g(nc + 2 * i + 1));
                }
                if mode == Mode::Spinning {
                    let s = 3 * nc + 3 * i;
                    torque = Vec3::new(g(s), g(s + 1), g(s + 2));
                }
                Some(ContactReport {
                    bodies: [c.bodies.0, c.bodies.1],
                    point_a: c.point_a,
                    point_b: c.point_b,
                    plane: contact_plane(c.normal)?,
                    distance: c.depth,
                    effective_radius: c.effective_radius,
                    force,
                    torque,
                })
            })
            .collect()
    }

    // UpdateMaterialSurfaceData: sliding friction and cohesion of the first
    // shape of every body, zero without shapes.
    fn first_shape_friction(&self) -> Vec<(f32, f32)> {
        let mut out = vec![None; self.bodies.len()];
        for (shape, m) in self.collision.shapes().iter().zip(&self.materials) {
            let slot = &mut out[shape.body];
            if slot.is_none() {
                *slot = Some((m.friction.sliding_friction, m.cohesion));
            }
        }
        out.into_iter().map(|f| f.unwrap_or((0., 0.))).collect()
    }

    // Setup, Update, the collision passes, ReportContacts and the matrices
    // of RunTimeStep, with the solver settings `solver`.
    async fn prepare(
        &self,
        dt: f64,
        solver: &SolverSettings,
        phases: &mut Phases,
    ) -> Option<Prepared> {
        if !(dt.is_finite() && dt > 0.) {
            return None;
        }
        phases.start(phase::UPDATE).await?;
        // UpdateRigidBodies, Update3DOFBodies and ProcessParticles; the
        // particle velocities follow the sorted order (PostProcess).
        let (mut v, mut hf, states) = load(&self.bodies, self.gravity, dt);
        // UpdateShafts and UpdateMotorLinks.
        if !self.compiled_quirks {
            self.loads.apply(&self.bodies, self.time, dt, &mut hf)?;
        }
        self.shafts.load(self.time, dt, &mut v, &mut hf)?;
        let particles = self.particles.as_ref().filter(|p| !p.is_empty());
        let neighbors = match particles {
            Some(p) => {
                let n = particle_neighbors(p.positions(), p.settings())?;
                hf.extend(p.gravity_impulse(self.gravity, dt));
                v.extend(p.sorted_velocities(&n));
                Some(n)
            }
            None => None,
        };

        // UpdateLinks and UpdateOtherPhysics.
        let bilaterals = step_rows(&self.links, &self.bilaterals, &self.bodies, solver, dt)?;
        let shaft_rows = self
            .shafts
            .rows(self.compiled_quirks, |b| self.bodies[b].rotation);
        phases.stop(phase::UPDATE).await?;

        // Collision and ReportContacts.
        phases.start(phase::COLLISION).await?;
        let bounds = neighbors.as_ref().map(|n| (n.min, n.max));
        let mut outcome = collide(&self.collision, &states, bounds, phases).await?;
        let measures =
            self.measures
                .collision
                .updated(&outcome, &self.collision, &states, neighbors.as_ref());
        let position = |b: usize| self.bodies[b].position;
        let composites = self.hooks.composites(
            &mut outcome.contacts,
            &self.materials,
            &outcome.active,
            true,
            self.compiled_quirks.then_some(&position),
        )?;
        if outcome.contacts.len() > self.contact_limit {
            return None;
        }
        let materials: Vec<Contact> = composites.iter().map(nsc_contact).collect();
        phases.stop(phase::COLLISION).await?;

        // The rows of RunTimeStep.
        phases.start(phase::ADVANCE).await?;
        phases.start(phase::SETUP).await?;
        let row_bodies = row_bodies(&self.bodies, &outcome.active);
        let inverse_inertia = self.shafts.inverse_inertia(self.compiled_quirks);
        phases.stop(phase::SETUP).await?;
        phases.start(phase::MATRICES).await?;
        // The first density row in the block and the densities of a fluid.
        let mut density_offset = 0;
        let mut density = Vec::new();
        let nodes = match (particles, &neighbors) {
            (Some(p), Some(n)) => {
                let s = p.settings();
                let found = self.collision.rigid_particle(
                    &outcome,
                    &n.sorted,
                    s.kernel_radius,
                    s.family,
                )?;
                let friction = self.first_shape_friction();
                let mut rows = p.rows(
                    n,
                    &found,
                    &row_bodies,
                    &friction,
                    self.shafts.columns(),
                    dt,
                    self.compiled_quirks,
                )?;
                density_offset = rows.density_start;
                density = std::mem::take(&mut rows.density);
                Some(NodeInput {
                    particles: p.len(),
                    mass: s.mass,
                    rows,
                })
            }
            _ => None,
        };
        let columns = ShaftColumns {
            inverse_inertia: &inverse_inertia,
            motors: self.shafts.motors().len(),
            rows: &shaft_rows,
        };
        let rows = RigidRigid::with_columns(
            solver.solver_mode,
            &outcome.contacts,
            &materials,
            &bilaterals,
            columns,
            nodes,
            &row_bodies,
            dt,
            solver.alpha,
            solver.contact_recovery_speed,
            solver.use_full_inertia_tensor,
        )?;
        let CollisionOutcome {
            active,
            contacts,
            shape_position,
            ..
        } = outcome;
        phases.stop(phase::MATRICES).await?;
        Some(Prepared {
            v,
            shape_position,
            hf,
            active,
            contacts,
            materials,
            neighbors,
            rows,
            links: bilaterals.len(),
            density_offset,
            density,
            measures,
        })
    }

    /// `DoStepDynamics(dt)`: one step of `AdvanceDynamics`. On any error
    /// (invalid step, refused settings, too many contacts, a non-finite
    /// result) the system is left unchanged and `None` is returned.
    pub fn step(&mut self, dt: f64) -> Option<StepReport> {
        let phases = self.control.phases();
        run_now(self.run(dt, true, phases))
    }

    /// [`Self::step`] with a clock that the caller reads: see
    /// [`TimedStep`].
    pub fn timed_step(self, dt: f64) -> TimedStep<Self, StepReport> {
        self.timed(dt, true)
    }

    fn timed(mut self, dt: f64, advance_states: bool) -> TimedStep<Self, StepReport> {
        TimedStep::new(|time| async move {
            let phases = self.control.manual_phases(&time);
            let report = self.run(dt, advance_states, phases).await;
            (self, report)
        })
    }

    /// The timers, the clock and the thread counts of the system.
    pub fn control(&self) -> &RunControl {
        &self.control
    }

    /// [`Self::control`] for changes.
    pub fn control_mut(&mut self) -> &mut RunControl {
        &mut self.control
    }

    /// `SetNumThreads` with the counts of [`RunControl::num_threads`].
    pub fn set_num_threads(&mut self, chrono: i32, collision: i32, eigen: i32) {
        self.control.set_num_threads(chrono, collision, eigen);
        self.collision
            .set_num_threads(chrono.max(1).unsigned_abs() as usize);
    }

    /// The text of `PrintStepStats`: one line per timer of the last step.
    pub fn step_stats(&self) -> String {
        self.control.report()
    }

    /// `SolveSystem`: the step without its end. The contacts, rows,
    /// impulses, velocities ([`Self::velocities`]) and measures are those
    /// that [`Self::step`] would leave, while the bodies, shafts, particle
    /// states and the time stay (a fluid keeps the density impulses of
    /// `PostSolve`). Refused, with the system unchanged, as a step.
    pub fn solve_system(&mut self, dt: f64) -> Option<StepReport> {
        let phases = self.control.phases();
        run_now(self.run(dt, false, phases))
    }

    /// [`Self::solve_system`] as [`Self::timed_step`].
    pub fn timed_solve_system(self, dt: f64) -> TimedStep<Self, StepReport> {
        self.timed(dt, false)
    }

    /// `AssembleSystem`: the contacts, link and shaft rows of a step of
    /// `dt` with the velocities and impulses of every column, solved by
    /// nothing. The link rows clamp their correction at
    /// `max_recovery_speed` (`SetMaxPenetrationRecoverySpeed`, m/s) in place
    /// of `bilateral_clamp_speed`, and `force` is `h f + M v`
    /// (`VariablesFbIncrementMq`). The compiled function never returns once
    /// the system has a contact: its loop runs to `num_rigid_contacts`
    /// (ChSystemMulticoreNSC.cpp:157), which `AddContact` increments.
    /// `None`, with the system unchanged, for a speed that is negative or
    /// not finite and as a step.
    pub fn assemble_system(&self, dt: f64, max_recovery_speed: f64) -> Option<AssembledSystem> {
        if !(max_recovery_speed.is_finite() && max_recovery_speed >= 0.) {
            return None;
        }
        let solver = SolverSettings {
            bilateral_clamp_speed: max_recovery_speed,
            clamp_bilaterals: true,
            ..self.solver
        };
        let Prepared {
            v, mut hf, rows, ..
        } = run_now(self.prepare(dt, &solver, &mut self.control.phases()))?;
        for (row, col, m) in self.mass_matrix() {
            hf[row] += m * v[col];
        }
        hf.iter().all(|f| f.is_finite()).then_some(AssembledSystem {
            rows,
            velocity: v,
            force: hf,
        })
    }

    /// `ChIterativeSolverMulticore::ComputeMassMatrix`: the entries (row,
    /// column, value) of M in storage order, one row per velocity column.
    /// Every body has its entries, the full inertia tensor with
    /// `use_full_inertia_tensor` and its diagonal without; the entries of a
    /// fixed body are zero. A fixed shaft is zero too, where the compiled
    /// matrix (`compiled_quirks`) keeps its inertia.
    pub fn mass_matrix(&self) -> Vec<(usize, usize, f64)> {
        let mut out = mass_matrix(
            &self.bodies,
            &self.shafts.inverse_inertia(self.compiled_quirks),
            self.shafts.motors().len(),
            self.solver.use_full_inertia_tensor,
        );
        let first = 6 * self.bodies.len() + self.shafts.columns();
        let nodes = self.particles.iter().flat_map(|p| p.mass_diagonal());
        out.extend(nodes.enumerate().map(|(k, m)| (first + k, first + k, m)));
        out
    }

    // One step; `advance` false leaves the states as SolveSystem does.
    async fn run(
        &mut self,
        dt: f64,
        advance_states: bool,
        mut phases: Phases,
    ) -> Option<StepReport> {
        phases.start(phase::STEP).await?;
        let mut solver = self.solver;
        // Setup: the tolerance at impulse level.
        solver.tol_speed = dt * solver.tolerance;
        let mode = solver.solver_mode;
        let particles = self.particles.as_ref().filter(|p| !p.is_empty());
        let Prepared {
            v,
            shape_position,
            hf,
            active,
            contacts,
            materials,
            neighbors,
            rows,
            links,
            density_offset,
            density,
            measures: collision_measures,
        } = self.prepare(dt, &solver, &mut phases).await?;
        phases.start(phase::SOLVE).await?;
        let m_invk = rows.free_velocity(&v, &hf)?;
        let problem = rows.problem();
        let n = problem.size();
        let mut gamma = vec![0.; n];
        // PreSolve of a fluid: the warm start of its density rows.
        let density_start = problem.unilaterals() + problem.bilaterals() + density_offset;
        if let Some(p) = particles {
            p.warm_start(&mut gamma, density_start);
        }
        let mut memory = self.memory.clone();
        let mut local = self.solver.local_solver_mode;
        let mut measures = MeasuresContainer {
            collision: collision_measures,
            solver: self.measures.solver.restarted(),
        };
        let mut iterations = 0;
        let mut last_rhs = Vec::new();
        let mut fluid = None;
        phases.start(phase::STAB).await?;
        let velocity = if n > 0 {
            let r_full = rows.rhs(&m_invk)?;
            // PerformStabilization: MINRES on the bilateral rows alone.
            let limit = solver.max_iteration_bilateral as usize;
            let out = problem.stabilize(limit, &r_full, &mut gamma, &solver)?;
            iterations += out.performed;
            if out.performed > 0 {
                measures.solver.add(&out, SolverType::MinRes);
            }
            phases.stop(phase::STAB).await?;
            let stages = [
                (Mode::Normal, solver.max_iteration_normal),
                (Mode::Sliding, solver.max_iteration_sliding),
                (Mode::Spinning, solver.max_iteration_spinning),
            ];
            for (stage, limit) in stages {
                if stage.width() > mode.width() || limit == 0 {
                    continue;
                }
                local = stage;
                let r = problem.stage_rhs(stage, &r_full)?;
                let kind = if self.compiled_quirks {
                    self.kind
                } else {
                    solver.solver_type
                };
                let update = RhsUpdate {
                    r_full: &r_full,
                    m_invk: &m_invk,
                };
                let update = (!self.compiled_quirks).then_some(update);
                let out: Outcome = problem.solve_with(
                    kind,
                    stage,
                    limit as usize,
                    &r,
                    &mut gamma,
                    &solver,
                    &mut memory,
                    update,
                )?;
                iterations += out.performed;
                measures.solver.add(&out, kind);
                last_rhs = r;
            }
            // PostSolve of a fluid, before ComputeImpulses.
            if let (Some(p), Some(nb)) = (particles, &neighbors) {
                if p.fluid_settings().is_some() {
                    fluid = Some(p.post_solve(
                        nb,
                        &mut gamma,
                        density_start,
                        density,
                        self.compiled_quirks,
                    )?);
                }
            }
            rows.velocity(&m_invk, &gamma)?
        } else {
            phases.stop(phase::STAB).await?;
            m_invk
        };
        phases.stop(phase::SOLVE).await?;
        phases.stop(phase::ADVANCE).await?;

        let start_row = u32::try_from(problem.unilaterals() + problem.bilaterals()).ok()?;
        let rows_bodies = rows.body_columns();
        if advance_states {
            // AdvanceDynamics, then UpdatePosition of the particles.
            phases.start(phase::UPDATE).await?;
            let bodies = advance(&self.bodies, &active, &velocity, dt)?;
            let first = rows.body_columns();
            let from = problem.unilaterals() + links;
            let to = problem.unilaterals() + problem.bilaterals();
            let shafts = self.shafts.advance(
                &velocity[first..rows.particle_offset()],
                &gamma[from..to],
                dt,
                self.compiled_quirks,
            )?;
            if let (Some(p), Some(n)) = (fluid.as_ref().or(particles), &neighbors) {
                let mut p = p.clone();
                if !p.advance(n, &velocity[rows.particle_offset()..], dt) {
                    return None;
                }
                fluid = Some(p);
            }
            phases.stop(phase::UPDATE).await?;
            phases.stop(phase::STEP).await?;
            self.bodies = bodies;
            self.shafts = shafts;
            self.time += dt;
        } else {
            phases.stop(phase::STEP).await?;
        }
        self.control.finish(phases, advance_states);
        if fluid.is_some() {
            self.particles = fluid;
        }
        if let Some(p) = self.particles.as_mut() {
            // Setup3DOF.
            p.set_start_row(start_row);
        }
        self.solver.tol_speed = solver.tol_speed;
        self.solver.local_solver_mode = local;
        let [normal, sliding, spinning] = memory.step_lengths;
        measures.solver.normal_apgd_step_length = normal;
        measures.solver.sliding_apgd_step_length = sliding;
        measures.solver.spinning_apgd_step_length = spinning;
        measures.solver.lambda_max = memory.lambda_max;
        let report = StepReport {
            contacts: contacts.len(),
            iterations,
            residual: measures.solver.residual,
        };
        self.memory = memory;
        self.measures = measures;
        self.hooks.added.clear();
        self.last = Some(StepData {
            contacts,
            materials,
            rows,
            gamma,
            velocity,
            applied: hf[..rows_bodies].to_vec(),
            stage_rhs: last_rhs,
            mode,
            shape_position,
            step: dt,
            neighbors: neighbors.map_or(0, |n| n.lists.iter().map(Vec::len).sum()),
        });
        Some(report)
    }
}

// The state of a step before its solve.
struct Prepared {
    // The velocities and the impulses of the applied forces.
    v: Vec<f64>,
    shape_position: Vec<Vec3>,
    hf: Vec<f64>,
    active: Vec<bool>,
    contacts: Vec<RigidContact>,
    materials: Vec<Contact>,
    neighbors: Option<ParticleNeighbors>,
    rows: RigidRigid,
    // Bilateral rows before the shaft rows.
    links: usize,
    density_offset: usize,
    density: Vec<f64>,
    measures: CollisionMeasures,
}

/// What `AssembleSystem` puts into the system descriptor.
#[derive(Clone, Debug)]
pub struct AssembledSystem {
    /// The constraint rows with their right-hand sides
    /// ([`RigidRigid::d_t`], [`RigidRigid::bias`]).
    pub rows: RigidRigid,
    /// The speed of every velocity column (m/s, rad/s).
    pub velocity: Vec<f64>,
    /// `h f + M v` of every velocity column (N·s, N·m·s).
    pub force: Vec<f64>,
}

// hf / h of the body columns, zero for bodies that `hf` does not hold.
fn applied_forces(hf: &[f64], h: f64, bodies: usize) -> Vec<f64> {
    let mut out: Vec<f64> = hf.iter().map(|f| f / h).collect();
    out.resize(6 * bodies, 0.);
    out
}

// GetBodySize of ChInstancedShapesVSG for the collision source: the largest
// side of the box around the shapes of a body, in the body frame.
fn network_bodies<'a>(
    bodies: &[RigidBody],
    collision: &CollisionSystem,
    shapes: &'a [Vec3],
) -> Option<NetworkBodies<'a>> {
    let mut collision = collision.clone();
    collision.set_envelope(0.)?;
    let rest = BodyState {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        active: true,
        collide: false,
    };
    let boxes = collision.run(&vec![rest; bodies.len()])?;
    let shape_body: Vec<usize> = collision.shapes().iter().map(|s| s.body).collect();
    let mut around: Vec<Option<(Vec3, Vec3)>> = vec![None; bodies.len()];
    for (&b, (lo, hi)) in shape_body
        .iter()
        .zip(boxes.aabb_min.iter().zip(&boxes.aabb_max))
    {
        let (a, c) = around[b].unwrap_or((*lo, *hi));
        around[b] = Some((
            Vec3::new(a.x.min(lo.x), a.y.min(lo.y), a.z.min(lo.z)),
            Vec3::new(c.x.max(hi.x), c.y.max(hi.y), c.z.max(hi.z)),
        ));
    }
    let side = |b: &Option<(Vec3, Vec3)>| {
        b.map_or(0., |(lo, hi)| {
            let d = hi - lo;
            d.x.max(d.y).max(d.z)
        })
    };
    Some(NetworkBodies {
        center: bodies.iter().map(|b| b.position).collect(),
        size: around.iter().map(side).collect(),
        active: bodies.iter().map(|b| !b.fixed).collect(),
        shapes,
        shape_body,
    })
}

fn smc_contact(m: &CompositeSmc) -> smc::Material {
    let f = f64::from;
    smc::Material {
        friction: [f(m.mu_eff), f(m.mu_roll_eff), f(m.mu_spin_eff)],
        young: f(m.e_eff),
        shear: f(m.g_eff),
        adhesion: [
            f(m.adhesion_eff),
            f(m.adhesion_mult_dmt_eff),
            f(m.adhesion_s_perko_eff),
        ],
        restitution: f(m.cr_eff),
        user: [f(m.kn), f(m.kt), f(m.gn), f(m.gt)],
    }
}

fn nsc_contact(m: &CompositeNsc) -> Contact {
    let f = f64::from;
    Contact {
        depth: 0.,
        cohesion: f(m.cohesion),
        friction: [
            f(m.sliding_friction),
            f(m.rolling_friction),
            f(m.spinning_friction),
        ],
        compliance: [
            f(m.compliance),
            f(m.compliance_t),
            f(m.compliance_rolling),
            f(m.compliance_spinning),
        ],
    }
}

// ComputeMassMatrix without the particles: the inverse of an inverse
// inertia of zero is zero.
fn mass_matrix(
    bodies: &[RigidBody],
    inverse_inertia: &[f64],
    motors: usize,
    full: bool,
) -> Vec<(usize, usize, f64)> {
    let mut out = Vec::new();
    for (i, b) in bodies.iter().enumerate() {
        let on = if b.fixed { 0. } else { 1. };
        let at = 6 * i;
        out.extend((0..3).map(|k| (at + k, at + k, on * b.mass)));
        for (r, row) in b.inertia.iter().enumerate() {
            let columns = if full { 0..3 } else { r..r + 1 };
            out.extend(columns.map(|c| (at + 3 + r, at + 3 + c, on * row[c])));
        }
    }
    let shaft = |&w: &f64| if w == 0. { 0. } else { 1.0 / w };
    let first = 6 * bodies.len();
    let diagonal = inverse_inertia.iter().map(shaft);
    let motors = std::iter::repeat_n(1., motors);
    out.extend(
        diagonal
            .chain(motors)
            .enumerate()
            .map(|(k, m)| (first + k, first + k, m)),
    );
    out
}

/// One contact as `ChContactContainerMulticore::ReportAllContacts` passes
/// it to `OnReportContact`: the bodies, the points on both shapes (world
/// frame, m), the contact plane (`SetFromAxisX` of the normal with the Y
/// axis suggested; its columns are the normal and the two tangents), the
/// signed distance and effective radius (m), and the force (N) and torque
/// (N·m) in the contact frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactReport {
    pub bodies: [usize; 2],
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub plane: Matrix3,
    pub distance: f64,
    pub effective_radius: f64,
    pub force: Vec3,
    pub torque: Vec3,
}

// The contact plane of ReportAllContacts.
fn contact_plane(normal: Vec3) -> Option<Matrix3> {
    let [x, y, z] = crate::basis::Basis3::from_axis_x(normal, Some(Vec3::new(0., 1., 0.)))?.axes();
    Some([[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]])
}

// ChMatrix33 transposed times ChVector3.
fn mat_t_vec(m: &Matrix3, v: Vec3) -> Vec3 {
    let col = |c: usize| m[0][c] * v.x + m[1][c] * v.y + m[2][c] * v.z;
    Vec3::new(col(0), col(1), col(2))
}

/// Counters of one smooth-contact step: the rigid contacts that the
/// collision system reported (`cd_data->num_rigid_contacts`) and the
/// contacts that found no free history slot
/// (`GetNumContactHistoryOverflows`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SmcReport {
    pub contacts: usize,
    pub overflows: usize,
    /// Iterations of the stabilization of the bilateral rows (`maxd_hist`).
    pub iterations: usize,
    /// `measures.solver.residual`: of the last stabilization, kept from an
    /// earlier step when none ran.
    pub residual: f64,
}

/// `ChSystemMulticoreSMC` with its `ChCollisionSystemChronoMulticore` and
/// `ChContactContainerMulticoreSMC`: penalty forces of
/// [`smc::body_forces`] at the poses and velocities of the start of the
/// step, added to the generalized forces as impulses (`hf += h F`), then
/// `v = v + M^-1 hf` and the integration of [`SystemNsc`]. The SMC settings
/// are those of [`SolverSettings::smc`]; the step sets their `step` to the
/// step size. `Setup` keeps the collision envelope at zero, and with the
/// MultiStep model gives every body [`smc::MAX_SHEAR`] history slots.
///
/// The history key of the compiled kernel is the body and shape pair
/// (ChIterativeSolverMulticoreSMC.cpp:206), so all contact points of one
/// shape pair, such as the four corners of a box on a floor, share one
/// slot: each point adds its tangential displacement to the slot and its
/// step to the contact duration. The step keeps that behavior.
#[derive(Clone, Debug)]
pub struct SystemSmc {
    bodies: Vec<RigidBody>,
    // Material of each stored collision shape, in storage order.
    materials: Vec<ContactMaterialSmc>,
    collision: CollisionSystem,
    solver: SolverSettings,
    gravity: Vec3,
    time: f64,
    // MAX_SHEAR slots per body; all free unless the model is MultiStep.
    history: Vec<smc::Slot>,
    contact_limit: usize,
    contacts: Vec<RigidContact>,
    contact_materials: Vec<smc::Material>,
    // Six values per body of the last step: force (world) and torque (body).
    forces: Vec<f64>,
    total_overflows: u64,
    bilaterals: Vec<BilateralRow>,
    links: Vec<LinkLock>,
    bilateral_impulses: Vec<f64>,
    measures: MeasuresContainer,
    hooks: ContactHooks<ContactMaterialSmc>,
    // The impulses of the applied and contact forces on the bodies.
    applied: Vec<f64>,
    // CalculateConstraintViolation of the last step.
    violation: Vec<f64>,
    // The centers of the shapes in the last collision run.
    shape_position: Vec<Vec3>,
    // `ct_body_map` of the last step.
    contact_map: Vec<Option<usize>>,
    compiled_quirks: bool,
    // Force and torques of each contact of the last step, and the poses of
    // the bodies at the start of that step.
    contact_loads: Vec<smc::ContactForce>,
    poses: Vec<(Vec3, Quat)>,
    // The shafts, their items and the motor variables.
    shafts: ShaftSet,
    // The body loads of a ChLoadContainer.
    loads: BodyLoads,
    // system_timer, its clock and the thread counts.
    control: RunControl,
    // `settings.step_size`: the step of the last step.
    step_size: f64,
}

impl Default for SystemSmc {
    fn default() -> Self {
        Self::new()
    }
}

impl SystemSmc {
    /// An empty system with the defaults of `ChSystemMulticoreSMC`: the
    /// solver settings of ChSettings.h (Hertz from material properties,
    /// OneStep, constant adhesion), gravity (0, 0, -9.81) and the collision
    /// settings with a zero envelope.
    pub fn new() -> Self {
        let mut collision = CollisionSystem::new(false);
        collision.set_envelope(0.).expect("zero envelope");
        Self {
            bodies: Vec::new(),
            materials: Vec::new(),
            collision,
            solver: SolverSettings::default(),
            gravity: Vec3::new(0., 0., -9.81),
            time: 0.,
            history: Vec::new(),
            contact_limit: smc::MAX_SMC_CONTACTS,
            contacts: Vec::new(),
            contact_materials: Vec::new(),
            forces: Vec::new(),
            total_overflows: 0,
            bilaterals: Vec::new(),
            links: Vec::new(),
            bilateral_impulses: Vec::new(),
            measures: MeasuresContainer::default(),
            hooks: ContactHooks::default(),
            contact_map: Vec::new(),
            applied: Vec::new(),
            violation: Vec::new(),
            shape_position: Vec::new(),
            compiled_quirks: false,
            contact_loads: Vec::new(),
            poses: Vec::new(),
            shafts: ShaftSet::default(),
            loads: BodyLoads::default(),
            control: RunControl::new(true),
            step_size: Settings::default().step_size,
        }
    }

    /// [`Self::new`] with the frame of the torque of
    /// [`Self::report_contacts`]: false for the frame of body B at the start
    /// of the step, where the kernel computed the force, true for the frame
    /// after the step, which ChContactContainerMulticore.cpp:130 reads; and
    /// the growth of the multistep contact duration: once per shape pair and
    /// step for false, once per contact point for true, as compiled
    /// ([`smc::Settings::compiled_quirks`]); and the inverse inertia of a
    /// fixed shaft ([`ShaftSet::inverse_inertia`]).
    pub fn with_quirks(compiled_quirks: bool) -> Self {
        Self {
            compiled_quirks,
            ..Self::new()
        }
    }

    /// `GetSettings`: the solver settings, the step size and the gravity of
    /// the last `Setup`, with the defaults of [`Settings`] before the first
    /// step (`gravity` is that of the system here, zero in C++ until
    /// `Setup`).
    pub fn settings(&self) -> Settings {
        let g = self.gravity;
        Settings {
            solver: self.solver,
            step_size: self.step_size,
            gravity: [g.x, g.y, g.z],
            smooth_contact: true,
        }
    }

    /// The choice of [`Self::with_quirks`].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `measures` of the data manager after the last step.
    pub fn measures(&self) -> &MeasuresContainer {
        &self.measures
    }

    /// `ChIterativeSolverMulticore::GetResidual`: the residual of the last
    /// iteration of the last step that solved a constraint, 0 without one.
    pub fn solver_residual(&self) -> f64 {
        self.measures.solver.last_residual()
    }

    /// `SetMaterialCompositionStrategy`: the laws that combine the materials
    /// of two shapes in the next steps.
    pub fn set_material_composition_strategy(
        &mut self,
        strategy: impl CompositionStrategy + Send + Sync + 'static,
    ) {
        self.hooks.set_strategy(Arc::new(strategy));
    }

    /// `RegisterAddContactCallback`: `callback` may change the composite
    /// material of every contact that the collision system reports in the
    /// next steps; `None` removes it. The contact it receives holds the
    /// points in the world frame, as `ChCollisionInfo` documents; the
    /// compiled call adds the position of each body to its point
    /// (ChContactContainerMulticoreSMC.cpp:143), which `compiled_quirks`
    /// gives. A composite value that is negative or not finite refuses the
    /// step.
    pub fn register_add_contact_callback(
        &mut self,
        callback: Option<AddContactCallback<CompositeSmc>>,
    ) {
        self.hooks.callback = callback;
    }

    /// `SetContactContainer`: the callback of `container` replaces that of
    /// the present one. False, with nothing changed, for the container of a
    /// non-smooth system, which C++ ignores without a message. Contacts
    /// added for the next step belong to the system and stay.
    ///
    /// Every C++ container registers its callback in the data manager of
    /// the system (ChContactContainerMulticore.h:44). So with
    /// `compiled_quirks` the callback of an ignored container replaces the
    /// old one, and a container without a callback leaves the old one.
    pub fn set_contact_container(&mut self, container: ContactContainer) -> bool {
        let (callback, own) = match container {
            ContactContainer::Smc(callback) => (callback, true),
            ContactContainer::Nsc(callback) => (callback.map(AddContactCallback::foreign), false),
        };
        if self.compiled_quirks {
            self.hooks.callback = callback.or(self.hooks.callback.take());
        } else if own {
            self.hooks.callback = callback;
        }
        own
    }

    /// `GetAddContactCallback`.
    pub fn add_contact_callback(&self) -> Option<&AddContactCallback<CompositeSmc>> {
        self.hooks.callback.as_ref()
    }

    /// `AddContact` for the next step only: a contact of the caller, after
    /// those of the collision system, as a custom collision callback adds
    /// it. It counts unless both bodies are inactive. With
    /// `materials` it is `AddContact(cinfo, mat1, mat2)`; without them
    /// `AddContact(cinfo)`, which takes the materials of the two shapes
    /// here: the compiled overload stores no composite material, so that
    /// the step reads past the material arrays. The callback of
    /// [`Self::register_add_contact_callback`] does not see it. False, with
    /// nothing added, for bodies out of range or equal, shapes that are not
    /// on the bodies when `materials` is `None`, an invalid material, a
    /// normal that is not a unit vector, a value that is not finite, an
    /// effective radius not above zero or more than
    /// [`super::contacts::MAX_ADDED_CONTACTS`] contacts.
    pub fn add_contact(&mut self, contact: AddedContact<ContactMaterialSmc>) -> bool {
        self.hooks
            .add(contact, self.bodies.len(), self.collision.shapes())
    }

    /// The number of contacts that wait for the next step.
    pub fn added_contacts(&self) -> usize {
        self.hooks.added.len()
    }

    /// Remove the contacts that wait for the next step. A refused step keeps
    /// them, so a list that passes the contact limit refuses every step until
    /// it is cleared.
    pub fn clear_added_contacts(&mut self) {
        self.hooks.added.clear();
    }

    /// The contacts that the collision system reports at the current poses,
    /// as [`SystemNsc::candidate_contacts`].
    pub fn candidate_contacts(&self) -> Option<Vec<(RigidContact, CompositeSmc)>> {
        let (_, _, states) = load(&self.bodies, self.gravity, 1.);
        let mut collision = self.collision.clone();
        collision.set_envelope(0.)?;
        let outcome = collision.run(&states)?;
        self.hooks.candidates(outcome.contacts, &self.materials)
    }

    /// The force network of the last step, as
    /// [`SystemNsc::force_network`], from the force on the second body of
    /// every contact.
    pub fn force_network(&self, options: &NetworkOptions) -> Option<ForceNetwork> {
        let multistep = self.solver.smc.displacement == smc::Displacement::MultiStep;
        let stored = |c: &RigidContact| {
            let (low, high) = (c.bodies.0.min(c.bodies.1), c.bodies.0.max(c.bodies.1));
            let (s1, s2) = (c.shapes.0.max(c.shapes.1), c.shapes.0.min(c.shapes.1));
            let key = [low as i64, s1 as i64, s2 as i64];
            let slots = self.history.get(smc::MAX_SHEAR * high..)?;
            let slot = slots
                .iter()
                .take(smc::MAX_SHEAR)
                .find(|h| h.neighbor == key)?;
            let d = slot.displacement;
            Some((d.x * d.x + d.y * d.y + d.z * d.z).sqrt())
        };
        let loads: Vec<ContactLoad> = self
            .contacts
            .iter()
            .zip(&self.contact_materials)
            .zip(&self.contact_loads)
            .map(|((c, m), f)| {
                let force = -f.force;
                let normal = force.dot(c.normal);
                let t = force - c.normal * normal;
                ContactLoad {
                    contact: *c,
                    normal,
                    tangential: (t.x * t.x + t.y * t.y + t.z * t.z).sqrt(),
                    friction: m.friction[0],
                    displacement: multistep.then(|| stored(c)).flatten().unwrap_or(0.),
                }
            })
            .collect();
        let shapes = &self.shape_position;
        network(
            options,
            &loads,
            &network_bodies(&self.bodies, &self.collision, shapes)?,
        )
    }

    /// `ComputeMassMatrix`, as [`SystemNsc::mass_matrix`].
    pub fn mass_matrix(&self) -> Vec<(usize, usize, f64)> {
        mass_matrix(
            &self.bodies,
            &self.shafts.inverse_inertia(self.compiled_quirks),
            self.shafts.motors().len(),
            self.solver.use_full_inertia_tensor,
        )
    }

    /// `GetBodyAppliedForce` and `GetBodyAppliedTorque`, as
    /// [`SystemNsc::applied_forces`]; the contact forces are included.
    pub fn applied_forces(&self) -> Vec<f64> {
        applied_forces(&self.applied, self.step_size, self.bodies.len())
    }

    /// `CalculateConstraintViolation`, as
    /// [`SystemNsc::constraint_violation`].
    pub fn constraint_violation(&self) -> &[f64] {
        &self.violation
    }

    /// `ct_body_map` (`host_SetContactForcesMap`): for every body its index
    /// among the bodies that a contact of the last step touches, in
    /// ascending body order, or `None` (-1) for a body without contacts.
    pub fn contact_forces_map(&self) -> &[Option<usize>] {
        &self.contact_map
    }

    /// `AddBody` with the collision model of the body: each shape with its
    /// `ChContactMaterialSMC` (family 1, mask 0x7fff). Returns the body
    /// index, or `None` with nothing added for more than [`MAX_BODIES`] bodies or a
    /// shape or material that the collision system or the material rejects.
    pub fn add_body(
        &mut self,
        body: RigidBody,
        shapes: &[(ShapeInstance, ContactMaterialSmc)],
    ) -> Option<usize> {
        self.add_body_in_family(body, FAMILY, MASK, shapes)
    }

    /// [`Self::add_body`] with the family group bits and the collision mask
    /// of the model (`SetFamily`, `DisallowCollisionsWith`).
    pub fn add_body_in_family(
        &mut self,
        body: RigidBody,
        family: i16,
        mask: i16,
        shapes: &[(ShapeInstance, ContactMaterialSmc)],
    ) -> Option<usize> {
        let index = self.bodies.len();
        if index >= MAX_BODIES || shapes.iter().any(|(_, m)| !m.valid()) {
            return None;
        }
        let (collision, materials) = add_shapes(
            &self.collision,
            &self.materials,
            index,
            (family, mask),
            shapes,
        )?;
        self.collision = collision;
        self.materials = materials;
        self.bodies.push(body);
        Some(index)
    }

    /// The bodies, indexed as `ChBody::GetIndex`.
    pub fn bodies(&self) -> &[RigidBody] {
        &self.bodies
    }

    /// `AddShaft` (see [`super::shafts`]): the shaft index, or `None` with
    /// nothing added as [`ShaftSet::add_shaft`] refuses.
    pub fn add_shaft(&mut self, shaft: Shaft) -> Option<usize> {
        self.shafts.add_shaft(shaft)
    }

    /// Replace the state of shaft `index` between steps, as
    /// [`ShaftSet::set_shaft`].
    pub fn set_shaft(&mut self, index: usize, shaft: Shaft) -> bool {
        self.shafts.set_shaft(index, shaft)
    }

    /// The shafts, their items, the motor variables and the item reactions
    /// of the last step.
    pub fn shafts(&self) -> &ShaftSet {
        &self.shafts
    }

    /// `Add` of a shaft item on existing shafts and bodies: its index, or
    /// `None` with nothing added.
    pub fn add_shaft_link(&mut self, link: ShaftLink) -> Option<usize> {
        self.shafts.add_link(link, self.bodies.len())
    }

    /// `Add` of an item that applies torques to shafts, as
    /// [`ShaftSet::add_load`].
    pub fn add_shaft_load(&mut self, load: ShaftLoad) -> Option<usize> {
        self.shafts.add_load(load)
    }

    /// `Add` of a load to the `ChLoadContainer` of the system, as
    /// [`BodyLoads::add`]. `ChSystemMulticore` ignores the loads of a
    /// container, as a step does with `compiled_quirks`.
    pub fn add_body_load(&mut self, load: BodyLoad) -> Option<usize> {
        self.loads.add(load, &self.bodies)
    }

    /// `AddLink` of a motor with one variable (its column only; the rows
    /// of the motor link enter through `set_bilaterals`).
    pub fn add_motor(&mut self, motor: MotorVariable) -> Option<usize> {
        self.shafts.add_motor(motor)
    }

    /// The speed of motor `index` in the next step, as
    /// [`ShaftSet::set_motor_speed`].
    pub fn set_motor_speed(&mut self, index: usize, speed: f64) -> bool {
        self.shafts.set_motor_speed(index, speed)
    }

    /// The body `index` for editing between steps.
    pub fn body_mut(&mut self, index: usize) -> Option<&mut RigidBody> {
        self.bodies.get_mut(index)
    }

    /// The collision system, for its grid and narrowphase. The step sets
    /// its envelope back to zero, as `Setup` does.
    pub fn collision_mut(&mut self) -> &mut CollisionSystem {
        &mut self.collision
    }

    /// Move the triangle shapes of body `body` before the next step: the
    /// vertices of each, relative to the body frame, in the order the body
    /// added them, as `ChVehicleCosimTerrainNodeGranularOMP::UpdateMeshProxy`
    /// writes them into `shape_data.triangle_rigid` (the body pose and
    /// velocity are set with [`Self::body_mut`]). False, with nothing
    /// changed, as [`CollisionSystem::set_body_triangles`] refuses.
    pub fn set_body_triangles(&mut self, body: usize, triangles: &[[Vec3; 3]]) -> bool {
        self.collision.set_body_triangles(body, triangles)
    }

    /// `GetSettings()->solver`: [`SolverSettings::smc`] and
    /// `use_full_inertia_tensor` act on this step.
    pub fn solver_settings(&self) -> &SolverSettings {
        &self.solver
    }

    /// Replace the solver settings. False, with the settings unchanged, for
    /// SMC settings that [`smc::body_forces`] refuses (a negative or
    /// non-finite speed, Flores with a zero characteristic speed); their
    /// `step` is ignored.
    pub fn set_solver_settings(&mut self, settings: SolverSettings) -> bool {
        let mut check = settings.smc;
        check.step = 1.;
        let ok = smc::settings_valid(&check);
        if ok {
            self.solver = settings;
        }
        ok
    }

    /// Largest number of rigid contacts that a step accepts, at most and by
    /// default [`smc::MAX_SMC_CONTACTS`]. A step with more contacts is
    /// refused. False, with the limit unchanged, above the default.
    pub fn set_contact_limit(&mut self, limit: usize) -> bool {
        let ok = limit <= smc::MAX_SMC_CONTACTS;
        if ok {
            self.contact_limit = limit;
        }
        ok
    }

    /// The active link constraints of the system descriptor, as
    /// `UpdateLinks` injects them (`Update`, `ConstraintsBiLoad_C` with
    /// 1/step, `bilateral_clamp_speed` and `clamp_bilaterals`,
    /// `ConstraintsBiLoad_Ct`, `LoadConstraintJacobians`), in descriptor
    /// order: every step solves them after the contact forces, so a caller with
    /// joints sets the rows of the current state before each step. False,
    /// with the rows unchanged, for more than
    /// [`super::constraints::MAX_BILATERALS`] rows, a body index out of
    /// range, a row on one body or a non-finite value.
    pub fn set_bilaterals(&mut self, rows: &[BilateralRow]) -> bool {
        let ok = bilaterals_valid(rows, self.bodies.len());
        if ok {
            self.bilaterals = rows.to_vec();
        }
        ok
    }

    /// The bilateral rows of the next step.
    pub fn bilaterals(&self) -> &[BilateralRow] {
        &self.bilaterals
    }

    /// `AddLink`, as [`SystemNsc::add_link`].
    pub fn add_link(&mut self, link: LinkLock) -> Option<usize> {
        add_link(&mut self.links, link, self.bodies.len())
    }

    /// The links of the system, in the order of `AddLink`.
    pub fn links(&self) -> &[LinkLock] {
        &self.links
    }

    /// The rows of the links and of [`Self::set_bilaterals`] for a step of
    /// `dt`, as [`SystemNsc::bilateral_rows`].
    pub fn bilateral_rows(&self, dt: f64) -> Option<Vec<BilateralRow>> {
        step_rows(
            &self.links,
            &self.bilaterals,
            &self.bodies,
            &self.solver,
            dt,
        )
    }

    /// The Lagrange multipliers of the bilateral rows of the last step, N·s.
    pub fn bilateral_impulses(&self) -> &[f64] {
        &self.bilateral_impulses
    }

    /// `SetGravitationalAcceleration`, m/s². False for a non-finite value.
    pub fn set_gravity(&mut self, g: Vec3) -> bool {
        let ok = g.is_finite();
        if ok {
            self.gravity = g;
        }
        ok
    }

    /// Simulation time, s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// `SetChTime`, s. False, with the time unchanged, for a non-finite
    /// value.
    pub fn set_time(&mut self, time: f64) -> bool {
        let ok = time.is_finite();
        if ok {
            self.time = time;
        }
        ok
    }

    /// `GetBodyContactForce` (world frame, N) and `GetBodyContactTorque`
    /// (body frame, N·m) of body `index` from the last step: one entry of
    /// [`Self::contact_forces`] without the copy of all bodies. Zero for a
    /// body without contacts or out of range.
    pub fn contact_load(&self, index: usize) -> (Vec3, Vec3) {
        let range = index
            .checked_mul(6)
            .and_then(|k| Some(k..k.checked_add(6)?));
        match range.and_then(|r| self.forces.get(r)) {
            Some(f) => (Vec3::new(f[0], f[1], f[2]), Vec3::new(f[3], f[4], f[5])),
            None => (Vec3::ZERO, Vec3::ZERO),
        }
    }

    /// The rigid contacts of the last step, in the order of the collision
    /// system.
    pub fn contacts(&self) -> &[RigidContact] {
        &self.contacts
    }

    /// The composite material of each contact of the last step
    /// (`fric_rigid_rigid`, `modulus_rigid_rigid`, `adhesion_rigid_rigid`,
    /// `cr_rigid_rigid`, `smc_rigid_rigid`).
    pub fn contact_materials(&self) -> &[smc::Material] {
        &self.contact_materials
    }

    /// The contact history (`shear_neigh`, `shear_disp`,
    /// `contact_relvel_init`, `contact_duration`): `MAX_SHEAR` slots per
    /// body as of the last step, all free unless the model is MultiStep.
    pub fn history(&self) -> &[smc::Slot] {
        &self.history
    }

    /// `GetTotalContactHistoryOverflows`.
    pub fn total_overflows(&self) -> u64 {
        self.total_overflows
    }

    /// `GetBodyContactForce` and `GetBodyContactTorque` of every body: six
    /// values per body, the contact force in the world frame (N) and the
    /// contact torque in the body frame (N·m) of the last step. Zero before
    /// the first step, for a body without contacts and for a body added
    /// after the step.
    pub fn contact_forces(&self) -> Vec<f64> {
        let mut out = self.forces.clone();
        out.resize(6 * self.bodies.len(), 0.);
        out
    }

    /// `ReportAllContacts` after the last step: the force and torque on
    /// body B (`ct_force`, `ct_torque` of the second body), the torque moved
    /// from the center of mass of B to the contact point, both in the
    /// contact frame. See [`Self::with_quirks`] for the frame of B.
    pub fn report_contacts(&self) -> Option<Vec<ContactReport>> {
        self.contacts
            .iter()
            .zip(&self.contact_loads)
            .map(|(c, f)| {
                let b = c.bodies.1;
                let (position, rotation) = if self.compiled_quirks {
                    let body = self.bodies.get(b)?;
                    (body.position, body.rotation)
                } else {
                    *self.poses.get(b)?
                };
                let r = crate::rotation::raw_quat_matrix(rotation);
                let plane = contact_plane(c.normal)?;
                let force_abs = -f.force;
                let force_loc = mat_t_vec(&r, force_abs);
                let pt_loc = mat_t_vec(&r, c.point_b - position);
                let torque_loc = f.torque[1] - pt_loc.cross(force_loc);
                let torque_abs = mat_vec(&r, torque_loc);
                Some(ContactReport {
                    bodies: [c.bodies.0, b],
                    point_a: c.point_a,
                    point_b: c.point_b,
                    plane,
                    distance: c.depth,
                    effective_radius: c.effective_radius,
                    force: mat_t_vec(&plane, force_abs),
                    torque: mat_t_vec(&plane, torque_abs),
                })
            })
            .collect()
    }

    /// `DoStepDynamics(dt)`: one step of `AdvanceDynamics`. On any error
    /// (invalid step, too many contacts, a contact or body that the force
    /// kernel refuses, a non-finite result) the system is left unchanged
    /// and `None` is returned.
    pub fn step(&mut self, dt: f64) -> Option<SmcReport> {
        let phases = self.control.phases();
        run_now(self.run(dt, phases))
    }

    /// [`Self::step`] with a clock that the caller reads: see
    /// [`TimedStep`].
    pub fn timed_step(mut self, dt: f64) -> TimedStep<Self, SmcReport> {
        TimedStep::new(|time| async move {
            let phases = self.control.manual_phases(&time);
            let report = self.run(dt, phases).await;
            (self, report)
        })
    }

    /// The timers, the clock and the thread counts of the system.
    pub fn control(&self) -> &RunControl {
        &self.control
    }

    /// [`Self::control`] for changes.
    pub fn control_mut(&mut self) -> &mut RunControl {
        &mut self.control
    }

    /// `SetNumThreads` with the counts of [`RunControl::num_threads`].
    pub fn set_num_threads(&mut self, chrono: i32, collision: i32, eigen: i32) {
        self.control.set_num_threads(chrono, collision, eigen);
        self.collision
            .set_num_threads(chrono.max(1).unsigned_abs() as usize);
    }

    /// The text of `PrintStepStats`: the numbers of bodies, contacts and
    /// bilateral rows and the times of the last step.
    pub fn step_stats(&self) -> String {
        self.control.smooth_report([
            self.bodies.len(),
            self.contacts.len(),
            self.bilateral_impulses.len(),
        ])
    }

    async fn run(&mut self, dt: f64, mut phases: Phases) -> Option<SmcReport> {
        phases.start(phase::STEP).await?;
        if !(dt.is_finite() && dt > 0.) {
            return None;
        }
        let mut settings = self.solver.smc;
        settings.step = dt;
        settings.compiled_quirks = self.compiled_quirks;
        let nb = self.bodies.len();

        // Setup: zero envelope; MAX_SHEAR history slots per body with
        // MultiStep, none (here: all free) otherwise.
        let mut collision = self.collision.clone();
        collision.set_envelope(0.)?;
        let multistep = settings.displacement == smc::Displacement::MultiStep;
        let mut history = if multistep {
            let mut h = self.history.clone();
            h.resize(nb * smc::MAX_SHEAR, smc::Slot::default());
            h
        } else {
            smc::new_history(nb)?
        };

        // UpdateRigidBodies, UpdateLinks, UpdateOtherPhysics, UpdateShafts,
        // collision and ReportContacts.
        phases.start(phase::UPDATE).await?;
        let (mut v, mut hf, states) = load(&self.bodies, self.gravity, dt);
        if !self.compiled_quirks {
            self.loads.apply(&self.bodies, self.time, dt, &mut hf)?;
        }
        self.shafts.load(self.time, dt, &mut v, &mut hf)?;
        let bilaterals = step_rows(
            &self.links,
            &self.bilaterals,
            &self.bodies,
            &self.solver,
            dt,
        )?;
        let shaft_rows = self
            .shafts
            .rows(self.compiled_quirks, |b| self.bodies[b].rotation);
        phases.stop(phase::UPDATE).await?;
        phases.start(phase::COLLISION).await?;
        let mut outcome = collide(&collision, &states, None, &mut phases).await?;
        let mut measures = MeasuresContainer {
            collision: self
                .measures
                .collision
                .updated(&outcome, &collision, &states, None),
            solver: self.measures.solver.clone(),
        };
        let position = |b: usize| self.bodies[b].position;
        let composites = self.hooks.composites(
            &mut outcome.contacts,
            &self.materials,
            &outcome.active,
            false,
            self.compiled_quirks.then_some(&position),
        )?;
        if outcome.contacts.len() > self.contact_limit {
            return None;
        }
        let materials: Vec<smc::Material> = composites.iter().map(smc_contact).collect();
        phases.stop(phase::COLLISION).await?;
        phases.start(phase::ADVANCE).await?;

        // RunTimeStep: ProcessContacts and host_AddContactForces.
        let mut forces = vec![0.; 6 * nb];
        let mut loads = Vec::new();
        let poses: Vec<(Vec3, Quat)> = self
            .bodies
            .iter()
            .map(|b| (b.position, b.rotation))
            .collect();
        let mut overflows = 0;
        let mut contact_map = vec![None; nb];
        if !outcome.contacts.is_empty() {
            phases.start(phase::PROCESS_CONTACT).await?;
            let bodies: Vec<smc::Body> = self
                .bodies
                .iter()
                .map(|b| smc::Body {
                    mass: b.mass,
                    position: b.position,
                    rotation: b.rotation,
                    velocity: b.velocity,
                    angular_velocity: b.angular_velocity_local(),
                })
                .collect();
            let contacts: Vec<smc::Contact> = outcome
                .contacts
                .iter()
                .zip(&materials)
                .map(|(c, m)| smc::Contact {
                    bodies: [c.bodies.0, c.bodies.1],
                    shapes: [c.shapes.0, c.shapes.1],
                    point_a: c.point_a,
                    point_b: c.point_b,
                    normal: c.normal,
                    depth: c.depth,
                    effective_radius: c.effective_radius,
                    material: *m,
                })
                .collect();
            let out = smc::body_forces(&settings, &bodies, &contacts, &mut history)?;
            overflows = out.overflows;
            loads = out.contacts;
            for (index, ((&b, f), t)) in
                out.body.iter().zip(&out.force).zip(&out.torque).enumerate()
            {
                // host_SetContactForcesMap.
                contact_map[b] = Some(index);
                let (hf_f, hf_t) = (*f * dt, *t * dt);
                for (k, x) in [hf_f.x, hf_f.y, hf_f.z, hf_t.x, hf_t.y, hf_t.z]
                    .into_iter()
                    .enumerate()
                {
                    hf[6 * b + k] += x;
                }
                forces[6 * b..6 * b + 6].copy_from_slice(&[f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            phases.stop(phase::PROCESS_CONTACT).await?;
        } else if multistep {
            // No contact persists through a step without contacts.
            history.iter_mut().for_each(|h| h.neighbor = [-1, -1, -1]);
        }

        // ComputeInvMassMatrix: M_invk = v + M^-1 hf; with bilateral rows
        // PerformStabilization from R_full = -b - D^T M_invk and
        // ComputeImpulses v = M_invk + M^-1 D γ.
        let constrained = !(bilaterals.is_empty() && shaft_rows.is_empty());
        if constrained {
            phases.start(phase::SETUP).await?;
        }
        let inverse_inertia = self.shafts.inverse_inertia(self.compiled_quirks);
        let columns = ShaftColumns {
            inverse_inertia: &inverse_inertia,
            motors: self.shafts.motors().len(),
            rows: &shaft_rows,
        };
        if constrained {
            phases.stop(phase::SETUP).await?;
            phases.start(phase::MATRICES).await?;
        }
        let rows = RigidRigid::with_columns(
            self.solver.solver_mode,
            &[],
            &[],
            &bilaterals,
            columns,
            None,
            &row_bodies(&self.bodies, &outcome.active),
            dt,
            self.solver.alpha,
            self.solver.contact_recovery_speed,
            self.solver.use_full_inertia_tensor,
        )?;
        if constrained {
            phases.stop(phase::MATRICES).await?;
        }
        let m_invk = rows.free_velocity(&v, &hf)?;
        let mut gamma = vec![0.; rows.problem().size()];
        let mut iterations = 0;
        let velocity = if gamma.is_empty() {
            m_invk
        } else {
            let mut solver = self.solver;
            solver.tol_speed = dt * solver.tolerance;
            measures.solver = measures.solver.restarted();
            phases.start(phase::STAB).await?;
            let r_full = rows.rhs(&m_invk)?;
            let limit = solver.max_iteration_bilateral as usize;
            let out = rows
                .problem()
                .stabilize(limit, &r_full, &mut gamma, &solver)?;
            iterations = out.performed;
            if out.performed > 0 {
                measures.solver.add(&out, SolverType::MinRes);
            }
            phases.stop(phase::STAB).await?;
            rows.velocity(&m_invk, &gamma)?
        };
        phases.stop(phase::ADVANCE).await?;
        if !forces.iter().all(|x| x.is_finite()) {
            return None;
        }

        // AdvanceDynamics.
        phases.start(phase::UPDATE).await?;
        let bodies = advance(&self.bodies, &outcome.active, &velocity, dt)?;
        let first = rows.body_columns();
        let shafts = self.shafts.advance(
            &velocity[first..rows.particle_offset()],
            &gamma[bilaterals.len()..],
            dt,
            self.compiled_quirks,
        )?;
        phases.stop(phase::UPDATE).await?;
        phases.stop(phase::STEP).await?;
        self.control.finish(phases, true);
        self.bodies = bodies;
        self.shafts = shafts;
        self.collision = collision;
        self.history = history;
        self.time += dt;
        self.contacts = outcome.contacts;
        self.contact_materials = materials;
        self.forces = forces;
        self.total_overflows += overflows as u64;
        self.bilateral_impulses = gamma;
        self.contact_map = contact_map;
        self.shape_position = outcome.shape_position;
        self.violation = rows.bilateral_residuals(&velocity);
        hf.truncate(rows.body_columns());
        self.applied = hf;
        // Setup: the tolerance at impulse level.
        self.solver.tol_speed = dt * self.solver.tolerance;
        self.step_size = dt;
        let residual = measures.solver.residual;
        self.measures = measures;
        self.hooks.added.clear();
        self.contact_loads = loads;
        self.poses = poses;
        Some(SmcReport {
            contacts: self.contacts.len(),
            overflows,
            iterations,
            residual,
        })
    }
}

fn add_link(links: &mut Vec<LinkLock>, link: LinkLock, bodies: usize) -> Option<usize> {
    let ok = links.len() < MAX_LINKS && link.bodies().iter().all(|&b| b < bodies);
    ok.then(|| {
        links.push(link);
        links.len() - 1
    })
}

// The two parts of the collision run with their timers.
async fn collide(
    collision: &CollisionSystem,
    states: &[BodyState],
    particles: Option<(Vec3, Vec3)>,
    phases: &mut Phases,
) -> Option<CollisionOutcome> {
    phases.start(phase::BROAD).await?;
    let stage = collision.run_broadphase(states, particles)?;
    phases.stop(phase::BROAD).await?;
    phases.start(phase::NARROW).await?;
    let out = collision.run_narrowphase(states, stage)?;
    phases.stop(phase::NARROW).await?;
    Some(out)
}

// UpdateLinks: the rows of the links from the poses at the start of the
// step, then the rows given as input; None past MAX_BILATERALS rows.
fn step_rows(
    links: &[LinkLock],
    rows: &[BilateralRow],
    bodies: &[RigidBody],
    solver: &SolverSettings,
    dt: f64,
) -> Option<Vec<BilateralRow>> {
    let mut out = link_rows(
        links,
        bodies,
        dt,
        solver.bilateral_clamp_speed,
        solver.clamp_bilaterals,
    )?;
    out.extend_from_slice(rows);
    (out.len() <= super::constraints::MAX_BILATERALS).then_some(out)
}

fn bilaterals_valid(rows: &[BilateralRow], bodies: usize) -> bool {
    rows.len() <= super::constraints::MAX_BILATERALS
        && rows.iter().all(|r| {
            let [a, b] = r.bodies;
            a < bodies
                && b < bodies
                && a != b
                && r.rhs.is_finite()
                && r.jacobian.iter().flatten().all(|v| v.is_finite())
        })
}

// The collision shapes of body `index` with one material per stored shape:
// a mesh stores one shape per face, all with the material of the mesh.
fn add_shapes<M: Copy>(
    collision: &CollisionSystem,
    materials: &[M],
    index: usize,
    group: (i16, i16),
    shapes: &[(ShapeInstance, M)],
) -> Option<(CollisionSystem, Vec<M>)> {
    let mut collision = collision.clone();
    let instances: Vec<ShapeInstance> = shapes.iter().map(|(s, _)| s.clone()).collect();
    let first = if instances.is_empty() {
        collision.shapes().len()
    } else {
        collision.add(index, group.0, group.1, &instances)?
    };
    let stored = collision.shapes().len() - first;
    let mut out = materials.to_vec();
    for (shape, material) in shapes {
        let count = match &shape.shape {
            ModelShape::TriangleMesh(faces) => faces.len(),
            _ => 1,
        };
        out.extend(std::iter::repeat_n(*material, count));
    }
    (out.len() == materials.len() + stored).then_some((collision, out))
}

// UpdateRigidBodies: v from VariablesQbLoadSpeed, hf from
// VariablesFbLoadForces into a cleared force vector, and the poses for the
// collision system.
fn load(bodies: &[RigidBody], gravity: Vec3, dt: f64) -> (Vec<f64>, Vec<f64>, Vec<BodyState>) {
    let nb = bodies.len();
    let mut v = Vec::with_capacity(6 * nb);
    let mut hf = Vec::with_capacity(6 * nb);
    let mut states = Vec::with_capacity(nb);
    for b in bodies {
        let w = b.angular_velocity_local();
        let gyro = w.cross(mat_vec(&b.inertia, w));
        let force = gravity * b.mass;
        v.extend([b.velocity.x, b.velocity.y, b.velocity.z, w.x, w.y, w.z]);
        hf.extend([
            0. + dt * force.x,
            0. + dt * force.y,
            0. + dt * force.z,
            0. + dt * (0. - gyro.x),
            0. + dt * (0. - gyro.y),
            0. + dt * (0. - gyro.z),
        ]);
        states.push(BodyState {
            position: b.position,
            rotation: b.rotation,
            active: !b.fixed,
            collide: b.collide,
        });
    }
    (v, hf, states)
}

// The bodies as the rows and M^-1 read them.
fn row_bodies(bodies: &[RigidBody], active: &[bool]) -> Vec<RowBody> {
    bodies
        .iter()
        .zip(active)
        .map(|(b, &active)| RowBody {
            position: b.position,
            rotation: b.rotation,
            active,
            inverse_mass: 1. / b.mass,
            inverse_inertia: b.inverse_inertia,
        })
        .collect()
}

// AdvanceDynamics: scatter the new velocities to the active bodies, then
// VariablesQbIncrementPosition and VariablesQbSetSpeed. None for a
// non-finite state.
fn advance(
    bodies: &[RigidBody],
    active: &[bool],
    velocity: &[f64],
    dt: f64,
) -> Option<Vec<RigidBody>> {
    let mut bodies = bodies.to_vec();
    for (i, b) in bodies.iter_mut().enumerate() {
        if !active[i] {
            continue;
        }
        let lin = Vec3::new(velocity[6 * i], velocity[6 * i + 1], velocity[6 * i + 2]);
        let w = Vec3::new(
            velocity[6 * i + 3],
            velocity[6 * i + 4],
            velocity[6 * i + 5],
        );
        if !b.fixed {
            increment_position(b, lin, w, dt);
        }
        b.velocity = lin;
        b.rotation_dt = half(cross_q(b.rotation, Quat::new(0., w.x, w.y, w.z)));
        if !b.position.is_finite() || !b.rotation.is_finite() || !b.rotation_dt.is_finite() {
            return None;
        }
    }
    Some(bodies)
}

// ChBody::VariablesQbIncrementPosition: pos' = pos + dt v and
// rot' = Δ(dt |R ω|, R ω / |R ω|) rot, without a normalization.
fn increment_position(b: &mut RigidBody, lin: Vec3, w: Vec3, dt: f64) {
    b.position += lin * dt;
    let m = crate::rotation::raw_quat_matrix(b.rotation);
    let abs = mat_vec(&m, w);
    let length = (abs.x * abs.x + abs.y * abs.y + abs.z * abs.z).sqrt();
    let angle = length * dt;
    // ChVector3::Normalize: the X axis below the smallest normal number.
    let axis = if length < f64::MIN_POSITIVE {
        Vec3::new(1., 0., 0.)
    } else {
        abs * (1. / length)
    };
    // A one-bit difference in this increment can change the next step's
    // constraint residual. Use the same small-angle pair as the body solver.
    let (sinhalf, coshalf) = crate::math::half_sin_cos(angle);
    let delta = Quat::new(
        coshalf,
        axis.x * sinhalf,
        axis.y * sinhalf,
        axis.z * sinhalf,
    );
    b.rotation = cross_q(delta, b.rotation);
}
