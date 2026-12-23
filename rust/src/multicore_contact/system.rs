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
//! name says otherwise. Bilateral constraints, shafts, motors and 3-DOF
//! containers are not part of this step.

use super::constraints::{Body as RowBody, RigidRigid, MAX_BODIES};
use super::settings::{SolverSettings, SolverType};
use super::solver::Outcome;
use super::{Contact, Mode};
use crate::collision::system::{
    BodyState, CollisionSystem, ModelShape, RigidContact, ShapeInstance,
};
use crate::math::{Quat, Vec3};
use crate::physics::contact_material::{CompositeNsc, CompositionLaws, ContactMaterialNsc};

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
    /// `GetInvInertia`, 1/(kg m²).
    pub fn inverse_inertia(&self) -> Matrix3 {
        self.inverse_inertia
    }
}

/// Counters of one step: the rigid contacts that the collision system
/// reported, the iterations of all stages (`maxd_hist` size, as
/// `GetSolver()->GetIterations()` reads it) and the residual of the last
/// solve (`measures.solver.residual`, kept from an earlier step when no
/// solve ran).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepReport {
    pub contacts: usize,
    pub iterations: usize,
    pub residual: f64,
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
    residual: f64,
    contact_limit: usize,
    last: Option<StepData>,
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
    /// [`SystemNsc`]; the collision system keeps its documented behavior.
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
            residual: 0.,
            contact_limit: super::solver::MAX_CONTACTS,
            last: None,
        }
    }

    /// `AddBody` with the collision model of the body: each shape with its
    /// contact material (family 1, mask 0x7fff). Returns the body index, or
    /// `None` with nothing added for more than 4096 bodies or a shape or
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
        let mut collision = self.collision.clone();
        let instances: Vec<ShapeInstance> = shapes.iter().map(|(s, _)| s.clone()).collect();
        let first = if instances.is_empty() {
            collision.shapes().len()
        } else {
            collision.add(index, FAMILY, MASK, &instances)?
        };
        let stored = collision.shapes().len() - first;
        let mut materials = self.materials.clone();
        // A mesh stores one shape per face, all with the material of the mesh.
        for (shape, material) in shapes {
            let count = match &shape.shape {
                ModelShape::TriangleMesh(faces) => faces.len(),
                _ => 1,
            };
            materials.extend(std::iter::repeat_n(*material, count));
        }
        if materials.len() != self.materials.len() + stored {
            return None;
        }
        self.collision = collision;
        self.materials = materials;
        self.bodies.push(body);
        Some(index)
    }

    /// The bodies, indexed as `ChBody::GetIndex`.
    pub fn bodies(&self) -> &[RigidBody] {
        &self.bodies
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

    /// `GetSettings()->solver`. `Setup` overwrites `tol_speed` with
    /// step × tolerance at each step.
    pub fn solver_settings(&self) -> &SolverSettings {
        &self.solver
    }

    /// Replace the solver settings. The step refuses the settings that the
    /// solvers refuse (see [`super::solver`]).
    pub fn set_solver_settings(&mut self, settings: SolverSettings) {
        self.solver = settings;
    }

    /// `ChangeSolverType`: the solver of the step and `solver_type` of the
    /// settings. ChIterativeSolverMulticoreNSC.cpp:375 creates no solver
    /// for CONJUGATE_GRADIENT and MINRES and keeps the pointer it deleted;
    /// here every type is accepted.
    pub fn change_solver_type(&mut self, kind: SolverType) {
        self.kind = kind;
        self.solver.solver_type = kind;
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

    /// `DoStepDynamics(dt)`: one step of `AdvanceDynamics`. On any error
    /// (invalid step, refused settings, too many contacts, a non-finite
    /// result) the system is left unchanged and `None` is returned.
    pub fn step(&mut self, dt: f64) -> Option<StepReport> {
        if !(dt.is_finite() && dt > 0.) {
            return None;
        }
        let mut solver = self.solver;
        // Setup: the tolerance at impulse level.
        solver.tol_speed = dt * solver.tolerance;
        let nb = self.bodies.len();

        // UpdateRigidBodies: v from VariablesQbLoadSpeed, hf from
        // VariablesFbLoadForces into a cleared force vector.
        let mut v = Vec::with_capacity(6 * nb);
        let mut hf = Vec::with_capacity(6 * nb);
        let mut states = Vec::with_capacity(nb);
        for b in &self.bodies {
            let w = b.angular_velocity_local();
            let gyro = w.cross(mat_vec(&b.inertia, w));
            let force = self.gravity * b.mass;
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

        // Collision and ReportContacts.
        let outcome = self.collision.run(&states)?;
        if outcome.contacts.len() > self.contact_limit {
            return None;
        }
        let laws = CompositionLaws::default();
        let mut materials = Vec::with_capacity(outcome.contacts.len());
        for c in &outcome.contacts {
            let (s1, s2) = c.shapes;
            let m = CompositeNsc::new(&laws, self.materials.get(s1)?, self.materials.get(s2)?)?;
            materials.push(Contact {
                depth: 0.,
                cohesion: f64::from(m.cohesion),
                friction: [
                    f64::from(m.sliding_friction),
                    f64::from(m.rolling_friction),
                    f64::from(m.spinning_friction),
                ],
                compliance: [
                    f64::from(m.compliance),
                    f64::from(m.compliance_t),
                    f64::from(m.compliance_rolling),
                    f64::from(m.compliance_spinning),
                ],
            });
        }

        // RunTimeStep.
        let row_bodies: Vec<RowBody> = self
            .bodies
            .iter()
            .zip(&outcome.active)
            .map(|(b, &active)| RowBody {
                position: b.position,
                rotation: b.rotation,
                active,
                inverse_mass: 1. / b.mass,
                inverse_inertia: b.inverse_inertia,
            })
            .collect();
        let mode = solver.solver_mode;
        let rows = RigidRigid::new(
            mode,
            &outcome.contacts,
            &materials,
            &row_bodies,
            dt,
            solver.alpha,
            solver.contact_recovery_speed,
            solver.use_full_inertia_tensor,
        )?;
        let m_invk = rows.free_velocity(&v, &hf)?;
        let problem = rows.problem();
        let n = problem.size();
        let mut gamma = vec![0.; n];
        let mut report = StepReport {
            contacts: outcome.contacts.len(),
            iterations: 0,
            residual: self.residual,
        };
        let velocity = if n > 0 {
            let r_full = rows.rhs(&m_invk)?;
            let stages = [
                (Mode::Normal, solver.max_iteration_normal),
                (Mode::Sliding, solver.max_iteration_sliding),
                (Mode::Spinning, solver.max_iteration_spinning),
            ];
            for (stage, limit) in stages {
                if stage.width() > mode.width() || limit == 0 {
                    continue;
                }
                let r = problem.stage_rhs(stage, &r_full)?;
                let kind = if self.compiled_quirks {
                    self.kind
                } else {
                    solver.solver_type
                };
                let out: Outcome =
                    problem.solve(kind, stage, limit as usize, &r, &mut gamma, &solver)?;
                report.iterations += out.performed;
                report.residual = out.residual;
            }
            rows.velocity(&m_invk, &gamma)?
        } else {
            m_invk
        };

        // AdvanceDynamics: scatter to the active bodies.
        let mut bodies = self.bodies.clone();
        for (i, b) in bodies.iter_mut().enumerate() {
            if !outcome.active[i] {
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
        self.bodies = bodies;
        self.solver.tol_speed = solver.tol_speed;
        self.residual = report.residual;
        self.time += dt;
        self.last = Some(StepData {
            contacts: outcome.contacts,
            materials,
            rows,
            gamma,
            step: dt,
        });
        Some(report)
    }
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
    let halfang = angle / 2.;
    let sinhalf = halfang.sin();
    let delta = Quat::new(
        halfang.cos(),
        axis.x * sinhalf,
        axis.y * sinhalf,
        axis.z * sinhalf,
    );
    b.rotation = cross_q(delta, b.rotation);
}
