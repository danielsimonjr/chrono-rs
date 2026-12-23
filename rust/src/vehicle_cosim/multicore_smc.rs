//! The step of `ChSystemMulticoreSMC` for rigid bodies without links, as the
//! granular terrain node ([super::granular_omp]) uses it: `AdvanceDynamics` of
//! `ChSystemMulticore` with `Update` (`UpdateRigidBodies`: forces and speeds of
//! each `ChBody`), the collision of [CollisionSystem], the composite material of
//! each contact (`ChContactContainerMulticoreSMC::AddContact`,
//! [CompositeSmc]), `ChIterativeSolverMulticoreSMC::RunTimeStep` (contact forces
//! of [body_forces], `ComputeInvMassMatrix`, `ComputeImpulses`) and the scatter
//! of the speeds with `ChBody::VariablesQbIncrementPosition` and
//! `VariablesQbSetSpeed`.
//!
//! This is glue over the ported parts, not a second implementation of them; it
//! is the place for the system step of Chrono::Multicore once that exists
//! elsewhere in the crate. Bilateral constraints, shafts, motors, 3-DOF nodes,
//! the full inertia tensor and applied loads other than gravity are not
//! supported.
//!
//! A body keeps, as `ChBody` does, its quaternion derivative rather than its
//! angular velocity: the angular velocity in the body frame is
//! `ChGlMatrix34(q) * q_dt` each time it is read. The arithmetic follows the
//! compiled double-precision build operation by operation where it matters
//! (quaternion products, rotation matrices, `ChVector3::Normalize`, the 3 x 3
//! inverse of Eigen for the inertia). Units are SI: kg, m, s, N and N m; torques
//! and angular velocities of bodies are in the body frame.

use crate::collision::system::{BodyState, CollisionSystem, ModelShape, ShapeInstance};
use crate::math::{Quat, Vec3};
use crate::multicore_contact::smc::{
    body_forces, Body as SmcBody, Contact as SmcContact, Displacement, Material as SmcMaterial,
    Settings as SmcSettings, Slot, MAX_SHEAR, MAX_SMC_BODIES,
};
use crate::physics::contact_material::{CompositeSmc, ContactMaterialSmc, DefaultComposition};

/// One `ChBody` of the multicore system.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct McBody {
    /// `GetTag`.
    pub tag: i32,
    /// Mass in kg and the diagonal of the inertia tensor in kg m^2.
    pub mass: f64,
    pub inertia: Vec3,
    pub position: Vec3,
    pub rotation: Quat,
    /// Linear velocity in the absolute frame, m/s.
    pub velocity: Vec3,
    /// Quaternion derivative (`GetRotDt`), 1/s.
    pub rot_dt: Quat,
    pub fixed: bool,
    pub collide: bool,
}

impl McBody {
    /// A body at rest at `position`, unrotated.
    pub fn new(tag: i32, mass: f64, inertia: Vec3, position: Vec3) -> Self {
        Self {
            tag,
            mass,
            inertia,
            position,
            rotation: Quat::new(1., 0., 0., 0.),
            velocity: Vec3::ZERO,
            rot_dt: Quat::new(0., 0., 0., 0.),
            fixed: false,
            collide: true,
        }
    }

    /// `GetAngVelLocal`: `ChGlMatrix34(q) * q_dt`, rad/s.
    pub fn angular_velocity_local(&self) -> Vec3 {
        gl_times(self.rotation, self.rot_dt)
    }

    /// `GetAngVelParent`: `ChGwMatrix34(q) * q_dt`, rad/s.
    pub fn angular_velocity_parent(&self) -> Vec3 {
        let (q, d) = (self.rotation, self.rot_dt);
        let (e0, e1, e2, e3) = (2. * q.w, 2. * q.x, 2. * q.y, 2. * q.z);
        Vec3::new(
            -e1 * d.w + e0 * d.x + -e3 * d.y + e2 * d.z,
            -e2 * d.w + e3 * d.x + e0 * d.y + -e1 * d.z,
            -e3 * d.w + -e2 * d.x + e1 * d.y + e0 * d.z,
        )
    }

    /// `SetAngVelLocal`: `q_dt = 0.5 (q x (0, w))`.
    pub fn set_angular_velocity_local(&mut self, w: Vec3) {
        self.rot_dt = scale(cross(self.rotation, Quat::new(0., w.x, w.y, w.z)), 0.5);
    }

    /// `SetAngVelParent`: `q_dt = 0.5 ((0, w) x q)`.
    pub fn set_angular_velocity_parent(&mut self, w: Vec3) {
        self.rot_dt = scale(cross(Quat::new(0., w.x, w.y, w.z), self.rotation), 0.5);
    }

    fn valid(&self) -> bool {
        let q = self.rotation;
        let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        let d = self.rot_dt;
        self.mass.is_finite()
            && self.mass > 0.
            && self.inertia.is_finite()
            && self.inertia.x > 0.
            && self.inertia.y > 0.
            && self.inertia.z > 0.
            && self.position.is_finite()
            && self.velocity.is_finite()
            && (n - 1.).abs() <= 1e-9
            && [d.w, d.x, d.y, d.z].iter().all(|v| v.is_finite())
    }
}

/// `ChGlMatrix34(q) * p` with the products summed left to right.
fn gl_times(q: Quat, p: Quat) -> Vec3 {
    let (e0, e1, e2, e3) = (2. * q.w, 2. * q.x, 2. * q.y, 2. * q.z);
    Vec3::new(
        -e1 * p.w + e0 * p.x + e3 * p.y + -e2 * p.z,
        -e2 * p.w + -e3 * p.x + e0 * p.y + e1 * p.z,
        -e3 * p.w + e2 * p.x + -e1 * p.y + e0 * p.z,
    )
}

/// `ChQuaternion::Cross(a, b)`, the product a b.
pub(crate) fn cross(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

fn scale(q: Quat, s: f64) -> Quat {
    Quat::new(q.w * s, q.x * s, q.y * s, q.z * s)
}

/// `ChMatrix33(q) * v` (`GetRotMat() * v`).
fn rotate(q: Quat, v: Vec3) -> Vec3 {
    let m = crate::rotation::raw_quat_matrix(q);
    Vec3::new(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    )
}

/// `Vcross`.
fn vcross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

/// Diagonal of the inverse of a diagonal inertia as Eigen inverts a 3 x 3
/// matrix (`compute_inverse_size3`): cofactors times the reciprocal of the
/// determinant.
fn inverse_inertia(j: Vec3) -> Vec3 {
    let det = j.y * j.z * j.x;
    let inv = 1. / det;
    Vec3::new(j.y * j.z * inv, j.x * j.z * inv, j.x * j.y * inv)
}

/// `ChBody::VariablesQbIncrementPosition`: the new position and rotation of a
/// body moving with `velocity` and the local angular velocity `w` for `h`.
fn increment_position(position: Vec3, q: Quat, velocity: Vec3, w: Vec3, h: f64) -> (Vec3, Quat) {
    let position = position + velocity * h;
    let mut axis = rotate(q, w);
    let length = (axis.x * axis.x + axis.y * axis.y + axis.z * axis.z).sqrt();
    let angle = length * h;
    // ChVector3::Normalize scales by the reciprocal of the length.
    if length < f64::MIN_POSITIVE {
        axis = Vec3::new(1., 0., 0.);
    } else {
        axis *= 1. / length;
    }
    let half = angle / 2.;
    let s = half.sin();
    let delta = Quat::new(half.cos(), axis.x * s, axis.y * s, axis.z * s);
    (position, cross(delta, q))
}

/// Most bodies of one system (the limit of the SMC kernel).
pub const MAX_BODIES: usize = MAX_SMC_BODIES;

/// The rigid-body part of `ChSystemMulticoreSMC` (see the module documentation).
#[derive(Clone, Debug)]
pub struct MulticoreSmc {
    pub bodies: Vec<McBody>,
    pub collision: CollisionSystem,
    /// Settings of `ChIterativeSolverMulticoreSMC`; the step is set by [Self::step].
    pub settings: SmcSettings,
    /// Gravitational acceleration, m/s^2.
    pub gravity: Vec3,
    /// Material of each stored collision shape, in `Add` order.
    materials: Vec<ContactMaterialSmc>,
    /// Contact history, `MAX_SHEAR` slots per body; sized at each step as
    /// `ChSystemMulticoreSMC::Setup` does and written by the MultiStep model only.
    history: Vec<Slot>,
    history_multistep: bool,
    /// Contact force (N, absolute frame) and torque (N m, body frame) of each
    /// body touched by a contact in the last step (`ct_body_force`,
    /// `ct_body_torque` through `ct_body_map`).
    contact_loads: Vec<Option<(Vec3, Vec3)>>,
    contacts: usize,
    overflows: usize,
    time: f64,
}

impl MulticoreSmc {
    /// An empty system with gravity `gravity` and the given collision system.
    pub fn new(gravity: Vec3, collision: CollisionSystem, settings: SmcSettings) -> Self {
        Self {
            bodies: Vec::new(),
            collision,
            settings,
            gravity,
            materials: Vec::new(),
            history: Vec::new(),
            history_multistep: false,
            contact_loads: Vec::new(),
            contacts: 0,
            overflows: 0,
            time: 0.,
        }
    }

    /// `AddBody` with its collision model: shape instances with their
    /// materials (a triangle mesh gives one stored shape per face, each with
    /// the mesh's material); `family` and `mask` are the group bits and the
    /// mask of the model. Returns the body index, or None, with nothing added,
    /// for an invalid body or material, more than [MAX_BODIES] bodies or
    /// shapes that [CollisionSystem::add] rejects.
    pub fn add_body(
        &mut self,
        body: McBody,
        family: i16,
        mask: i16,
        shapes: &[(ShapeInstance, ContactMaterialSmc)],
    ) -> Option<usize> {
        if !body.valid() || self.bodies.len() >= MAX_BODIES || shapes.iter().any(|s| !s.1.valid()) {
            return None;
        }
        let id = self.bodies.len();
        if !shapes.is_empty() {
            let instances: Vec<ShapeInstance> = shapes.iter().map(|s| s.0.clone()).collect();
            self.collision.add(id, family, mask, &instances)?;
        }
        for (instance, material) in shapes {
            let stored = match &instance.shape {
                ModelShape::TriangleMesh(t) => t.len(),
                _ => 1,
            };
            self.materials
                .extend(std::iter::repeat_n(*material, stored));
        }
        self.bodies.push(body);
        self.contact_loads.push(None);
        Some(id)
    }

    /// `SetChTime`, s.
    pub fn set_time(&mut self, time: f64) {
        self.time = time;
    }

    /// `GetChTime`, s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// `GetNumContacts` of the last step.
    pub fn num_contacts(&self) -> usize {
        self.contacts
    }

    /// Contacts of the last step that found no free history slot.
    pub fn history_overflows(&self) -> usize {
        self.overflows
    }

    /// `GetBodyContactForce` (absolute frame) and `GetBodyContactTorque` (body
    /// frame) of body `i` from the last step; zero for a body without contact.
    pub fn contact_load(&self, i: usize) -> (Vec3, Vec3) {
        self.contact_loads
            .get(i)
            .copied()
            .flatten()
            .unwrap_or((Vec3::ZERO, Vec3::ZERO))
    }

    /// One `DoStepDynamics(h)`. Returns None, with the system unchanged, for a
    /// step that is not finite and positive, a collision or contact that the
    /// ported parts reject, or a state that would stop being finite.
    pub fn step(&mut self, h: f64) -> Option<()> {
        if !(h.is_finite() && h > 0.) || self.bodies.is_empty() {
            return None;
        }
        let n = self.bodies.len();
        // UpdateRigidBodies: speeds (qb) and forces times h (fb) of each body.
        let w: Vec<Vec3> = self
            .bodies
            .iter()
            .map(McBody::angular_velocity_local)
            .collect();
        let mut hf_lin = Vec::with_capacity(n);
        let mut hf_ang = Vec::with_capacity(n);
        for (b, w) in self.bodies.iter().zip(&w) {
            let force = self.gravity * b.mass;
            let jw = Vec3::new(b.inertia.x * w.x, b.inertia.y * w.y, b.inertia.z * w.z);
            let gyro = vcross(*w, jw);
            hf_lin.push(force * h);
            hf_ang.push((Vec3::ZERO - gyro) * h);
        }
        // Collision detection on the bodies at the start of the step.
        let states: Vec<BodyState> = self
            .bodies
            .iter()
            .map(|b| BodyState {
                position: b.position,
                rotation: b.rotation,
                active: !b.fixed,
                collide: b.collide,
            })
            .collect();
        let outcome = self.collision.run(&states)?;
        let strategy = DefaultComposition;
        let mut contacts = Vec::with_capacity(outcome.contacts.len());
        for c in &outcome.contacts {
            let m1 = self.materials.get(c.shapes.0)?;
            let m2 = self.materials.get(c.shapes.1)?;
            let cm = CompositeSmc::new(&strategy, m1, m2)?;
            let f = f64::from;
            contacts.push(SmcContact {
                bodies: [c.bodies.0, c.bodies.1],
                shapes: [c.shapes.0, c.shapes.1],
                point_a: c.point_a,
                point_b: c.point_b,
                normal: c.normal,
                depth: c.depth,
                effective_radius: c.effective_radius,
                material: SmcMaterial {
                    friction: [f(cm.mu_eff), f(cm.mu_roll_eff), f(cm.mu_spin_eff)],
                    young: f(cm.e_eff),
                    shear: f(cm.g_eff),
                    adhesion: [
                        f(cm.adhesion_eff),
                        f(cm.adhesion_mult_dmt_eff),
                        f(cm.adhesion_s_perko_eff),
                    ],
                    restitution: f(cm.cr_eff),
                    user: [f(cm.kn), f(cm.kt), f(cm.gn), f(cm.gt)],
                },
            });
        }
        let smc_bodies: Vec<SmcBody> = self
            .bodies
            .iter()
            .zip(&w)
            .map(|(b, w)| SmcBody {
                mass: b.mass,
                position: b.position,
                rotation: b.rotation,
                velocity: b.velocity,
                angular_velocity: *w,
            })
            .collect();
        let settings = SmcSettings {
            step: h,
            ..self.settings
        };
        // Setup: MultiStep keeps the slots in use and adds empty ones for new
        // bodies; any other model discards the stored history.
        let multistep = settings.displacement == Displacement::MultiStep;
        if !multistep && self.history_multistep {
            self.history.clear();
        }
        self.history_multistep = multistep;
        self.history.resize(n * MAX_SHEAR, Slot::default());
        // Only MultiStep writes the history: keep a copy to restore on failure.
        let backup = multistep.then(|| self.history.clone());
        let restore = |sys: &mut Self| {
            if let Some(b) = &backup {
                sys.history.clone_from(b);
            }
        };
        let mut loads = vec![None; n];
        let mut overflows = 0;
        if !contacts.is_empty() {
            let Some(forces) = body_forces(&settings, &smc_bodies, &contacts, &mut self.history)
            else {
                restore(self);
                return None;
            };
            overflows = forces.overflows;
            for ((&b, f), t) in forces.body.iter().zip(&forces.force).zip(&forces.torque) {
                hf_lin[b] += *f * h;
                hf_ang[b] += *t * h;
                loads[b] = Some((*f, *t));
            }
        } else if multistep {
            // No contact persists through a step without contacts.
            self.history.iter_mut().for_each(|s| s.neighbor = [-1; 3]);
        }
        // ComputeInvMassMatrix and ComputeImpulses, then the scatter of the
        // active bodies (the collision may have put bodies to sleep).
        let mut next = self.bodies.clone();
        for (i, b) in next.iter_mut().enumerate() {
            if !outcome.active.get(i).copied().unwrap_or(false) {
                continue;
            }
            let inv_mass = 1. / b.mass;
            let inv_j = inverse_inertia(b.inertia);
            let v = b.velocity + hf_lin[i] * inv_mass;
            let a = hf_ang[i];
            let wn = w[i] + Vec3::new(inv_j.x * a.x, inv_j.y * a.y, inv_j.z * a.z);
            let (p, q) = increment_position(b.position, b.rotation, v, wn, h);
            b.position = p;
            b.rotation = q;
            b.velocity = v;
            b.set_angular_velocity_local(wn);
            if !b.valid() {
                restore(self);
                return None;
            }
        }
        self.bodies = next;
        self.contact_loads = loads;
        self.contacts = contacts.len();
        self.overflows = overflows;
        self.time += h;
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sphere(r: f64, m: ContactMaterialSmc) -> Vec<(ShapeInstance, ContactMaterialSmc)> {
        vec![(
            ShapeInstance {
                shape: ModelShape::Sphere { radius: r },
                position: Vec3::ZERO,
                rotation: Quat::new(1., 0., 0., 0.),
            },
            m,
        )]
    }

    #[test]
    fn free_fall_is_semi_implicit_euler() {
        let mut sys = MulticoreSmc::new(
            Vec3::new(0., 0., -9.81),
            CollisionSystem::new(false),
            SmcSettings::default(),
        );
        let b = McBody::new(1, 2., Vec3::new(1., 1., 1.), Vec3::new(0., 0., 1.));
        sys.add_body(b, 1, 0x7fff, &sphere(0.1, ContactMaterialSmc::default()))
            .unwrap();
        sys.step(0.01).unwrap();
        sys.step(0.01).unwrap();
        let b = sys.bodies[0];
        // v1 = -0.0981, z1 = 1 - 0.000981, v2 = -0.1962, z2 = z1 - 0.001962.
        assert!((b.velocity.z + 0.1962).abs() < 1e-15);
        assert!((b.position.z - (1. - 0.000981 - 0.001962)).abs() < 1e-15);
        assert_eq!(sys.num_contacts(), 0);
        assert!((sys.time() - 0.02).abs() < 1e-17);
    }

    #[test]
    fn spin_turns_about_the_parent_axis() {
        let mut sys = MulticoreSmc::new(
            Vec3::ZERO,
            CollisionSystem::new(false),
            SmcSettings::default(),
        );
        let mut b = McBody::new(1, 1., Vec3::new(1., 1., 1.), Vec3::ZERO);
        b.set_angular_velocity_parent(Vec3::new(0., 0., 2.));
        sys.add_body(b, 1, 0x7fff, &[]).unwrap();
        sys.step(0.25).unwrap();
        let q = sys.bodies[0].rotation;
        // A quarter radian about Z per step: angle 0.5 rad.
        assert!((q.w - 0.25f64.cos()).abs() < 1e-15 && (q.z - 0.25f64.sin()).abs() < 1e-15);
        let w = sys.bodies[0].angular_velocity_parent();
        assert!((w.z - 2.).abs() < 1e-14 && w.x.abs() < 1e-15);
    }

    #[test]
    fn rejections_leave_the_system_unchanged() {
        let mut sys = MulticoreSmc::new(
            Vec3::ZERO,
            CollisionSystem::new(false),
            SmcSettings::default(),
        );
        assert!(sys.step(1e-3).is_none());
        let mut bad = McBody::new(1, 0., Vec3::new(1., 1., 1.), Vec3::ZERO);
        assert!(sys
            .add_body(bad, 1, 0x7fff, &sphere(0.1, ContactMaterialSmc::default()))
            .is_none());
        bad.mass = 1.;
        let mat = ContactMaterialSmc {
            young_modulus: -1.,
            ..ContactMaterialSmc::default()
        };
        assert!(sys.add_body(bad, 1, 0x7fff, &sphere(0.1, mat)).is_none());
        assert!(sys.bodies.is_empty() && sys.collision.shapes().is_empty());
        sys.add_body(bad, 1, 0x7fff, &sphere(0.1, ContactMaterialSmc::default()))
            .unwrap();
        let before = sys.bodies.clone();
        for h in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(sys.step(h).is_none());
        }
        assert_eq!(sys.bodies, before);
        assert_eq!(sys.time(), 0.);
    }

    #[test]
    fn gyroscopic_torque_with_anisotropic_inertia() {
        let mut sys = MulticoreSmc::new(
            Vec3::ZERO,
            CollisionSystem::new(false),
            SmcSettings::default(),
        );
        let mut b = McBody::new(1, 1., Vec3::new(1., 2., 3.), Vec3::ZERO);
        b.set_angular_velocity_local(Vec3::new(1., 1., 1.));
        sys.add_body(b, 1, 0x7fff, &[]).unwrap();
        let h = 0.01;
        sys.step(h).unwrap();
        // w x Jw = (1, 1, 1) x (1, 2, 3) = (1, -2, 1); the speed changes by
        // -J^-1 (w x Jw) h with J^-1 = (1, 1/2, 1/3).
        let w = sys.bodies[0].angular_velocity_local();
        let want = Vec3::new(1. - h, 1. + h, 1. - h / 3.);
        assert!((w - want).norm() < 1e-13, "{w:?}");
    }

    #[test]
    fn time_and_quaternion_checks() {
        let mut sys = MulticoreSmc::new(
            Vec3::ZERO,
            CollisionSystem::new(false),
            SmcSettings::default(),
        );
        sys.set_time(5.);
        assert_eq!(sys.time(), 5.);
        let mut b = McBody::new(1, 1., Vec3::new(1., 1., 1.), Vec3::ZERO);
        b.rotation = Quat::new(1. + 1e-6, 0., 0., 0.);
        assert!(sys.add_body(b, 1, 0x7fff, &[]).is_none());
        b.rotation = Quat::new(1. + 1e-12, 0., 0., 0.);
        assert!(sys.add_body(b, 1, 0x7fff, &[]).is_some());
    }

    /// Two touching spheres with the multi-step history.
    fn touching(displacement: Displacement) -> MulticoreSmc {
        let settings = SmcSettings {
            displacement,
            ..SmcSettings::default()
        };
        let mut sys = MulticoreSmc::new(Vec3::ZERO, CollisionSystem::new(false), settings);
        for (tag, x) in [(1, 0.), (2, 0.19)] {
            let b = McBody::new(tag, 1., Vec3::new(1., 1., 1.), Vec3::new(x, 0., 0.));
            sys.add_body(b, 1, 0x7fff, &sphere(0.1, ContactMaterialSmc::default()))
                .unwrap();
        }
        sys
    }

    #[test]
    fn multistep_history_lifecycle() {
        let used =
            |sys: &MulticoreSmc| sys.history.iter().filter(|s| s.neighbor != [-1; 3]).count();
        let mut sys = touching(Displacement::MultiStep);
        sys.step(1e-4).unwrap();
        assert!(used(&sys) > 0);
        // No contact after the bodies part: every slot is freed.
        sys.bodies[1].position.x = 1.;
        sys.step(1e-4).unwrap();
        assert_eq!(sys.num_contacts(), 0);
        assert_eq!(used(&sys), 0);
        // Another model discards the stored history.
        let mut sys = touching(Displacement::MultiStep);
        sys.step(1e-4).unwrap();
        sys.settings.displacement = Displacement::OneStep;
        sys.step(1e-4).unwrap();
        assert!(sys.history.iter().all(|s| *s == Slot::default()));
        // A failed step restores the history of the step before.
        let mut sys = touching(Displacement::MultiStep);
        sys.step(1e-4).unwrap();
        let before = sys.history.clone();
        sys.bodies[0].velocity.x = 1e308;
        assert!(sys.step(1e1).is_none());
        assert_eq!(sys.history, before);
    }
}
