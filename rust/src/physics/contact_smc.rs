//! [SmcContact]: `ChContactSMC` (src/chrono/physics/ChContactSMC.cpp), one penalty contact of a [System] as an object:
//! its force, the generalized forces of its two bodies at any state, and the Jacobians of a stiff contact.
//!
//! Lengths are in m, forces in N, torques in N m. A force acts on body B, its opposite on body A. States have the
//! layout of [super::BodyContactable].
//!
//! [SmcContact::set_compiled_quirks] replays the historical C++ results from `47d2a9b0d1`. That version omitted
//! stiff contact Jacobians (#479), transformed collision-reference coordinates as center-of-mass coordinates (#504)
//! and mixed local and world axes in point velocities (#502). The default uses the corrected behavior.
use super::{contact_material::CompositeSmc, contact_nsc::to_plane, smc, Hit, System};
use crate::{
    descriptor::{DescriptorInsertion, KrmBlock},
    fea::contact::ContactError,
    geometry::Contact,
    math::Vec3,
};

/// Perturbation of the finite differences of `CalculateJacobians`.
const PERTURBATION: f64 = 1e-5;
/// Speed coordinates of the two bodies.
const N: usize = 12;

/// The Jacobians of a stiff contact over the 12 speed coordinates of bodies A and B, row-major.
#[derive(Clone, Debug, PartialEq)]
pub struct SmcJacobian {
    /// `GetJacobianK`: K = -dQ/dx, for a position change given as a speed increment.
    pub k: Vec<f64>,
    /// `GetJacobianR`: R = -dQ/dw.
    pub r: Vec<f64>,
}

/// `ChContactSMC`: a penalty contact between two bodies of a system in SMC mode.
#[derive(Clone, Debug)]
pub struct SmcContact {
    hit: Hit,
    composite: CompositeSmc,
    force: Vec3,
    torque: Vec3,
    jacobian: Option<SmcJacobian>,
    krm: Option<KrmBlock>,
    compiled_quirks: bool,
}

/// The states of both bodies.
struct States {
    x: [[f64; 7]; 2],
    w: [[f64; 6]; 2],
}

impl SmcContact {
    /// The contact `hit` of `system` with the material `composite`, evaluated for the step `step` in s of the
    /// tangential displacement. With [System::contact_stiff] it has Jacobians.
    pub fn new(
        system: &System,
        step: f64,
        hit: Hit,
        composite: &CompositeSmc,
    ) -> Result<Self, ContactError> {
        let mut contact = Self {
            hit,
            composite: *composite,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            jacobian: None,
            krm: None,
            compiled_quirks: false,
        };
        contact.reset(system, step, hit, composite)?;
        Ok(contact)
    }

    /// `Reset`: reinitialize the contact for reuse, with the arguments of [Self::new]: the force from the speeds of the
    /// bodies, and the Jacobians. An error leaves the contact as it was: [ContactError::Index] for an unknown body or a
    /// system that is not in SMC mode, [ContactError::NonFinite] for a geometry that is not valid or without overlap, a
    /// step that is not positive or a material that the contact law refuses.
    pub fn reset(
        &mut self,
        system: &System,
        step: f64,
        hit: Hit,
        composite: &CompositeSmc,
    ) -> Result<(), ContactError> {
        system.smc.ok_or(ContactError::Index)?;
        let [a, b] = hit.contactables(system)?;
        let valid = composite.values().iter().all(|v| v.is_finite());
        if !hit.valid_geometry() || !valid || hit.contact.depth >= 0. {
            return Err(ContactError::NonFinite);
        }
        let mut next = Self {
            hit,
            composite: *composite,
            jacobian: None,
            krm: None,
            ..self.clone()
        };
        let c = hit.contact;
        let speeds = [
            a.contact_point_speed_abs(c.point_a)?,
            b.contact_point_speed_abs(c.point_b)?,
        ];
        (next.force, next.torque) =
            next.calculate_force_torque(system, step, -c.depth, c.normal, speeds)?;
        if system.has_stiff_contacts() && !self.compiled_quirks {
            next.jacobian = Some(next.calculate_jacobians(system, step)?);
        }
        *self = next;
        Ok(())
    }

    /// With `true`, the contact behaves as the historical C++ class did: see the module documentation. The next [Self::reset] or
    /// [Self::calculate_q] uses it.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The bodies (`GetObjA`, `GetObjB`) and the geometry of the contact.
    pub fn hit(&self) -> &Hit {
        &self.hit
    }

    /// The composite material of the last [Self::reset].
    pub fn composite(&self) -> &CompositeSmc {
        &self.composite
    }

    /// `GetContactPenetration`: the overlap in m, positive.
    pub fn contact_penetration(&self) -> f64 {
        -self.hit.contact.depth
    }

    /// `GetContactForceAbs`: the force on body B in world axes.
    pub fn contact_force_abs(&self) -> Vec3 {
        self.force
    }

    // A caller can supply an evaluated non-stiff law for this contact.
    // Never pair that sample with derivatives of a different force law.
    pub(super) fn set_wrench(&mut self, force: Vec3, torque: Vec3) -> bool {
        if self.jacobian.is_some()
            || self.krm.is_some()
            || !force.is_finite()
            || !torque.is_finite()
        {
            return false;
        }
        self.force = force;
        self.torque = torque;
        true
    }

    /// `GetContactTorqueAbs`: the couple on body B in world axes, zero for the built-in laws.
    pub fn contact_torque_abs(&self) -> Vec3 {
        self.torque
    }

    /// `GetContactForce`: the force on body B in the contact axes.
    pub fn contact_force(&self) -> Vec3 {
        to_plane(self.hit.contact_plane(), self.force)
    }

    /// `GetContactTorque`: the couple on body B in the contact axes.
    pub fn contact_torque(&self) -> Vec3 {
        to_plane(self.hit.contact_plane(), self.torque)
    }

    /// `CalculateForceTorque`: the force and the couple on body B in world axes, for the overlap `delta`, the normal
    /// `normal_dir` and the world speeds of the points on A and B, by the contact law of `system`. Zero without overlap.
    pub fn calculate_force_torque(
        &self,
        system: &System,
        step: f64,
        delta: f64,
        normal_dir: Vec3,
        [vel1, vel2]: [Vec3; 2],
    ) -> Result<(Vec3, Vec3), ContactError> {
        let c = &self.hit.contact;
        self.force_at_points(
            system,
            step,
            delta,
            normal_dir,
            [vel1, vel2],
            [c.point_a, c.point_b],
        )
    }

    fn force_at_points(
        &self,
        system: &System,
        step: f64,
        delta: f64,
        normal_dir: Vec3,
        [vel1, vel2]: [Vec3; 2],
        [point_a, point_b]: [Vec3; 2],
    ) -> Result<(Vec3, Vec3), ContactError> {
        let settings = system.smc.ok_or(ContactError::Index)?;
        if !(delta.is_finite() && normal_dir.is_finite() && vel1.is_finite() && vel2.is_finite()) {
            return Err(ContactError::NonFinite);
        }
        if delta <= 0. {
            return Ok((Vec3::ZERO, Vec3::ZERO));
        }
        let [a, b] = self.hit.contactables(system)?;
        let contact = Contact {
            normal: normal_dir,
            point_a,
            point_b,
            depth: -delta,
            ..self.hit.contact
        };
        let relative = vel2 - vel1;
        let masses = [a.contactable_mass(), b.contactable_mass()];
        let (law, pair) = (system.smc_force, &self.composite);
        let force = smc::law_force(settings, law, masses, pair, contact, relative, step);
        Ok((force.ok_or(ContactError::NonFinite)?, Vec3::ZERO))
    }

    /// `CalculateQ`: the generalized forces on the 12 speed coordinates of A and B when the bodies have the position
    /// states `x` and the speed states `w`. The two contact points stay fixed on their bodies.
    pub fn calculate_q(
        &self,
        system: &System,
        step: f64,
        x: [&[f64]; 2],
        w: [&[f64]; 2],
    ) -> Result<[f64; N], ContactError> {
        let bodies = self.hit.contactables(system)?;
        let c = &self.hit.contact;
        let mut points = [c.point_a, c.point_b];
        let mut speeds = [Vec3::ZERO; 2];
        for (i, body) in bodies.iter().enumerate() {
            let frame = if self.compiled_quirks {
                body.collision_model_frame()
            } else {
                body.center_of_mass_frame()
            };
            let local = frame.inverse_transform_point(points[i]);
            let trial = body.contact_point(local, x[i])?;
            points[i] = if self.compiled_quirks {
                trial
            } else {
                let reference = body.contact_point(local, &body.state_block_pos())?;
                points[i] + (trial - reference)
            };
            speeds[i] = body
                .with_compiled_quirks(self.compiled_quirks)
                .contact_point_speed(local, x[i], w[i])?;
        }
        let (normal, delta, witnesses) = if self.compiled_quirks {
            let separation = points[0] - points[1];
            let normal = separation.normalized();
            let mut delta = separation.norm();
            if normal.dot(c.normal) < 0. {
                delta = -delta;
            }
            (normal, delta, [c.point_a, c.point_b])
        } else {
            // Keep the collision normal fixed so sliding along a plane adds no penalty force.
            let change = (points[0] - c.point_a) - (points[1] - c.point_b);
            (c.normal, -c.depth + change.dot(c.normal), points)
        };
        let (force, torque) =
            self.force_at_points(system, step, delta, normal, speeds, witnesses)?;
        let mut q = [0.; N];
        bodies[0].compute_q(-force, -torque, points[0], x[0], &mut q, 0)?;
        bodies[1].compute_q(force, torque, points[1], x[1], &mut q, 6)?;
        Ok(q)
    }

    /// `CreateJacobians` and `CalculateJacobians`: K and R by forward differences of [Self::calculate_q] with the
    /// maximum perturbation 1e-5. Smaller position increments keep shallow contacts engaged.
    pub fn calculate_jacobians(
        &self,
        system: &System,
        step: f64,
    ) -> Result<SmcJacobian, ContactError> {
        let bodies = self.hit.contactables(system)?;
        let at = States {
            x: [bodies[0].state_block_pos(), bodies[1].state_block_pos()],
            w: [bodies[0].state_block_vel(), bodies[1].state_block_vel()],
        };
        let q = |x: &[[f64; 7]; 2], w: &[[f64; 6]; 2]| {
            self.calculate_q(system, step, [&x[0], &x[1]], [&w[0], &w[1]])
        };
        let q0 = q(&at.x, &at.w)?;
        let mut out = SmcJacobian {
            k: vec![0.; N * N],
            r: vec![0.; N * N],
        };
        let column = |m: &mut [f64], j: usize, q1: [f64; N], h: f64| {
            for i in 0..N {
                m[i * N + j] = (q1[i] - q0[i]) * (-1. / h);
            }
        };
        let c = &self.hit.contact;
        let mut position_step = [PERTURBATION; 2];
        if !self.compiled_quirks {
            for (i, point) in [c.point_a, c.point_b].into_iter().enumerate() {
                let x = at.x[i];
                let scale = (point - Vec3::new(x[0], x[1], x[2])).norm().max(1.);
                position_step[i] = (-0.25 * c.depth / scale).clamp(1e-12, PERTURBATION);
            }
        }
        for j in 0..N {
            let (body, i) = (j / 6, j % 6);
            let mut dw = [0.; 6];
            dw[i] = position_step[body];
            let mut x = at.x;
            x[body] = bodies[body].increment_state(&x[body], &dw)?;
            column(&mut out.k, j, q(&x, &at.w)?, position_step[body]);
            let mut w = at.w;
            w[body][i] += PERTURBATION;
            column(&mut out.r, j, q(&at.x, &w)?, PERTURBATION);
        }
        out.k
            .iter()
            .chain(&out.r)
            .all(|v| v.is_finite())
            .then_some(out)
            .ok_or(ContactError::NonFinite)
    }

    /// `GetJacobianK`; None for a contact that is not stiff.
    pub fn jacobian_k(&self) -> Option<&[f64]> {
        Some(&self.jacobian.as_ref()?.k)
    }

    /// `GetJacobianR`; None for a contact that is not stiff.
    pub fn jacobian_r(&self) -> Option<&[f64]> {
        Some(&self.jacobian.as_ref()?.r)
    }

    /// `GetJacobianKRM`: the block of the last [Self::load_krm], on the variables of the two bodies. Before it the block
    /// is zero; None for a contact that is not stiff.
    pub fn jacobian_krm(&self) -> Option<KrmBlock> {
        self.jacobian.as_ref()?;
        Some(
            self.krm
                .clone()
                .unwrap_or_else(|| self.block(vec![0.; N * N])),
        )
    }

    fn block(&self, matrix: Vec<f64>) -> KrmBlock {
        KrmBlock {
            variables: vec![self.hit.a, self.hit.b],
            matrix,
            has_kr: true,
        }
    }

    /// `ContKRMmatricesLoad`: set the block to K `k_factor` + R `r_factor`. Nothing for a contact that is not stiff.
    pub fn load_krm(&mut self, k_factor: f64, r_factor: f64) -> Result<(), ContactError> {
        let Some(j) = &self.jacobian else {
            return Ok(());
        };
        let matrix: Vec<f64> =
            j.k.iter()
                .zip(&j.r)
                .map(|(k, r)| k * k_factor + r * r_factor)
                .collect();
        if matrix.iter().any(|v| !v.is_finite()) {
            return Err(ContactError::NonFinite);
        }
        self.krm = Some(self.block(matrix));
        Ok(())
    }

    /// `ContInjectKRMmatrices`: append the block of a stiff contact to `descriptor`, whose variables are the bodies of
    /// the system in their order. Returns its index, None for a contact that is not stiff.
    pub fn inject_krm(&self, descriptor: &mut DescriptorInsertion<'_>) -> Option<usize> {
        Some(descriptor.insert_krm_block(self.jacobian_krm()?))
    }

    /// `ContIntLoadResidual_F`: add `c` times the force and the couple to the system residual `r` at the speed offsets of
    /// the active bodies. An error leaves `r` unchanged.
    pub fn load_residual_f(
        &self,
        system: &System,
        r: &mut [f64],
        c: f64,
    ) -> Result<(), ContactError> {
        let [a, b] = self.hit.contactables(system)?;
        let (f, t) = (self.force * c, self.torque * c);
        let points = [self.hit.contact.point_a, self.hit.contact.point_b];
        let mut kept: Option<(usize, [f64; 6])> = None;
        for ((body, point), sign) in [a, b].iter().zip(points).zip([-1., 1.]) {
            let Some(at) = body.offset_w() else {
                continue;
            };
            let before = r.get(at..at + 6).and_then(|s| s.try_into().ok());
            if let Err(error) = body.load_residual_f(f * sign, t * sign, point, r) {
                if let Some((at, old)) = kept {
                    r[at..at + 6].copy_from_slice(&old);
                }
                return Err(error);
            }
            kept = before.map(|old| (at, old));
        }
        Ok(())
    }
}
