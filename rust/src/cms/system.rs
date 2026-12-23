//! A reduced `ChCmsAssembly` stepped in a `ChSystem` with its boundary items: the reduced
//! descriptor of the assembly (`InjectVariables`, `InjectKRMMatrices`, `LoadKRMMatrices`,
//! `IntToDescriptor`, `IntLoadResidual_Mv`), advanced by `ChTimestepperEulerImplicitLinearized`
//! with a direct solver.
//!
//! The reduced matrices of the assembly hold the mass of the boundary items, and its reduced
//! forces their gravity (with the modal automatic gravity) and their inertial forces, so the
//! boundary items add nothing of their own. No boundary links: the boundary items move freely.
//! SI units.
use super::{
    items::{CmsItems, CmsNode},
    matrix::Mat,
    reduction::{CmsAssembly, CmsError},
};
use crate::{math::Vec3, rotation_spline::from_rot_vec};

/// The reduced assembly in a system: its boundary items, the gravity, the loads on its internal
/// items, the time and the modal accelerations of the last step.
#[derive(Clone, Debug)]
pub struct CmsSystem {
    assembly: CmsAssembly,
    gravity: Vec3,
    applied: Vec<f64>,
    time: f64,
    accelerations: Vec<f64>,
}

impl CmsSystem {
    /// The reduced assembly of the items, with the gravity (m/s²). The free boundary nodes of the
    /// items, in their order, are the boundary items of the assembly. The velocities of the boundary
    /// nodes of the items are the initial velocities.
    pub fn new(assembly: CmsAssembly, items: &CmsItems, gravity: Vec3) -> Result<Self, CmsError> {
        let mut own: Vec<CmsNode> = Vec::new();
        for id in items.bodies().into_iter().chain(items.meshes()) {
            let (item, internal) = items.item(id).ok_or(CmsError::InvalidInput)?;
            if internal {
                continue;
            }
            own.extend(item.nodes().iter().filter(|n| !n.fixed));
        }
        let (nb, ni, nm) = assembly.sizes();
        if own.len() != nb || !gravity.is_finite() {
            return Err(CmsError::InvalidInput);
        }
        let mut system = Self {
            assembly,
            gravity,
            applied: vec![0.; 6 * ni],
            time: 0.,
            accelerations: vec![0.; nm],
        };
        let (mut x, mut v) = system.assembly.state();
        for (i, o) in own.iter().enumerate() {
            let (p, q, w, s) = (o.position, o.rotation, o.velocity, o.angular_velocity);
            x[7 * i..7 * i + 7].copy_from_slice(&[p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            v[6 * i..6 * i + 6].copy_from_slice(&[w.x, w.y, w.z, s.x, s.y, s.z]);
        }
        system.assembly.set_state(&x, &v)?;
        Ok(system)
    }

    pub fn assembly(&self) -> &CmsAssembly {
        &self.assembly
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// Replace the reduced assembly, for one loaded by [CmsAssembly::load_reduced_model]. Rejects
    /// an assembly of other sizes (boundary items, internal items, modal coordinates); the time,
    /// the applied loads and the gravity are kept.
    pub fn set_assembly(&mut self, assembly: CmsAssembly) -> Result<(), CmsError> {
        if assembly.sizes() != self.assembly.sizes() {
            return Err(CmsError::InvalidInput);
        }
        self.assembly = assembly;
        Ok(())
    }

    /// Stop the assembly (`ChCmsAssembly::ForceToRest`): zero velocities of the boundary items,
    /// zero modal velocities and accelerations.
    pub fn force_to_rest(&mut self) -> Result<(), CmsError> {
        self.assembly.force_to_rest()?;
        self.accelerations.fill(0.);
        Ok(())
    }

    /// Modal accelerations of the last step, `(q_dt(new) - q_dt(old)) / dt`
    /// (`IntStateGatherAcceleration`, `GetModalCoordinatesAccLevel`).
    pub fn accelerations(&self) -> &[f64] {
        &self.accelerations
    }

    /// Loads on the internal items, 6 per item (force in the absolute frame, torque in the item
    /// frame): the loads of their `ChLoadBodyForce`, `ChLoadBodyTorque` or `ChLoadBodyBody`. Rejects
    /// a wrong length or a non-finite value with the loads unchanged.
    pub fn set_applied(&mut self, applied: &[f64]) -> Result<(), CmsError> {
        if applied.len() != self.applied.len() || !applied.iter().all(|v| v.is_finite()) {
            return Err(CmsError::InvalidInput);
        }
        self.applied.copy_from_slice(applied);
        Ok(())
    }

    /// One step of `ChTimestepperEulerImplicitLinearized` (`DoStepDynamics`) of length `dt` (s):
    /// solve `(M + dt R + dt² K) v_new = M v + dt f` with the tangent matrices of the current state,
    /// then `x += v_new dt` (rotations of the boundary items by `q exp(w dt)`, modal coordinates
    /// added). Rejects a step that is not positive and finite, or a singular system, with the state
    /// unchanged.
    pub fn step(&mut self, dt: f64) -> Result<(), CmsError> {
        if !(dt.is_finite() && dt > 0.) {
            return Err(CmsError::InvalidInput);
        }
        let saved = self.snapshot();
        let result = self.advance(dt);
        if result.is_err() {
            self.restore(saved);
        }
        result
    }

    // The time, the modal accelerations and the changing members of the assembly.
    pub(crate) fn snapshot(&self) -> (f64, Vec<f64>, super::reduction::Snapshot) {
        (
            self.time,
            self.accelerations.clone(),
            self.assembly.snapshot(),
        )
    }

    pub(crate) fn restore(
        &mut self,
        (time, accelerations, assembly): (f64, Vec<f64>, super::reduction::Snapshot),
    ) {
        self.time = time;
        self.accelerations = accelerations;
        self.assembly.restore(assembly);
    }

    fn advance(&mut self, dt: f64) -> Result<(), CmsError> {
        let (x, v) = self.assembly.state();
        let nb = self.assembly.sizes().0;
        let nb6 = 6 * nb;
        let n = v.len();
        // R = dt f + M v, with the modal mass of the last tangent matrices (IntLoadResidual_Mv).
        let mut r = self.assembly.modal_matrices().mass.mul_vec(&v);
        let f = self.assembly.forces(self.gravity, &self.applied)?;
        r.iter_mut().zip(&f).for_each(|(r, f)| *r += dt * f);
        // H = M + dt R + dt² K (LoadKRMMatrices(dt², dt, 1), the modal H block of the descriptor).
        let t = self.assembly.tangent_matrices(dt * dt, dt, 1.)?;
        let h = t
            .mass
            .add(&t.damping.scale(dt))
            .add(&t.stiffness.scale(dt * dt));
        let rhs = Mat::from_rows(n, 1, &r).ok_or(CmsError::InvalidInput)?;
        let v_new = h.solve(&rhs).ok_or(CmsError::Singular)?.data().to_vec();
        if !v_new.iter().all(|a| a.is_finite()) {
            return Err(CmsError::Singular);
        }
        // x += v_new dt (IntStateIncrement).
        let mut x_new = x.clone();
        for i in 0..nb {
            for a in 0..3 {
                x_new[7 * i + a] += v_new[6 * i + a] * dt;
            }
            let q = crate::math::Quat::new(x[7 * i + 3], x[7 * i + 4], x[7 * i + 5], x[7 * i + 6]);
            let w = Vec3::new(v_new[6 * i + 3], v_new[6 * i + 4], v_new[6 * i + 5]);
            let q = q * from_rot_vec(w * dt);
            x_new[7 * i + 3..7 * i + 7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
        }
        let nb7 = 7 * nb;
        for k in 0..n - nb6 {
            x_new[nb7 + k] += v_new[nb6 + k] * dt;
        }
        self.assembly.set_state(&x_new, &v_new)?;
        self.accelerations = (0..n - nb6)
            .map(|k| (v_new[nb6 + k] - v[nb6 + k]) / dt)
            .collect();
        self.time += dt;
        Ok(())
    }
}
