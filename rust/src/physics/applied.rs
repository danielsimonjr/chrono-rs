//! Body residuals corresponding to ChSystem::GetBodyAppliedForce/Torque.
use super::{Body, BodyAccumulator, System, Vec3};
use std::sync::OnceLock;

#[derive(Clone, Debug)]
pub(super) struct Applied {
    active_len: usize,
    gravity: Vec3,
    penalty: bool,
    transient: Vec<(usize, BodyAccumulator)>,
    residual: OnceLock<Vec<BodyAccumulator>>,
}

impl Applied {
    // One-step forces are consumed by Body::advance. Capture them using
    // the same incoming orientation as the persistent torque slots.
    pub(super) fn start(bodies: &[Body], gravity: Vec3, penalty: bool) -> Self {
        let mut sample = Self {
            active_len: bodies.len(),
            gravity,
            penalty,
            transient: Vec::new(),
            residual: OnceLock::new(),
        };
        for (id, body) in bodies.iter().enumerate() {
            sample.record(id, body, body.force, body.torque);
        }
        sample
    }

    fn record(&mut self, id: usize, body: &Body, force: Vec3, torque: Vec3) {
        if !body.fixed && (force != Vec3::ZERO || torque != Vec3::ZERO) {
            self.transient.push((
                id,
                BodyAccumulator {
                    force,
                    torque: body.orientation.conjugate().rotate(torque),
                },
            ));
        }
    }

    // Wheel bristles advance internal states, so use
    // the transferred trial loads instead of advancing a second time.
    pub(super) fn capture_coupling(&mut self, bodies: &[Body], before: Vec<(Vec3, Vec3)>) {
        for (id, (body, (f, t))) in bodies.iter().zip(before).enumerate() {
            self.record(id, body, body.force - f, body.torque - t);
        }
    }

    pub(super) fn evaluate(&self, system: &System) -> Option<Vec<BodyAccumulator>> {
        self.evaluate_with_motors(system, false, false)
    }

    /// Force and torque motors are non-stiff. Their axes follow the scattered bodies at each Newton iterate.
    pub(super) fn evaluate_with_motors(
        &self,
        system: &System,
        motors: bool,
        retained_spin: bool,
    ) -> Option<Vec<BodyAccumulator>> {
        let mut bodies = system.bodies.clone();
        for body in &mut bodies {
            body.clear_loads();
            body.validate().ok()?;
            body.orientation = body.orientation.normalized();
        }
        // Evaluate force laws at the scattered state, independently of
        // the integration residual and without advancing plastic history.
        crate::loads::apply_body_loads(
            &system.loads,
            &system.load_functions,
            &mut bodies,
            system.time,
        )?;
        if motors {
            for load in &system.link_loads {
                load.apply(&system.joints, &mut bodies, system.time)?;
            }
        }
        for mount in &system.hydraulics {
            mount.apply_residual(&mut bodies)?;
        }
        for mount in &system.bushings {
            mount.apply(&mut bodies)?;
        }
        crate::loads::apply_custom_loads(&system.custom_loads, &mut bodies)?;
        for spring in &system.springs {
            spring.apply(&mut bodies, &system.bodies, system.time)?;
        }
        for link in &system.torsion {
            for (id, force, torque) in link.loads(&bodies)? {
                bodies[id].apply_force(force);
                bodies[id].apply_torque(torque);
            }
        }

        let mut out = vec![BodyAccumulator::default(); self.active_len];
        for &(id, load) in &self.transient {
            out[id].force += load.force;
            out[id].torque += load.torque;
        }
        for (id, (body, load)) in bodies.iter().zip(&mut out).enumerate() {
            if body.fixed {
                *load = BodyAccumulator::default();
                continue;
            }
            let local = body.orientation.conjugate();
            load.force += self.gravity * body.mass + body.force;
            load.torque += local.rotate(body.torque);
            for slot in &body.accumulators {
                load.force += slot.force;
                load.torque += slot.torque;
            }
            if body.use_gyro_torque {
                let spin = if retained_spin {
                    system.bodies[id]
                        .rotation_state()
                        .map(|(q, v)| crate::mbd_matrix::gl_times_q(q, v))
                } else {
                    None
                };
                load.torque -=
                    body.gyro(spin.unwrap_or_else(|| local.rotate(body.angular_velocity)));
            }
            if self.penalty {
                let wrench = system.contact_wrench(id)?;
                load.force += wrench.force;
                load.torque += local.rotate(wrench.torque);
            }
            if let Some(soil) = system.scm_load(id) {
                load.force += soil.force;
                load.torque += local.rotate(soil.torque);
            }
            if !load.force.is_finite() || !load.torque.is_finite() {
                return None;
            }
        }
        Some(out)
    }
}

impl Body {
    pub(super) fn gyro(&self, w: Vec3) -> Vec3 {
        let i = self.inertia;
        w.cross(Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z))
    }
}

impl System {
    /// Applied world force and body-local torque, including gravity, the
    /// gyroscopic term when enabled, spring forces and penalty contacts.
    /// NSC and joint constraint reactions are excluded. The first successful
    /// read after each accepted step samples the current state and persistent
    /// accumulators for all bodies. It caches the result until the next step.
    /// One-shot loads belong to the step that consumed them. Fixed, new and
    /// restored bodies report zero. Invalid IDs or invalid residuals return
    /// `None`. Reading does not change the dynamics or checkpoint.
    pub fn applied_load(&self, id: usize) -> Option<BodyAccumulator> {
        self.bodies.get(id)?;
        let Some(sample) = self.applied.as_ref().filter(|s| id < s.active_len) else {
            return Some(BodyAccumulator::default());
        };
        if sample.residual.get().is_none() {
            let _ = sample.residual.set(sample.evaluate(self)?);
        }
        sample.residual.get()?.get(id).copied()
    }
}
