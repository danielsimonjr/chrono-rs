//! Backward Euler for constrained rigid bodies with mounted hydraulic circuits.
//! ChHydraulicActuatorBase contributes a Jacobian only for its ODE states.
//! Body and hydraulic correction blocks can therefore be solved separately.
mod anchors;
mod linearized;
use super::{applied::Applied, Body, Error, Mount, Quat, State, System, Vec3};
pub use anchors::HydraulicMarkers;
pub use linearized::HydraulicWrench;

fn components(state: State) -> [f64; 4] {
    let [a, b, c] = state.pressure;
    [state.spool, a, b, c]
}

fn state([spool, a, b, c]: [f64; 4]) -> State {
    State {
        spool,
        pressure: [a, b, c],
    }
}

fn max_abs(values: &[f64]) -> Option<f64> {
    values
        .iter()
        .all(|x| x.is_finite())
        .then(|| values.iter().fold(0f64, |m, x| m.max(x.abs())))
}

// ChExternalDynamicsODE::ComputeJac perturbs each coordinate by 1e-8.
// The valve depends on the spool alone. The chambers depend on the spool
// and their respective pressure. The optional throttle sees the first
// chamber too, so the I - dt J block is lower triangular in this order.
fn circuit_correction(
    mount: &Mount,
    start: State,
    (stroke, speed): (f64, f64),
    dt: f64,
) -> Option<(State, f64)> {
    let y = components(mount.state);
    let rates = |z| {
        let response = mount
            .actuator
            .evaluate(state(z), stroke, speed, mount.command)
            .ok()?;
        Some(components(response.rate))
    };
    let rhs = rates(y)?;
    let mut delta = components(start);
    for i in 0..4 {
        delta[i] = (delta[i] - y[i]) + dt * rhs[i];
    }
    let norm = max_abs(&delta)?;
    let n = if mount.actuator.throttle.is_some() {
        4
    } else {
        3
    };
    for j in 0..n {
        let mut shifted = y;
        shifted[j] += 1e-8;
        let perturbed = rates(shifted)?;
        let column = |i: usize| dt * ((perturbed[i] - rhs[i]) * 1e8);
        let pivot = 1. - column(j);
        if !pivot.is_normal() {
            return None;
        }
        delta[j] /= pivot;
        for i in j + 1..n {
            delta[i] += column(i) * delta[j];
        }
    }
    for i in 0..4 {
        delta[i] += y[i];
    }
    max_abs(&delta)?;
    Some((state(delta), norm))
}

#[derive(Clone, Copy, Default)]
struct Rates {
    linear: Vec3,
    spin: Vec3,
}

impl Rates {
    fn initial(body: &Body) -> Self {
        Self {
            linear: body.velocity,
            spin: body
                .orientation
                .normalized()
                .conjugate()
                .rotate(body.angular_velocity),
        }
    }

    // Chrono increments the old position with the latest linear speed and
    // composes the old orientation with a local angular increment.
    fn scatter(self, old: &Body, body: &mut Body, dt: f64) -> Option<()> {
        let q = old.orientation.normalized();
        body.rotation_state = None;
        body.clear_loads();
        if old.fixed {
            body.orientation = q;
            body.velocity = Vec3::ZERO;
            body.angular_velocity = Vec3::ZERO;
        } else {
            let angle = self.spin.norm() * dt;
            if !angle.is_finite() {
                return None;
            }
            body.position = old.position + self.linear * dt;
            body.velocity = self.linear;
            body.orientation = if angle > 0. {
                (q * Quat::from_axis_angle(self.spin, angle)).normalized()
            } else {
                q
            };
            body.angular_velocity = body.orientation.rotate(self.spin);
        }
        body.validate().ok()
    }

    fn add_scaled(&mut self, other: Self, scale: f64) {
        self.linear += other.linear * scale;
        self.spin += other.spin * scale;
    }

    fn dot(self, other: Self) -> f64 {
        self.linear.dot(other.linear) + self.spin.dot(other.spin)
    }

    fn inv_mass(self, body: &Body) -> Self {
        if body.fixed {
            return Self::default();
        }
        let i = body.inertia;
        Self {
            linear: self.linear / body.mass,
            spin: Vec3::new(self.spin.x / i.x, self.spin.y / i.y, self.spin.z / i.z),
        }
    }

    fn correction(
        self,
        old: &Body,
        body: &Body,
        g: Vec3,
        dt: f64,
        load: Self,
    ) -> Option<(Self, f64)> {
        if old.fixed {
            return Some((Self::default(), 0.));
        }
        let initial = Self::initial(old);
        let mut force = old.force + g * body.mass + body.force;
        let mut torque = old.orientation.normalized().conjugate().rotate(old.torque)
            + body.orientation.conjugate().rotate(body.torque);
        for slot in &old.accumulators {
            force += slot.force;
            torque += slot.torque;
        }
        if body.use_gyro_torque {
            torque -= body.gyro(self.spin);
        }
        let m = body.inertia;
        let dw = initial.spin - self.spin;
        let f = (initial.linear - self.linear) * body.mass + force * dt + load.linear * dt;
        let t = Vec3::new(m.x * dw.x, m.y * dw.y, m.z * dw.z) + torque * dt + load.spin * dt;
        let norm = max_abs(&[f.x, f.y, f.z, t.x, t.y, t.z])?;
        Some((Self { linear: f, spin: t }.inv_mass(body), norm))
    }
}

impl System {
    fn validate_hydraulic_assembly(&self) -> Result<(), Error> {
        // The external items advance only in the steps of the bodies (physics/external_dynamics.rs).
        if self.hydraulics.is_empty()
            || !self.external_items().is_empty()
            || self.has_mesh_or_shaft()
            || self.scm.is_some()
            || !self.gravity.is_finite()
            || !self.wheels.is_empty()
            || !self.loads.is_empty()
            || !self.custom_loads.is_empty()
            || !self.springs.is_empty()
            || !self.torsion.is_empty()
            || !self.bushings.is_empty()
        {
            return Err(Error::InvalidEnvironment);
        }
        for b in &self.bodies {
            b.validate()?;
            if b.limit_speed
                || b.radius != 0.
                || b.mesh.is_some()
                || b.cuboid.is_some()
                || b.capsule.is_some()
                || b.cylinder.is_some()
                || b.shapes.is_some()
            {
                return Err(Error::InvalidEnvironment);
            }
        }
        Ok(())
    }

    /// World reaction on body A about its joint anchor, indexed by the
    /// zero-based position in [Self::joints]. Available only after a successful
    /// [Self::step_implicit_hydraulics], [Self::step_linearized_hydraulics],
    /// [Self::step_sparse_qr_hydraulics], [Self::step_marker_hydraulics],
    /// [Self::step_driven_hydraulics] or [Self::step_commanded_hydraulics]
    /// until another step or checkpoint restore.
    pub fn hydraulic_joint_reaction(&self, id: usize) -> Option<crate::joints::JointReaction> {
        let (joint, reaction) = self.hydraulic_reactions.get(id)?;
        (joint == self.joints.get(id)?).then_some(*reaction)
    }

    /// Step mounted two- or three-volume hydraulic circuits and rigid bodies
    /// with Chrono's implicit Euler scheme. Supports spherical and direct
    /// revolute joints and [crate::joints::Joint::lock_spherical] (up to 48
    /// independent rows, 3 for a spherical and 5 for a revolute joint),
    /// gravity, one-step body forces and persistent accumulators.
    /// Collision geometry, speed limits, other joints and other mounts are
    /// unsupported. The ordinary [Self::step] retains its RK4 circuit update.
    ///
    /// Return the number of corrections at convergence. Each iteration
    /// checks the infinity norm of the position, momentum and ODE residuals
    /// against the positive absolute tolerance. The limit includes the final
    /// convergence check. Invalid input or nonconvergence leaves state intact.
    pub fn step_implicit_hydraulics(
        &mut self,
        dt: f64,
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<usize, Error> {
        self.step_failure = None;
        self.with_step_hooks(|s| s.solve_implicit_hydraulics(dt, max_iterations, tolerance))
    }

    fn solve_implicit_hydraulics(
        &mut self,
        dt: f64,
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<usize, Error> {
        if !self.custom_contacts().is_empty() {
            return Err(Error::InvalidEnvironment);
        }
        let time = self.time + dt;
        if !time.is_finite()
            || time <= self.time
            || !tolerance.is_finite()
            || tolerance <= 0.
            || !(1..=100_000).contains(&max_iterations)
        {
            return Err(Error::InvalidStep);
        }
        self.validate_hydraulic_assembly()?;
        let mut anchor = self
            .hydraulics
            .iter()
            .map(|m| {
                let (s, v, _) = m.sample(&self.bodies)?;
                Some((s, v))
            })
            .collect::<Option<Vec<_>>>()
            .ok_or(Error::InvalidHydraulic)?;
        let mut rates: Vec<_> = self.bodies.iter().map(Rates::initial).collect();
        let mut correction = vec![Rates::default(); rates.len()];
        let mut constraints = anchors::Anchors::default();
        self.next.clone_from(&self.bodies);
        self.trial_hydraulics.clone_from(&self.hydraulics);
        let mut predicted = Vec::with_capacity(self.hydraulics.len());
        for iteration in 0..max_iterations {
            for ((old, body), &rate) in self.bodies.iter().zip(&mut self.next).zip(&rates) {
                rate.scatter(old, body, dt).ok_or(Error::InvalidBody)?;
            }
            let mut norm = 0f64;
            predicted.clear();
            for ((old, mount), previous) in self
                .hydraulics
                .iter()
                .zip(&self.trial_hydraulics)
                .zip(&mut anchor)
            {
                // ChExternalDynamicsODE::Update runs ahead of its derived
                // actuator's attachment update. The pressure RHS sees the
                // previous iterate's length and speed, while body residuals
                // use the current iterate's force and anchor moment arms.
                let (next, r) = circuit_correction(mount, old.state, *previous, dt)
                    .ok_or(Error::InvalidHydraulic)?;
                *previous = mount
                    .apply_residual(&mut self.next)
                    .ok_or(Error::InvalidHydraulic)?;
                predicted.push(next);
                norm = norm.max(r);
            }
            norm = norm.max(
                constraints
                    .assemble(&self.joints, &self.next, &mut correction)
                    .ok_or(Error::ConstraintFailure)?,
            );
            for (((old, body), rate), delta) in self
                .bodies
                .iter()
                .zip(&self.next)
                .zip(&rates)
                .zip(&mut correction)
            {
                let (change, r) = rate
                    .correction(old, body, self.gravity, dt, *delta)
                    .ok_or(Error::InvalidBody)?;
                *delta = change;
                norm = norm.max(r);
            }
            constraints
                .solve(
                    &self.next,
                    dt,
                    &mut correction,
                    norm < tolerance,
                    f64::INFINITY,
                )
                .ok_or(Error::ConstraintFailure)?;
            if norm < tolerance {
                let reactions = constraints
                    .reactions(&self.joints, &self.next)
                    .ok_or(Error::ConstraintFailure)?;
                self.commit_hydraulic_step(time, dt)?;
                self.hydraulic_samples.clear();
                self.hydraulic_reactions = reactions;
                return Ok(iteration);
            }
            for (rate, &change) in rates.iter_mut().zip(&correction) {
                rate.add_scaled(change, 1.);
            }
            for (mount, &next) in self.trial_hydraulics.iter_mut().zip(&predicted) {
                mount.state = next;
            }
        }
        Err(Error::ConstraintFailure)
    }

    fn commit_hydraulic_step(&mut self, time: f64, dt: f64) -> Result<(), Error> {
        for (body, old) in self.next.iter_mut().zip(&self.bodies) {
            body.clear_loads();
            if body.fixed {
                body.acceleration = Vec3::ZERO;
                body.angular_acceleration = Vec3::ZERO;
            } else {
                let dw = Rates::initial(body).spin - Rates::initial(old).spin;
                body.acceleration = (body.velocity - old.velocity) / dt;
                body.angular_acceleration = body.orientation.rotate(dw / dt);
            }
            body.validate()?;
        }
        self.hits.clear();
        self.trial_contact_reactions.clear();
        self.contact_meter = self.trial_contact_work(dt)?;
        self.applied = Some(Applied::start(&self.bodies, self.gravity, false));
        self.previous_nsc_contact = false;
        self.contact_reports.clear();
        self.contact_loads.clear();
        self.contact_moments.clear();
        self.child_pairs.clear();
        self.sweep = Default::default();
        self.contact_stats = None;
        self.reactions.clear();
        self.multipliers.clear();
        self.edited_distance_output.clear();
        self.distance_reactions.clear();
        self.prismatic_reactions.clear();
        self.universal_reactions.clear();
        self.link_reactions.clear();
        std::mem::swap(&mut self.bodies, &mut self.next);
        std::mem::swap(&mut self.hydraulics, &mut self.trial_hydraulics);
        self.time = time;
        Ok(())
    }
}
