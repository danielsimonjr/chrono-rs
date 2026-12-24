//! ChTimestepperEulerImplicitLinearized solves for the next absolute state.
//! The 1e-8 finite differences in the chamber equations see pressures of
//! several MPa. Preserve evaluation and circuit factorization order. When
//! joints are present, the reduced solve can round differently from the
//! global sparse QR and amplify pressure differences with an open valve.
use super::{
    anchors::{Anchors, Descriptor},
    components, state, Body, Error, HydraulicMarkers, Mount, Quat, Rates, State, System, Vec3,
};
use crate::{
    joints::contact::{local_spin, rotation, scatter},
    rotation::raw_quat_matrix,
};

// Householder QR in circuit order, as in ChSolverSparseQR for these dense
// 3- and 4-state KRM blocks. The last column is the right hand side.
fn solve(matrix: &mut [[f64; 5]; 4], n: usize) -> Option<()> {
    for i in 0..n {
        let head = matrix[i][i];
        let mut tail = 0.;
        for row in &matrix[i + 1..n] {
            tail += row[i] * row[i];
        }
        if tail == 0. {
            continue;
        }
        let diag = -(head * head + tail).sqrt().copysign(head);
        let scale = (diag - head) / diag;
        let mut v = [0.; 4];
        v[i] = 1.;
        for k in i + 1..n {
            v[k] = matrix[k][i] / (head - diag);
        }
        matrix[i][i] = diag;
        #[allow(clippy::needless_range_loop)] // Column index shared by several rows.
        for col in i + 1..=4 {
            let mut value = 0.;
            for k in i..n {
                value += v[k] * matrix[k][col];
            }
            let factor = scale * value;
            for k in i..n {
                matrix[k][col] -= factor * v[k];
            }
        }
    }
    for i in (0..n).rev() {
        if !matrix[i][i].is_normal() {
            return None;
        }
        let x = matrix[i][4] / matrix[i][i];
        if !x.is_finite() {
            return None;
        }
        matrix[i][4] = x;
        for row in &mut matrix[..i] {
            row[4] -= x * row[i];
        }
    }
    Some(())
}

fn circuit(
    mount: &Mount,
    [stroke, speed, command]: [f64; 3],
    dt: f64,
) -> Option<([[f64; 5]; 4], usize)> {
    let a = &mount.actuator;
    let volume = a.cylinder.volumes(stroke).ok()?;
    let area = a.cylinder.areas().ok()?;
    // Respect ChHydraulicActuator2/3::EvaluatePressureRates arithmetic.
    // Regrouping the reciprocal bulk modulus into a compliance changes
    // the pressure Jacobian before it is multiplied by the old pressures.
    let bulk = |i: usize| {
        let v = volume[i] + a.hoses[i];
        (a.oil_bulk.recip()
            + volume[i] / v * a.cylinder_bulk.recip()
            + a.hoses[i] / v * a.hose_bulk.recip())
        .recip()
            / v
    };
    let rate = |y| {
        let State {
            spool,
            pressure: [p, q, t],
        } = state(y);
        let [left, right] = a
            .valve
            .linearized_flows(spool, [p, q], a.pump, a.tank)
            .ok()?;
        let third = if let Some(throttle) = a.throttle {
            (a.oil_bulk.recip() + a.hose_bulk.recip()).recip() / a.hoses[2]
                * (left - throttle.linearized_flow(t, p).ok()?)
        } else {
            0.
        };
        Some([
            (command.clamp(-1., 1.) - spool) / (core::f64::consts::TAU * a.valve.frequency).recip(),
            bulk(0) * (left - area[0] * speed),
            bulk(1) * (area[1] * speed - right),
            third,
        ])
    };
    let mut y = components(mount.state);
    let rhs = rate(y)?;
    let mut matrix = [[0.; 5]; 4];
    let n = if a.throttle.is_some() { 4 } else { 3 };
    for i in 0..4 {
        matrix[i][4] = y[i] + dt * rhs[i];
    }
    for j in 0..n {
        y[j] += 1e-8;
        let shifted = rate(y)?;
        y[j] -= 1e-8;
        for i in 0..n {
            matrix[i][j] = (i == j) as u8 as f64 - dt * ((shifted[i] - rhs[i]) * 1e8);
        }
    }
    Some((matrix, n))
}

// Keep the order in ChQuaternion::Cross for attachment point velocities.
pub(super) fn product(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

fn transform(q: Quat, v: Vec3) -> Vec3 {
    let [x, y, z] = raw_quat_matrix(q).map(|[a, b, c]| a * v.x + b * v.y + c * v.z);
    Vec3::new(x, y, z)
}

fn point(body: &Body, anchor: Vec3) -> (Vec3, Vec3) {
    let q = rotation(body);
    let p = body.position + transform(q, anchor);
    if body.fixed {
        return (p, Vec3::ZERO);
    }
    let derivative = body
        .rotation_state()
        .map(|(_, d)| d)
        .unwrap_or_else(|| product(Quat::from_scalar_vector(0., body.angular_velocity), q) * 0.5);
    let speed = product(
        product(derivative, Quat::from_scalar_vector(0., anchor)),
        q.conjugate(),
    );
    (p, body.velocity + speed.vector() * 2.)
}

/// Instantaneous output from one mounted actuator, including fixed supports.
/// All vectors use world axes. The two torques are about the respective
/// centers of mass. Positive axial force pushes the anchors apart.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HydraulicWrench {
    pub body_a: usize,
    pub body_b: usize,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub force_a: Vec3,
    pub force_b: Vec3,
    pub torque_a: Vec3,
    pub torque_b: Vec3,
    pub axial_force: f64,
    pub stroke: f64,
    pub speed: f64,
}

fn wrench(m: &Mount, bodies: &[Body], initial: f64) -> Option<HydraulicWrench> {
    let a = bodies.get(m.a)?;
    let b = bodies.get(m.b)?;
    let (pa, va) = point(a, m.anchor_a);
    let (pb, vb) = point(b, m.anchor_b);
    let d = pa - pb;
    let length = d.norm_squared().sqrt();
    if !length.is_normal() {
        return None;
    }
    let dir = d * length.recip();
    let speed = dir.dot(va - vb);
    let stroke = length - initial;
    let axial_force = m
        .actuator
        .cylinder
        .force([m.state.pressure[0], m.state.pressure[1]], stroke, speed)
        .ok()?;
    let f = dir * axial_force;
    let torque_a = (pa - a.position).cross(f);
    let torque_b = (pb - b.position).cross(-f);
    (f.is_finite() && torque_a.is_finite() && torque_b.is_finite()).then_some(HydraulicWrench {
        body_a: m.a,
        body_b: m.b,
        point_a: pa,
        point_b: pb,
        force_a: f,
        force_b: -f,
        torque_a,
        torque_b,
        axial_force,
        stroke,
        speed,
    })
}

fn transfer(
    m: &Mount,
    bodies: &[Body],
    loads: &mut [Rates],
    dt: f64,
    initial: f64,
) -> Option<[f64; 3]> {
    let w = wrench(m, bodies, initial)?;
    for (id, force, moment) in [(m.a, w.force_a, w.torque_a), (m.b, w.force_b, w.torque_b)] {
        let torque = transform(rotation(&bodies[id]).conjugate(), moment);
        loads[id].linear += force * dt;
        loads[id].spin += torque * dt;
    }
    Some([w.stroke, w.speed, m.command])
}

// ChSolverSparseQR on a set of free bodies orders the scalar translations
// first and the three-column inertia blocks next. For principal inertias,
// each Householder reflector is a signed swap of two rows. Keep its actual
// additions and subtractions. Even a one-ULP change of angular momentum can
// select a different 1e-8 pressure difference at the next ODE evaluation.
// The three coordinate permutations are identical, so process XYZ at once.
fn body_momenta(bodies: &[Body], loads: &mut [Rates], unconstrained: bool) {
    let mut rows = Vec::new();
    let mut active = Vec::new();
    for (id, (b, load)) in bodies.iter().zip(loads.iter_mut()).enumerate() {
        if b.fixed {
            continue;
        }
        let w = local_spin(b, b.angular_velocity);
        let i = b.inertia;
        let linear = load.linear + b.velocity * b.mass;
        let angular = load.spin + Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z);
        if !unconstrained {
            *load = Rates {
                linear,
                spin: angular,
            };
            continue;
        }
        active.push(id);
        rows.push((rows.len(), linear, 1.));
        rows.push((rows.len(), angular, 1.));
    }
    let n = rows.len() / 2;
    let mut position: Vec<_> = (0..rows.len()).collect();
    for k in 0..rows.len() {
        let col = if k < n { 2 * k } else { 2 * (k - n) + 1 };
        let j = position[col];
        if j != k {
            let (old, top, sign) = rows[k];
            let (_, bottom, s) = rows[j];
            let projection = top + bottom * s;
            rows[k] = (col, top - projection, -1.);
            rows[j] = (old, bottom - projection * s, -sign * s);
            position[old] = j;
        }
    }
    for (col, value, sign) in rows {
        let i = active[col / 2];
        if col % 2 == 0 {
            loads[i].linear = value * sign;
        } else {
            loads[i].spin = value * sign;
        }
    }
}

impl System {
    /// Resolve one mounted cylinder independently of gravity, gyroscopic
    /// loads, other actuators and joint reactions. Uses the reference
    /// distance stored at mounting and the current scattered pose.
    pub fn hydraulic_wrench(&self, id: usize) -> Option<HydraulicWrench> {
        let mount = self.hydraulics.get(id)?;
        wrench(mount, &self.bodies, mount.initial_length)
    }

    /// One linearized implicit Euler step for free or fixed rigid bodies with
    /// mounted hydraulic actuators. Supports the same direct revolute and
    /// spherical joints as [Self::step_implicit_hydraulics]. Each constraint
    /// row uses the system's recovery speed override (default 0.6).
    /// As in ChSystem, the ODE uses the command
    /// and attachment kinematics latched by the previous step. The first
    /// solve uses the current command and zero stroke and extension speed.
    /// Joints use a reduced mass solve. With an open valve, the finite
    /// difference pressure Jacobian is sensitive to sparse solver ordering,
    /// so pressure and reaction histories can differ from full-system QR.
    pub fn step_linearized_hydraulics(&mut self, dt: f64) -> Result<(), Error> {
        self.linearized_hydraulic_step(dt, false, None, None)
    }

    /// As [Self::step_linearized_hydraulics], solving one full assembly
    /// with [crate::linear::solve_ordered_qr]. The limit of 128 unknowns
    /// includes six rates per non-fixed body, three or four states per
    /// circuit and one multiplier per joint row. Requires full rank.
    pub fn step_sparse_qr_hydraulics(&mut self, dt: f64) -> Result<(), Error> {
        self.linearized_hydraulic_step(dt, true, None, None)
    }

    /// Full QR for spherical, direct revolute and unrestricted prismatic
    /// joints, with local joint frames and zero-stroke lengths from
    /// [Self::hydraulic_markers]. Uses the ChLinkRevolute and ChLinkLock
    /// marker Jacobians, including the quaternion-rate transform.
    pub fn step_marker_hydraulics(
        &mut self,
        dt: f64,
        markers: &HydraulicMarkers,
    ) -> Result<(), Error> {
        self.step_failure = None;
        markers.check(self).ok_or(Error::ConstraintFailure)?;
        self.linearized_hydraulic_step(dt, true, Some(markers), None)
    }

    /// Advance a marker-based assembly driven by one scalar law per
    /// actuator. Sample at the incoming system time, as for a continuous
    /// ChFunction installed before initialization. Only attachment motion
    /// is delayed by the external-ODE update. Supply the laws each step,
    /// including after restoring the checkpoint.
    pub fn step_driven_hydraulics(
        &mut self,
        dt: f64,
        markers: &HydraulicMarkers,
        inputs: &[&dyn crate::functions::ScalarFunction],
    ) -> Result<(), Error> {
        self.step_failure = None;
        if inputs.len() != self.hydraulics.len()
            || inputs.len() > crate::linear::ORDERED_QR_LIMIT / 3
        {
            return Err(Error::InvalidHydraulic);
        }
        let commands = inputs
            .iter()
            .map(|input| input.value(self.time))
            .collect::<Vec<_>>();
        self.step_commanded_hydraulics(dt, markers, &commands)
    }

    /// [Self::step_driven_hydraulics] with the current-time law values
    /// provided directly in actuator order. Each finite command saturates
    /// at ±1. A failed solve also rolls back the input samples.
    pub fn step_commanded_hydraulics(
        &mut self,
        dt: f64,
        markers: &HydraulicMarkers,
        commands: &[f64],
    ) -> Result<(), Error> {
        self.step_failure = None;
        if commands.len() != self.hydraulics.len() || commands.iter().any(|v| !v.is_finite()) {
            return Err(Error::InvalidHydraulic);
        }
        markers.check(self).ok_or(Error::ConstraintFailure)?;
        self.linearized_hydraulic_step(dt, true, Some(markers), Some(commands))
    }

    fn linearized_hydraulic_step(
        &mut self,
        dt: f64,
        ordered: bool,
        markers: Option<&HydraulicMarkers>,
        commands: Option<&[f64]>,
    ) -> Result<(), Error> {
        self.step_failure = None;
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::InvalidStep);
        }
        self.validate_hydraulic_assembly()?;
        let mut constraints = Anchors::default();
        if let Some(markers) = markers {
            constraints.refresh_markers(&self.joints, &self.bodies, markers)
        } else {
            constraints.refresh(&self.joints, &self.bodies)
        }
        .ok_or(Error::ConstraintFailure)?;
        let mut descriptor = if ordered {
            Some(
                Descriptor::new(&self.bodies, &self.hydraulics, &constraints)
                    .ok_or(Error::ConstraintFailure)?,
            )
        } else {
            None
        };
        let mut loads = Vec::with_capacity(self.bodies.len());
        for b in &self.bodies {
            let mut force = b.force + self.gravity * b.mass;
            let mut torque = transform(rotation(b).conjugate(), b.torque);
            for a in &b.accumulators {
                force += a.force;
                torque += a.torque;
            }
            if b.use_gyro_torque {
                torque -= b.gyro(local_spin(b, b.angular_velocity));
            }
            loads.push(Rates {
                linear: force * dt,
                spin: torque * dt,
            });
        }
        self.trial_hydraulics.clone_from(&self.hydraulics);
        let mut samples = Vec::with_capacity(self.hydraulics.len());
        for (i, m) in self.trial_hydraulics.iter_mut().enumerate() {
            if let Some(commands) = commands {
                m.command = commands[i];
            }
            let sample = transfer(
                m,
                &self.bodies,
                &mut loads,
                dt,
                markers.map_or(m.initial_length, |x| x.lengths[i]),
            )
            .ok_or(Error::InvalidHydraulic)?;
            samples.push(sample);
            let mut previous = self
                .hydraulic_samples
                .get(i)
                .copied()
                .unwrap_or([0., 0., m.command]);
            if commands.is_some() {
                previous[2] = m.command;
            }
            let (mut matrix, n) = circuit(m, previous, dt).ok_or(Error::InvalidHydraulic)?;
            if let Some(full) = &mut descriptor {
                full.circuit(&matrix, n);
            } else {
                solve(&mut matrix, n).ok_or(Error::InvalidHydraulic)?;
                m.state = state(matrix.map(|r| r[4]));
            }
        }
        // Solve for absolute velocities at the incoming configuration.
        // The hydraulic tangent contributes only to the actuator block.
        body_momenta(&self.bodies, &mut loads, !ordered && self.joints.is_empty());
        let recovery = self.max_penetration_recovery_speed().unwrap_or(0.6);
        if let Some(full) = descriptor {
            full.solve(
                &mut loads,
                &mut self.trial_hydraulics,
                &self.joints,
                &mut constraints,
                dt,
                recovery,
            )
            .ok_or(Error::ConstraintFailure)?;
        } else {
            for (rate, body) in loads.iter_mut().zip(&self.bodies) {
                *rate = rate.inv_mass(body);
            }
            constraints
                .solve(&self.bodies, dt, &mut loads, false, recovery)
                .ok_or(Error::ConstraintFailure)?;
        }
        self.next.clone_from(&self.bodies);
        for ((old, body), rates) in self.bodies.iter().zip(&mut self.next).zip(loads) {
            if old.fixed {
                body.velocity = Vec3::ZERO;
                body.angular_velocity = Vec3::ZERO;
                body.rotation_state = None;
                continue;
            }
            let solved = rates.spin;
            body.velocity = rates.linear;
            body.position += body.velocity * dt;
            scatter(body, rotation(old), solved, dt);
            body.validate()?;
        }
        for m in &self.trial_hydraulics {
            m.sample(&self.next).ok_or(Error::InvalidHydraulic)?;
        }
        // ChSystem scatters the new pose before reporting the solved
        // multipliers in the updated joint marker frames.
        if let Some(markers) = markers {
            constraints.refresh_markers(&self.joints, &self.next, markers)
        } else {
            constraints.refresh(&self.joints, &self.next)
        }
        .ok_or(Error::ConstraintFailure)?;
        let reactions = constraints
            .reactions(&self.joints, &self.next)
            .ok_or(Error::ConstraintFailure)?;
        self.commit_hydraulic_step(time, dt)?;
        self.hydraulic_reactions = reactions;
        self.hydraulic_samples = samples;
        Ok(())
    }
}
