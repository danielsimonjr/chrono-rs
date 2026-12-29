//! ChLinkMateGeneric, ChLinkRevolute and ChLinkMotorRotation rows for displaced markers and archived solvers.
//! With a REVOLUTE spindle, speed and angle motors contribute six rows. Torque drives and hinges use five. The other
//! spindles of a motor drop some of its first five rows.
//! A moving carrier contributes to every incident link, so its reaction
//! changes the velocity seen by the next link.

use super::{Formulation, Link, SystemSolver};
use crate::{
    joints::lock::{cqw_row, lock_jacobians},
    math::{Frame, Quat, Vec3, Wrench},
    mbd_matrix::gl,
    physics::Body,
    robot::motor::unwrap_turns,
    solver::Constraint,
};

#[derive(Clone, Debug)]
pub(super) struct Anchor {
    link: Link,
    solver: SystemSolver,
    reactions: [f64; 6],
    pub(super) phase: f64,
    /// `mrot` of a motor with a FREE spindle: the Z component of the relative rotation vector, with its turns.
    pub(super) angle: f64,
    pub reaction: Wrench,
    pub applied_torque: Option<f64>,
}

pub(super) struct Command {
    incoming: f64,
    outgoing: f64,
    rate: f64,
}

// P = (q.w I + [q.xyz]x) / 2 maps the three rotation multipliers to torque.
fn project(q: Quat, v: Vec3) -> Vec3 {
    (v * q.w + q.vector().cross(v)) * 0.5
}

fn append_block(jac: &mut Vec<(usize, f64)>, offset: usize, v: Vec3, w: Vec3) {
    jac.extend(
        [v.x, v.y, v.z, w.x, w.y, w.z]
            .into_iter()
            .enumerate()
            .map(|(i, value)| (offset + i, value)),
    );
}

/// The pose before the last step of EulerImplicitLinearized, from the outgoing rates of `body`.
fn incoming(body: &Body, dt: f64) -> Frame {
    let spin = body.orientation.conjugate().rotate(body.angular_velocity);
    let undo = Quat::from_axis_angle(spin, -dt * spin.norm());
    Frame::new(body.position - body.velocity * dt, body.orientation * undo)
}

impl Link {
    /// Check the outgoing velocities against the rows of a motor with any spindle, assembled at the incoming poses for
    /// the command of the last step. The motor row of a speed motor with a free spindle takes no part: the archive does
    /// not store its target, which differs from the twist of the saved pose.
    pub(super) fn check_rows(
        &self,
        bodies: &[Body],
        command: Command,
        dt: f64,
        recovery: f64,
    ) -> Option<()> {
        let mut pair = [
            bodies[self.first].snapshot(),
            bodies[self.second].snapshot(),
        ];
        let mut velocity = Vec::with_capacity(12);
        for body in &mut pair {
            let (v, w) = (
                body.velocity,
                body.orientation.conjugate().rotate(body.angular_velocity),
            );
            velocity.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
            let frame = incoming(body, dt);
            body.position = frame.position;
            body.orientation = frame.rotation.normalized();
        }
        let link = Self {
            first: 0,
            second: 1,
            ..*self
        };
        let anchor = Anchor::new(link, SystemSolver::Psor(Default::default()));
        let mut rows = Vec::with_capacity(6);
        anchor.append(&pair, &[0, 6], &mut rows, &command, recovery, dt)?;
        if self.tilting() && self.angle.is_none() {
            rows.clear();
        }
        let scale = velocity.iter().fold(1., |a: f64, v| a.max(v.abs()));
        rows.iter()
            .all(|row| {
                let rate = row.jacobian().iter().map(|&(i, j)| j * velocity[i]);
                (rate.sum::<f64>() + row.bias).abs() <= 1e-10 * scale
            })
            .then_some(())
    }

    // Invert EulerImplicitLinearized's pose increment using the archived
    // *outgoing* rates. The mate constraint is imposed at the incoming
    // pose, so a nonzero gap at the saved pose is expected.
    pub(super) fn check_orbit(&self, bodies: &[Body], dt: f64, recovery: f64) -> Option<()> {
        let first = &bodies[self.first];
        let second = &bodies[self.second];
        let p = incoming(first, dt);
        let q = incoming(second, dt);
        let arm_a = p.rotation.rotate(self.local[0].position);
        let arm_b = q.rotation.rotate(self.local[1].position);
        let gap = (p.position + arm_a) - (q.position + arm_b);
        let scale = first.velocity.norm().max(second.velocity.norm()).max(1.);
        if !scale.is_finite() {
            return None;
        }
        if self.formulation == Formulation::Revolute {
            // ChLinkRevolute differentiates p2 - p1 in fixed world axes.
            let relative = (first.velocity + first.angular_velocity.cross(arm_a))
                - (second.velocity + second.angular_velocity.cross(arm_b));
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                let bias = gap.dot(axis) / dt;
                let residual = relative.dot(axis) + bias.clamp(-recovery, recovery);
                if !bias.is_finite() || !residual.is_finite() || residual.abs() > 1e-10 * scale {
                    return None;
                }
            }
            return Some(());
        }
        // Differentiating the gap in marker 2's rotating axes adds
        // omega_2 cross gap to the second marker's point velocity.
        let v1 = first.velocity + first.angular_velocity.cross(arm_a);
        let v2 = second.velocity + second.angular_velocity.cross(arm_b + gap);
        let local = (q.rotation * self.local[1].rotation).conjugate();
        let rate = local.rotate(v1 - v2);
        let c = local.rotate(gap) / dt;
        if !rate.is_finite() || !c.is_finite() {
            return None;
        }
        // The markers start coincident along the common fixed axis. A
        // planar orbit never introduces axial motion or axial drift, even
        // when the transverse recovery speed is saturated.
        if self.spherical() {
            if (rate.z + c.z.clamp(-recovery, recovery)).abs() > 1e-10 * scale {
                return None;
            }
        } else if !self.slider() && (rate.z.abs() > 1e-10 * scale || c.z.abs() > 1e-10 * scale) {
            return None;
        }
        for (v, bias) in [(rate.x, c.x), (rate.y, c.y)] {
            if (v + bias.clamp(-recovery, recovery)).abs() > 1e-10 * scale {
                return None;
            }
        }
        Some(())
    }
}

impl Anchor {
    pub fn new(link: Link, solver: SystemSolver) -> Self {
        Self {
            link,
            solver,
            reactions: [0.; 6],
            phase: 0.,
            angle: 0.,
            reaction: Wrench::default(),
            applied_torque: None,
        }
    }

    /// Start a motor at its archived angle. The row of a free spindle holds the twist and not the archived angle.
    pub fn restore(&mut self, angle: f64, bodies: &[Body]) {
        self.angle = angle;
        self.phase = if self.link.tilting() {
            Link::twist(self.link.relative(bodies), angle)
        } else {
            angle
        };
    }

    /// Whether [Self::angle] is the tracked angle of the motor.
    pub fn tilting(&self) -> bool {
        self.link.tilting()
    }

    /// `GetMotorAngle` of a torque drive, whose phase follows the solved motion.
    pub fn motor_angle(&self) -> f64 {
        if self.tilting() {
            self.angle
        } else {
            self.phase
        }
    }

    pub fn driven(&self) -> bool {
        self.link.function.is_some()
    }

    pub fn torque_function(&self) -> Option<u32> {
        self.link.function.filter(|_| self.link.torque_drive)
    }

    // ChLinkMotorRotationTorque::IntLoadResidual_F applies a pure couple
    // along marker 2's world Z. The opposite loads are in local body axes.
    pub fn apply_torque(&self, bodies: &[Body], loads: &mut [Wrench]) -> Option<()> {
        if let Some(value) = self.applied_torque {
            let m = &self.link;
            let a = &bodies[m.first];
            let b = &bodies[m.second];
            let torque = (b.orientation * m.local[1].rotation).rotate(Vec3::Z) * value;
            loads[m.first].torque += a.orientation.conjugate().rotate(torque);
            loads[m.second].torque -= b.orientation.conjugate().rotate(torque);
            if !loads[m.first].torque.is_finite() || !loads[m.second].torque.is_finite() {
                return None;
            }
        }
        Some(())
    }

    fn width(&self) -> usize {
        self.link.mask().iter().filter(|&&row| row).count()
    }

    pub fn relative_speed(&self, bodies: &[Body]) -> f64 {
        let m = &self.link;
        let spin = bodies[m.first].angular_velocity - bodies[m.second].angular_velocity;
        if m.tilting() {
            // GetMotorAngleDt takes the Z component in the axes of marker 1.
            let axes = bodies[m.first].orientation * m.local[0].rotation;
            return axes.conjugate().rotate(spin).z;
        }
        spin.dot(m.frame.rotation.rotate(Vec3::Z))
    }

    pub fn command(
        &self,
        value: f64,
        targets: &mut impl Iterator<Item = (f64, f64)>,
        dt: f64,
    ) -> Option<Command> {
        let command = if self.link.torque_drive {
            // No shadow rotation and no prescribed angular velocity.
            Command {
                incoming: 0.,
                outgoing: 0.,
                rate: 0.,
            }
        } else if let Some(angle) = self.link.angle {
            let (rate, end) = targets.next()?;
            Command {
                incoming: value + angle.offset,
                outgoing: end + angle.offset,
                rate,
            }
        } else {
            Command {
                incoming: self.phase,
                outgoing: self.phase + dt * value,
                rate: value,
            }
        };
        (command.incoming.is_finite() && command.outgoing.is_finite()).then_some(command)
    }

    fn markers(&self, bodies: &[Body], target: f64) -> (Frame, Frame, Quat) {
        let m = &self.link;
        let a = bodies[m.first].frame() * m.local[0];
        let b = bodies[m.second].frame() * m.local[1];
        let q = b.rotation.conjugate() * (a.rotation * Quat::from_axis_angle(Vec3::Z, -target));
        (a, b, q)
    }

    // EulerImplicitLinearized gathers the last constraint force multiplied by
    // the incoming dt. ArchiveIn resets these values. ADMM also needs the
    // incoming descriptor velocity for its first dual residual.
    fn solve<const LEGACY_PJACOBI: bool>(
        anchors: &mut [Self],
        inv: &[f64],
        free: &[f64],
        previous: &[f64],
        rows: &mut [Constraint],
        dt: f64,
    ) -> Option<Vec<f64>> {
        let solver = anchors.first()?.solver;
        let warm = match solver {
            SystemSolver::Admm(s) => s.warm_start,
            SystemSolver::Bb(s) => s.solver.warm_start,
            SystemSolver::Apgd(s) => s.solver.warm_start,
            SystemSolver::Psor(s) => s.solver.warm_start,
            SystemSolver::PJacobi(s) => s.solver.warm_start,
        };
        if warm {
            for (row, force) in rows.iter_mut().zip(
                anchors
                    .iter()
                    .flat_map(|a| a.reactions.into_iter().take(a.width())),
            ) {
                row.lambda = dt * force;
            }
        }
        let velocity = match solver {
            SystemSolver::Psor(s) => s.solver.solve(inv, free, rows).ok()?.velocity,
            SystemSolver::PJacobi(s) if LEGACY_PJACOBI => {
                s.solver
                    .solve_legacy_archive(inv, free, rows)
                    .ok()?
                    .velocity
            }
            SystemSolver::PJacobi(s) => s.solver.solve(inv, free, rows).ok()?.velocity,
            SystemSolver::Bb(s) => {
                let (solver, options) = s.configuration()?;
                solver
                    .solve_chrono(inv, free, rows, &[], options)
                    .ok()?
                    .0
                    .velocity
            }
            SystemSolver::Apgd(s) => {
                s.solver
                    .solve_rigid::<true>(inv, free, rows, rows.len(), &[])
                    .ok()?
                    .velocity
            }
            SystemSolver::Admm(s) => {
                let (solver, options, steps) = s.configuration(warm.then_some(previous))?;
                solver
                    .solve_with_steps(inv, free, rows, &[], options, steps)
                    .ok()?
                    .velocity
            }
        };
        if warm {
            for (row, force) in rows.iter().zip(anchors.iter_mut().flat_map(|a| {
                let width = a.width();
                &mut a.reactions[..width]
            })) {
                *force = row.lambda * dt.recip();
                if !force.is_finite() {
                    return None;
                }
            }
        }
        Some(velocity)
    }

    fn append(
        &self,
        bodies: &[Body],
        offsets: &[usize],
        rows: &mut Vec<Constraint>,
        command: &Command,
        recovery: f64,
        dt: f64,
    ) -> Option<()> {
        let (a, b, q) = self.markers(bodies, command.incoming);
        if self.link.shadowed() && q.w.abs() <= 1e-12 {
            return None;
        }
        let [first, second] = [self.link.first, self.link.second];
        let correction = |c: f64| (c / dt).clamp(-recovery, recovery);
        let capacity = if bodies[first].fixed || bodies[second].fixed {
            6
        } else {
            12
        };
        if matches!(
            self.link.formulation,
            Formulation::Lock(_) | Formulation::Prismatic(_) | Formulation::Spherical(_)
        ) {
            // The ChLinkLock rows of the general lock joint: X, Y, Z, E1, E2, E3 of its seven lock rows.
            let frame = |f: Frame| (f.position, f.rotation);
            let (b1, b2) = (&bodies[first], &bodies[second]);
            let jac = lock_jacobians(
                [frame(self.link.local[0]), frame(self.link.local[1])],
                (b1.position, b1.orientation),
                (b2.position, b2.orientation),
                None,
            );
            let (gl1, gl2) = (gl(b1.orientation).0, gl(b2.orientation).0);
            let values = [
                jac.rel_pos.x,
                jac.rel_pos.y,
                jac.rel_pos.z,
                jac.rel_rot.x,
                jac.rel_rot.y,
                jac.rel_rot.z,
            ];
            for (i, active) in self.link.mask().into_iter().enumerate() {
                if !active {
                    continue;
                }
                let row = if i < 3 { i } else { i + 1 };
                let w1 = cqw_row(&jac.cq1[row], &gl1);
                let w2 = cqw_row(&jac.cq2[row], &gl2);
                let block =
                    |w: [f64; 6]| (Vec3::new(w[0], w[1], w[2]), Vec3::new(w[3], w[4], w[5]));
                let mut row_jac = Vec::with_capacity(capacity);
                if !b1.fixed {
                    let (v, w) = block(w1);
                    append_block(&mut row_jac, offsets[first], v, w);
                }
                if !b2.fixed {
                    let (v, w) = block(w2);
                    append_block(&mut row_jac, offsets[second], v, w);
                }
                let bias = correction(values[i]) - if i == 5 { 0.5 * command.rate } else { 0. };
                rows.push(Constraint::bilateral(row_jac, bias));
            }
            return Some(());
        }
        let error = a.position - b.position;
        // Both derivatives use the first anchor. The second marker's axes
        // rotate with body 2, adding the separation to its moment arm.
        let local_a = bodies[first].orientation.conjugate();
        let local_b = bodies[second].orientation.conjugate();
        let arm_a = self.link.local[0].position;
        let direct = self.link.formulation == Formulation::Revolute;
        let mut arm_b = self.link.local[1].position;
        if !direct {
            arm_b += local_b.rotate(error);
        }
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        let mask = self.link.mask();
        let active = |rows: &[bool]| {
            axes.into_iter()
                .zip(rows.to_vec())
                .filter_map(|(axis, row)| row.then_some(axis))
        };
        for axis in active(&mask[..3]) {
            // The direct hinge uses world XYZ components of p2 - p1.
            let n = if direct {
                -axis
            } else {
                b.rotation.rotate(axis)
            };
            let mut jac = Vec::with_capacity(capacity);
            if !bodies[first].fixed {
                append_block(&mut jac, offsets[first], n, arm_a.cross(local_a.rotate(n)));
            }
            if !bodies[second].fixed {
                append_block(
                    &mut jac,
                    offsets[second],
                    -n,
                    arm_b.cross(local_b.rotate(-n)),
                );
            }
            rows.push(Constraint::bilateral(jac, correction(error.dot(n))));
        }
        for axis in active(&mask[3..]) {
            let (w, bias) = if direct {
                // Dot constraints X1·Z2 and Y1·Z2. Their derivatives are
                // (omega1 - omega2)·(axis1 × Z2).
                let u = a.rotation.rotate(axis);
                let z = b.rotation.rotate(Vec3::Z);
                (u.cross(z), correction(u.dot(z)))
            } else {
                (
                    b.rotation.rotate(project(q, axis)),
                    correction(q.vector().dot(axis)) - 0.5 * command.rate * axis.z,
                )
            };
            let mut jac = Vec::with_capacity(capacity);
            if !bodies[first].fixed {
                append_block(&mut jac, offsets[first], Vec3::ZERO, local_a.rotate(w));
            }
            if !bodies[second].fixed {
                append_block(&mut jac, offsets[second], Vec3::ZERO, -local_b.rotate(w));
            }
            rows.push(Constraint::bilateral(jac, bias));
        }

        Some(())
    }

    /// Gather DOFs in body order and Jacobian rows in link order. The
    /// velocity blocks include free bodies even when there are no rows.
    pub fn step_all<const LEGACY_PJACOBI: bool>(
        anchors: &mut [Self],
        bodies: &mut [Body],
        gravity: Vec3,
        applied: &[Wrench],
        commands: Vec<Command>,
        recovery: f64,
        dt: f64,
    ) -> Option<()> {
        let size = 6 * bodies.iter().filter(|body| !body.fixed).count();
        let mut offsets = Vec::with_capacity(bodies.len());
        let mut inv = Vec::with_capacity(size);
        let mut free = Vec::with_capacity(size);
        let mut previous = Vec::with_capacity(size);
        for (index, rotor) in bodies.iter().enumerate() {
            offsets.push(free.len());
            if rotor.fixed {
                continue;
            }
            let local = rotor.orientation.conjugate();
            let m = rotor.mass().recip();
            let i = rotor.inertia;
            inv.extend([m, m, m, i.x.recip(), i.y.recip(), i.z.recip()]);
            let load = applied.get(index)?;
            let v = rotor.velocity + (gravity + load.force * m) * dt;
            let old = local.rotate(rotor.angular_velocity);
            let gyro = super::body::gyro(rotor) - load.torque;
            let w = old - Vec3::new(gyro.x / i.x, gyro.y / i.y, gyro.z / i.z) * dt;
            free.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
            previous.extend([
                rotor.velocity.x,
                rotor.velocity.y,
                rotor.velocity.z,
                old.x,
                old.y,
                old.z,
            ]);
        }
        let mut rows = Vec::with_capacity(size);
        for (anchor, command) in anchors.iter().zip(&commands) {
            anchor.append(bodies, &offsets, &mut rows, command, recovery, dt)?;
        }
        let solution = if rows.is_empty() {
            free
        } else {
            Self::solve::<LEGACY_PJACOBI>(anchors, &inv, &free, &previous, &mut rows, dt)?
        };
        for ((rotor, u), old) in bodies
            .iter_mut()
            .filter(|b| !b.fixed)
            .zip(solution.as_chunks::<6>().0)
            .zip(previous.as_chunks::<6>().0)
        {
            let old = Vec3::new(old[3], old[4], old[5]);
            let velocity = Vec3::new(u[0], u[1], u[2]);
            let spin = Vec3::new(u[3], u[4], u[5]);
            let delta = Quat::from_axis_angle(spin, dt * spin.norm());
            rotor.orientation = (rotor.orientation * delta).normalized();
            rotor.position += velocity * dt;
            rotor.acceleration = (velocity - rotor.velocity) / dt;
            rotor.angular_acceleration = rotor.orientation.rotate((spin - old) / dt);
            rotor.velocity = velocity;
            rotor.angular_velocity = rotor.orientation.rotate(spin);
            rotor.validate().ok()?;
        }
        let mut remaining = rows.as_slice();
        for (anchor, command) in anchors.iter_mut().zip(commands) {
            let (block, rest) = remaining.split_at(anchor.width());
            anchor.scatter(bodies, command, block, dt)?;
            remaining = rest;
        }
        Some(())
    }

    fn scatter(
        &mut self,
        bodies: &[Body],
        command: Command,
        rows: &[Constraint],
        dt: f64,
    ) -> Option<()> {
        // ChLinkMate scatters its reaction in the updated second marker,
        // including the moment of the force due to the remaining gap.
        let (a, b, q) = self.markers(bodies, command.outgoing);
        if self.link.formulation == Formulation::Revolute {
            // IntStateScatterReactions reports the wrench on body 2
            // about joint frame 2. Its own application point was used
            // for the Jacobian, so the residual gap adds no moment.
            let local = b.rotation.conjugate();
            let force =
                local.rotate(Vec3::new(rows[0].lambda, rows[1].lambda, rows[2].lambda)) / dt;
            let axes = a
                .rotation
                .rotate(Vec3::new(rows[3].lambda, rows[4].lambda, 0.));
            let torque = Vec3::Z.cross(local.rotate(axes)) / dt;
            self.reaction = Wrench { force, torque };
            return (force.is_finite() && torque.is_finite()).then_some(());
        }
        let gap = b.rotation.conjugate().rotate(a.position - b.position);
        // GetReaction2 uses minus the multipliers, including the moment
        // arm caused by a residual gap. Passive mates omit the Rz row.
        let mut values = rows.iter();
        let [x, y, z, rx, ry, rz] = self.link.mask().map(|row| {
            if row {
                values.next().map_or(0., |r| r.lambda)
            } else {
                0.
            }
        });
        let linear = -Vec3::new(x, y, z);
        let couple = -Vec3::new(rx, ry, rz);
        let force = linear / dt;
        let torque = (gap.cross(linear) + project(q, couple)) / dt;
        self.reaction = Wrench { force, torque };
        if self.link.tilting() {
            // The nearest turn of the rotation vector, as ChLinkMotorRotation::Update counts it.
            let rotation = self.link.relative(bodies).rotation_vector();
            self.angle = unwrap_turns(self.angle, rotation.map_or(0., |r| r.z));
            self.phase = command.outgoing;
        } else if self.link.torque_drive {
            // Track the nearest turn of the unconstrained relative angle.
            let delta = self.relative_speed(bodies) * dt;
            if delta.abs() >= std::f64::consts::PI {
                return None;
            }
            self.phase += delta;
            let residual = q * Quat::from_axis_angle(Vec3::Z, -self.phase);
            self.phase += 2. * residual.z.atan2(residual.w);
            if !self.phase.is_finite() {
                return None;
            }
        } else {
            self.phase = command.outgoing;
        }
        (force.is_finite() && torque.is_finite()).then_some(())
    }
}
