//! ChLinkMateGeneric and ChLinkMotorRotation rows for displaced markers and archived solvers.
//! Each moving body has one motor to a fixed support, so every six-row
//! block is independent even when several motors share a support.

use super::{Motor, SystemSolver};
use crate::{
    math::{Frame, Quat, Vec3},
    physics::Body,
    solver::Constraint,
};

#[derive(Clone, Debug)]
pub(super) struct Anchor {
    motor: Motor,
    solver: SystemSolver,
    reactions: [f64; 6],
    pub(super) phase: f64,
    pub torque: f64,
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

fn row(v: Vec3, w: Vec3, bias: f64) -> Constraint {
    let jac = [v.x, v.y, v.z, w.x, w.y, w.z]
        .into_iter()
        .enumerate()
        .collect();
    Constraint::bilateral(jac, bias)
}

impl Motor {
    // Invert EulerImplicitLinearized's pose increment using the archived
    // *outgoing* rates. The mate constraint is imposed at the incoming
    // pose, so a nonzero gap at the saved pose is expected.
    pub(super) fn check_orbit(&self, bodies: &[Body], dt: f64, recovery: f64) -> Option<()> {
        let first = &bodies[self.first];
        let second = &bodies[self.second];
        let previous = |body: &Body| {
            let spin = body.orientation.conjugate().rotate(body.angular_velocity);
            let undo = Quat::from_axis_angle(spin, -dt * spin.norm());
            Frame::new(body.position - body.velocity * dt, body.orientation * undo)
        };
        let p = previous(first);
        let q = previous(second);
        let arm_a = p.rotation.rotate(self.local[0].position);
        let arm_b = q.rotation.rotate(self.local[1].position);
        let gap = (p.position + arm_a) - (q.position + arm_b);
        // Differentiating the gap in marker 2's rotating axes adds
        // omega_2 cross gap to the second marker's point velocity.
        let v1 = first.velocity + first.angular_velocity.cross(arm_a);
        let v2 = second.velocity + second.angular_velocity.cross(arm_b + gap);
        let local = (q.rotation * self.local[1].rotation).conjugate();
        let rate = local.rotate(v1 - v2);
        let c = local.rotate(gap) / dt;
        let scale = first.velocity.norm().max(second.velocity.norm()).max(1.);
        if !rate.is_finite() || !c.is_finite() || !scale.is_finite() {
            return None;
        }
        // The markers start coincident along the common fixed axis. A
        // planar orbit never introduces axial motion or axial drift, even
        // when the transverse recovery speed is saturated.
        if rate.z.abs() > 1e-10 * scale || c.z.abs() > 1e-10 * scale {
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
    pub fn new(motor: Motor, solver: SystemSolver) -> Self {
        Self {
            motor,
            solver,
            reactions: [0.; 6],
            phase: 0.,
            torque: 0.,
        }
    }

    pub fn relative_speed(&self, bodies: &[Body]) -> f64 {
        let m = &self.motor;
        let spin = bodies[m.first].angular_velocity - bodies[m.second].angular_velocity;
        spin.dot(m.frame.rotation.rotate(Vec3::Z))
    }

    pub fn command(
        &self,
        value: f64,
        targets: &mut impl Iterator<Item = (f64, f64)>,
        dt: f64,
    ) -> Option<Command> {
        let command = if let Some(angle) = self.motor.angle {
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
        let m = &self.motor;
        let a = bodies[m.first].frame() * m.local[0];
        let b = bodies[m.second].frame() * m.local[1];
        let q = b.rotation.conjugate() * (a.rotation * Quat::from_axis_angle(Vec3::Z, -target));
        (a, b, q)
    }

    // EulerImplicitLinearized gathers the last constraint force multiplied by
    // the incoming dt. ArchiveIn resets these values. ADMM also needs the
    // incoming descriptor velocity for its first dual residual.
    fn solve(
        &mut self,
        inv: &[f64],
        free: &[f64],
        previous: &[f64],
        rows: &mut [Constraint],
        dt: f64,
    ) -> Option<Vec<f64>> {
        let warm = match self.solver {
            SystemSolver::Admm(s) => s.warm_start,
            SystemSolver::Bb(s) => s.solver.warm_start,
            SystemSolver::Apgd(s) => s.solver.warm_start,
            SystemSolver::Psor(s) => s.solver.warm_start,
            SystemSolver::PJacobi(s) => s.solver.warm_start,
        };
        if warm {
            for (row, force) in rows.iter_mut().zip(self.reactions) {
                row.lambda = dt * force;
            }
        }
        let velocity = match self.solver {
            SystemSolver::Psor(s) => s.solver.solve(inv, free, rows).ok()?.velocity,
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
                    .solve_rigid(inv, free, rows, rows.len(), &[])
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
            for (row, force) in rows.iter().zip(&mut self.reactions) {
                *force = row.lambda * dt.recip();
                if !force.is_finite() {
                    return None;
                }
            }
        }
        Some(velocity)
    }

    pub fn step(
        &mut self,
        bodies: &mut [Body],
        gravity: Vec3,
        command: Command,
        recovery: f64,
        dt: f64,
    ) -> Option<()> {
        let (a, b, q) = self.markers(bodies, command.incoming);
        if q.w.abs() <= 1e-12 {
            return None;
        }
        let (index, sign) = if bodies[self.motor.first].fixed {
            (self.motor.second, -1.)
        } else {
            (self.motor.first, 1.)
        };
        let rotor = &mut bodies[index];
        let local = rotor.orientation.conjugate();
        let error = a.position - b.position;
        // Both derivatives use the first anchor. The second marker's axes
        // rotate with body 2, adding the separation to its moment arm.
        // Preserve the local arm even if a large common world translation
        // rounds away the difference between the COM and its marker.
        let arm = if index == self.motor.first {
            self.motor.local[0].position
        } else {
            self.motor.local[1].position + local.rotate(error)
        };
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        let correction = |c: f64| (c / dt).clamp(-recovery, recovery);
        let mut rows = Vec::with_capacity(6);
        for axis in axes {
            let n = b.rotation.rotate(axis);
            rows.push(row(
                n * sign,
                arm.cross(local.rotate(n * sign)),
                correction(error.dot(n)),
            ));
        }
        for axis in axes {
            let w = local.rotate(b.rotation.rotate(project(q, axis))) * sign;
            let bias = correction(q.vector().dot(axis)) - 0.5 * command.rate * axis.z;
            rows.push(row(Vec3::ZERO, w, bias));
        }

        let m = rotor.mass().recip();
        let i = rotor.inertia;
        let inv = [m, m, m, i.x.recip(), i.y.recip(), i.z.recip()];
        let v = rotor.velocity + gravity * dt;
        let old = local.rotate(rotor.angular_velocity);
        let gyro = old.cross(Vec3::new(i.x * old.x, i.y * old.y, i.z * old.z));
        let w = old - Vec3::new(gyro.x / i.x, gyro.y / i.y, gyro.z / i.z) * dt;
        let free = [v.x, v.y, v.z, w.x, w.y, w.z];
        let previous = [
            rotor.velocity.x,
            rotor.velocity.y,
            rotor.velocity.z,
            old.x,
            old.y,
            old.z,
        ];
        let u = self.solve(&inv, &free, &previous, &mut rows, dt)?;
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

        // ChLinkMate scatters its reaction in the updated second marker,
        // including the moment of the force due to the remaining gap.
        let (a, b, q) = self.markers(bodies, command.outgoing);
        let gap = b.rotation.conjugate().rotate(a.position - b.position);
        let impulse = |i: usize| Vec3::new(rows[i].lambda, rows[i + 1].lambda, rows[i + 2].lambda);
        self.torque = (gap.cross(impulse(0)) + project(q, impulse(3))).z / dt;
        self.phase = command.outgoing;
        self.torque.is_finite().then_some(())
    }
}
