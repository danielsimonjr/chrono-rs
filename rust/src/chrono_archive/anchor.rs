//! ChLinkMateGeneric and ChLinkMotorRotation rows for displaced markers.
//! Each moving body has one motor to a fixed support, so every six-row
//! block is independent even when several motors share a support.

use super::Motor;
use crate::{
    math::{Frame, Quat, Vec3},
    physics::Body,
    solver::{ChronoPsor, Constraint},
};

#[derive(Clone, Debug)]
pub(super) struct Anchor {
    motor: Motor,
    phase: f64,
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

impl Anchor {
    pub fn new(motor: Motor) -> Self {
        Self {
            motor,
            phase: 0.,
            torque: 0.,
        }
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
        let solution = ChronoPsor::default().solve(&inv, &free, &mut rows).ok()?;
        let u = &solution.velocity;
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
