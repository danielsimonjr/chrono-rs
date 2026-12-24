//! ChLinkMotorRotationTorque in parallel with the six passive ChLinkMateRevolute
//! hinges of IndustrialRobot6dof. Positions and rates use EulerImplicitLinearized.
use super::IndustrialArm;
use crate::{
    dense::Cholesky,
    math::{Frame, Quat, Vec3},
    rotation_spline::{from_rot_vec, rot_vec},
};
use std::f64::consts::TAU;

/// A torque-driven arm at the end of a step. All arrays run from base to tool.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriveState {
    pub time: f64,
    pub tool: Frame,
    /// Unwrapped motor angles in radians. Sample at less than half a turn per step.
    pub joints: [f64; 6],
    /// Relative angular rates in rad/s along each child marker's local Z.
    pub rates: [f64; 6],
    /// Distance between each pair of joint markers in metres.
    pub drift: [f64; 6],
    /// GetReaction2 forces (N) on the parent in its joint frame.
    pub reactions: [Vec3; 6],
}

/// Fixed-base industrial arm with six commanded torques. The optional payload
/// is a separate body welded to the last link, with its own gyroscopic torque.
#[derive(Clone, Debug)]
pub struct ArmDrive {
    gravity: Vec3,
    links: Vec<Link>,
    // [child, parent] local markers, including the weld if present.
    markers: Vec<[Frame; 2]>,
    tcp: Frame,
    state: DriveState,
}

#[derive(Clone, Copy, Debug)]
struct Link {
    pose: Frame,
    mass: f64,
    inertia: Vec3,
    velocity: Vec3,
    spin: Vec3,
}

impl Link {
    fn new(pose: Frame, mass: f64, inertia: Vec3) -> Self {
        Self {
            pose,
            mass,
            inertia,
            velocity: Vec3::ZERO,
            spin: Vec3::ZERO,
        }
    }

    fn local(&self, frame: Frame) -> Frame {
        Frame::new(
            self.pose.inverse_transform_point(frame.position),
            self.pose.rotation.conjugate() * frame.rotation,
        )
    }
}

impl IndustrialArm {
    /// Start at the zero configuration at rest under uniform world gravity.
    /// A dynamic payload requires three strictly positive principal moments.
    pub fn torque_drive(&self, gravity: Vec3) -> Option<ArmDrive> {
        if !gravity.is_finite() {
            return None;
        }
        let frames = *self.kinematics.absolute_frames();
        let centers = Self::centers(frames.map(|f| f.position));
        let mut links = Vec::with_capacity(8);
        let unit = Vec3::new(1., 1., 1.);
        links.push(Link::new(
            Frame::new(frames[0].position, Quat::IDENTITY),
            1.,
            unit,
        ));
        for (center, mass) in centers.into_iter().zip(self.masses) {
            links.push(Link::new(Frame::new(center, Quat::IDENTITY), mass, unit));
        }
        let tcp = links[6].local(frames[6]);
        let mut joints = frames;
        if let Some(payload) = &self.payload {
            let d = payload.inertia;
            if d.x <= 0. || d.y <= 0. || d.z <= 0. {
                return None;
            }
            joints[6].position = frames[6].transform_point(payload.offset);
            links.push(Link::new(joints[6], payload.mass, d));
        }
        let mut markers = Vec::with_capacity(links.len() - 1);
        for (pair, joint) in links.windows(2).zip(joints) {
            let local = [pair[1].local(joint), pair[0].local(joint)];
            if !local.iter().all(|f| f.position.is_finite()) {
                return None;
            }
            markers.push(local);
        }
        Some(ArmDrive {
            gravity,
            links,
            markers,
            tcp,
            state: DriveState {
                time: 0.,
                tool: frames[6],
                joints: [0.; 6],
                rates: [0.; 6],
                drift: [0.; 6],
                reactions: [Vec3::ZERO; 6],
            },
        })
    }
}

// World linear and local angular components per link. Include the fixed
// base as a zero inverse mass block so every joint uses the same indexing.
type Row = [f64; 48];

fn put(row: &mut Row, k: usize, v: Vec3) {
    row[k..k + 3].copy_from_slice(&[v.x, v.y, v.z]);
}
fn get(row: &Row, k: usize) -> Vec3 {
    Vec3::new(row[k], row[k + 1], row[k + 2])
}
fn dot(a: &Row, b: &Row) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl ArmDrive {
    pub fn state(&self) -> DriveState {
        self.state
    }

    // The motor and the corresponding passive mate share the same markers.
    fn assemble(&self, torques: [f64; 6]) -> (Vec<Row>, Vec<f64>, [Vec3; 8]) {
        let mut loads = [Vec3::ZERO; 8];
        let mut rows = Vec::with_capacity(36);
        let mut rhs = Vec::with_capacity(36);
        for (i, &[child, parent]) in self.markers.iter().enumerate() {
            let a = self.links[i + 1];
            let b = self.links[i];
            let first = a.pose * child;
            let second = b.pose * parent;
            let gap = first.position - second.position;
            let q = second.rotation.conjugate() * first.rotation;
            if let Some(&command) = torques.get(i) {
                let moment = second.rotation.rotate(Vec3::Z) * command;
                loads[i + 1] += moment;
                loads[i] -= moment;
            }
            // ChLinkMateGeneric differentiates the gap in the moving parent
            // frame. Hence the parent's moment arm includes the current gap.
            let k = 6 * i;
            let ra = a.pose.rotation.conjugate();
            let rb = b.pose.rotation.conjugate();
            let arm = parent.position + rb.rotate(gap);
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                let n = second.rotation.rotate(axis);
                let mut row = [0.; 48];
                put(&mut row, k + 6, n);
                put(&mut row, k + 9, child.position.cross(ra.rotate(n)));
                put(&mut row, k, -n);
                put(&mut row, k + 3, arm.cross(rb.rotate(-n)));
                rows.push(row);
                rhs.push(gap.dot(n));
            }
            // Quaternion-vector residual. Only the payload weld locks Z.
            let axes = [Vec3::X, Vec3::Y, Vec3::Z];
            for &axis in &axes[..if i == 6 { 3 } else { 2 }] {
                let moment = second
                    .rotation
                    .rotate((axis * q.w + q.vector().cross(axis)) * 0.5);
                let mut row = [0.; 48];
                put(&mut row, k + 9, ra.rotate(moment));
                put(&mut row, k + 3, rb.rotate(-moment));
                rows.push(row);
                rhs.push(q.vector().dot(axis));
            }
        }
        (rows, rhs, loads)
    }

    fn solve_velocity(&self, dt: f64, torques: [f64; 6]) -> Option<(Row, Vec<f64>)> {
        let (rows, mut rhs, loads) = self.assemble(torques);
        let mut inv = [0.; 48];
        let mut velocity = [0.; 48];
        for (i, link) in self.links.iter().enumerate().skip(1) {
            let k = i * 6;
            let d = link.inertia;
            let w = link.spin;
            let gyro = w.cross(Vec3::new(d.x * w.x, d.y * w.y, d.z * w.z));
            let moment = link.pose.rotation.conjugate().rotate(loads[i]) - gyro;
            inv[k..k + 3].fill(link.mass.recip());
            put(
                &mut inv,
                k + 3,
                Vec3::new(d.x.recip(), d.y.recip(), d.z.recip()),
            );
            put(&mut velocity, k, link.velocity + self.gravity * dt);
            put(
                &mut velocity,
                k + 3,
                w + Vec3::new(moment.x / d.x, moment.y / d.y, moment.z / d.z) * dt,
            );
        }

        // Solve J M^-1 J^T lambda = -J v_free - C/dt. The six
        // revolutes and optional weld give 30 or 36 independent rows.
        // ChSystemNSC limits recovery to 0.6 per constraint component.
        let n = rows.len();
        let mut gram = vec![0.; n * n];
        for (i, row) in rows.iter().enumerate() {
            rhs[i] = -(rhs[i] / dt).clamp(-0.6, 0.6) - dot(row, &velocity);
            let weighted = std::array::from_fn(|k| row[k] * inv[k]);
            for j in 0..=i {
                gram[i * n + j] = dot(&weighted, &rows[j]);
                gram[j * n + i] = gram[i * n + j];
            }
        }
        let impulses = Cholesky::new(&gram).ok()?.solve(&rhs).ok()?;
        for (row, lambda) in rows.iter().zip(&impulses) {
            for k in 6..self.links.len() * 6 {
                velocity[k] += inv[k] * row[k] * lambda;
            }
        }
        Some((velocity, impulses))
    }

    /// Apply six motor torques (N m) for one step of length `dt` seconds.
    /// Invalid commands and failed solves leave the state unchanged.
    pub fn step(&mut self, dt: f64, torques: [f64; 6]) -> Option<DriveState> {
        let time = self.state.time + dt;
        if !time.is_finite() || time <= self.state.time || !torques.iter().all(|x| x.is_finite()) {
            return None;
        }
        let (velocity, impulses) = self.solve_velocity(dt, torques)?;
        let mut next = self.links.clone();
        for (i, link) in next.iter_mut().enumerate().skip(1) {
            link.velocity = get(&velocity, i * 6);
            link.spin = get(&velocity, i * 6 + 3);
            link.pose.position += link.velocity * dt;
            link.pose.rotation = (link.pose.rotation * from_rot_vec(link.spin * dt)).normalized();
            if !link.pose.position.is_finite() || !link.pose.rotation.is_finite() {
                return None;
            }
        }
        let mut state = self.state;
        state.time = time;
        state.tool = next[6].pose * self.tcp;
        for i in 0..6 {
            let [child, parent] = self.markers[i];
            let a = next[i + 1];
            let b = next[i];
            let first = a.pose * child;
            let second = b.pose * parent;
            let q = second.rotation.conjugate() * first.rotation;
            let z = rot_vec(q).z;
            state.joints[i] = z + TAU * ((state.joints[i] - z) / TAU).round_ties_even();
            let omega = a.pose.rotation.rotate(a.spin) - b.pose.rotation.rotate(b.spin);
            state.rates[i] = first.rotation.rotate(Vec3::Z).dot(omega);
            state.drift[i] = (first.position - second.position).norm();
            let k = 5 * i;
            state.reactions[i] = -Vec3::new(impulses[k], impulses[k + 1], impulses[k + 2]) / dt;
            if !state.joints[i].is_finite()
                || !state.rates[i].is_finite()
                || !state.drift[i].is_finite()
                || !state.reactions[i].is_finite()
            {
                return None;
            }
        }
        self.links = next;
        self.state = state;
        Some(state)
    }
}
