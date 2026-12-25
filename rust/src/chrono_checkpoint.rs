//! Chrono `ChCheckpointASCII` component exchange for rigid bodies and shafts.
//!
//! The upstream file has no version field. This reader accepts only the
//! unversioned `COMPONENT` layout with an empty indexed joint block. It does
//! not include geometry, constraints, loads, or solver history. Restore into
//! matching components in the same order as the C++ assembly.

use crate::{
    chrono_io::checkpoint_block::{CheckpointReader, CheckpointWriter},
    math::{Quat, Vec3},
    physics::Body,
};
use std::fmt::Write;

pub(crate) const MAX_ITEMS: usize = 100_000;
const MAX_BYTES: usize = 64 * 1024 * 1024;

/// COM state stored by `ChCheckpointASCII::SaveBodies`. Quaternions use wxyz.
/// Retaining the actual quaternion derivative avoids rounding it twice.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    pub position: Vec3,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub orientation_rate: Quat,
}

impl BodyState {
    /// Construct from a unit quaternion and world linear and angular velocities.
    pub fn new(
        position: Vec3,
        orientation: Quat,
        velocity: Vec3,
        angular_velocity: Vec3,
    ) -> Option<Self> {
        let Vec3 { x, y, z } = angular_velocity * 0.5;
        let state = Self {
            position,
            orientation,
            velocity,
            orientation_rate: Quat::new(0., x, y, z) * orientation,
        };
        state.valid().then_some(state)
    }

    /// Preserve the original rotation state of a contact solve when available.
    pub fn from_body(body: &Body) -> Option<Self> {
        if let Some((orientation, orientation_rate)) = body.rotation_state() {
            let state = Self {
                position: body.position,
                orientation,
                velocity: body.velocity,
                orientation_rate,
            };
            return state.valid().then_some(state);
        }
        Self::new(
            body.position,
            body.orientation,
            body.velocity,
            body.angular_velocity,
        )
    }

    /// World angular velocity in radians per second. Follow the component
    /// order of Chrono's GetAngVelParent and the rigid contact solver.
    pub fn angular_velocity(&self) -> Vec3 {
        let Quat { w, x, y, z } = self.orientation;
        let Quat {
            w: dw,
            x: dx,
            y: dy,
            z: dz,
        } = self.orientation_rate;
        2. * Vec3::new(
            -x * dw + w * dx - z * dy + y * dz,
            -y * dw + z * dx + w * dy - x * dz,
            -z * dw - y * dx + x * dy + w * dz,
        )
    }

    fn valid(&self) -> bool {
        let q = self.orientation;
        let d = self.orientation_rate;
        let norm = d.norm();
        // A derivative of a unit quaternion must be tangent to the unit sphere.
        self.position.is_finite()
            && self.velocity.is_finite()
            && (q.norm() - 1.).abs() <= 1e-12
            && norm.is_finite()
            && (q.w * d.w + q.vector().dot(d.vector())).abs() <= 1e-12 * norm
            && self.angular_velocity().is_finite()
    }

    /// The state of the 14 numbers of a line of `SaveBodies`. None for another count or a state that is not of a body.
    pub(crate) fn from_fields(values: &[f64]) -> Option<Self> {
        let &[x, y, z, qw, qx, qy, qz, vx, vy, vz, dw, dx, dy, dz] = values else {
            return None;
        };
        let state = Self {
            position: Vec3::new(x, y, z),
            orientation: Quat::new(qw, qx, qy, qz),
            velocity: Vec3::new(vx, vy, vz),
            orientation_rate: Quat::new(dw, dx, dy, dz),
        };
        state.valid().then_some(state)
    }

    /// Update pose and velocity only, preserving mass, shape and fixed status.
    pub fn apply(&self, body: &mut Body) -> Option<()> {
        self.valid().then(|| self.assign(body))
    }

    fn assign(&self, body: &mut Body) {
        body.position = self.position;
        body.orientation = self.orientation.normalized();
        body.velocity = self.velocity;
        body.angular_velocity = self.angular_velocity();
        body.rotation_state = Some((self.orientation, self.orientation_rate));
    }

    pub(crate) fn fields(&self) -> [f64; 14] {
        let p = self.position;
        let q = self.orientation;
        let v = self.velocity;
        let d = self.orientation_rate;
        [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, d.w, d.x, d.y, d.z,
        ]
    }
}

/// Body and shaft states at a common time, in C++ component order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ComponentCheckpoint {
    pub time: f64,
    pub bodies: Vec<BodyState>,
    /// Shaft position and speed in radians and radians per second.
    pub shafts: Vec<[f64; 2]>,
}

pub(crate) fn fields<const N: usize>(line: &str) -> Option<[f64; N]> {
    let mut tokens = line.split_ascii_whitespace();
    let mut values = [0.0_f64; N];
    for value in &mut values {
        *value = tokens.next()?.parse().ok()?;
    }
    (tokens.next().is_none() && values.iter().all(|x| x.is_finite())).then_some(values)
}

impl ComponentCheckpoint {
    pub fn from_bodies(time: f64, bodies: &[Body]) -> Option<Self> {
        if !time.is_finite() || bodies.len() > MAX_ITEMS {
            return None;
        }
        Some(Self {
            time,
            bodies: bodies
                .iter()
                .map(BodyState::from_body)
                .collect::<Option<_>>()?,
            shafts: Vec::new(),
        })
    }

    /// Apply all body states atomically. Time and shaft states are separate.
    pub fn apply_bodies(&self, bodies: &mut [Body]) -> Option<()> {
        if bodies.len() != self.bodies.len() || !self.valid() {
            return None;
        }
        for (state, body) in self.bodies.iter().zip(bodies) {
            state.assign(body);
        }
        Some(())
    }

    fn valid(&self) -> bool {
        self.time.is_finite()
            && self.bodies.len() + self.shafts.len() <= MAX_ITEMS
            && self.bodies.iter().all(BodyState::valid)
            && self.shafts.iter().flatten().all(|v| v.is_finite())
    }

    /// Read at most 64 MiB and 100,000 total bodies and shafts.
    pub fn parse(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES || !text.is_ascii() {
            return None;
        }
        let mut lines = text.lines();
        if lines.next()?.trim() != "COMPONENT" {
            return None;
        }
        let [time] = fields::<1>(lines.next()?)?;
        let mut counts = lines.next()?.split_ascii_whitespace();
        let np: usize = counts.next()?.parse().ok()?;
        let nv: usize = counts.next()?.parse().ok()?;
        // Each body adds 7 position and 6 speed coordinates, each shaft
        // adds one of each. Body rows nevertheless store 4 quaternion rates.
        let nb = np.checked_sub(nv)?;
        let ns = nv.checked_sub(nb.checked_mul(6)?)?;
        if counts.next().is_some() || nb.checked_add(ns)? > MAX_ITEMS {
            return None;
        }
        let mut bodies = Vec::new();
        let mut shafts = Vec::new();
        for _ in 0..nb {
            let [x, y, z, qw, qx, qy, qz, vx, vy, vz, dw, dx, dy, dz] =
                fields::<14>(lines.next()?)?;
            let state = BodyState {
                position: Vec3::new(x, y, z),
                orientation: Quat::new(qw, qx, qy, qz),
                velocity: Vec3::new(vx, vy, vz),
                orientation_rate: Quat::new(dw, dx, dy, dz),
            };
            bodies.push(state.valid().then_some(state)?);
        }
        for _ in 0..ns {
            shafts.push(fields::<2>(lines.next()?)?);
        }
        // The joint block, read with no joints: ReadIndexedBlocks of zero objects.
        let mut joints = CheckpointReader::parse(lines.next()?, false).ok()?;
        joints.read_indexed_blocks(0, |_, _| Ok(())).ok()?;
        if joints.check_at_end().is_err() || lines.any(|line| !line.trim().is_empty()) {
            return None;
        }
        Some(Self {
            time,
            bodies,
            shafts,
        })
    }

    /// Write the round-trippable body/shaft subset of ChCheckpointASCII.
    pub fn to_ascii(&self) -> Option<String> {
        if !self.valid() {
            return None;
        }
        let nb = self.bodies.len();
        let ns = self.shafts.len();
        let mut text = format!(
            "COMPONENT\n{:e}\n{} {}\n",
            self.time,
            7 * nb + ns,
            6 * nb + ns
        );
        for body in &self.bodies {
            for value in body.fields() {
                write!(text, "{value:e} ").ok()?;
            }
            text.push('\n');
        }
        for [position, speed] in &self.shafts {
            writeln!(text, "{position:e} {speed:e} ").ok()?;
        }
        // ChCheckpoint::Save always calls SaveJoints, even with no joints.
        // WriteIndexedBlocks of zero joints.
        let mut joints = CheckpointWriter::default();
        joints.write_indexed_blocks(0, |_, _| Some(()))?;
        text.push_str(&joints.to_text());
        text.push('\n');
        Some(text)
    }
}
