//! In-process state exchange for wheeled vehicles. Follows SynChronoManager's
//! heartbeat and SynWheeledVehicleAgent's absolute chassis and wheel frames.
//! Size-prefixed SynFlatBuffers state and quit messages can be exchanged
//! through the in-process receiver or a caller-provided transport.

pub mod agents;
pub mod environment;
mod fb;
mod gauge;
pub mod gps;
pub mod lanes;
pub mod log;
pub mod manager;
pub mod messages;
mod messages_json;
pub mod multipath;
pub mod schema;
mod wire;
pub mod zombie;
use crate::{
    kinematics::MovingFrame,
    math::{Frame, Quat},
    rotation_spline::{from_rot_vec, rot_vec},
};
pub use messages_json::{envelopes_from_json, envelopes_to_json};
pub use wire::{decode_messages, encode_messages, Message, WheeledReceiver};

/// A local owner snapshot. The source is `[node_id, agent_id]` and time is in
/// seconds. Use absolute reference frames and wheel poses in axle then wheel
/// order. Motion is in world axes. For offset wheels, use the spindle's
/// derivatives with the wheel center's pose, as in SynWheeledVehicleAgent.
#[derive(Clone, Debug, PartialEq)]
pub struct VehicleState {
    pub source: [u32; 2],
    pub time: f64,
    pub chassis: MovingFrame,
    pub wheels: Vec<MovingFrame>,
}

/// Pose-only view used to draw the remote vehicle.
#[derive(Clone, Debug, PartialEq)]
pub struct VehiclePose {
    pub chassis: Frame,
    pub wheels: Vec<Frame>,
}

/// A receiver for one remote agent. Keeps the most recent two heartbeats.
/// A separate receiver per owner prevents timestamps from interfering.
#[derive(Clone, Debug)]
pub struct WheeledChannel {
    source: [u32; 2],
    wheels: usize,
    heartbeat: f64,
    next: f64,
    last_input: Option<f64>,
    latest: Option<VehicleState>,
    previous: Option<VehicleState>,
    connected: bool,
}

impl WheeledChannel {
    /// Use 0.01 s for the default SynChronoManager heartbeat. Accept 1..=256
    /// wheels and nonnegative keys representable by Chrono's signed int
    /// pairing formula.
    pub fn new(source: [u32; 2], wheels: usize, heartbeat: f64) -> Option<Self> {
        if !valid_source(source)
            || !(1..=256).contains(&wheels)
            || !heartbeat.is_finite()
            || heartbeat <= 0.
        {
            return None;
        }
        Some(Self {
            source,
            wheels,
            heartbeat,
            next: 0.,
            last_input: None,
            latest: None,
            previous: None,
            connected: true,
        })
    }

    /// Submit an owner snapshot. Returns true if published, false if early.
    /// Each accepted call advances the deadline by just one heartbeat, even
    /// after a skipped interval. Require strictly increasing input times,
    /// including early submissions. Invalid inputs leave all state unchanged.
    pub fn synchronize(&mut self, state: VehicleState) -> Option<bool> {
        let t = state.time;
        if !self.connected
            || state.source != self.source
            || state.wheels.len() != self.wheels
            || t < 0.
            || !t.is_finite()
            || self.last_input.is_some_and(|last| t <= last)
            || !std::iter::once(&state.chassis)
                .chain(&state.wheels)
                .all(|frame| frame.is_finite() && frame.quaternion_rate().is_some())
        {
            return None;
        }
        let publish = t >= self.next;
        if publish {
            let next = self.next + self.heartbeat;
            if !next.is_finite() || next <= self.next {
                return None;
            }
            self.previous = self.latest.replace(state);
            self.next = next;
        }
        self.last_input = Some(t);
        Some(publish)
    }

    pub fn next_sync(&self) -> Option<f64> {
        self.connected.then_some(self.next)
    }

    /// Last publication, held unchanged between synchronization calls.
    pub fn latest(&self) -> Option<&VehicleState> {
        self.latest.as_ref()
    }

    /// Optional display interpolation between retained publications only.
    /// Positions interpolate linearly and rotations take the shortest arc.
    /// Exact endpoints preserve the original signed quaternion. This is
    /// separate from Chrono's sample-and-hold replica update.
    pub fn pose_at(&self, t: f64) -> Option<VehiclePose> {
        let b = self.latest()?;
        let a = self.previous.as_ref().unwrap_or(b);
        if !t.is_finite() || t < a.time || t > b.time {
            return None;
        }
        let interpolate = |a_pose: &MovingFrame, b_pose: &MovingFrame| {
            if t == a.time {
                return Some(a_pose.frame);
            }
            if t == b.time {
                return Some(b_pose.frame);
            }
            let u = (t - a.time) / (b.time - a.time);
            let position = a_pose.frame.position * (1. - u) + b_pose.frame.position * u;
            let q = a_pose.frame.rotation;
            let mut delta = q.conjugate() * b_pose.frame.rotation;
            if delta.w < 0. {
                delta = Quat::new(-delta.w, -delta.x, -delta.y, -delta.z);
            }
            let rotation = q * from_rot_vec(rot_vec(delta) * u);
            position.is_finite().then(|| Frame::new(position, rotation))
        };
        Some(VehiclePose {
            chassis: interpolate(&a.chassis, &b.chassis)?,
            wheels: a
                .wheels
                .iter()
                .zip(&b.wheels)
                .map(|(left, right)| interpolate(left, right))
                .collect::<Option<_>>()?,
        })
    }

    /// Drop retained frames and reject updates until [Self::reset].
    pub fn disconnect(&mut self) {
        self.latest = None;
        self.previous = None;
        self.last_input = None;
        self.connected = false;
    }

    /// Reconnect the same source and restart its clock at zero.
    pub fn reset(&mut self) {
        self.disconnect();
        self.connected = true;
        self.next = 0.;
    }
}

fn valid_source(source: [u32; 2]) -> bool {
    let [node, agent] = source.map(u64::from);
    let key = node.max(agent).pow(2) + if node >= agent { node + agent } else { node };
    key <= i32::MAX as u64
}
