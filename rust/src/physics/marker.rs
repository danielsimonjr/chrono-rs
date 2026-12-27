//! `ChMarker` (ChMarker.h): a frame attached to the center of mass of a body, moved relative to the body by four
//! motion laws (translation along the body axes x, y and z, rotation about an axis), with its absolute frame, and the
//! marker list of `ChBody` (`AddMarker`, `RemoveMarker`, `RemoveAllMarkers`, `SearchMarker`, `GetMarkers`) with the
//! marker search of `ChSystem`.
//!
//! [MarkerMotion] holds the rest frame and the axis and computes `ChMarker::UpdateTime` and the rest frame of
//! `ImposeRelativeTransform` from samples of the laws: the one implementation that the markers of a [System] and the
//! markers read from a Chrono archive (rust/src/chrono_archive/marker.rs) use. Frames relative to the body are in its
//! center-of-mass axes, absolute frames in world axes; m, s, rad.
use super::{object::ObjectInfo, Body, System};
use crate::{
    functions::Sample,
    kinematics::MovingFrame,
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    quaternion_rate::QuaternionRate,
};

/// Most markers that one system holds.
pub const MAX_MARKERS: usize = 16_384;

/// Most bytes that the names of more than [SHORT_NAME] bytes of all markers and forces of one system take together:
/// a step copies the markers and forces with their names.
pub const MAX_LONG_NAME_BYTES: usize = 1 << 22;

/// A name of a marker or force with no more bytes is always accepted.
pub const SHORT_NAME: usize = 128;

/// `ChMarker::MotionType`: the laws drive the marker (FUNCTIONS, the default), a change of its frame from outside
/// was differenced (KEYFRAMED), or another item moves it (EXTERNAL). Only FUNCTIONS applies the laws.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MotionType {
    #[default]
    Functions,
    Keyframed,
    External,
}

/// The rest frame (`m_rest_csys`, relative to the body) and the rotation axis (`m_motion_axis`, body axes) of a
/// marker.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MarkerMotion {
    pub rest: Frame,
    pub axis: Vec3,
}

impl Default for MarkerMotion {
    fn default() -> Self {
        Self {
            rest: Frame::IDENTITY,
            axis: Vec3::Z,
        }
    }
}

impl MarkerMotion {
    /// The rest frame for which [Self::local_frame] gives `pose` (relative to the body) when the laws have the values
    /// `[x, y, z, angle]`, as ChMarker.h documents `ChMarker::ImposeRelativeTransform`: the translation is taken off
    /// the position and the rotation by `-angle` about the axis multiplies the rotation on the left, the side on which
    /// `ChMarker::UpdateTime` applies the angle.
    pub fn resting(axis: Vec3, pose: Frame, values: [f64; 4]) -> Self {
        let [x, y, z, angle] = values;
        Self {
            rest: Frame {
                position: pose.position - Vec3::new(x, y, z),
                rotation: Quat::from_axis_angle(axis, -angle) * pose.rotation,
            },
            axis,
        }
    }

    /// The rest frame that the compiled `ChMarker::ImposeRelativeTransform` sets: the rotation by `-angle` about the
    /// axis multiplies the rotation on the right (ChMarker.cpp:127, marked there with a TODO) where
    /// `ChMarker::UpdateTime` multiplies on the left, so the marker leaves `pose` at the next update unless the angle
    /// is zero or the axis is an axis of the rotation of `pose`.
    pub fn imposed(axis: Vec3, pose: Frame, values: [f64; 4]) -> Self {
        let [x, y, z, angle] = values;
        Self {
            rest: Frame {
                position: pose.position - Vec3::new(x, y, z),
                rotation: pose.rotation * Quat::from_axis_angle(axis, -angle),
            },
            axis,
        }
    }

    /// `ChMarker::UpdateTime`: the frame relative to the body for the samples (value, first and second derivative)
    /// of the laws x, y, z and angle. When the angle and its two derivatives are zero, the rotation `current` stays
    /// and the angular rates are zero.
    pub fn local_frame(&self, current: Quat, samples: [Sample; 4]) -> MovingFrame {
        let [x, y, z, a] = samples;
        let rotation = if a[..3] == [0.; 3] {
            current
        } else {
            Quat::from_axis_angle(self.axis, a[0]) * self.rest.rotation
        };
        MovingFrame {
            frame: Frame {
                position: self.rest.position + Vec3::new(x[0], y[0], z[0]),
                rotation,
            },
            velocity: Vec3::new(x[1], y[1], z[1]),
            acceleration: Vec3::new(x[2], y[2], z[2]),
            angular_velocity: self.axis.normalized() * a[1],
            angular_acceleration: self.axis.normalized() * a[2],
        }
    }
}

/// The acceleration (m/s²) and the second quaternion derivative (1/s²) of the frame `local` (relative to the center of
/// mass) of a body as ChFrameMoving::TransformLocalToParent computes them in the update of an EULER_IMPLICIT_LINEARIZED
/// step: that step scatters the new pose and speed (`new`) and updates the items before it scatters the new
/// acceleration, so the body acceleration and its q̈ are those of the previous step (`old`). The three quaternions
/// then do not belong to one instant.
pub(crate) fn stale_acceleration(old: &Body, new: &Body, local: Frame) -> Option<(Vec3, Quat)> {
    let second = old.moving_frame().quaternion_rate()?.dt2();
    stale_with(old.acceleration, second, new, local)
}

/// [stale_acceleration] of a body before its first step, whose acceleration and q̈ are zero: a body that turns still gives a
/// frame away from its center of mass a centripetal acceleration.
pub(crate) fn initial_acceleration(body: &Body, local: Frame) -> Option<(Vec3, Quat)> {
    stale_with(
        Vec3::ZERO,
        Quat::from_scalar_vector(0., Vec3::ZERO),
        body,
        local,
    )
}

fn stale_with(acceleration: Vec3, second: Quat, new: &Body, local: Frame) -> Option<(Vec3, Quat)> {
    let rate = new.moving_frame().quaternion_rate()?.dt();
    let arm = Quat::from_scalar_vector(0., local.position);
    let linear = acceleration
        + 2. * (second * arm * new.orientation.conjugate()).vector()
        + 2. * (rate * arm * rate.conjugate()).vector();
    Some((linear, second * local.rotation))
}

/// `ChMarker::UpdateState` in the update of an EULER_IMPLICIT_LINEARIZED step (see [stale_acceleration]): the absolute
/// frame of `local` with the relative and Coriolis accelerations. None when a result is not finite.
pub(crate) fn stale_world(old: &Body, new: &Body, local: MovingFrame) -> Option<MovingFrame> {
    let second = old.moving_frame().quaternion_rate()?.dt2();
    stale_world_with(old.acceleration, second, new, local)
}

fn stale_world_with(
    acceleration: Vec3,
    second: Quat,
    new: &Body,
    local: MovingFrame,
) -> Option<MovingFrame> {
    let (linear, second) = stale_with(acceleration, second, new, local.frame)?;
    let mut world = new.moving_frame().to_world(local);
    let rotate = |v| new.orientation.rotate(v);
    world.acceleration = linear
        + rotate(local.acceleration)
        + 2. * new.angular_velocity.cross(rotate(local.velocity));
    world.angular_acceleration = 2. * (second * world.frame.rotation.conjugate()).vector()
        + rotate(local.angular_acceleration)
        + new.angular_velocity.cross(rotate(local.angular_velocity));
    world.is_finite().then_some(world)
}

/// The rest frame of the compiled `ChMarker::ImposeRelativeTransform` for an axis of any length: ChMarker.cpp:126
/// hands the axis to `QuatFromAngleAxis` without the normalization that this function documents, so the rest rotation
/// `[cos(-angle/2), axis sin(-angle/2)]` has not the length 1. None when it is not finite or has no length.
fn compiled_rest(axis: Vec3, pose: Frame, values: [f64; 4]) -> Option<MarkerMotion> {
    let mut motion = MarkerMotion::imposed(axis, pose, values);
    if (axis.norm() - 1.).abs() > UNIT {
        let (sin, cos) = (-values[3] * 0.5).sin_cos();
        motion.rest.rotation = pose.rotation * Quat::from_scalar_vector(cos, axis * sin);
        let square = motion.rest.rotation.norm().powi(2);
        (square.is_normal() && square.recip().is_finite()).then_some(())?;
    }
    Some(motion)
}

// A quaternion whose length differs from 1 by no more is a rotation.
const UNIT: f64 = 1e-12;

/// `frame` with its rotation at length 1, and the square of the length it had. A ChFrameMoving with a rotation of
/// length `n` reports the angular velocity and acceleration `2 vec(q̇ q*)` and `2 vec(q̈ q*)`, which are `n²` times
/// the rates of the turning axes.
fn unit_rates(frame: MovingFrame) -> (MovingFrame, f64) {
    let length = frame.frame.rotation.norm();
    if (length - 1.).abs() <= UNIT {
        return (frame, 1.);
    }
    let square = length * length;
    let unit = MovingFrame {
        frame: Frame {
            rotation: frame.frame.rotation * length.recip(),
            ..frame.frame
        },
        angular_velocity: frame.angular_velocity * square.recip(),
        angular_acceleration: frame.angular_acceleration * square.recip(),
        ..frame
    };
    (unit, square)
}

/// The inverse of [unit_rates].
fn scale_rates(mut frame: MovingFrame, square: f64) -> MovingFrame {
    if square != 1. {
        frame.frame.rotation *= square.sqrt();
        frame.angular_velocity *= square;
        frame.angular_acceleration *= square;
    }
    frame
}

/// A `ChMarker` of a [System]: its identity, body, motion laws, rest frame, frame relative to the body and absolute
/// frame.
#[derive(Debug)]
pub struct Marker {
    info: ObjectInfo,
    body: usize,
    motion_type: MotionType,
    laws: [Modulation; 4],
    motion: MarkerMotion,
    local: MovingFrame,
    world: MovingFrame,
    // UpdatedExternalTime: the frame and the quaternion derivative of the last call.
    last: (Frame, Vec3, Quat),
    // With CompiledQuirks::marker_updates, the scalar part of q̇ q* of a finite-difference q̇ (UpdatedExternalTime):
    // ChFrameMoving keeps q̇ off the tangent space, and TransformLocalToParent turns the part along q into an angular
    // acceleration `2 s ω` of the body. Zero without the quirk.
    along: f64,
}

impl Clone for Marker {
    /// A state snapshot keeps the identity of the marker, as the bodies of a cloned system keep theirs.
    fn clone(&self) -> Self {
        Self {
            info: self.info.snapshot(),
            ..*self
        }
    }
}

impl Default for Marker {
    fn default() -> Self {
        Self::new()
    }
}

impl Marker {
    /// `ChMarker()`: at the body center, laws zero, axis z, rest frame the identity, motion type FUNCTIONS.
    pub fn new() -> Self {
        Self {
            info: ObjectInfo::new(),
            body: 0,
            motion_type: MotionType::Functions,
            laws: [Modulation::Constant(0.); 4],
            motion: MarkerMotion::default(),
            local: MovingFrame::default(),
            world: MovingFrame::default(),
            last: (Frame::IDENTITY, Vec3::ZERO, Quat::new(0., 0., 0., 0.)),
            along: 0.,
        }
    }

    /// `ChMarker(name, body, rel_csys, rel_csys_dt, rel_csys_dtdt)`: a marker with a name and its frame relative to
    /// the body, with the velocities and accelerations relative to the body in body axes. None for a name longer
    /// than [super::object::MAX_NAME] or a frame that is not finite.
    pub fn with_frame(name: &str, local: MovingFrame) -> Option<Self> {
        let mut marker = Self::new();
        (local.is_finite() && marker.info.set_name(name)).then_some(())?;
        marker.local = MovingFrame {
            frame: Frame::new(local.frame.position, local.frame.rotation),
            ..local
        };
        Some(marker)
    }

    /// `ChObj` identity: name, tag and identifier.
    pub fn info(&self) -> &ObjectInfo {
        &self.info
    }

    /// `ChObj::SetName`. False for a name longer than [super::object::MAX_NAME].
    pub fn set_name(&mut self, name: &str) -> bool {
        self.info.set_name(name)
    }

    /// `ChMarker::GetBody`: the index of the body.
    pub fn body(&self) -> usize {
        self.body
    }

    /// `ChMarker::GetMotionType`.
    pub fn motion_type(&self) -> MotionType {
        self.motion_type
    }

    /// `ChMarker::SetMotionType`.
    pub fn set_motion_type(&mut self, motion_type: MotionType) {
        self.motion_type = motion_type;
    }

    /// `ChMarker::GetMotionX`, `GetMotionY`, `GetMotionZ` and `GetMotionAngle`, in this order (m and rad).
    pub fn motion_laws(&self) -> [Modulation; 4] {
        self.laws
    }

    /// `ChMarker::SetMotionX` (index 0), `SetMotionY` (1), `SetMotionZ` (2) and `SetMotionAngle` (3). False for
    /// another index or a law with a parameter that is not finite.
    pub fn set_motion_law(&mut self, index: usize, law: Modulation) -> bool {
        let Some(slot) = self.laws.get_mut(index).filter(|_| law.is_finite()) else {
            return false;
        };
        *slot = law;
        true
    }

    /// `ChMarker::GetMotionAxis` (body axes).
    pub fn motion_axis(&self) -> Vec3 {
        self.motion.axis
    }

    /// `ChMarker::SetMotionAxis`: the axis as given; the update normalizes it. False for an axis that is not finite
    /// or has no length.
    pub fn set_motion_axis(&mut self, axis: Vec3) -> bool {
        if !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE {
            return false;
        }
        self.motion.axis = axis;
        true
    }

    /// `ChMarker::GetRestCoordsys`: the rest frame relative to the body.
    pub fn rest_coordsys(&self) -> Frame {
        self.motion.rest
    }

    /// The frame relative to the body (`ChMarker` as a `ChFrameMoving`), velocities in body axes.
    pub fn local_frame(&self) -> MovingFrame {
        self.local
    }

    /// `ChMarker::GetAbsFrame` (with `GetAbsCoordsys`, `GetAbsCoordsysDt`, `GetAbsCoordsysDt2`, `GetAbsAngVel` and
    /// `GetAbsAngAcc`): the absolute frame of the last update, in world axes.
    pub fn abs_frame(&self) -> MovingFrame {
        self.world
    }

    /// The laws at the time; None unless each value and its first two derivatives are finite.
    fn samples(&self, time: f64) -> Option<[Sample; 4]> {
        let [x, y, z, a] = self.laws.map(|law| {
            // The third derivative is not used here.
            law.sample(time)
                .filter(|s| s[..3].iter().all(|v| v.is_finite()))
        });
        Some([x?, y?, z?, a?])
    }

    /// `ChMarker::UpdateTime`: with motion type FUNCTIONS, the frame relative to the body follows the laws at the
    /// time; the other types keep it. False with the marker unchanged for a law that is not finite there.
    pub fn update_time(&mut self, time: f64) -> bool {
        if self.motion_type != MotionType::Functions {
            return true;
        }
        let Some(samples) = self.samples(time) else {
            return false;
        };
        let (motion, square) = {
            let length = self.motion.rest.rotation.norm();
            let mut motion = self.motion;
            if (length - 1.).abs() > UNIT {
                motion.rest.rotation *= length.recip();
                (motion, length * length)
            } else {
                (motion, 1.)
            }
        };
        let turning = samples[3][..3] != [0.; 3];
        let mut local = motion.local_frame(self.local.frame.rotation, samples);
        if turning {
            local = scale_rates(local, square);
        }
        if !local.is_finite() {
            return false;
        }
        self.local = local;
        self.along = 0.;
        true
    }

    /// `ChMarker::UpdateState`: the absolute frame from the frame relative to the body and the body motion.
    pub fn update_state(&mut self, body: &Body) {
        let (local, square) = unit_rates(self.local);
        let mut world = body.moving_frame().to_world(local);
        if self.along != 0. {
            world.angular_acceleration += body.angular_velocity * (2. * self.along / square);
        }
        self.world = scale_rates(world, square);
    }

    /// Forget the part of q̇ along q that only [super::CompiledQuirks::marker_updates] keeps.
    pub(super) fn clear_along(&mut self) {
        self.along = 0.;
    }
}

impl System {
    /// `ChBody::AddMarker`: attach `marker` to body `body` and return the index of the marker in the system. The
    /// absolute frame follows the body at once. None, with the system unchanged, for a missing body, a system that
    /// holds [MAX_MARKERS] markers or a name past [MAX_LONG_NAME_BYTES].
    pub fn add_marker(&mut self, body: usize, mut marker: Marker) -> Option<usize> {
        let b = self.body(body)?;
        if self.markers.len() >= MAX_MARKERS || !self.names_fit(0, marker.info.name().len()) {
            return None;
        }
        marker.body = body;
        marker.update_state(b);
        self.markers.push(Some(marker));
        // ChBody::AddMarker marks the system out of date.
        self.force_update();
        Some(self.markers.len() - 1)
    }

    /// Marker `id`, or None for a missing or removed marker.
    pub fn marker(&self, id: usize) -> Option<&Marker> {
        self.markers.get(id)?.as_ref()
    }

    /// Whether the long names of the markers and forces stay within [MAX_LONG_NAME_BYTES] when a name of `old` bytes
    /// becomes one of `new` bytes.
    pub(super) fn names_fit(&self, old: usize, new: usize) -> bool {
        if new <= SHORT_NAME {
            return true;
        }
        let long = |n: usize| if n > SHORT_NAME { n } else { 0 };
        let markers = self.markers.iter().flatten().map(|m| m.info.name().len());
        let forces = self.forces.iter().flatten().map(|f| f.info().name().len());
        let used: usize = markers.chain(forces).map(long).sum();
        used - long(old) + new <= MAX_LONG_NAME_BYTES
    }

    /// Change marker `id` through `edit` (its name, laws, axis or motion type); the absolute frame is not updated
    /// until the next step or [System::update_markers]. False for a missing marker.
    pub fn edit_marker(&mut self, id: usize, edit: impl FnOnce(&mut Marker)) -> bool {
        let Some(Some(marker)) = self.markers.get(id) else {
            return false;
        };
        let mut trial = marker.clone();
        edit(&mut trial);
        if !trial.motion.axis.is_finite() || trial.motion.axis.norm() < f64::MIN_POSITIVE {
            return false;
        }
        trial.body = marker.body;
        let names = (marker.info.name().len(), trial.info.name().len());
        if !self.names_fit(names.0, names.1) {
            return false;
        }
        self.markers[id] = Some(trial);
        true
    }

    /// `ChMarker::ImposeRelativeTransform`: put marker `id` at `pose` relative to its body at the current time; the
    /// rest frame takes the values of the laws off, so the marker stays there when it is updated to the current time
    /// ([super::CompiledQuirks::marker_updates] gives the rest frame of the C++). `ImposeAbsoluteTransform` with `absolute`: `pose` is in world
    /// coordinates. False, with the marker unchanged, for a missing marker or a pose or law that is not finite.
    pub fn impose_marker_transform(&mut self, id: usize, pose: Frame, absolute: bool) -> bool {
        let time = self.time;
        let Some(marker) = self.markers.get(id).and_then(Option::as_ref) else {
            return false;
        };
        let Some(body) = self.bodies.get(marker.body) else {
            return false;
        };
        let local = if absolute {
            Frame {
                position: body.point_to_local(pose.position),
                rotation: body.orientation.conjugate() * pose.rotation,
            }
        } else {
            pose
        };
        let Some(samples) = marker.samples(time) else {
            return false;
        };
        let local = Frame::new(local.position, local.rotation);
        let (axis, values) = (marker.motion.axis, samples.map(|s| s[0]));
        let motion = if self.compiled_quirks.marker_updates {
            match compiled_rest(axis, local, values) {
                Some(motion) => motion,
                None => return false,
            }
        } else {
            MarkerMotion::resting(axis, local, values)
        };
        if !local.position.is_finite()
            || !local.rotation.is_finite()
            || !motion.rest.position.is_finite()
        {
            return false;
        }
        let mut marker = marker.clone();
        marker.local.frame = local;
        marker.motion = motion;
        marker.update_state(body);
        self.markers[id] = Some(marker);
        true
    }

    /// `ChMarker::SetAbsCoordsys`, `SetAbsCoordsysDt` and `SetAbsCoordsysDt2` together: the absolute frame of marker
    /// `id` until its next update, as the C++ keeps it (for internal use there). False for a missing marker or a
    /// frame that is not finite.
    pub fn set_marker_abs_frame(&mut self, id: usize, frame: MovingFrame) -> bool {
        let Some(Some(marker)) = self.markers.get_mut(id) else {
            return false;
        };
        if !frame.is_finite() {
            return false;
        }
        marker.world = frame;
        true
    }

    /// `ChMarker::SetBody`: move marker `id` to body `body`, keeping its frame relative to the body. False for a
    /// missing marker or body.
    pub fn set_marker_body(&mut self, id: usize, body: usize) -> bool {
        let Some(b) = self.bodies.get(body).filter(|b| !b.removed) else {
            return false;
        };
        let Some(Some(marker)) = self.markers.get_mut(id) else {
            return false;
        };
        marker.body = body;
        marker.update_state(b);
        true
    }

    /// `ChMarker::UpdatedExternalTime`: when the frame relative to the body changed since the last call within a
    /// step `|mtime - prevtime| < 0.1` (not zero), the laws are constant zero and the motion type is not EXTERNAL, the
    /// velocity and acceleration relative to the body come from finite differences and the type becomes KEYFRAMED;
    /// the frame is then kept as the last one. The difference of the quaternion has a part along the quaternion, which
    /// no rotation has (ChFrameMoving.h: dot(q, q_dt) = 0): the marker takes the angular velocity `Gw(q) q̇` and drops
    /// that part, which [super::CompiledQuirks::marker_updates] keeps. False for a missing marker.
    pub fn marker_updated_external_time(&mut self, id: usize, prevtime: f64, mtime: f64) -> bool {
        let compiled = self.compiled_quirks.marker_updates;
        let Some(Some(marker)) = self.markers.get_mut(id) else {
            return false;
        };
        let Some(body) = self.bodies.get(marker.body) else {
            return false;
        };
        if marker.motion_type == MotionType::External {
            return true;
        }
        marker.motion_type = MotionType::Functions;
        let step = mtime - prevtime;
        let pose = marker.local.frame;
        let (last, last_velocity, last_qdt) = marker.last;
        let laws_zero = marker
            .laws
            .iter()
            .all(|l| matches!(l, Modulation::Constant(v) if *v == 0.));
        let moved = pose.position != last.position || pose.rotation != last.rotation;
        if moved && step.abs() < 0.1 && step != 0. && laws_zero {
            let q = pose.rotation;
            let velocity = (pose.position - last.position) * (1. / step);
            let qdt = (q - last.rotation) * (1. / step);
            let acceleration = (velocity - last_velocity) * (1. / step);
            let qdtdt = (qdt - last_qdt) * (1. / step);
            let rate = |d: Quat| (d * q.conjugate()).vector() * 2.;
            marker.local.velocity = velocity;
            marker.local.angular_velocity = rate(qdt);
            marker.local.acceleration = acceleration;
            marker.local.angular_acceleration = rate(qdtdt);
            marker.along = if compiled {
                (qdt * q.conjugate()).w
            } else {
                0.
            };
            marker.update_state(body);
            marker.motion_type = MotionType::Keyframed;
            marker.last = (pose, velocity, qdt);
        } else {
            let w = marker.local.angular_velocity;
            let qdt = Quat::from_scalar_vector(0., w * 0.5) * pose.rotation
                + pose.rotation * marker.along;
            marker.last = (pose, marker.local.velocity, qdt);
        }
        true
    }

    /// `ChBody::RemoveMarker`: the index stays reserved; the system is out of date. False for a missing or removed
    /// marker.
    pub fn remove_marker(&mut self, id: usize) -> bool {
        match self.markers.get_mut(id) {
            Some(slot @ Some(_)) => {
                *slot = None;
                self.force_update();
                true
            }
            _ => false,
        }
    }

    /// `ChBody::RemoveAllMarkers`: remove the markers of body `body` and return their number.
    pub fn remove_all_markers(&mut self, body: usize) -> usize {
        let mut count = 0;
        for slot in &mut self.markers {
            if slot.as_ref().is_some_and(|m| m.body == body) {
                *slot = None;
                count += 1;
            }
        }
        self.force_update();
        count
    }

    /// `ChBody::GetMarkers`: the indices of the markers of body `body`, in the order they were added.
    pub fn body_markers(&self, body: usize) -> Vec<usize> {
        (0..self.markers.len())
            .filter(|&i| self.marker(i).is_some_and(|m| m.body == body))
            .collect()
    }

    /// `ChSystem::SearchMarker(name)` (`ChBody::SearchMarker` with `body`): the first marker with this name, of any
    /// body or of one body.
    pub fn search_marker(&self, name: &str, body: Option<usize>) -> Option<usize> {
        (0..self.markers.len()).find(|&i| {
            self.marker(i)
                .is_some_and(|m| body.is_none_or(|b| m.body == b) && m.info.name() == name)
        })
    }

    /// `ChSystem::SearchMarker(int id)` (`ChBody::SearchMarker(int)` with `body`): the marker with this identifier.
    pub fn search_marker_id(&self, identifier: u32, body: Option<usize>) -> Option<usize> {
        (0..self.markers.len()).find(|&i| {
            self.marker(i).is_some_and(|m| {
                body.is_none_or(|b| m.body == b) && m.info.identifier() == identifier
            })
        })
    }

    /// `ChBody::UpdateMarkers`: update the markers of every body to the time `time` and their absolute frames to the
    /// body motion. False, with no marker changed, when a law is not finite at that time.
    pub fn update_markers(&mut self, time: f64) -> bool {
        let Some(next) = self.next_markers(&self.bodies, time, None, None) else {
            return false;
        };
        self.markers = next;
        true
    }

    /// `ChBody::Update`: limit the speeds of body `body` when its limits are on, then update its markers and its forces to
    /// the time `time` and the body motion. The gyroscopic torque is computed when it is read, and the update flags of
    /// the C++ select nothing here. The time of the system stays. With [super::CompiledQuirks::marker_updates] the
    /// accelerations of the markers follow the q̈ that the body holds as a ChBody. False, with nothing changed, for a
    /// missing body or a speed, law, marker or force that is not finite.
    pub fn update_body(&mut self, body: usize, time: f64) -> bool {
        let mut next = match self.bodies.get(body) {
            Some(b) if time.is_finite() => b.clone(),
            _ => return false,
        };
        if !next.clamp_speed() {
            return false;
        }
        let mut bodies = self.bodies.clone();
        bodies[body] = next.clone();
        let quirk = self.compiled_quirks.marker_updates;
        let old = quirk.then(|| self.held_accelerations());
        let Some(markers) = self.next_markers(&bodies, time, old.as_deref(), Some(body)) else {
            return false;
        };
        if !self.update_body_forces(&next, body, time) {
            return false;
        }
        self.markers = markers;
        if let Some(b) = self.body_mut(body) {
            *b = next;
        }
        true
    }

    /// The acceleration and q̈ that each body holds as a ChBody: q̈ is the one set with the frame setters, or the one
    /// that the last step of the default timestepper scattered, or zero (QNULL, as ChFrameMoving starts) for a body
    /// that no step has moved yet.
    pub(super) fn held_accelerations(&self) -> Vec<(Vec3, Quat)> {
        let zero = Quat::new(0., 0., 0., 0.);
        self.bodies
            .iter()
            .enumerate()
            .map(|(i, b)| {
                let held = b
                    .retained_qddot()
                    .or_else(|| self.step_qddot.get(i).copied().flatten());
                (b.acceleration, held.unwrap_or(zero))
            })
            .collect()
    }

    /// The markers at the time for the body states `bodies`. With `old`, the accelerations that the bodies held at the
    /// start of the step (see [Self::held_accelerations]): the absolute accelerations follow [stale_world], as the C++ updates
    /// the markers before it scatters the new accelerations. With None they follow the motion
    /// of `bodies`. With `only`, the markers of the other bodies stay. None when a marker is not finite.
    fn next_markers(
        &self,
        bodies: &[Body],
        time: f64,
        old: Option<&[(Vec3, Quat)]>,
        only: Option<usize>,
    ) -> Option<Vec<Option<Marker>>> {
        let mut next = self.markers.clone();
        let own = |m: &&mut Marker| only.is_none_or(|b| b == m.body);
        for marker in next.iter_mut().flatten().filter(own) {
            let body = bodies.get(marker.body)?;
            marker.update_time(time).then_some(())?;
            match old.and_then(|o| o.get(marker.body)) {
                Some(&(acceleration, second)) => {
                    let (local, square) = unit_rates(marker.local);
                    let mut world = stale_world_with(acceleration, second, body, local)?;
                    world.angular_acceleration +=
                        body.angular_velocity * (2. * marker.along / square);
                    marker.world = scale_rates(world, square);
                }
                None => marker.update_state(body),
            }
            marker.world.is_finite().then_some(())?;
        }
        Some(next)
    }

    /// Whether the law of every marker is finite at the time.
    pub(super) fn marker_laws_hold(&self, time: f64) -> bool {
        let mut live = self.markers.iter().flatten();
        live.all(|m| m.motion_type != MotionType::Functions || m.samples(time).is_some())
    }

    /// The markers and forces at the end of a step of the default timestepper, whose bodies are [System::next] with
    /// the speeds of the `inactive` bodies still to restore. None when one of them is not finite.
    pub(super) fn next_items(&self, time: f64, inactive: &[(usize, bool)]) -> Option<StepItems> {
        let live =
            self.markers.iter().any(Option::is_some) || self.forces.iter().any(Option::is_some);
        if !live {
            return Some(StepItems::default());
        }
        let mut bodies = self.next.clone();
        for &(id, _) in inactive {
            bodies[id].velocity = self.bodies[id].velocity;
            bodies[id].angular_velocity = self.bodies[id].angular_velocity;
        }
        // The C++ updates the markers before it scatters the new accelerations.
        let old = self
            .compiled_quirks
            .marker_updates
            .then(|| self.held_accelerations());
        Some(StepItems {
            markers: Some(self.next_markers(&bodies, time, old.as_deref(), None)?),
            forces: Some(self.next_forces(&bodies, time)?),
        })
    }

    /// Store the items of [Self::next_items] after the bodies of the step.
    pub(super) fn commit_items(&mut self, items: StepItems) {
        // The solve sets the rates of the active bodies, so their quaternion derivatives have no part along q.
        for body in self.bodies.iter_mut().filter(|b| b.is_active()) {
            body.rate_along = None;
        }
        if let Some(markers) = items.markers {
            self.markers = markers;
        }
        if let Some(forces) = items.forces {
            self.forces = forces;
        }
        if self.compiled_quirks.marker_updates {
            let second = |b: &Body| {
                let local = |v| b.direction_to_local(v);
                let (w, a) = (local(b.angular_velocity), local(b.angular_acceleration));
                QuaternionRate::from_local(b.orientation, w, a).map(QuaternionRate::dt2)
            };
            self.step_qddot = self.bodies.iter().map(second).collect();
        }
    }
}

/// The markers and forces that a step commits; None leaves them.
#[derive(Default)]
pub(super) struct StepItems {
    markers: Option<Vec<Option<Marker>>>,
    forces: Option<Vec<Option<super::Force>>>,
}
