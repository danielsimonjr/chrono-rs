//! The six motors between two bodies (ChLinkMotorRotationAngle, -Speed, -Torque and ChLinkMotorLinearPosition, -Speed,
//! -Force) as standalone joints. A motor is a [MateLink] whose frame 1 is turned back by the imposed angle, or whose row
//! along Z has the imposed position: there is no second set of rows.

use super::{
    direct::{opposite, unit_frame},
    motor_angle_wrapped, motor_num_turns, LockBodyState, MateLink,
};
use crate::{
    archive::{Reader, Writer},
    coupled::{Guide, Spindle},
    math::{Frame, Quat, Vec3, Wrench},
    robot::motor::libm_remainder,
    rotation_spline::rot_vec,
    shaft::MotorFunction,
};
use std::f64::consts::TAU;

/// What the law of a [MotorLink] gives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotorKind {
    /// ChLinkMotorRotationAngle: the angle of frame 1 about the Z axis of frame 2 (rad).
    RotationAngle,
    /// ChLinkMotorRotationSpeed: its rate (rad/s).
    RotationSpeed,
    /// ChLinkMotorRotationTorque: the torque on body 1 about Z of frame 2 (N·m).
    RotationTorque,
    /// ChLinkMotorLinearPosition: the position of frame 1 along the Z axis of frame 2 (m).
    LinearPosition,
    /// ChLinkMotorLinearSpeed: its rate (m/s).
    LinearSpeed,
    /// ChLinkMotorLinearForce: the force on body 1 along Z of frame 2 (N).
    LinearForce,
}

impl MotorKind {
    /// All kinds; the index is the code in archives and in the Wasm interface.
    pub const ALL: [Self; 6] = [
        Self::RotationAngle,
        Self::RotationSpeed,
        Self::RotationTorque,
        Self::LinearPosition,
        Self::LinearSpeed,
        Self::LinearForce,
    ];

    /// Whether the motor is a ChLinkMotorRotation.
    pub fn is_rotation(self) -> bool {
        matches!(
            self,
            Self::RotationAngle | Self::RotationSpeed | Self::RotationTorque
        )
    }

    /// Whether the motor integrates its speed in a hidden variable.
    fn is_speed(self) -> bool {
        matches!(self, Self::RotationSpeed | Self::LinearSpeed)
    }

    /// Whether the motor applies a load and has no row of its own.
    fn is_load(self) -> bool {
        matches!(self, Self::RotationTorque | Self::LinearForce)
    }

    /// The rows of the mate: `held` in the order x, y, z, rx, ry of a spindle or x, y, rx, ry, rz of a guide, and the row
    /// of the motor.
    fn mask(self, held: [bool; 5]) -> [bool; 6] {
        let [a, b, c, d, e] = held;
        let own = !self.is_load();
        if self.is_rotation() {
            [a, b, c, d, e, own]
        } else {
            [a, b, own, c, d, e]
        }
    }
}

/// A motor between frame 1 of body 1 and frame 2 of body 2, evaluated at the states that [Self::update] receives.
#[derive(Clone, Debug, PartialEq)]
pub struct MotorLink {
    kind: MotorKind,
    // The rows, with frame 1 turned back by the imposed angle.
    mate: MateLink,
    frame1: Frame,
    held: [bool; 5],
    function: MotorFunction,
    offset: f64,
    avoid_drift: bool,
    // The hidden variable of a speed motor (rad or m) and its rate.
    hidden: f64,
    hidden_rate: f64,
    // The angle with full turns, or the position, then its first and second derivative.
    motion: [f64; 3],
    // The law and its derivative at the last update.
    sample: [f64; 2],
    time: f64,
    bodies: [LockBodyState; 2],
    compiled: bool,
}

fn frame(s: &LockBodyState) -> Frame {
    Frame {
        position: s.position,
        rotation: s.rotation,
    }
}

/// The motion of frame 1 in the axes of frame 2.
struct Relative {
    position: Vec3,
    rotation: Quat,
    velocity: Vec3,
    acceleration: Vec3,
    // In the axes of frame 1.
    spin: Vec3,
    spin_rate: Vec3,
}

/// `frame2.TransformParentToLocal(frame1)` of the moving frames on the bodies.
fn relative(bodies: &[LockBodyState; 2], frames: [Frame; 2]) -> Relative {
    // Pose, velocity, acceleration, angular velocity and acceleration of a link frame in world axes.
    let place = |i: usize| {
        let (b, f) = (&bodies[i], frames[i]);
        let turn = |v: Vec3| b.rotation.rotate(v);
        let (w, a, r) = (
            turn(b.angular_velocity),
            turn(b.angular_acceleration),
            turn(f.position),
        );
        (
            frame(b) * f,
            b.velocity + w.cross(r),
            b.acceleration + a.cross(r) + w.cross(w.cross(r)),
            w,
            a,
        )
    };
    let ((f1, v1, a1, w1, e1), (f2, v2, a2, w2, e2)) = (place(0), place(1));
    let d = f1.position - f2.position;
    let v = v1 - v2 - w2.cross(d);
    let a = a1 - a2 - e2.cross(d) - w2.cross(w2.cross(d)) - w2.cross(v) * 2.;
    let into1 = |v: Vec3| f1.rotation.conjugate().rotate(v);
    let into2 = |v: Vec3| f2.rotation.conjugate().rotate(v);
    Relative {
        position: into2(d),
        rotation: f2.rotation.conjugate() * f1.rotation,
        velocity: into2(v),
        acceleration: into2(a),
        spin: into1(w1 - w2),
        spin_rate: into1(e1 - e2 + w1.cross(w2)),
    }
}

/// The angle with full turns nearest to the `last` one, as `ChLinkMotorRotation::Update` counts them.
fn count_turns(last: f64, rotation: Quat) -> f64 {
    let last_rot = libm_remainder(last, TAU);
    let turns = last - last_rot;
    let new_rot = libm_remainder(rot_vec(rotation).z, TAU);
    let gap = (new_rot - last_rot).abs();
    if (new_rot + TAU - last_rot).abs() < gap {
        turns + new_rot + TAU
    } else if (new_rot - TAU - last_rot).abs() < gap {
        turns + new_rot - TAU
    } else {
        turns + new_rot
    }
}

impl MotorLink {
    /// The default constructor of the class: a law that is zero, a revolute spindle or a prismatic guide, no offset,
    /// drift avoidance on, and both frames and both bodies at the identity.
    pub fn new(kind: MotorKind) -> Self {
        // x, y, z, rx, ry of ChLinkMotorRotation; x, y, rx, ry, rz of ChLinkMotorLinear.
        let held = [true; 5];
        Self {
            kind,
            mate: MateLink::new(kind.mask(held)),
            frame1: Frame::IDENTITY,
            held,
            function: MotorFunction::Constant(0.),
            offset: 0.,
            avoid_drift: true,
            hidden: 0.,
            hidden_rate: 0.,
            motion: [0.; 3],
            sample: [0.; 2],
            time: 0.,
            bodies: [LockBodyState::at_rest(Frame::IDENTITY); 2],
            compiled: false,
        }
    }

    /// The class of the motor.
    pub fn kind(&self) -> MotorKind {
        self.kind
    }

    /// `SetMotorFunction`, with the names `SetAngleFunction`, `SetSpeedFunction`, `SetTorqueFunction`, `SetMotionFunction`
    /// and `SetForceFunction`: the law acts from the next [Self::update]. False, unchanged, for a law that is not finite
    /// at the time of the last update.
    pub fn set_function(&mut self, function: MotorFunction) -> bool {
        let ok = function
            .sample(self.time)
            .is_some_and(|v| v.iter().all(|v| v.is_finite()));
        if ok {
            self.function = function;
        }
        ok
    }

    /// `GetMotorFunction`, with the names `GetAngleFunction`, `GetSpeedFunction`, `GetTorqueFunction`,
    /// `GetMotionFunction` and `GetForceFunction`.
    pub fn function(&self) -> MotorFunction {
        self.function
    }

    /// `SetAngleOffset` (rad) or `SetMotionOffset` (m): added to the imposed angle or position from the next
    /// [Self::update]. False, unchanged, for a motor that imposes a torque or a force, or a value that is not finite.
    pub fn set_offset(&mut self, offset: f64) -> bool {
        let ok = offset.is_finite() && !self.kind.is_load();
        if ok {
            self.offset = offset;
        }
        ok
    }

    /// `GetAngleOffset` or `GetMotionOffset`.
    pub fn offset(&self) -> f64 {
        self.offset
    }

    /// `AvoidAngleDrift` or `SetAvoidPositionDrift`: whether a speed motor also holds the integral of its speed. False,
    /// unchanged, for another motor.
    pub fn set_avoid_drift(&mut self, on: bool) -> bool {
        let ok = self.kind.is_speed();
        if ok {
            self.avoid_drift = on;
        }
        ok
    }

    /// `GetAvoidPositionDrift`.
    pub fn avoid_drift(&self) -> bool {
        self.avoid_drift
    }

    /// `SetSpindleConstraint(x, y, z, rx, ry)` or `SetGuideConstraint(x, y, rx, ry, rz)`: the movements that the joint
    /// holds besides the motor. The multipliers restart from zero.
    pub fn set_constraint(&mut self, held: [bool; 5]) {
        self.held = held;
        self.mate.set_constrained_coords(self.kind.mask(held));
        self.impose();
    }

    /// `SetSpindleConstraint(SpindleConstraint)`. False, unchanged, for a linear motor.
    pub fn set_spindle_constraint(&mut self, spindle: Spindle) -> bool {
        let [x, y, z, rx, ry, _] = spindle.mask();
        let ok = self.kind.is_rotation();
        if ok {
            self.set_constraint([x, y, z, rx, ry]);
        }
        ok
    }

    /// `SetGuideConstraint(GuideConstraint)`. False, unchanged, for a rotation motor.
    pub fn set_guide_constraint(&mut self, guide: Guide) -> bool {
        let [x, y, _, rx, ry, rz] = guide.mask();
        let ok = !self.kind.is_rotation();
        if ok {
            self.set_constraint([x, y, rx, ry, rz]);
        }
        ok
    }

    /// The movements that [Self::set_constraint] holds.
    pub fn constraint(&self) -> [bool; 5] {
        self.held
    }

    /// Whether the motor does what the compiled classes do against their documentation: the stiffness of a motor other
    /// than ChLinkMotorRotationAngle and -Speed is that of [MateLink::compiled_quirks], [Self::angle_wrapped] lies in
    /// (−2π, 2π), and `GetMotorPosDt` and `GetMotorPosDt2` do not follow a solve
    /// ([Self::int_state_scatter_acceleration]).
    pub fn compiled_quirks(&self) -> bool {
        self.compiled
    }

    /// See [Self::compiled_quirks].
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled = on;
        let turned = matches!(
            self.kind,
            MotorKind::RotationAngle | MotorKind::RotationSpeed
        );
        self.mate.set_compiled_quirks(on && !turned);
    }

    /// `IsDisabled`.
    pub fn is_disabled(&self) -> bool {
        self.mate.is_disabled()
    }

    /// `SetDisabled`: a disabled motor has no rows and no reactions.
    pub fn set_disabled(&mut self, disabled: bool) {
        self.mate.set_disabled(disabled);
    }

    /// `Initialize(body1, body2, pos_are_relative, frame1, frame2)`, with `Initialize(body1, body2, absframe)` for two
    /// equal world frames. The angle and the hidden variable stay. False, unchanged, for an invalid body or frame.
    pub fn initialize(
        &mut self,
        bodies: [LockBodyState; 2],
        relative: bool,
        frames: [Frame; 2],
    ) -> bool {
        if !bodies.iter().all(LockBodyState::valid) || !frames.iter().all(|&f| unit_frame(f)) {
            return false;
        }
        let mut next = self.clone();
        let poses = [frame(&bodies[0]), frame(&bodies[1])];
        if !next.mate.initialize_frames(poses, relative, frames) {
            return false;
        }
        next.frame1 = next.mate.frames_rel()[0];
        if next.update(self.time, bodies).is_none() {
            return false;
        }
        *self = next;
        true
    }

    /// Put the imposed angle or position into the rows of the mate, at the last update.
    fn impose(&mut self) -> Option<()> {
        let poses = [frame(&self.bodies[0]), frame(&self.bodies[1])];
        let turn = match self.kind {
            MotorKind::RotationAngle => self.sample[0] + self.offset,
            MotorKind::RotationSpeed if self.avoid_drift => self.hidden + self.offset,
            MotorKind::RotationSpeed => {
                let [f1, f2] = [
                    poses[0].rotation * self.frame1.rotation,
                    poses[1].rotation * self.mate.frames_rel()[1].rotation,
                ];
                rot_vec(f2.conjugate() * f1).z
            }
            _ => 0.,
        };
        let shadow = Frame {
            position: self.frame1.position,
            rotation: self.frame1.rotation * Quat::from_axis_angle(Vec3::Z, -turn),
        };
        self.mate.update_with_frame1(self.time, poses, shadow)?;
        // The row of the motor follows those of X and Y.
        let row = usize::from(self.held[0]) + usize::from(self.held[1]);
        let violation = match self.kind {
            MotorKind::LinearPosition => self.motion[0] - self.sample[0] - self.offset,
            MotorKind::LinearSpeed if self.avoid_drift => {
                self.motion[0] - self.hidden - self.offset
            }
            MotorKind::LinearSpeed => 0.,
            _ => return Some(()),
        };
        self.mate.set_violation(row, violation)
    }

    /// `Update(time)` at the states of the bodies. None, with the motor unchanged, for a state that is not valid or a law
    /// or row that is not finite.
    pub fn update(&mut self, time: f64, bodies: [LockBodyState; 2]) -> Option<()> {
        if !time.is_finite() || !bodies.iter().all(LockBodyState::valid) {
            return None;
        }
        let mut next = self.clone();
        next.sample = self.function.sample(time)?;
        (next.time, next.bodies) = (time, bodies);
        next.set_motion()?;
        next.impose()?;
        *self = next;
        Some(())
    }

    fn set_motion(&mut self) -> Option<()> {
        let rel = relative(&self.bodies, [self.frame1, self.mate.frames_rel()[1]]);
        self.motion = if self.kind.is_rotation() {
            let angle = count_turns(self.motion[0], rel.rotation);
            [angle, rel.spin.z, rel.spin_rate.z]
        } else {
            [rel.position.z, rel.velocity.z, rel.acceleration.z]
        };
        let ok = self
            .motion
            .iter()
            .chain(&self.sample)
            .all(|v| v.is_finite());
        ok.then_some(())
    }

    /// `IntStateScatterAcceleration` after a solve: the rate and the second derivative of the angle or position at the new
    /// velocities and accelerations of the bodies, and the rate of the hidden variable. The linear motors with
    /// [Self::compiled_quirks] keep the derivatives of the last `Update`. None, unchanged, for an invalid state.
    pub fn int_state_scatter_acceleration(&mut self, bodies: [LockBodyState; 2]) -> Option<()> {
        if !bodies.iter().all(LockBodyState::valid) {
            return None;
        }
        let mut next = self.clone();
        next.bodies = bodies;
        next.set_motion()?;
        if self.kind.is_rotation() || !self.compiled {
            self.motion[1..].copy_from_slice(&next.motion[1..]);
        }
        if self.kind.is_speed() {
            self.hidden_rate = self.sample[0];
        }
        Some(())
    }

    /// `GetMotorAngle` with full turns (rad) of a rotation motor, or `GetMotorPos` (m).
    pub fn position(&self) -> f64 {
        self.motion[0]
    }

    /// `GetMotorAngleDt` or `GetMotorPosDt`.
    pub fn position_dt(&self) -> f64 {
        self.motion[1]
    }

    /// `GetMotorAngleDt2` or `GetMotorPosDt2`, at the accelerations of the last update.
    pub fn position_dt2(&self) -> f64 {
        self.motion[2]
    }

    /// `GetMotorNumTurns` of a rotation motor.
    pub fn num_turns(&self) -> Option<i32> {
        let angle = self.motion[0];
        self.kind.is_rotation().then(|| motor_num_turns(angle))?
    }

    /// `GetMotorAngleWrapped` of a rotation motor: in [−π, π], or as compiled in (−2π, 2π).
    pub fn angle_wrapped(&self) -> Option<f64> {
        let wrap = || motor_angle_wrapped(self.motion[0], self.compiled);
        self.kind.is_rotation().then(wrap)?
    }

    /// `GetMotorTorque` on body 1 about Z (N·m); None for a linear motor.
    pub fn motor_torque(&self) -> Option<f64> {
        match self.kind {
            MotorKind::RotationTorque => Some(self.sample[0]),
            kind => kind.is_rotation().then(|| -self.reaction2().torque.z),
        }
    }

    /// `GetMotorForce` on body 1 along Z (N); None for a rotation motor.
    pub fn motor_force(&self) -> Option<f64> {
        match self.kind {
            MotorKind::LinearForce => Some(self.sample[0]),
            kind => (!kind.is_rotation()).then(|| -self.reaction2().force.z),
        }
    }

    /// `SaveInternalState`: the angle with full turns of a rotation motor; None for a linear motor, which has none.
    pub fn save_internal_state(&self) -> Option<f64> {
        self.kind.is_rotation().then_some(self.motion[0])
    }

    /// `LoadInternalState` of a value that [Self::save_internal_state] gave. False, unchanged, for a linear motor or an
    /// angle that is not finite.
    pub fn load_internal_state(&mut self, angle: f64) -> bool {
        let ok = self.kind.is_rotation() && angle.is_finite();
        if ok {
            self.motion[0] = angle;
        }
        ok
    }

    /// `GetNumCoordsPosLevel`: 1 for the hidden variable of a speed motor, else 0.
    pub fn num_coords_pos_level(&self) -> usize {
        usize::from(self.kind.is_speed())
    }

    /// `IntStateGather`: the hidden variable of a speed motor, which its class keeps at the velocity level (rad or m).
    pub fn hidden(&self) -> f64 {
        self.hidden
    }

    /// `IntStateGatherAcceleration`: the rate of the hidden variable.
    pub fn hidden_rate(&self) -> f64 {
        self.hidden_rate
    }

    /// `IntStateScatter` of the hidden variable; it acts from the next [Self::update]. False, unchanged, for another motor
    /// or a value that is not finite.
    pub fn set_hidden(&mut self, value: f64) -> bool {
        let ok = self.kind.is_speed() && value.is_finite();
        if ok {
            self.hidden = value;
        }
        ok
    }

    /// The hidden variable after a step of `dt` seconds of the linearized Euler method: unit mass under the speed. False,
    /// unchanged, for another motor or a result that is not finite.
    pub fn advance(&mut self, dt: f64) -> bool {
        self.set_hidden(self.hidden + dt * self.sample[0])
    }

    /// `IntLoadResidual_F` on the bodies: `c` times the torque or the force of the law on body 1 and body 2 (force in world
    /// axes, torque in body axes); zero for a motor with a row. The force acts at frame 1.
    pub fn int_load_residual_f(&self, c: f64) -> [[f64; 6]; 2] {
        if !self.kind.is_load() {
            return [[0.; 6]; 2];
        }
        let [f1, f2] = self.frames_abs();
        let axis = f2.rotation.rotate(Vec3::Z * self.sample[0]) * c;
        [0, 1].map(|i| {
            let (b, v) = (&self.bodies[i], if i == 0 { axis } else { -axis });
            let (force, torque) = if self.kind.is_rotation() {
                (Vec3::ZERO, v)
            } else {
                (v, (f1.position - b.position).cross(v))
            };
            let t = b.rotation.conjugate().rotate(torque);
            [force.x, force.y, force.z, t.x, t.y, t.z]
        })
    }

    /// `IntLoadResidual_F` on the hidden variable: `c` times the speed; zero for another motor.
    pub fn hidden_load(&self, c: f64) -> f64 {
        if self.kind.is_speed() {
            c * self.sample[0]
        } else {
            0.
        }
    }

    /// `GetFrame1Rel` and `GetFrame2Rel`.
    pub fn frames_rel(&self) -> [Frame; 2] {
        [self.frame1, self.mate.frames_rel()[1]]
    }

    /// `GetFrame1Abs` and `GetFrame2Abs`.
    pub fn frames_abs(&self) -> [Frame; 2] {
        let [f1, f2] = self.frames_rel();
        [frame(&self.bodies[0]) * f1, frame(&self.bodies[1]) * f2]
    }

    /// `GetNumConstraints`: the rows of the spindle or guide and that of the motor; none when disabled.
    pub fn num_constraints(&self) -> usize {
        self.mate.num_constraints()
    }

    /// `GetConstraintViolation`: as [MateLink::constraint_violation], measured from the imposed angle or position.
    pub fn constraint_violation(&self) -> Vec<f64> {
        self.mate.constraint_violation()
    }

    /// The Jacobian of each active row, as [MateLink::jacobians].
    pub fn jacobians(&self) -> Vec<[f64; 12]> {
        self.mate.jacobians()
    }

    /// `IntStateGatherReactions`.
    pub fn int_state_gather_reactions(&self) -> Vec<f64> {
        self.mate.int_state_gather_reactions()
    }

    /// `IntStateScatterReactions`: as [MateLink::int_state_scatter_reactions].
    pub fn int_state_scatter_reactions(&mut self, l: &[f64]) -> bool {
        self.mate.int_state_scatter_reactions(l)
    }

    /// `GetReaction2`: force and torque on body 2 in link frame 2.
    pub fn reaction2(&self) -> Wrench {
        self.mate.reaction2()
    }

    /// `GetReaction1`: force and torque on body 1 in link frame 1.
    pub fn reaction1(&self) -> Wrench {
        let [f1, f2] = self.frames_abs();
        opposite(self.reaction2(), f2, f1)
    }

    /// `IntLoadConstraint_C`: as [MateLink::int_load_constraint_c].
    pub fn int_load_constraint_c(&self, c: f64, do_clamp: bool, recovery_clamp: f64) -> Vec<f64> {
        self.mate.int_load_constraint_c(c, do_clamp, recovery_clamp)
    }

    /// `IntLoadConstraint_Ct`: c times the rate that the law imposes on the row of the motor. The row of an angle is half
    /// the angle.
    pub fn int_load_constraint_ct(&self, c: f64) -> Vec<f64> {
        let mut out = vec![0.; self.num_constraints()];
        let [value, slope] = self.sample;
        let row = usize::from(self.held[0]) + usize::from(self.held[1]);
        let (row, rate) = match self.kind {
            MotorKind::RotationAngle => (out.len().wrapping_sub(1), -0.5 * slope),
            MotorKind::RotationSpeed => (out.len().wrapping_sub(1), -0.5 * value),
            MotorKind::LinearPosition => (row, -slope),
            MotorKind::LinearSpeed => (row, -value),
            _ => return out,
        };
        if let Some(v) = out.get_mut(row) {
            *v = c * rate;
        }
        out
    }

    /// `IntLoadResidual_CqL`: as [MateLink::int_load_residual_cql].
    pub fn int_load_residual_cql(&self, l: &[f64], c: f64) -> Option<[[f64; 6]; 2]> {
        self.mate.int_load_residual_cql(l, c)
    }

    /// `SetUseTangentStiffness`.
    pub fn set_use_tangent_stiffness(&mut self, on: bool) {
        self.mate.set_use_tangent_stiffness(on);
    }

    /// `LoadKRMMatrices`: as [MateLink::load_krm]. The load of a torque or force law has no part in it.
    pub fn load_krm(&self, kfactor: f64) -> Option<[[f64; 12]; 12]> {
        self.mate.load_krm(kfactor)
    }

    /// `ArchiveOut`, with the state of the last update, the multipliers and the hidden variable, which the C++ archive
    /// leaves out.
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"MOTR");
        let ok = self.write(&mut w);
        debug_assert!(ok.is_some());
        w.finish()
    }

    fn write(&self, w: &mut Writer) -> Option<()> {
        w.u8(self.kind as u8)?;
        let flags = [self.avoid_drift, self.compiled, self.is_disabled()];
        for &on in self.held.iter().chain(&flags) {
            w.bool(on)?;
        }
        w.bool(self.mate.use_tangent_stiffness())?;
        for f in self.frames_rel() {
            w.vec3(f.position)?;
            w.quat(f.rotation)?;
        }
        for b in &self.bodies {
            w.vec3(b.position)?;
            w.quat(b.rotation)?;
            for v in [
                b.velocity,
                b.angular_velocity,
                b.acceleration,
                b.angular_acceleration,
            ] {
                w.vec3(v)?;
            }
        }
        let (kind, values) = self.function.packed();
        w.u8(kind)?;
        for v in values {
            w.f64(v)?;
        }
        for v in [
            self.offset,
            self.hidden,
            self.hidden_rate,
            self.motion[0],
            self.time,
        ] {
            w.f64(v)?;
        }
        let l = self.int_state_gather_reactions();
        for i in 0..6 {
            w.f64(l.get(i).copied().unwrap_or(0.))?;
        }
        Some(())
    }

    /// `ArchiveIn`: None for a damaged record or a motor that the setters refuse.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"MOTR")?;
        let mut link = Self::new(*MotorKind::ALL.get(usize::from(r.u8()?))?);
        let mut on = [false; 9];
        for v in &mut on {
            *v = r.bool()?;
        }
        link.set_constraint([on[0], on[1], on[2], on[3], on[4]]);
        link.avoid_drift = on[5];
        link.set_compiled_quirks(on[6]);
        link.set_disabled(on[7]);
        link.set_use_tangent_stiffness(on[8]);
        let mut frame = || {
            Some(Frame {
                position: r.vec3()?,
                rotation: r.quat()?,
            })
        };
        let frames = [frame()?, frame()?];
        let mut body = || {
            Some(LockBodyState {
                position: r.vec3()?,
                rotation: r.quat()?,
                velocity: r.vec3()?,
                angular_velocity: r.vec3()?,
                acceleration: r.vec3()?,
                angular_acceleration: r.vec3()?,
            })
        };
        let bodies = [body()?, body()?];
        let kind = r.u8()?;
        let values = [r.f64()?, r.f64()?, r.f64()?, r.f64()?];
        let function = MotorFunction::unpack(kind, values)?;
        let mut v = [0.; 11];
        for v in &mut v {
            *v = r.f64()?;
        }
        if !r.done() || !v.iter().all(|v| v.is_finite()) {
            return None;
        }
        (link.offset, link.hidden, link.hidden_rate) = (v[0], v[1], v[2]);
        (link.motion[0], link.time) = (v[3], v[4]);
        let ok = link.set_function(function)
            && link.initialize(bodies, true, frames)
            && link.int_state_scatter_reactions(&v[5..5 + link.num_constraints()]);
        // The turns are those of the record, without the rounding of a new count.
        link.motion[0] = v[3];
        ok.then_some(link)
    }
}
