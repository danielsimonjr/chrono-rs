//! ChLinkMotorRotationSpeed with its default `AvoidAngleDrift(true)` and any spindle constraint (REVOLUTE by default,
//! FREE, CYLINDRICAL, OLDHAM: `ChLinkMotorRotation.cpp:41-73`). The motor is a ChLinkMateGeneric whose position rows
//! (those of the spindle) hold frame 1 of the rotor on frame 2 of the stator, and whose rotation rows (rx and ry of the
//! spindle, rz always) are rewritten by `ChLinkMotorRotationSpeed::Update` (`ChLinkMotorRotationSpeed.cpp:49-123`): frame 1
//! is turned back about its Z axis by the motor angle `aux_dt + rot_offset`, and the rows are the vector part of the
//! quaternion of that shadow frame in frame 2, through `P = 0.5 (e0 I + [v]x)`. The angle is the velocity state of a
//! hidden variable of unit mass that the force `speed` drives (`ChLinkMotorRotationSpeed.cpp:241-248`), so it gains
//! `h * speed` each step of the linearized Euler method. The rz row carries the rate `-speed / 2`
//! (`ChLinkMotorRotationSpeed.cpp:187-194`). C++ body 1 (the rotor) is A and C++ body 2 (the stator) is B; the speed
//! is in rad/s and the angle in radians, of frame 1 relative to frame 2 about its Z axis.
use super::{components, motion_imposed, Joint, MotionImposedLink};
use crate::{
    coupled::Spindle,
    math::{Frame, Quat, Vec3},
    physics::Body,
    solver::Constraint,
};

/// ChLinkMotorRotation::GetMotorNumTurns: the complete turns `floor(angle / 2 pi)` of the multi-turn motor angle `angle`
/// (rad), as the C++ `int`. None for an angle that is not finite or whose count does not fit an `i32`.
pub fn motor_num_turns(angle: f64) -> Option<i32> {
    let turns = (angle / std::f64::consts::TAU).floor();
    (turns.is_finite() && turns >= f64::from(i32::MIN) && turns <= f64::from(i32::MAX))
        .then_some(turns as i32)
}

/// GetMotorAngleWrapped of ChLinkMotorRotation and of ChShaftsMotor for the multi-turn motor angle `angle` (rad). Both
/// C++ classes document the range [-pi, pi], which is the default here: `angle` less the nearest whole number of turns,
/// without rounding (an angle inside the range is returned as it is). The compiled `fmod(angle, CH_2PI)`
/// (ChLinkMotorRotation.h:53, ChShaftsMotor.h:46) lies in (-2 pi, 2 pi) with the sign of the angle (4.48 rad stays
/// 4.48); `compiled_quirks` returns it. None for an angle that is not finite.
pub fn motor_angle_wrapped(angle: f64, compiled_quirks: bool) -> Option<f64> {
    use std::f64::consts::TAU;
    angle.is_finite().then(|| {
        if compiled_quirks {
            angle % TAU
        } else {
            crate::robot::motor::libm_remainder(angle, TAU)
        }
    })
}

/// The mate of the motor (its three position rows) and the state of the hidden angle variable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotationSpeedLink {
    pub(super) mate: MotionImposedLink,
    /// Imposed speed in rad/s (`SetSpeedFunction` with a constant).
    pub(super) speed: f64,
    /// `aux_dt + rot_offset` in radians: the angle that the speed integrates, plus the offset.
    pub(super) target: f64,
    /// Last measured multi-turn angle, independent of the imposed offset and speed.
    pub(super) measured: f64,
    /// `SetSpindleConstraint`: the rows of the mate besides the motor row rz.
    pub(super) spindle: Spindle,
}

impl RotationSpeedLink {
    pub(super) fn valid(&self) -> bool {
        self.mate.valid()
            && self.mate.mask == self.position_mask()
            && self.speed.is_finite()
            && self.target.is_finite()
            && self.measured.is_finite()
    }

    /// ChLinkMotorRotation::Update reads the actual relative frame before the
    /// speed motor applies its shadow rotation to the constraint rows.
    pub(crate) fn measured_angle(&self, bodies: &[Body]) -> Option<f64> {
        let (q1, q2) = self.frames(bodies)?;
        let z = (q2.conjugate() * q1).rotation_vector()?.z;
        Some(crate::robot::motor::unwrap_turns(self.measured, z))
    }

    pub(crate) fn set_marker_frame(&mut self, bodies: &[Body], frame: Frame) {
        self.mate.set_marker_frame(bodies, frame);
    }

    /// The speed motor retains the translational rows and replaces the
    /// spindle rotation rows using the shadow angle, always including rz.
    pub(crate) fn guide(&self) -> (MotionImposedLink, f64) {
        let mut mate = self.mate;
        mate.mask[3..].copy_from_slice(&self.rotation_mask());
        (mate, self.target)
    }

    /// The position rows of the spindle, which the mate carries.
    fn position_mask(&self) -> [bool; 6] {
        let m = self.spindle.mask();
        [m[0], m[1], m[2], false, false, false]
    }

    /// Active rotation rows rx, ry and rz (the motor row).
    fn rotation_mask(&self) -> [bool; 3] {
        let m = self.spindle.mask();
        [m[3], m[4], true]
    }

    /// The world rotations of frames 1 and 2.
    fn frames(&self, bodies: &[Body]) -> Option<(Quat, Quat)> {
        let (first, second) = super::pair(self.mate.a, self.mate.b, bodies)?;
        Some((
            first.frame().rotation * self.mate.q1,
            second.frame().rotation * self.mate.q2,
        ))
    }
}

impl Joint {
    /// ChLinkMotorRotationSpeed between `rotor` (C++ body 1) and `stator` (C++ body 2), initialized at the world frame
    /// `frame`, whose Z axis is the motor axis. `speed` is the imposed speed in rad/s and `offset` the
    /// `SetAngleOffset` in radians. Rejects invalid bodies, a non-finite speed or offset, or a frame that is not finite.
    pub fn rotation_speed(
        rotor: usize,
        stator: usize,
        frame: Frame,
        speed: f64,
        offset: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        Self::rotation_speed_spindle(
            rotor,
            stator,
            frame,
            speed,
            offset,
            Spindle::Revolute,
            bodies,
        )
    }

    /// [Joint::rotation_speed] with the spindle constraint of `SetSpindleConstraint`: FREE keeps only the motor row,
    /// CYLINDRICAL frees the translation along Z, OLDHAM keeps only the two tilts and the motor row.
    pub fn rotation_speed_spindle(
        rotor: usize,
        stator: usize,
        frame: Frame,
        speed: f64,
        offset: f64,
        spindle: Spindle,
        bodies: &[Body],
    ) -> Option<Self> {
        let m = spindle.mask();
        let mask = [m[0], m[1], m[2], false, false, false];
        let Self::MotionImposed(mate) = Self::mate(rotor, stator, frame, frame, mask, bodies)?
        else {
            return None;
        };
        let link = RotationSpeedLink {
            mate,
            speed,
            target: offset,
            measured: 0.,
            spindle,
        };
        link.valid().then_some(Self::RotationSpeed(link))
    }

    /// Set the speed of a ChLinkMotorRotationSpeed in rad/s from the next step. Returns false, changing nothing, for
    /// another joint or a non-finite speed.
    pub fn set_rotation_speed(&mut self, speed: f64) -> bool {
        match self {
            Self::RotationSpeed(link) if speed.is_finite() => {
                link.speed = speed;
                true
            }
            _ => false,
        }
    }

    /// Hold the angle `angle` in rad, which turns at `rate` in rad/s, in the next step: the rows of a
    /// ChLinkMotorRotationAngle whose function has this value and this derivative at the start of the step. Returns
    /// false, changing nothing, for another joint or a value that is not finite.
    pub(crate) fn set_rotation_angle(&mut self, angle: f64, rate: f64) -> bool {
        match self {
            Self::RotationSpeed(link) if angle.is_finite() && rate.is_finite() => {
                (link.target, link.speed) = (angle, rate);
                true
            }
            _ => false,
        }
    }

    /// `SetSpindleConstraint` between two steps. The frames, the speed and the angle stay, so a row that becomes active
    /// starts from the present gap of the markers and recovers it. The next step assembles the new rows, as C++ does
    /// after `ChSystem::Update`; without that Update the C++ step reads constraints that have no bodies. The reaction
    /// of the last step has other rows, so [Joint::rotation_speed_reaction] gives None until the next step. Returns
    /// false, changing nothing, for another joint.
    pub fn set_rotation_spindle(&mut self, spindle: Spindle) -> bool {
        match self {
            Self::RotationSpeed(link) => {
                link.spindle = spindle;
                link.mate.mask = link.position_mask();
                true
            }
            _ => false,
        }
    }

    /// The angle `aux_dt + rot_offset` in radians that a ChLinkMotorRotationSpeed holds, or None for another joint.
    pub fn rotation_speed_target(&self) -> Option<f64> {
        match self {
            Self::RotationSpeed(link) => Some(link.target),
            _ => None,
        }
    }

    /// `GetMotorAngleDt` of a ChLinkMotorRotationSpeed: the angular velocity in rad/s of frame 1 relative to frame 2,
    /// about the Z axis of frame 1 (`aframe12.GetAngVelLocal().z()`, in the axes of the relative frame).
    pub fn rotation_speed_rate(&self, bodies: &[Body]) -> Option<f64> {
        let Self::RotationSpeed(link) = self else {
            return None;
        };
        let (q1, _) = link.frames(bodies)?;
        let spin = |body: &Body| {
            if body.fixed {
                Vec3::ZERO
            } else {
                body.angular_velocity
            }
        };
        let relative = spin(&bodies[link.mate.a]) - spin(&bodies[link.mate.b]);
        let rate = q1.conjugate().rotate(relative).z;
        rate.is_finite().then_some(rate)
    }
}

impl Joint {
    /// `GetReaction2` of a ChLinkMotorRotationSpeed after a step: `react_force` in N and `react_torque` in N·m, in the
    /// axes of frame 2 (`ChLinkMate.cpp:466-471`), from the six row multipliers of `reaction`. As in the compiled
    /// ChTimestepperEulerImplicitLinearized, which updates the link at the new state before it scatters the
    /// reactions (`ChTimestepperImplicit.cpp:594-596`), the matrix `P` and the lever `r12` are those of `bodies`, the
    /// state after the step, with the advanced motor angle. None for another joint or a reaction of another size.
    pub fn rotation_speed_reaction(
        &self,
        reaction: &super::LinkReaction,
        bodies: &[Body],
    ) -> Option<(Vec3, Vec3)> {
        let Self::RotationSpeed(link) = self else {
            return None;
        };
        // Rows of the spindle in the order x, y, z, rx, ry, then the motor row rz; inactive rows carry zero.
        let mut rows = link.position_mask()[..3].to_vec();
        rows.extend(link.rotation_mask());
        if reaction.multipliers.len() != rows.iter().filter(|&&r| r).count() {
            return None;
        }
        let mut values = reaction.multipliers.iter();
        let [fx, fy, fz, mx, my, mz] = [0, 1, 2, 3, 4, 5].map(|i| {
            if rows[i] {
                *values.next().unwrap_or(&0.)
            } else {
                0.
            }
        });
        let (first, second) = super::pair(link.mate.a, link.mate.b, bodies)?;
        let (q1, q2) = link.frames(bodies)?;
        // gamma = -L; the multipliers of LinkReaction carry the sign of the C++ L.
        let (gamma_f, gamma_m) = (-Vec3::new(fx, fy, fz), -Vec3::new(mx, my, mz));
        let r12 = q2
            .conjugate()
            .rotate(first.point_to_world(link.mate.p1) - second.point_to_world(link.mate.p2));
        let residual = q2.conjugate() * q1 * Quat::from_axis_angle(Vec3::Z, -link.target);
        // P gamma_m with P = 0.5 (e0 I + [v]x).
        let p_gamma = (gamma_m * residual.w + residual.vector().cross(gamma_m)) * 0.5;
        let torque = r12.cross(gamma_f) + p_gamma;
        (gamma_f.is_finite() && torque.is_finite()).then_some((gamma_f, torque))
    }

    /// `GetMotorTorque` of a ChLinkMotorRotationSpeed (`ChLinkMotorRotationSpeed.h:53`): `-react_torque.z()` in N·m,
    /// the torque on the rotor (body 1) about the Z axis of frame 2. See [Joint::rotation_speed_reaction].
    pub fn rotation_speed_torque(
        &self,
        reaction: &super::LinkReaction,
        bodies: &[Body],
    ) -> Option<f64> {
        self.rotation_speed_reaction(reaction, bodies)
            .map(|(_, torque)| -torque.z)
    }
}

impl Joint {
    /// Integrate the hidden angle of a ChLinkMotorRotationSpeed after an accepted step of `dt` seconds.
    pub(crate) fn advance_rotation_speed(&mut self, dt: f64, bodies: &[Body]) {
        if let Self::RotationSpeed(link) = self {
            // Already checked for overflow during row assembly.
            link.target += link.speed * dt;
            if let Some(angle) = link.measured_angle(bodies) {
                link.measured = angle;
            }
        }
    }
}

/// The six rows in the order x, y, z, rx, ry, rz.
pub(super) fn append(
    link: RotationSpeedLink,
    previous: &[Body],
    time: f64,
    dt: f64,
    recovery_speed: f64,
    split: bool,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    if !link.valid() || !(link.target + link.speed * dt).is_finite() {
        return Err(());
    }
    motion_imposed::append(
        link.mate,
        previous,
        time,
        dt,
        recovery_speed,
        split,
        constraints,
    )?;
    let (first, second) = super::pair(link.mate.a, link.mate.b, previous).ok_or(())?;
    let (q_a, q_b) = (first.frame().rotation, second.frame().rotation);
    let (q1, q2) = link.frames(previous).ok_or(())?;
    // The shadow frame `frame1 * QuatFromAngleZ(target)*` seen from frame 2, and P = 0.5 (e0 I + [v]x) of it.
    let residual = if split {
        // ChLinkMotorRotationAngle rotates frame 1 before expressing it
        // in frame 2. HHT amplifies even small changes in that order.
        let shadow = q1 * Quat::from_axis_angle(Vec3::Z, link.target).conjugate();
        q2.conjugate() * shadow
    } else {
        // Preserve the combined velocity projection's evaluation order.
        q2.conjugate() * q1 * Quat::from_axis_angle(Vec3::Z, -link.target)
    };
    let v = residual.vector();
    let c = [residual.x, residual.y, residual.z];
    // rows() requests C alone in the full pass and Ct alone with a
    // zero recovery speed. The ordinary velocity solve uses both.
    let rates = if split && recovery_speed > 0. {
        [0.; 3]
    } else {
        [0., 0., -0.5 * link.speed]
    };
    let active = link.rotation_mask();
    for (i, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
        if !active[i] {
            continue;
        }
        // Row i of Jw1 = P' R_F2' R_B1 is R_B1' R_F2 P e_i, and Jw2 is its opposite for body 2.
        let p = (e * residual.w + v.cross(e)) * 0.5;
        let world = q2.rotate(p);
        let mut jac = components(6 * link.mate.a + 3, q_a.conjugate().rotate(world)).to_vec();
        jac.extend(components(
            6 * link.mate.b + 3,
            -q_b.conjugate().rotate(world),
        ));
        let bias = (c[i] / dt).clamp(-recovery_speed, recovery_speed) + rates[i];
        if !bias.is_finite() {
            return Err(());
        }
        constraints.push(Constraint::bilateral(jac, bias));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        archive::{Reader, Writer},
        physics::System,
    };

    fn world() -> System {
        let mut system = System::new(Vec3::ZERO);
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        system.add_body(ground);
        let mut rotor = Body::new(2., Vec3::new(0.5, 0., 0.)).unwrap();
        rotor.inertia = Vec3::new(0.3, 0.4, 0.5);
        system.add_body(rotor);
        system
    }

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 0., 0.), Quat::from_axis_angle(Vec3::X, 0.7))
    }

    #[test]
    fn holds_the_integrated_angle() {
        let mut system = world();
        let motor = Joint::rotation_speed(1, 0, frame(), 2., 0., system.bodies()).unwrap();
        system.joints.push(motor);
        let dt = 0.01;
        for _ in 0..10 {
            system.step(dt).unwrap();
        }
        let motor = system.joints[0];
        assert!((motor.rotation_speed_target().unwrap() - 0.2).abs() < 1e-14);
        assert!((motor.rotation_speed_rate(system.bodies()).unwrap() - 2.).abs() < 1e-9);
        let axis = frame().rotation.rotate(Vec3::Z);
        let expected = Quat::from_axis_angle(axis, 0.2);
        let actual = system.bodies()[1].orientation;
        let gap = (actual.rotate(Vec3::Y) - expected.rotate(Vec3::Y)).norm();
        assert!(gap < 1e-8, "{gap:e} {:?}", system.bodies()[1].position);
    }

    #[test]
    fn rejects_invalid_motors_and_speeds_without_a_change() {
        let system = world();
        let bodies = system.bodies();
        assert!(Joint::rotation_speed(1, 1, frame(), 1., 0., bodies).is_none());
        assert!(Joint::rotation_speed(1, 5, frame(), 1., 0., bodies).is_none());
        assert!(Joint::rotation_speed(1, 0, frame(), f64::NAN, 0., bodies).is_none());
        assert!(Joint::rotation_speed(1, 0, frame(), 1., f64::INFINITY, bodies).is_none());
        let mut motor = Joint::rotation_speed(1, 0, frame(), 1., 0.25, bodies).unwrap();
        let before = motor;
        assert!(!motor.set_rotation_speed(f64::NAN));
        assert_eq!(motor, before);
        assert!(motor.set_rotation_speed(-3.));
        assert_eq!(motor.rotation_speed_target(), Some(0.25));
        let mut other = Joint::mate(1, 0, frame(), frame(), [true; 6], bodies).unwrap();
        assert!(!other.set_rotation_speed(1.));
        assert_eq!(other.rotation_speed_target(), None);
        assert_eq!(other.rotation_speed_rate(bodies), None);
    }

    #[test]
    fn checkpoint_keeps_speed_and_angle_and_rejects_a_bad_record() {
        let system = world();
        let bodies = system.bodies();
        let mut motor = Joint::rotation_speed(1, 0, frame(), 1.5, 0.25, bodies).unwrap();
        motor.advance_rotation_speed(0.5, system.bodies());
        let mut writer = Writer::new(*b"TEST");
        motor.write(&mut writer).unwrap();
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
        assert_eq!(Joint::read(&mut reader, bodies), Some(motor));
        assert!(reader.done());
        assert_eq!(motor.rotation_speed_target(), Some(1.));
        // A full mate in place of the masked one is not a motor.
        let Joint::RotationSpeed(mut link) = motor else {
            unreachable!()
        };
        link.mate.mask = [true; 6];
        let mut writer = Writer::new(*b"TEST");
        Joint::RotationSpeed(link).write(&mut writer).unwrap();
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
        assert_eq!(Joint::read(&mut reader, bodies), None);
    }

    #[test]
    fn checkpoint_refuses_a_nested_motor_record_without_recursion() {
        let system = world();
        // A motor record holds one masked mate record. A run of motor tags must be refused, not read as a chain of
        // nested motors (each level a stack frame).
        let mut writer = Writer::new(*b"TEST");
        for _ in 0..1_000_000 {
            writer.u8(15).unwrap();
        }
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
        assert_eq!(Joint::read(&mut reader, system.bodies()), None);
        // A full mate (tag 13) in place of the masked one is refused too.
        let mut motor = Joint::rotation_speed(1, 0, frame(), 1.5, 0.25, system.bodies()).unwrap();
        motor.advance_rotation_speed(0.5, system.bodies());
        let mut writer = Writer::new(*b"TEST");
        motor.write(&mut writer).unwrap();
        let mut bytes = writer.finish();
        let header = Writer::new(*b"TEST").finish().len() - 4;
        assert_eq!(bytes[header..header + 2], [15, 14]);
        bytes[header + 1] = 13;
        bytes.remove(header + 2);
        let crc = crate::archive::crc32(&bytes[..bytes.len() - 4]);
        let at = bytes.len() - 4;
        bytes[at..].copy_from_slice(&crc.to_le_bytes());
        let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
        assert_eq!(Joint::read(&mut reader, system.bodies()), None);
    }
}
