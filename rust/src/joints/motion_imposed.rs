//! ChLinkMotionImposed. A moving frame M rides on frame 2 of body B with the
//! pose `(position(t), rotation(t))` given in frame 2 axes. Six rows hold
//! frame 1 of body A on M: three position rows and three rows on the vector
//! part of the relative quaternion. The row Jacobians and the rate terms are the
//! ones of ChLinkMotionImposed::Update and IntLoadConstraint_Ct.
//! C++ body 1 is A and C++ body 2 is B.
use super::{
    components,
    direct::{self, Row},
    pair, row, Joint,
};
use crate::{
    functions::Sample,
    math::{Frame, Quat, Vec3},
    position_law::PositionXYZ,
    rotation::AngleSequence,
    rotation_law::RotationAngles,
    shaft::MotorFunction,
    solver::Constraint,
};

/// Frame 1 in body A, frame 2 in body B and the six motion laws of
/// ChFunctionPositionXYZFunctions and ChFunctionRotationABCFunctions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionImposedLink {
    pub(super) a: usize,
    pub(super) b: usize,
    pub(super) p1: Vec3,
    pub(super) q1: Quat,
    pub(super) p2: Vec3,
    pub(super) q2: Quat,
    pub(super) position: [MotorFunction; 3],
    pub(super) angles: [MotorFunction; 3],
    pub(super) sequence: AngleSequence,
    /// Active rows in the order x, y, z, rx, ry, rz.
    pub(super) mask: [bool; 6],
}

impl MotionImposedLink {
    /// ChLinkMateGeneric::Initialize and ChMarker::ImposeAbsoluteTransform
    /// use the transpose of the cached body matrix. Roundoff in the gap is
    /// scaled by the inverse time step.
    pub(crate) fn set_marker_frame(&mut self, bodies: &[crate::physics::Body], frame: Frame) {
        use crate::{joints::lock::cross_q, mbd_matrix::Matrix, rotation::raw_quat_matrix};
        let local = |index: usize| {
            let b = &bodies[index];
            let p = Matrix(raw_quat_matrix(b.raw_quaternion().unwrap_or(b.orientation)))
                .transpose()
                * (frame.position - b.position);
            let q = cross_q(
                b.raw_quaternion().unwrap_or(b.orientation).conjugate(),
                frame.rotation,
            );
            (p, q)
        };
        (self.p1, self.q1) = local(self.a);
        (self.p2, self.q2) = local(self.b);
    }

    fn guide_markers(
        &self,
        bodies: &[crate::physics::Body],
        angle: Option<f64>,
    ) -> [(Vec3, Quat); 2] {
        use crate::{joints::lock::cross_q, mbd_matrix::Matrix, rotation::raw_quat_matrix};
        let world = |index: usize, point: Vec3, axis: Quat| {
            let b = &bodies[index];
            (
                b.position
                    + Matrix(raw_quat_matrix(b.raw_quaternion().unwrap_or(b.orientation))) * point,
                cross_q(b.raw_quaternion().unwrap_or(b.orientation), axis),
            )
        };
        let mut first = world(self.a, self.p1, self.q1);
        if let Some(angle) = angle {
            // ChLinkMotorRotationSpeed::Update rotates the world marker
            // before expressing the shadow frame relative to marker 2.
            first.1 = cross_q(first.1, Quat::from_axis_angle(Vec3::Z, angle).conjugate());
        }
        [first, world(self.b, self.p2, self.q2)]
    }

    /// ChLinkMateGeneric::Update for a motor guide. Use the
    /// marker matrices that generated the gap, including the local frame
    /// for Jr2 and the relative-quaternion projection for Jw1 and Jw2.
    pub(crate) fn guide_jacobians(
        &self,
        bodies: &[crate::physics::Body],
        rows: &mut [crate::physics::ConstraintRow],
        angle: Option<f64>,
    ) {
        use crate::{
            joints::lock::cross_q,
            mbd_matrix::{eigen_mul as mul, eigen_mul_packed as packet, star33, Matrix},
            rotation::raw_quat_matrix,
        };
        let a = &bodies[self.a];
        let b = &bodies[self.b];
        let [(p1, q1), (p2, q2)] = self.guide_markers(bodies, angle);
        let ra = Matrix(raw_quat_matrix(a.raw_quaternion().unwrap_or(a.orientation)));
        let rb = Matrix(raw_quat_matrix(b.raw_quaternion().unwrap_or(b.orientation)));
        let x = Matrix(raw_quat_matrix(q2)).transpose();
        let r1 = mul(packet(x, ra), star33(self.p1));
        let reach = rb.transpose() * (p1 - p2);
        let r2 = mul(
            Matrix(raw_quat_matrix(self.q2)).transpose(),
            star33(self.p2 + reach),
        );
        let residual = cross_q(q2.conjugate(), q1);
        let mut p = star33(residual.vector() * 0.5);
        for (i, row) in p.0.iter_mut().enumerate() {
            row[i] = residual.w * 0.5;
        }
        let proj = packet(p.transpose(), x);
        let w1 = mul(proj, ra);
        let w2 = mul(proj, rb);
        for (r, i) in rows.iter_mut().zip((0..6).filter(|&i| self.mask[i])) {
            let mut entries = r.jacobian.iter_mut();
            let mut write = |t: [f64; 3], w: [f64; 3]| {
                for ((_, v), x) in entries.by_ref().take(6).zip(t.into_iter().chain(w)) {
                    *v = x;
                }
            };
            if a.is_active() {
                if i < 3 {
                    write(x.0[i], r1.0[i].map(|x| -x));
                } else {
                    write([0.; 3], w1.0[i - 3]);
                }
            }
            if b.is_active() {
                if i < 3 {
                    write(x.0[i].map(|x| -x), r2.0[i]);
                } else {
                    write([0.; 3], w2.0[i - 3].map(|x| -x));
                }
            }
        }
    }

    /// ChLinkMotorLinearSpeed::Update subtracts the auxiliary state directly
    /// from the third mate coordinate, including during stabilization.
    pub(crate) fn guide_gaps(
        &self,
        bodies: &[crate::physics::Body],
        aux: f64,
        angle: Option<f64>,
    ) -> impl Iterator<Item = f64> {
        use crate::{joints::lock::cross_q, mbd_matrix::Matrix, rotation::raw_quat_matrix};
        let [(p1, q1), (p2, q2)] = self.guide_markers(bodies, angle);
        let dp = Matrix(raw_quat_matrix(q2)).transpose() * (p1 - p2);
        let dq = cross_q(q2.conjugate(), q1);
        [dp.x, dp.y, dp.z - aux, dq.x, dq.y, dq.z]
            .into_iter()
            .zip(self.mask)
            .filter_map(|(v, active)| active.then_some(v))
    }

    /// Translation rows of a stationary lock or a linear position motor.
    /// Both use unshifted markers. For the motor, pass the trial time
    /// to evaluate its imposed Z coordinate.
    pub(crate) fn marker_gaps(
        &self,
        bodies: &[crate::physics::Body],
        motor_time: Option<f64>,
        raw: bool,
    ) -> impl Iterator<Item = f64> {
        use crate::mbd_matrix::Matrix;
        let rotation = |q| Matrix(crate::rotation::raw_quat_matrix(q));
        let a = &bodies[self.a];
        let b = &bodies[self.b];
        let orientation = |body: &crate::physics::Body| {
            if raw {
                body.raw_quaternion().unwrap_or(body.orientation)
            } else {
                body.orientation
            }
        };
        let p1 = a.position + rotation(orientation(a)) * self.p1;
        let p2 = b.position + rotation(orientation(b)) * self.p2;
        let gap = if let Some(time) = motor_time {
            // ChLinkMotorLinearPosition::Update subtracts the prescribed
            // translation from the measured distance along frame 2's Z.
            let mut gap = rotation(b.orientation * self.q2).transpose() * (p1 - p2);
            gap.z -= sample(self.position[2], time)[0];
            gap
        } else {
            // ChLinkMarkers::UpdateRelMarkerCoords transforms the world
            // separation to body 2, then to the local marker axes.
            let local = rotation(orientation(b)).transpose() * (p1 - p2);
            rotation(self.q2).transpose() * local
        };
        [gap.x, gap.y, gap.z]
            .into_iter()
            .zip(self.mask)
            .filter_map(|(value, active)| active.then_some(value))
    }

    /// The fixed marker axes of a YAML mate at the projected pose.
    pub(crate) fn marker_axes(&self, bodies: &[crate::physics::Body]) -> Option<[Quat; 2]> {
        Some([
            bodies.get(self.a)?.orientation * self.q1,
            bodies.get(self.b)?.orientation * self.q2,
        ])
    }

    /// Recreate the marker reactions at the accepted pose, as ChSystem scatters
    /// the row multipliers after updating the moving frame, not at the solve pose.
    pub(crate) fn output_reactions(
        &self,
        bodies: &[crate::physics::Body],
        time: f64,
        multipliers: &[f64],
        legacy_arm: bool,
    ) -> Option<[crate::math::Wrench; 2]> {
        let poses = [bodies.get(self.a)?.frame(), bodies.get(self.b)?.frame()];
        let frames = [Frame::new(self.p1, self.q1), Frame::new(self.p2, self.q2)];
        let mut mate = super::MateLink::new(self.mask);
        // Only pre-#671 samples use the arm from the original second marker.
        mate.set_compiled_quirks(legacy_arm);
        if !mate.initialize_frames(poses, true, frames)
            || !mate.set_laws(super::MotionLaws {
                position: self.position,
                angles: self.angles,
                sequence: self.sequence,
            })
        {
            return None;
        }
        mate.update(time, poses)?;
        mate.int_state_scatter_reactions(multipliers)
            .then(|| [mate.reaction1(), mate.reaction2()])
    }

    pub(super) fn valid(&self) -> bool {
        self.p1.is_finite()
            && self.p2.is_finite()
            && [self.q1, self.q2]
                .iter()
                .all(|q| [q.w, q.x, q.y, q.z].iter().all(|v| v.is_finite()))
            && self
                .position
                .iter()
                .chain(&self.angles)
                .all(|law| law.sample(0.).is_some())
    }
}

/// Code of an angle sequence in checkpoints and in the Wasm interface.
pub(crate) fn sequence_code(sequence: AngleSequence) -> u8 {
    match sequence {
        AngleSequence::EulerZxz => 0,
        AngleSequence::CardanZxy => 1,
        AngleSequence::CardanZyx => 2,
        AngleSequence::CardanXyz => 3,
    }
}

pub(crate) fn sequence_from_code(code: u8) -> Option<AngleSequence> {
    Some(match code {
        0 => AngleSequence::EulerZxz,
        1 => AngleSequence::CardanZxy,
        2 => AngleSequence::CardanZyx,
        3 => AngleSequence::CardanXyz,
        _ => return None,
    })
}

impl Joint {
    /// ChLinkMotionImposed (C++ `Initialize(body1, body2, false, frame1, frame2)`).
    /// `frame_a` and `frame_b` are world frames, taken at the current poses. The
    /// frame M moves with `position` (metres, in frame 2 axes) and with the
    /// rotation of `angles` (radians) in the order `sequence`. Each law is a
    /// function of the simulation time at the start of the step. The default C++
    /// order is Cardan X-Y'-Z''. The Rust link evaluates the laws at the step
    /// start time, as C++ does.
    #[allow(clippy::too_many_arguments)]
    pub fn motion_imposed(
        a: usize,
        b: usize,
        frame_a: Frame,
        frame_b: Frame,
        position: [MotorFunction; 3],
        angles: [MotorFunction; 3],
        sequence: AngleSequence,
        bodies: &[crate::physics::Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let local = |body: &crate::physics::Body, f: Frame| {
            (
                body.point_to_local(f.position),
                body.frame().rotation.conjugate() * f.rotation,
            )
        };
        let ((p1, q1), (p2, q2)) = (local(first, frame_a), local(second, frame_b));
        let link = MotionImposedLink {
            a,
            b,
            p1,
            q1,
            p2,
            q2,
            position,
            angles,
            sequence,
            mask: [true; 6],
        };
        link.valid().then_some(Self::MotionImposed(link))
    }

    /// ChLinkMateGeneric: hold frame A on frame B in the rows of `mask`, in the
    /// order x, y, z, rx, ry, rz and in the axes of frame B. These are the rows
    /// of [Self::motion_imposed] at rest. Both frames are world frames at the
    /// current poses.
    pub fn mate(
        a: usize,
        b: usize,
        frame_a: Frame,
        frame_b: Frame,
        mask: [bool; 6],
        bodies: &[crate::physics::Body],
    ) -> Option<Self> {
        let rest = [MotorFunction::Constant(0.); 3];
        let sequence = AngleSequence::CardanXyz;
        let mut joint = Self::motion_imposed(a, b, frame_a, frame_b, rest, rest, sequence, bodies)?;
        if let Self::MotionImposed(link) = &mut joint {
            link.mask = mask;
        }
        Some(joint)
    }
}

impl Joint {
    /// `SetRotationFunction` of a link of [Self::motion_imposed], or `SetMotionAng1` to 3 of a ChLinkLockLock: other
    /// angle laws for the next step. False, unchanged, for another joint or an invalid law.
    pub fn set_imposed_angles(&mut self, angles: [MotorFunction; 3]) -> bool {
        let Self::MotionImposed(link) = self else {
            return false;
        };
        let next = MotionImposedLink { angles, ..*link };
        let valid = next.valid();
        if valid {
            *link = next;
        }
        valid
    }

    /// A mate without a row between two bodies: the place that a removed joint keeps in the joint list.
    pub(crate) fn detached(a: usize, b: usize) -> Self {
        let rest = [MotorFunction::Constant(0.); 3];
        Self::MotionImposed(MotionImposedLink {
            a,
            b,
            p1: Vec3::ZERO,
            q1: Quat::IDENTITY,
            p2: Vec3::ZERO,
            q2: Quat::IDENTITY,
            position: rest,
            angles: rest,
            sequence: AngleSequence::CardanXyz,
            mask: [false; 6],
        })
    }

    /// The rows of a mate or an imposed motion in the order x, y, z, rx, ry, rz; None for another joint.
    pub(crate) fn mate_mask(&self) -> Option<[bool; 6]> {
        match self {
            Self::MotionImposed(link) => Some(link.mask),
            _ => None,
        }
    }

    /// `ChLinkMateGeneric::SetConstrainedCoords` of a joint with [Self::mate_mask].
    pub(crate) fn set_mate_mask(&mut self, mask: [bool; 6]) {
        if let Self::MotionImposed(link) = self {
            link.mask = mask;
        }
    }

    pub(crate) fn is_detached(&self) -> bool {
        matches!(self, Self::MotionImposed(link) if link.mask == [false; 6])
    }
}

/// The laws of the motors along Z that ChLinkMotorLinearPosition and ChLinkMotorLinearSpeed impose. Each returns false,
/// changing nothing, for another joint or a value that is not finite.
impl Joint {
    /// The position in m along Z of [Self::motion_imposed], from the next step.
    pub(crate) fn set_z_position(&mut self, law: MotorFunction) -> bool {
        match self {
            Self::MotionImposed(link) if law.sample(0.).is_some() => {
                link.position[2] = law;
                true
            }
            _ => false,
        }
    }

    /// Go on along Z from the position imposed at `time` s with the speed `speed` in m/s: the sum of `speed * dt`
    /// that a ChLinkMotorLinearSpeed keeps.
    pub(crate) fn set_z_speed(&mut self, speed: f64, time: f64) -> bool {
        let Self::MotionImposed(link) = self else {
            return false;
        };
        let Some([value, _]) = link.position[2].sample(time) else {
            return false;
        };
        let law = MotorFunction::Ramp {
            intercept: value - speed * time,
            slope: speed,
        };
        self.set_z_position(law)
    }
}

fn sample(law: MotorFunction, t: f64) -> Sample {
    law.sample(t)
        .map_or([f64::NAN; 4], |[value, rate]| [value, rate, 0., 0.])
}

// The angle at `t` near the `start` of the step. A setpoint is a value and a rate at the start, and the rate of the
// rotation is the derivative of this function.
fn angle(law: MotorFunction, start: f64, t: f64) -> f64 {
    law.sample(t).map_or(f64::NAN, |[value, rate]| match law {
        MotorFunction::Setpoint(_) => value + rate * (t - start),
        _ => value,
    })
}

/// The frame M in frame 2 axes at `time`, and the rate terms of `IntLoadConstraint_Ct` in the order x, y, z, rx, ry, rz.
pub(super) fn motion(
    position: [MotorFunction; 3],
    angles: [MotorFunction; 3],
    sequence: AngleSequence,
    time: f64,
) -> Option<(Frame, [f64; 6])> {
    let [px, py, pz] = position;
    let [aa, ab, ac] = angles;
    let motion =
        PositionXYZ::new(|t| sample(px, t), |t| sample(py, t), |t| sample(pz, t)).evaluate(time)?;
    let law = RotationAngles::new(
        sequence,
        |t| angle(aa, time, t),
        |t| angle(ab, time, t),
        |t| angle(ac, time, t),
    );
    let rotation = law.orientation(time)?;
    let v = rotation.conjugate().rotate(-motion.velocity);
    let w = -law.evaluate(time)?.angular_velocity;
    let moving = Frame {
        position: motion.position,
        rotation,
    };
    Some((moving, [v.x, v.y, v.z, 0.5 * w.x, 0.5 * w.y, 0.5 * w.z]))
}

/// The rows of `ChLinkMotionImposed::Update` in the order x, y, z, rx, ry, rz: frame `f1` of the first body on the frame
/// `moving`, which is given in the axes of frame `f2` of the second body. With `moving` at the identity these are the rows
/// of ChLinkMateGeneric.
pub(super) fn mate_rows([f1, f2]: [Frame; 2], moving: Frame, [a, b]: [Frame; 2]) -> [Row; 6] {
    let (q_a, q_b, q_m) = (a.rotation, b.rotation, moving.rotation);
    // Frames in world axes: frame 1, frame 2 and the moving frame M.
    let w1_pos = a.position + q_a.rotate(f1.position);
    let w1_rot = q_a * f1.rotation;
    let w2_pos = b.position + q_b.rotate(f2.position);
    let w2_rot = q_b * f2.rotation;
    let m_pos = w2_pos + w2_rot.rotate(moving.position);
    let m_rot = w2_rot * q_m;
    let rel_pos = m_rot.conjugate().rotate(w1_pos - m_pos);
    let rel_rot = m_rot.conjugate() * w1_rot;
    // Frame M in body B axes, and frame 1 seen from body B.
    let m_in_b = f2.position + f2.rotation.rotate(moving.position);
    let reach = q_b.conjugate().rotate(w1_pos - m_pos);
    let imaginary = Vec3::new(rel_rot.x, rel_rot.y, rel_rot.z);
    let axis = |i: usize| [Vec3::X, Vec3::Y, Vec3::Z][i % 3];
    std::array::from_fn(|i| {
        let e = axis(i);
        if i < 3 {
            let u = m_rot.rotate(e);
            let u_a = q_a.conjugate().rotate(u);
            let u_b = q_b.conjugate().rotate(u);
            let c = [rel_pos.x, rel_pos.y, rel_pos.z][i];
            direct::row(
                c,
                u,
                -(u_a.cross(f1.position)),
                -u,
                u_b.cross(m_in_b + reach),
            )
        } else {
            // Row i of 0.5 * (e0 I + [v]x) rotated into body A axes.
            let s = (e * rel_rot.w + e.cross(imaginary)) * 0.5;
            let in_a = f1.rotation.rotate(s);
            let in_b = -(q_b.conjugate().rotate(q_a.rotate(in_a)));
            let c = [rel_rot.x, rel_rot.y, rel_rot.z][i - 3];
            direct::row(c, Vec3::ZERO, in_a, Vec3::ZERO, in_b)
        }
    })
}

/// The active rows in the order x, y, z, rx, ry, rz.
pub(super) fn append(
    link: MotionImposedLink,
    previous: &[crate::physics::Body],
    time: f64,
    dt: f64,
    speed: f64,
    split: bool,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    if !link.valid() {
        return Err(());
    }
    let (first, second) = pair(link.a, link.b, previous).ok_or(())?;
    let (moving, rates) = motion(link.position, link.angles, link.sequence, time).ok_or(())?;
    let frame = |position, rotation| Frame { position, rotation };
    let rows = mate_rows(
        [frame(link.p1, link.q1), frame(link.p2, link.q2)],
        moving,
        [first.frame(), second.frame()],
    );
    for (i, r) in rows.into_iter().enumerate() {
        if !link.mask[i] {
            continue;
        }
        let part = |k: usize| Vec3::new(r[k], r[k + 1], r[k + 2]);
        let mut jac = Vec::with_capacity(12);
        if i < 3 {
            jac.extend(row(link.a, part(1)));
        }
        jac.extend(components(6 * link.a + 3, part(4)));
        if i < 3 {
            jac.extend(row(link.b, part(7)));
        }
        jac.extend(components(6 * link.b + 3, part(10)));
        // rows() requests C alone at full recovery speed and Ct alone
        // at zero. The ordinary velocity solve still needs both terms.
        let rate = if split && speed > 0. { 0. } else { rates[i] };
        let bias = (r[0] / dt).clamp(-speed, speed) + rate;
        if !bias.is_finite() {
            return Err(());
        }
        constraints.push(Constraint::bilateral(jac, bias));
    }
    Ok(())
}
