//! ChLinkMateGeneric with its revolute form ChLinkMateRevolute, and ChLinkMotionImposed, as standalone joints. The rows of
//! the mates of a system come from the same function.

use super::{
    direct::{local_frame, opposite, unit_frame, Row},
    motion_imposed::{mate_rows, motion},
    sequence_code, sequence_from_code,
};
use crate::{
    archive::{Reader, Writer},
    basis::Basis3,
    math::{Frame, Quat, Vec3, Wrench},
    rotation::AngleSequence,
    shaft::MotorFunction,
};

/// The turn between the axes of a flipped mate.
const HALF_TURN_Y: Quat = Quat::new(0., 0., 1., 0.);

/// The laws of a ChLinkMotionImposed: the position of frame 1 in the axes of frame 2 (ChFunctionPositionXYZFunctions,
/// m) and its rotation (ChFunctionRotationABCFunctions, rad).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionLaws {
    pub position: [MotorFunction; 3],
    pub angles: [MotorFunction; 3],
    pub sequence: AngleSequence,
}

/// The laws of `ChLinkMotionImposed()`: no motion, and angles in the order X, Y', Z''.
impl Default for MotionLaws {
    fn default() -> Self {
        Self {
            position: [MotorFunction::Constant(0.); 3],
            angles: [MotorFunction::Constant(0.); 3],
            sequence: AngleSequence::CardanXyz,
        }
    }
}

impl MotionLaws {
    fn evaluate(&self, time: f64) -> Option<(Frame, [f64; 6])> {
        let (moving, rate) = motion(self.position, self.angles, self.sequence, time)?;
        let ok = moving.position.is_finite()
            && moving.rotation.is_finite()
            && rate.iter().all(|v| v.is_finite());
        ok.then_some((moving, rate))
    }
}

/// A mate between frame 1 of body 1 and frame 2 of body 2, evaluated at the frames that [Self::update] receives.
#[derive(Clone, Debug, PartialEq)]
pub struct MateLink {
    mask: [bool; 6],
    frames: [Frame; 2],
    flipped: bool,
    laws: Option<MotionLaws>,
    disabled: bool,
    stiff: bool,
    compiled: bool,
    bodies: [Frame; 2],
    time: f64,
    // The frame M in the axes of frame 2: the identity without laws.
    moving: Frame,
    rate: [f64; 6],
    // The active rows, in the order of the mask.
    rows: Vec<Row>,
    // The opposite of the multipliers, zero in a free row.
    gamma: [f64; 6],
}

fn pair3(v: [f64; 6]) -> (Vec3, Vec3) {
    (Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], v[4], v[5]))
}

impl MateLink {
    /// `ChLinkMateGeneric(x, y, z, rx, ry, rz)`: the constrained movements of frame 1 with respect to frame 2, with both
    /// frames and both bodies at the identity.
    pub fn new(mask: [bool; 6]) -> Self {
        let mut link = Self {
            mask,
            frames: [Frame::IDENTITY; 2],
            flipped: false,
            laws: None,
            disabled: false,
            stiff: false,
            compiled: false,
            bodies: [Frame::IDENTITY; 2],
            time: 0.,
            moving: Frame::IDENTITY,
            rate: [0.; 6],
            rows: Vec::new(),
            gamma: [0.; 6],
        };
        link.refresh();
        link
    }

    /// `ChLinkMateRevolute()`: only the rotation about Z is free.
    pub fn revolute() -> Self {
        Self::new([true, true, true, true, true, false])
    }

    /// `ChLinkMateFix()`: every movement is held.
    pub fn fix() -> Self {
        Self::new([true; 6])
    }

    /// `ChLinkMotionImposed()` with `SetPositionFunction` and `SetRotationFunction`. None for a law that is not finite at
    /// time zero.
    pub fn motion_imposed(laws: MotionLaws) -> Option<Self> {
        let mut link = Self::new([true; 6]);
        link.set_laws(laws).then_some(link)
    }

    /// `SetPositionFunction` and `SetRotationFunction`; they act from the next [Self::update]. False, unchanged, for a
    /// law that is not finite at the time of the last update.
    pub fn set_laws(&mut self, laws: MotionLaws) -> bool {
        let ok = laws.evaluate(self.time).is_some();
        if ok {
            self.laws = Some(laws);
        }
        ok
    }

    /// `GetPositionFunction` and `GetRotationFunction`; None for a mate that imposes no motion.
    pub fn laws(&self) -> Option<MotionLaws> {
        self.laws
    }

    /// Whether the joint does what the compiled classes do against their documentation: the stiffness of a mate mixes the
    /// axes of a turned body 2 (ChLinkMate.cpp, `LoadKRMMatrices`), and the reaction torque of an imposed motion is taken
    /// about the origin of frame 2 instead of that of the frame M in which it is given (`IntStateScatterReactions`), and
    /// the forms of `Initialize` with frames lose the choice of `SetFlipped`, though `IsFlipped` stays true.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled
    }

    /// See [Self::compiled_quirks].
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled = on;
    }

    /// `IsConstrainedX` to `IsConstrainedRz`.
    pub fn constrained_coords(&self) -> [bool; 6] {
        self.mask
    }

    /// `SetConstrainedCoords`: the multipliers restart from zero.
    pub fn set_constrained_coords(&mut self, mask: [bool; 6]) {
        self.mask = mask;
        self.gamma = [0.; 6];
        self.refresh();
    }

    /// `IsDisabled`.
    pub fn is_disabled(&self) -> bool {
        self.disabled
    }

    /// `SetDisabled`: a disabled mate has no rows.
    pub fn set_disabled(&mut self, disabled: bool) {
        self.disabled = disabled;
    }

    /// `IsFlipped`.
    pub fn is_flipped(&self) -> bool {
        self.flipped
    }

    /// `SetFlipped`: turn frame 1 by half a turn about its Y axis when the value changes, so that the Z axes of the two
    /// frames point in opposite directions. Both forms of `Initialize` keep the choice.
    pub fn set_flipped(&mut self, flipped: bool) {
        if flipped != self.flipped {
            self.frames[0].rotation = self.frames[0].rotation * HALF_TURN_Y;
            self.flipped = flipped;
            self.refresh();
        }
    }

    /// `Initialize(body1, body2, pos_are_relative, frame1, frame2)`, with `Initialize(body1, body2, absframe)` for two
    /// equal world frames. A flipped mate turns frame 1 by half a turn about its Y axis, unless it has
    /// [Self::compiled_quirks]. False, unchanged, for a frame that is not finite or not a rotation.
    pub fn initialize_frames(
        &mut self,
        bodies: [Frame; 2],
        relative: bool,
        mut frames: [Frame; 2],
    ) -> bool {
        if self.flipped && !self.compiled {
            frames[0].rotation = frames[0].rotation * HALF_TURN_Y;
        }
        self.place(bodies, relative, frames)
    }

    fn place(&mut self, bodies: [Frame; 2], relative: bool, frames: [Frame; 2]) -> bool {
        if !bodies.iter().chain(&frames).all(|&f| unit_frame(f)) {
            return false;
        }
        let mut next = self.clone();
        if relative {
            next.frames = frames;
        } else {
            next.frames = [0, 1].map(|i| local_frame(bodies[i], frames[i]));
        }
        next.bodies = bodies;
        next.gamma = [0.; 6];
        next.refresh();
        let ok = next.rows.iter().flatten().all(|v| v.is_finite());
        if ok {
            *self = next;
        }
        ok
    }

    /// `Initialize(body1, body2, pos_are_relative, point1, point2, dir1, dir2)`: the Z axes of the frames lie along the
    /// directions, against `dir1` when flipped. False, unchanged, for a point or direction that makes no frame.
    pub fn initialize_points(
        &mut self,
        bodies: [Frame; 2],
        relative: bool,
        points: [Vec3; 2],
        [dir1, dir2]: [Vec3; 2],
    ) -> bool {
        if !bodies.iter().all(|&f| unit_frame(f)) {
            return false;
        }
        let directions = [if self.flipped { -dir1 } else { dir1 }, dir2];
        let frame = |i: usize| {
            let (b, p, d) = (bodies[i], points[i], directions[i]);
            let (position, z) = if relative {
                (p, d)
            } else {
                (
                    b.inverse_transform_point(p),
                    b.rotation.conjugate().rotate(d),
                )
            };
            Some(Frame {
                position,
                rotation: Basis3::from_axis_z(z, None)?.quaternion(),
            })
        };
        let (Some(f1), Some(f2)) = (frame(0), frame(1)) else {
            return false;
        };
        self.place(bodies, true, [f1, f2])
    }

    fn refresh(&mut self) {
        let rows = mate_rows(self.frames, self.moving, self.bodies);
        self.rows = (0..6).filter(|&i| self.mask[i]).map(|i| rows[i]).collect();
    }

    /// `Update(time)` at the frames of the bodies. None, with the joint unchanged, for a frame that is not valid or a
    /// law or row that is not finite.
    pub fn update(&mut self, time: f64, bodies: [Frame; 2]) -> Option<()> {
        if !time.is_finite() || !bodies.iter().all(|&f| unit_frame(f)) {
            return None;
        }
        let mut next = self.clone();
        if let Some(laws) = self.laws {
            (next.moving, next.rate) = laws.evaluate(time)?;
        }
        next.time = time;
        next.bodies = bodies;
        next.refresh();
        let ok = next.rows.iter().flatten().all(|v| v.is_finite());
        ok.then(|| *self = next)
    }

    /// [Self::update] with frame 1 at `frame1` on its body.
    pub(super) fn update_with_frame1(
        &mut self,
        time: f64,
        bodies: [Frame; 2],
        frame1: Frame,
    ) -> Option<()> {
        let mut next = self.clone();
        next.frames[0] = frame1;
        next.update(time, bodies)?;
        *self = next;
        Some(())
    }

    /// Set the violation of constrained movement `row`, until the next update. None, unchanged, without that row.
    pub(super) fn set_violation(&mut self, row: usize, violation: f64) -> Option<()> {
        self.rows.get_mut(row).filter(|_| violation.is_finite())?[0] = violation;
        Some(())
    }

    /// `GetFrameM2`: the moving frame in the axes of frame 2, as last updated; the identity for a mate.
    pub fn frame_m2(&self) -> Frame {
        self.moving
    }

    /// `GetFrame1Rel` and `GetFrame2Rel`; for an imposed motion the second is the moving frame in the axes of body 2.
    pub fn frames_rel(&self) -> [Frame; 2] {
        [self.frames[0], self.frames[1] * self.moving]
    }

    /// `GetFrame1Abs` and `GetFrame2Abs`: [Self::frames_rel] in world axes.
    pub fn frames_abs(&self) -> [Frame; 2] {
        let [f1, f2] = self.frames_rel();
        [self.bodies[0] * f1, self.bodies[1] * f2]
    }

    /// `GetVisualModelFrame`: frame 2 in world axes, without the imposed motion.
    pub fn visual_model_frame(&self) -> Frame {
        self.bodies[1] * self.frames[1]
    }

    fn active(&self) -> &[Row] {
        if self.disabled {
            &[]
        } else {
            &self.rows
        }
    }

    /// `GetNumConstraints`: the constrained movements, none when disabled.
    pub fn num_constraints(&self) -> usize {
        self.active().len()
    }

    /// `GetConstraintViolation`: the position of frame 1 in the axes of frame 2 (m), then the vector part of the relative
    /// quaternion, for the constrained movements.
    pub fn constraint_violation(&self) -> Vec<f64> {
        self.rows.iter().map(|r| r[0]).collect()
    }

    /// The Jacobian of each active row: the translation of body 1 in world axes, its rotation in its own axes, then body 2.
    pub fn jacobians(&self) -> Vec<[f64; 12]> {
        self.active()
            .iter()
            .map(|r| std::array::from_fn(|i| r[1 + i]))
            .collect()
    }

    /// `IntStateGatherReactions`: the multipliers of the active rows.
    pub fn int_state_gather_reactions(&self) -> Vec<f64> {
        let on = |&i: &usize| self.mask[i] && !self.disabled;
        (0..6).filter(on).map(|i| -self.gamma[i]).collect()
    }

    /// `IntStateScatterReactions`: take the multipliers of the active rows (N, and twice the torque in N·m). A disabled
    /// mate has no reactions. False, unchanged, for another count or a value that is not finite.
    pub fn int_state_scatter_reactions(&mut self, l: &[f64]) -> bool {
        if l.len() != self.num_constraints() || !l.iter().all(|v| v.is_finite()) {
            return false;
        }
        self.gamma = [0.; 6];
        let on = (0..6).filter(|&i| self.mask[i]);
        for (i, l) in on.zip(l) {
            self.gamma[i] = -l;
        }
        true
    }

    /// The relative rotation of frame 1 in the axes of the second link frame.
    fn relative(&self) -> Quat {
        let [f1, f2] = self.frames_abs();
        f2.rotation.conjugate() * f1.rotation
    }

    /// `P γm`: the torque of the rotation rows in the axes of the second link frame.
    fn couple(&self) -> Vec3 {
        let (q, (_, m)) = (self.relative(), pair3(self.gamma));
        (m * q.w + Vec3::new(q.x, q.y, q.z).cross(m)) * 0.5
    }

    /// `GetReaction2`: force and torque on body 2 in the second link frame, at the last update.
    pub fn reaction2(&self) -> Wrench {
        let (force, _) = pair3(self.gamma);
        let [f1, f2] = self.frames_abs();
        // The compiled class measures the arm from frame 2, in the axes of frame 2.
        let from = if self.compiled {
            self.visual_model_frame()
        } else {
            f2
        };
        let arm = from
            .rotation
            .conjugate()
            .rotate(f1.position - from.position);
        Wrench {
            force,
            torque: arm.cross(force) + self.couple(),
        }
    }

    /// `GetReaction1`: force and torque on body 1 in link frame 1.
    pub fn reaction1(&self) -> Wrench {
        let [f1, f2] = self.frames_abs();
        opposite(self.reaction2(), f2, f1)
    }

    /// `IntLoadConstraint_C`: c · C of each active row, within ±`recovery_clamp` when `do_clamp`.
    pub fn int_load_constraint_c(&self, c: f64, do_clamp: bool, recovery_clamp: f64) -> Vec<f64> {
        let limit = |v: f64| v.max(-recovery_clamp).min(recovery_clamp);
        self.active()
            .iter()
            .map(|r| if do_clamp { limit(c * r[0]) } else { c * r[0] })
            .collect()
    }

    /// `IntLoadConstraint_Ct`: c times the rate of each active row that the laws impose, zero for a mate.
    pub fn int_load_constraint_ct(&self, c: f64) -> Vec<f64> {
        let on = |&i: &usize| self.mask[i] && !self.disabled;
        (0..6).filter(on).map(|i| c * self.rate[i]).collect()
    }

    /// `IntLoadResidual_CqL`: c · Cqᵀ · L for body 1 and body 2 (force in world axes, torque in body axes). None for
    /// another count of multipliers.
    pub fn int_load_residual_cql(&self, l: &[f64], c: f64) -> Option<[[f64; 6]; 2]> {
        if l.len() != self.num_constraints() {
            return None;
        }
        let mut out = [[0.; 6]; 2];
        for (r, l) in self.active().iter().zip(l) {
            for (i, v) in r[1..].iter().enumerate() {
                out[i / 6][i % 6] += v * l * c;
            }
        }
        Some(out)
    }

    /// `SetUseTangentStiffness`: whether [Self::load_krm] has a matrix.
    pub fn set_use_tangent_stiffness(&mut self, on: bool) {
        self.stiff = on;
    }

    /// Whether [Self::load_krm] has a matrix.
    pub fn use_tangent_stiffness(&self) -> bool {
        self.stiff
    }

    /// `LoadKRMMatrices`: `kfactor` times the derivative of −Cqᵀ L with respect to the coordinates of the bodies
    /// (translation in world axes, rotation in body axes) at the last multipliers. None without
    /// [Self::set_use_tangent_stiffness], when disabled and for a result that is not finite. A mate has no damping and
    /// no mass.
    pub fn load_krm(&self, kfactor: f64) -> Option<[[f64; 12]; 12]> {
        if !self.stiff || self.disabled {
            return None;
        }
        let [q1, q2] = self.bodies.map(|b| b.rotation);
        let [f1, f2] = self.frames_abs();
        let [r1, r2] = self.frames_rel().map(|f| f.position);
        let (gf, gm) = pair3(self.gamma);
        let (force, torque) = (f2.rotation.rotate(gf), f2.rotation.rotate(self.couple()));
        let rel = self.relative();
        let v = Vec3::new(rel.x, rel.y, rel.z);
        let reach = r2 + q2.conjugate().rotate(f1.position - f2.position);
        // The compiled mate leaves out the turn into the axes of body 2 and turns the argument out of them instead.
        let skew = |d: Vec3| {
            if self.compiled && self.laws.is_none() {
                force.cross(q2.rotate(d))
            } else {
                q2.conjugate().rotate(force.cross(d))
            }
        };
        let mut out = [[0.; 12]; 12];
        for j in 0..12 {
            let e = [Vec3::X, Vec3::Y, Vec3::Z][j % 3];
            // The turn of both bodies in world axes, and the change of the torque with the relative turn.
            let (w1, w2) = match j / 3 {
                1 => (q1.rotate(e), Vec3::ZERO),
                3 => (Vec3::ZERO, q2.rotate(e)),
                _ => (Vec3::ZERO, Vec3::ZERO),
            };
            let d = f1.rotation.conjugate().rotate(w1 - w2);
            let g = (gm * v.dot(d) + gm.cross(d * rel.w + v.cross(d))) * -0.25;
            let turn = f2.rotation.rotate(g);
            let pull = force.cross(w2);
            let into1 = |v: Vec3| q1.conjugate().rotate(v);
            let first = r1.cross(into1(force.cross(w1 - w2))) + into1(torque.cross(w1 - w2) + turn);
            let second = match j / 3 {
                0 => skew(e),
                1 => -skew(q1.rotate(r1.cross(e))),
                2 => -skew(e),
                _ => skew(q2.rotate(reach.cross(e))),
            } - q2.conjugate().rotate(turn);
            for (i, v) in [-pull, first, pull, second].into_iter().enumerate() {
                for (k, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                    out[3 * i + k][j] = x * kfactor;
                }
            }
        }
        out.iter().flatten().all(|x| x.is_finite()).then_some(out)
    }

    /// `ArchiveOut`, with the state of the last update and the multipliers, which the C++ archive leaves out.
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"MATE");
        let ok = self.write(&mut w);
        debug_assert!(ok.is_some());
        w.finish()
    }

    fn write(&self, w: &mut Writer) -> Option<()> {
        for &on in &self.mask {
            w.bool(on)?;
        }
        for v in [self.flipped, self.disabled, self.stiff, self.compiled] {
            w.bool(v)?;
        }
        for f in self.frames.iter().chain(&self.bodies) {
            w.vec3(f.position)?;
            w.quat(f.rotation)?;
        }
        w.f64(self.time)?;
        for &v in &self.gamma {
            w.f64(v)?;
        }
        w.bool(self.laws.is_some())?;
        if let Some(laws) = self.laws {
            w.u8(sequence_code(laws.sequence))?;
            for law in laws.position.iter().chain(&laws.angles) {
                let (kind, values) = law.packed();
                w.u8(kind)?;
                for v in values {
                    w.f64(v)?;
                }
            }
        }
        Some(())
    }

    /// `ArchiveIn`: None for a damaged record or a joint that the setters refuse.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"MATE")?;
        let mut on = [false; 10];
        for v in &mut on {
            *v = r.bool()?;
        }
        let mut link = Self::new([on[0], on[1], on[2], on[3], on[4], on[5]]);
        let mut frame = || {
            let f = Frame {
                position: r.vec3()?,
                rotation: r.quat()?,
            };
            unit_frame(f).then_some(f)
        };
        link.frames = [frame()?, frame()?];
        let bodies = [frame()?, frame()?];
        let time = r.f64()?;
        for v in &mut link.gamma {
            *v = r.f64()?;
        }
        if r.bool()? {
            let sequence = sequence_from_code(r.u8()?)?;
            let mut law = || {
                let kind = r.u8()?;
                let values = [r.f64()?, r.f64()?, r.f64()?, r.f64()?];
                MotorFunction::unpack(kind, values)
            };
            link.laws = Some(MotionLaws {
                position: [law()?, law()?, law()?],
                angles: [law()?, law()?, law()?],
                sequence,
            });
        }
        [link.flipped, link.disabled, link.stiff, link.compiled] = [on[6], on[7], on[8], on[9]];
        link.update(time, bodies)?;
        r.done().then_some(link)
    }
}
