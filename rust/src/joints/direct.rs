//! ChLinkRevolute, ChLinkRevoluteSpherical, ChLinkRevoluteTranslational and ChLinkUniversal as standalone joints: the
//! classes of ChLink that hold rows of their own. The rows of the joint classes of a system come from the same functions.

use super::{rev_sph::connector_rows, rev_trans::slider_rows, universal::levers};
use crate::{
    archive::{Reader, Writer},
    math::{Frame, Quat, Vec3, Wrench},
};

/// The violation, then the Jacobian: translation and rotation of body 1, translation and rotation of body 2. The
/// translations are in world axes, the rotations in the axes of the body.
pub(super) type Row = [f64; 13];

/// The class of a [DirectLink].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirectType {
    /// ChLinkRevolute: X, Y and Z of the point, then `x1 · z2` and `y1 · z2`.
    Revolute,
    /// ChLinkRevoluteSpherical: the distance, then the axis of body 1 across the connector.
    RevoluteSpherical,
    /// ChLinkRevoluteTranslational: `z1 · x2`, `z1 · y2`, then the connector along `z1` and the distance along `x2`.
    RevoluteTranslational,
    /// ChLinkUniversal: X, Y and Z of the point, then `x1 · y2`.
    Universal,
}

impl DirectType {
    fn joins_points(self) -> bool {
        matches!(self, Self::RevoluteSpherical | Self::RevoluteTranslational)
    }

    fn rows(self) -> usize {
        match self {
            Self::Revolute => 5,
            Self::RevoluteSpherical => 2,
            Self::RevoluteTranslational | Self::Universal => 4,
        }
    }
}

/// The points and directions of [DirectLink::from_points], as arguments of the C++ `Initialize`. A revolute-spherical
/// joint reads no guides. The directions need not be unit vectors, and a joint that starts with a violation keeps it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DirectPoints {
    /// The points on body 1 and body 2.
    pub points: [Vec3; 2],
    /// `dir1` or `dirZ1`: the revolute axis on body 1.
    pub axis: Vec3,
    /// `dirX2` and `dirY2` on body 2.
    pub guides: [Vec3; 2],
    /// The imposed distance; None for that of the initial points (`auto_distance`).
    pub distance: Option<f64>,
}

/// One of the four joints between body 1 and body 2, evaluated at the frames that [Self::update] receives.
#[derive(Clone, Debug, PartialEq)]
pub struct DirectLink {
    kind: DirectType,
    // The link frames of a revolute or universal joint; the points of the others, with the identity.
    frames: [Frame; 2],
    axis: Vec3,
    guides: [Vec3; 2],
    distance: f64,
    disabled: bool,
    compiled: bool,
    bodies: [Frame; 2],
    rows: Vec<Row>,
    multipliers: Vec<f64>,
    // On body 1 in link frame 1 for a joint of points, else on body 2 in link frame 2.
    reaction: Wrench,
}

pub(super) fn unit_frame(f: Frame) -> bool {
    f.position.is_finite() && f.rotation.is_finite() && (f.rotation.norm() - 1.).abs() <= 1e-10
}

fn direction(v: Vec3) -> Option<Vec3> {
    (v.is_finite() && v.norm() >= f64::MIN_POSITIVE).then(|| v.normalized())
}

pub(super) fn local_frame(body: Frame, f: Frame) -> Frame {
    Frame {
        position: body.inverse_transform_point(f.position),
        rotation: (body.rotation.conjugate() * f.rotation).normalized(),
    }
}

/// `ChMatrix33(x, y, z).GetQuaternion()`: not a unit quaternion for axes that are not orthonormal.
fn matrix_quaternion(x: Vec3, y: Vec3, z: Vec3) -> Quat {
    let trace = x.x + y.y + z.z;
    let q = Quat::from_axes(x, y, z);
    // One component is half the square root below, and the others have the ratios of `q`.
    let half = |d: f64| 0.5 * (d + 1.).sqrt();
    let scale = if trace >= 0. {
        half(trace) / q.w
    } else if x.x >= y.y && x.x >= z.z {
        half(x.x - y.y - z.z) / q.x
    } else if y.y >= z.z {
        half(y.y - z.z - x.x) / q.y
    } else {
        half(z.z - x.x - y.y) / q.z
    };
    Quat::new(q.w * scale, q.x * scale, q.y * scale, q.z * scale)
}

/// The columns of `ChMatrix33::SetFromQuaternion`, a rotation only for a unit quaternion.
fn columns(q: Quat) -> [Vec3; 3] {
    let Quat { w, x, y, z } = q;
    let d = |a: f64, b: f64| (a * a + b * b) * 2. - 1.;
    [
        Vec3::new(d(w, x), 2. * (x * y + w * z), 2. * (x * z - w * y)),
        Vec3::new(2. * (x * y - w * z), d(w, y), 2. * (y * z + w * x)),
        Vec3::new(2. * (x * z + w * y), 2. * (y * z - w * x), d(w, z)),
    ]
}

/// The opposite of the wrench `w` in frame `from`, in frame `to`: how ChLink moves a reaction to the other body.
pub(super) fn opposite(w: Wrench, from: Frame, to: Frame) -> Wrench {
    let ([fx, fy, fz], [tx, ty, tz]) = (columns(from.rotation), columns(to.rotation));
    let out = |v: Vec3| -(fx * v.x + fy * v.y + fz * v.z);
    let into = |v: Vec3| Vec3::new(tx.dot(v), ty.dot(v), tz.dot(v));
    let force = out(w.force);
    let local = into(force);
    Wrench {
        force: local,
        torque: into(-to.position).cross(local) + into(from.position.cross(force) + out(w.torque)),
    }
}

impl super::Joint {
    /// Rebuild the two connector frames from the current pose. Unlike a lock joint,
    /// neither end stores a fixed marker rotation in its body.
    pub(crate) fn connector_reactions(
        &self,
        bodies: &[crate::physics::Body],
        multipliers: &[f64],
    ) -> Option<[Wrench; 2]> {
        let (kind, points, axis, guides, distance) = match *self {
            Self::RevoluteSpherical {
                local_a,
                local_b,
                axis_a,
                length,
                ..
            } => (
                DirectType::RevoluteSpherical,
                [local_a, local_b],
                axis_a,
                [Vec3::X, Vec3::Y],
                length,
            ),
            Self::RevoluteTranslational {
                p1,
                p2,
                z1,
                x2,
                y2,
                distance,
                ..
            } => (
                DirectType::RevoluteTranslational,
                [p1, p2],
                z1,
                [x2, y2],
                distance,
            ),
            _ => return None,
        };
        let [a, b] = self.bodies();
        let poses = [bodies.get(a)?.frame(), bodies.get(b)?.frame()];
        let frames = points.map(|point| Frame::new(point, Quat::IDENTITY));
        let mut link = DirectLink::new(kind, poses, frames, axis, guides, distance)?;
        link.int_state_scatter_reactions(multipliers)
            .then(|| [link.reaction1(), link.reaction2()])
    }
}

impl DirectLink {
    /// `Initialize(body1, body2, frame)` of a revolute or universal joint and `Initialize(body1, body2, csys, distance)`
    /// of the others, for a frame in world axes: the axis is Z (X and Y are the two axes of a universal joint), and the
    /// point on body 2 lies `distance` along X. None for a frame that is not finite or whose rotation is not a unit
    /// quaternion, for a distance that is not finite, and for a revolute-spherical joint without a connector.
    pub fn from_frame(
        kind: DirectType,
        bodies: [Frame; 2],
        frame: Frame,
        distance: f64,
    ) -> Option<Self> {
        if !kind.joins_points() {
            return Self::from_frames(kind, bodies, false, [frame; 2]);
        }
        if !unit_frame(frame) || !distance.is_finite() {
            return None;
        }
        let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| frame.rotation.rotate(v));
        let points = DirectPoints {
            points: [frame.position, frame.position + x * distance],
            axis: z,
            guides: [x, y],
            distance: Some(distance),
        };
        Self::from_points(kind, bodies, false, points)
    }

    /// `Initialize(body1, body2, local, frame1, frame2)` of a revolute or universal joint; the frames are on the bodies
    /// when `local`, else in world axes. None for another joint or an invalid frame.
    pub fn from_frames(
        kind: DirectType,
        bodies: [Frame; 2],
        local: bool,
        frames: [Frame; 2],
    ) -> Option<Self> {
        if kind.joins_points() || !frames.iter().chain(&bodies).all(|&f| unit_frame(f)) {
            return None;
        }
        let frames = if local {
            frames
        } else {
            [
                local_frame(bodies[0], frames[0]),
                local_frame(bodies[1], frames[1]),
            ]
        };
        Self::new(kind, bodies, frames, Vec3::Z, [Vec3::X, Vec3::Y], 0.)
    }

    /// `Initialize(body1, body2, local, ...)` with the points and directions of a revolute-spherical or
    /// revolute-translational joint, on the bodies when `local`, else in world axes. None for another joint, a value
    /// that is not finite, a direction of length zero, or a revolute-spherical joint without a connector.
    pub fn from_points(
        kind: DirectType,
        bodies: [Frame; 2],
        local: bool,
        p: DirectPoints,
    ) -> Option<Self> {
        if !kind.joins_points()
            || !bodies.iter().all(|&f| unit_frame(f))
            || !p.points.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let [b1, b2] = bodies;
        let into = |b: Frame, v: Vec3| {
            if local {
                v
            } else {
                b.rotation.conjugate().rotate(v)
            }
        };
        let axis = into(b1, direction(p.axis)?);
        let guides = if kind == DirectType::RevoluteTranslational {
            [
                into(b2, direction(p.guides[0])?),
                into(b2, direction(p.guides[1])?),
            ]
        } else {
            [Vec3::X, Vec3::Y]
        };
        let points = if local {
            p.points
        } else {
            [
                b1.inverse_transform_point(p.points[0]),
                b2.inverse_transform_point(p.points[1]),
            ]
        };
        let frames = points.map(|position| Frame {
            position,
            rotation: Quat::IDENTITY,
        });
        let mut link = Self::new(kind, bodies, frames, axis, guides, p.distance.unwrap_or(0.))?;
        if p.distance.is_none() {
            link.distance = link.current_distance();
            link.update(bodies)?;
        }
        Some(link)
    }

    fn new(
        kind: DirectType,
        bodies: [Frame; 2],
        frames: [Frame; 2],
        axis: Vec3,
        guides: [Vec3; 2],
        distance: f64,
    ) -> Option<Self> {
        let mut link = Self {
            kind,
            frames,
            axis,
            guides,
            distance,
            disabled: false,
            compiled: false,
            bodies,
            rows: Vec::new(),
            multipliers: vec![0.; kind.rows()],
            reaction: Wrench::default(),
        };
        link.update(bodies)?;
        Some(link)
    }

    /// The class of the joint.
    pub fn kind(&self) -> DirectType {
        self.kind
    }

    /// Whether the joint does what the compiled classes do against their documentation: the second row of a
    /// revolute-spherical joint takes a wrong rotation of body 1 (ChLinkRevoluteSpherical.cpp, `Update`), the reactions of
    /// a revolute-translational joint are zero (before #729), `IntLoadResidual_CqL` of these two joints
    /// gives their loads also when disabled, and a link frame made of axes that a violated joint does not hold
    /// perpendicular has no unit quaternion.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled
    }

    /// See [Self::compiled_quirks]. The rows change at the next [Self::update].
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled = on;
    }

    /// `IsDisabled`.
    pub fn is_disabled(&self) -> bool {
        self.disabled
    }

    /// `SetDisabled`: a disabled joint has no solver terms and keeps its last reactions.
    pub fn set_disabled(&mut self, disabled: bool) {
        self.disabled = disabled;
    }

    /// `Update` at the frames of the bodies: the violations and Jacobians. None, with the joint unchanged, for a frame
    /// that is not valid, a result that is not finite or a revolute-spherical joint whose points coincide.
    pub fn update(&mut self, bodies: [Frame; 2]) -> Option<()> {
        if !bodies.iter().all(|&f| unit_frame(f)) {
            return None;
        }
        let points = self.frames.map(|f| f.position);
        let rows: Vec<Row> = match self.kind {
            DirectType::RevoluteSpherical => {
                connector_rows(points, self.axis, self.distance, bodies, self.compiled)?.to_vec()
            }
            DirectType::RevoluteTranslational => {
                let [x2, y2] = self.guides;
                slider_rows(points, [self.axis, x2, y2], self.distance, bodies)
                    .into_iter()
                    .map(|(c, n, turn1, turn2)| {
                        let n = n.unwrap_or(Vec3::ZERO);
                        row(c, -n, turn1, n, turn2)
                    })
                    .collect()
            }
            DirectType::Revolute | DirectType::Universal => self.frame_rows(bodies),
        };
        if !rows.iter().flatten().all(|v| v.is_finite()) {
            return None;
        }
        self.rows = rows;
        self.bodies = bodies;
        Some(())
    }

    /// The point rows, then the product of an axis of frame 1 and an axis of frame 2.
    fn frame_rows(&self, bodies: [Frame; 2]) -> Vec<Row> {
        let turns = bodies.map(|b| b.rotation);
        let [f1, f2] = [bodies[0] * self.frames[0], bodies[1] * self.frames[1]];
        let arms = [0, 1].map(|i| turns[i].rotate(self.frames[i].position));
        let gap = f2.position - f1.position;
        let (axes1, axis2) = self.axes();
        let mut rows = Vec::with_capacity(5);
        for n in [Vec3::X, Vec3::Y, Vec3::Z] {
            let turn = |i: usize| turns[i].conjugate().rotate(arms[i].cross(n));
            rows.push(row(gap.dot(n), -n, -turn(0), n, turn(1)));
        }
        let a2 = f2.rotation.rotate(axis2);
        for &axis in axes1 {
            let a1 = f1.rotation.rotate(axis);
            let [turn1, turn2] = levers([a1, a2], turns);
            rows.push(row(a1.dot(a2), Vec3::ZERO, turn1, Vec3::ZERO, turn2));
        }
        rows
    }

    /// The axes of frame 1 and of frame 2 whose products are the last rows of a revolute or universal joint.
    fn axes(&self) -> (&'static [Vec3], Vec3) {
        match self.kind {
            DirectType::Universal => (&[Vec3::X], Vec3::Y),
            _ => (&[Vec3::X, Vec3::Y], Vec3::Z),
        }
    }

    /// `GetNumConstraintsBilateral`: 5, 2, 4 or 4 rows, also when disabled.
    pub fn num_constraints_bilateral(&self) -> usize {
        self.kind.rows()
    }

    /// `GetNumAffectedCoords`: the velocities of two bodies.
    pub fn num_affected_coords(&self) -> usize {
        12
    }

    /// `GetConstraintViolation`: C of each row, in m, or without a unit for a product of axes.
    pub fn constraint_violation(&self) -> Vec<f64> {
        self.rows.iter().map(|r| r[0]).collect()
    }

    /// The Jacobian of each row: the translation of body 1 in world axes, its rotation in its own axes, then body 2.
    pub fn jacobians(&self) -> Vec<[f64; 12]> {
        self.rows
            .iter()
            .map(|r| std::array::from_fn(|i| r[1 + i]))
            .collect()
    }

    /// `GetPoint1Rel` and `GetPoint2Rel`, or the origins of the link frames.
    pub fn points_rel(&self) -> [Vec3; 2] {
        self.frames.map(|f| f.position)
    }

    /// `GetPoint1Abs` and `GetPoint2Abs`, or the origins of the link frames, in world axes.
    pub fn points_abs(&self) -> [Vec3; 2] {
        [0, 1].map(|i| self.bodies[i].transform_point(self.frames[i].position))
    }

    /// `GetDir1Rel` of a revolute-spherical joint, the axis Z1 of a revolute-translational one, and for the others the
    /// Z axis of frame 1, in the axes of body 1.
    pub fn axis_rel(&self) -> Vec3 {
        if self.kind.joins_points() {
            self.axis
        } else {
            self.frames[0].rotation.rotate(Vec3::Z)
        }
    }

    /// `GetDir1Abs` or `GetDirZ1Abs`: [Self::axis_rel] in world axes.
    pub fn axis_abs(&self) -> Vec3 {
        self.bodies[0].rotation.rotate(self.axis_rel())
    }

    /// `GetDirX2Abs` and `GetDirY2Abs`; for the other joints the X and Y axes of frame 2.
    pub fn guides_abs(&self) -> [Vec3; 2] {
        if self.kind == DirectType::RevoluteTranslational {
            self.guides.map(|g| self.bodies[1].rotation.rotate(g))
        } else {
            let q = self.frames_abs()[1].rotation;
            [q.rotate(Vec3::X), q.rotate(Vec3::Y)]
        }
    }

    /// `GetImposedDistance`, in m; zero for a revolute or universal joint.
    pub fn imposed_distance(&self) -> f64 {
        self.distance
    }

    /// `GetCurrentDistance`: between the points, or for a revolute-translational joint along X2; the gap of the frames for
    /// a revolute or universal joint.
    pub fn current_distance(&self) -> f64 {
        let [p1, p2] = self.points_abs();
        if self.kind == DirectType::RevoluteTranslational {
            (p2 - p1).dot(self.guides_abs()[0])
        } else {
            (p2 - p1).norm()
        }
    }

    /// `GetFrame1Rel` and `GetFrame2Rel`. The frames of a joint of points follow both bodies: X along the connector (or the
    /// guide X2) and Z along the revolute axis.
    pub fn frames_rel(&self) -> [Frame; 2] {
        let [b1, b2] = self.bodies;
        let axes = match self.kind {
            DirectType::Revolute | DirectType::Universal => return self.frames,
            DirectType::RevoluteSpherical => {
                let [p1, p2] = self.points_abs();
                let (x, z) = ((p2 - p1).normalized(), self.axis_abs());
                [x, z.cross(x), z]
            }
            DirectType::RevoluteTranslational => {
                let [x, y] = self.guides_abs();
                [x, y, self.axis_abs()]
            }
        };
        let frame = |b: Frame, i: usize| {
            let [x, y, z] = axes.map(|v| b.rotation.conjugate().rotate(v));
            let rotation = if self.compiled {
                matrix_quaternion(x, y, z)
            } else {
                Quat::from_axes(x, y, z)
            };
            Frame {
                position: self.frames[i].position,
                rotation,
            }
        };
        [frame(b1, 0), frame(b2, 1)]
    }

    /// `GetFrame1Abs` and `GetFrame2Abs`: [Self::frames_rel] in world axes.
    pub fn frames_abs(&self) -> [Frame; 2] {
        let rel = self.frames_rel();
        [0, 1].map(|i| Frame {
            position: self.bodies[i].transform_point(rel[i].position),
            rotation: self.bodies[i].rotation * rel[i].rotation,
        })
    }

    /// `GetVisualModelFrame`: link frame 1 in world axes.
    pub fn visual_model_frame(&self) -> Frame {
        self.frames_abs()[0]
    }

    /// `GetReaction1`: force and torque on body 1 in link frame 1, from the last [Self::int_state_scatter_reactions].
    pub fn reaction1(&self) -> Wrench {
        if self.kind.joins_points() {
            self.reaction
        } else {
            let [f1, f2] = self.frames_abs();
            opposite(self.reaction, f2, f1)
        }
    }

    /// `GetReaction2`: force and torque on body 2 in link frame 2; see [Self::reaction1].
    pub fn reaction2(&self) -> Wrench {
        if self.kind.joins_points() {
            let [f1, f2] = self.frames_abs();
            opposite(self.reaction, f1, f2)
        } else {
            self.reaction
        }
    }

    /// `IntStateGatherReactions`: the multipliers of the rows, empty when disabled.
    pub fn int_state_gather_reactions(&self) -> &[f64] {
        if self.disabled {
            &[]
        } else {
            &self.multipliers
        }
    }

    /// `IntStateScatterReactions`: take the multipliers of the rows (N or N·m) and compute the reactions at the last
    /// update. A disabled joint keeps its values. False, unchanged, for another count or a value that is not finite.
    pub fn int_state_scatter_reactions(&mut self, l: &[f64]) -> bool {
        if l.len() != self.rows.len() || !l.iter().all(|v| v.is_finite()) {
            return false;
        }
        if self.disabled {
            return true;
        }
        let reaction = self.wrench(l);
        let ok = reaction.force.is_finite() && reaction.torque.is_finite();
        if ok {
            self.multipliers = l.to_vec();
            self.reaction = reaction;
        }
        ok
    }

    fn wrench(&self, l: &[f64]) -> Wrench {
        match self.kind {
            DirectType::Revolute | DirectType::Universal => {
                let into = self.frames_abs()[1].rotation.conjugate();
                let q1 = self.frames_abs()[0].rotation;
                let (axes1, axis2) = self.axes();
                let couple = axes1
                    .iter()
                    .zip(&l[3..])
                    .fold(Vec3::ZERO, |s, (&a, &l)| s + q1.rotate(a) * l);
                Wrench {
                    force: into.rotate(Vec3::new(l[0], l[1], l[2])),
                    torque: axis2.cross(into.rotate(couple)),
                }
            }
            DirectType::RevoluteSpherical => Wrench {
                force: Vec3::new(-l[0], 0., -l[1]),
                torque: Vec3::new(0., self.current_distance() * l[1], 0.),
            },
            DirectType::RevoluteTranslational if self.compiled => Wrench::default(),
            DirectType::RevoluteTranslational => {
                // The load of the rows on body 1, moved from its center to the point on it.
                let (mut force, mut turn) = (Vec3::ZERO, Vec3::ZERO);
                for (r, &l) in self.rows.iter().zip(l) {
                    force += Vec3::new(r[1], r[2], r[3]) * l;
                    turn += Vec3::new(r[4], r[5], r[6]) * l;
                }
                let q = self.bodies[0].rotation;
                let into = self.frames_abs()[0].rotation.conjugate();
                let arm = q.rotate(self.frames[0].position);
                Wrench {
                    force: into.rotate(force),
                    torque: into.rotate(q.rotate(turn) - arm.cross(force)),
                }
            }
        }
    }

    /// `IntLoadConstraint_C`: c · C of each row, within ±`recovery_clamp` when `do_clamp`. Empty when disabled.
    pub fn int_load_constraint_c(&self, c: f64, do_clamp: bool, recovery_clamp: f64) -> Vec<f64> {
        if self.disabled {
            return Vec::new();
        }
        let limit = |v: f64| v.max(-recovery_clamp).min(recovery_clamp);
        self.rows
            .iter()
            .map(|r| if do_clamp { limit(c * r[0]) } else { c * r[0] })
            .collect()
    }

    /// `IntLoadResidual_CqL`: c · Cqᵀ · L for body 1 and body 2 (force in world axes, torque in body axes). Zero when
    /// disabled, except as [Self::compiled_quirks] says; None for another count of multipliers.
    pub fn int_load_residual_cql(&self, l: &[f64], c: f64) -> Option<[[f64; 6]; 2]> {
        if l.len() != self.rows.len() {
            return None;
        }
        let mut out = [[0.; 6]; 2];
        if !self.disabled || (self.compiled && self.kind.joins_points()) {
            for (r, l) in self.rows.iter().zip(l) {
                for (i, v) in r[1..].iter().enumerate() {
                    out[i / 6][i % 6] += v * l * c;
                }
            }
        }
        Some(out)
    }

    /// `ArchiveOut`, with the frames of the last update and the multipliers, which the C++ archive leaves out.
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"DIRL");
        let ok = (|| {
            w.u8(self.kind as u8)?;
            for f in self.frames.iter().chain(&self.bodies) {
                w.vec3(f.position)?;
                w.quat(f.rotation)?;
            }
            for v in [self.axis, self.guides[0], self.guides[1]] {
                w.vec3(v)?;
            }
            w.f64(self.distance)?;
            w.bool(self.disabled)?;
            w.bool(self.compiled)?;
            for &v in &self.multipliers {
                w.f64(v)?;
            }
            w.vec3(self.reaction.force)?;
            w.vec3(self.reaction.torque)
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// `ArchiveIn`: None for a damaged record or a joint that the constructors refuse.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"DIRL")?;
        let kind = match r.u8()? {
            0 => DirectType::Revolute,
            1 => DirectType::RevoluteSpherical,
            2 => DirectType::RevoluteTranslational,
            3 => DirectType::Universal,
            _ => return None,
        };
        let mut frame = || {
            let f = Frame {
                position: r.vec3()?,
                rotation: r.quat()?,
            };
            unit_frame(f).then_some(f)
        };
        let (frames, bodies) = ([frame()?, frame()?], [frame()?, frame()?]);
        let mut unit = || r.vec3().filter(|v| (v.norm() - 1.).abs() <= 1e-10);
        let (axis, guides) = (unit()?, [unit()?, unit()?]);
        let mut link = Self::new(kind, bodies, frames, axis, guides, r.f64()?)?;
        link.disabled = r.bool()?;
        link.compiled = r.bool()?;
        for v in &mut link.multipliers {
            *v = r.f64()?;
        }
        link.reaction = Wrench {
            force: r.vec3()?,
            torque: r.vec3()?,
        };
        link.update(bodies)?;
        r.done().then_some(link)
    }
}

pub(super) fn row(c: f64, move1: Vec3, turn1: Vec3, move2: Vec3, turn2: Vec3) -> Row {
    let mut out = [c; 13];
    for (i, v) in [move1, turn1, move2, turn2].into_iter().enumerate() {
        out[1 + 3 * i..4 + 3 * i].copy_from_slice(&[v.x, v.y, v.z]);
    }
    out
}
