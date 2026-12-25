//! ChLinkLockPulley: a [LinkLock] with the X row only, whose markers sit on the upper tangent points of the belt.
use super::{LinkLock, LockBodyState, LockCoords, LockType};
use crate::{
    archive::{Reader, Writer},
    joints::{
        gear::unwrap,
        marker::{belt, Belt},
    },
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::{FRAC_PI_4, PI, TAU};

/// Count of values of [LinkLockPulley::save_internal_state].
const INTERNAL: usize = 32;

/// ChLinkLockPulley between body 1 and body 2: two pulleys on parallel shafts with an open belt. The row holds the belt
/// length, so the belt speeds of the two pulleys are equal; with [Self::set_enforce_phase] it also holds the phase of a
/// synchronous belt.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkLockPulley {
    link: LinkLock,
    radii: [f64; 2],
    phase: f64,
    enforce_phase: bool,
    rotations: [f64; 2],
    shafts: [Frame; 2],
    distance: f64,
    /// The upper segment, then the lower one: the ends on pulley 1 and on pulley 2.
    belt: [Vec3; 4],
    /// The imposed position of marker 1 in marker 2 of the last placement.
    hold: Option<Vec3>,
}

impl Default for LinkLockPulley {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkLockPulley {
    /// `ChLinkLockPulley()`: radii of 1 m, shafts at the body origins, no phase check.
    pub fn new() -> Self {
        let mut link = LinkLock::lock_lock();
        link.build_link_mask([true, false, false, false, false, false, false]);
        Self {
            link,
            radii: [1.; 2],
            phase: 0.,
            enforce_phase: false,
            rotations: [0.; 2],
            shafts: [Frame::IDENTITY; 2],
            distance: 0.,
            belt: [Vec3::ZERO; 4],
            hold: None,
        }
    }

    /// The lock joint that carries the rows.
    pub fn link(&self) -> &LinkLock {
        &self.link
    }

    /// The lock joint, for `Initialize`, the force and limit terms and [LinkLock::set_compiled_quirks]. With compiled
    /// quirks the belt length is not held: `ChLinkLockLock::UpdateTime` (ChLinkLock.cpp:2098) replaces the length that
    /// `ChLinkLockPulley::Update` imposed by the motion function X, zero, unless a limit is active.
    pub fn link_mut(&mut self) -> &mut LinkLock {
        &mut self.link
    }

    fn set_radius(&mut self, i: usize, radius: f64) -> bool {
        let ok = radius.is_finite() && radius > 0.;
        if ok {
            self.radii[i] = radius;
        }
        ok
    }

    /// `SetRadius1` in metres. False, unchanged, for a radius that is not positive and finite.
    pub fn set_radius1(&mut self, radius: f64) -> bool {
        self.set_radius(0, radius)
    }

    /// `SetRadius2` in metres; see [Self::set_radius1].
    pub fn set_radius2(&mut self, radius: f64) -> bool {
        self.set_radius(1, radius)
    }

    /// `GetRadius1`.
    pub fn radius1(&self) -> f64 {
        self.radii[0]
    }

    /// `GetRadius2`.
    pub fn radius2(&self) -> f64 {
        self.radii[1]
    }

    /// `GetTransmissionRatio`: radius 1 over radius 2.
    pub fn transmission_ratio(&self) -> f64 {
        self.radii[0] / self.radii[1]
    }

    /// `SetPhase` in radians. False, unchanged, for a value that is not finite.
    pub fn set_phase(&mut self, phase: f64) -> bool {
        if phase.is_finite() {
            self.phase = phase;
        }
        phase.is_finite()
    }

    /// `GetPhase`.
    pub fn phase(&self) -> f64 {
        self.phase
    }

    /// `SetEnforcePhase`: the imposed belt length takes a correction toward the phase, at most 45 degrees of pulley 1.
    pub fn set_enforce_phase(&mut self, on: bool) {
        self.enforce_phase = on;
    }

    /// `GetEnforcePhase`.
    pub fn enforce_phase(&self) -> bool {
        self.enforce_phase
    }

    /// `GetRotation1` and `GetRotation2`: the total rotations of the interaxis in the shaft axes, in radians.
    pub fn rotations(&self) -> [f64; 2] {
        self.rotations
    }

    /// `ResetRotations`.
    pub fn reset_rotations(&mut self) {
        self.rotations = [0.; 2];
    }

    /// `SetFrameShaft1` (`which` 0) and `SetFrameShaft2` (1): the shaft along Z in the axes of its body. False,
    /// unchanged, for an invalid frame or index.
    pub fn set_frame_shaft(&mut self, which: usize, frame: Frame) -> bool {
        set_shaft(&mut self.shafts, which, frame)
    }

    /// `GetFrameShaft1` and `GetFrameShaft2`.
    pub fn frame_shafts(&self) -> [Frame; 2] {
        self.shafts
    }

    /// `GetPosShaft1`, `GetPosShaft2` and, as the Z axes, `GetDirShaft1` and `GetDirShaft2`: the shafts in world axes.
    pub fn shafts_abs(&self, body1: &LockBodyState, body2: &LockBodyState) -> [Frame; 2] {
        shafts_abs(&self.shafts, body1, body2)
    }

    /// `GetBeltUpPos1` and `GetBeltUpPos2`: the upper segment in world axes.
    pub fn belt_up(&self) -> [Vec3; 2] {
        [self.belt[0], self.belt[1]]
    }

    /// `GetBeltBottomPos1` and `GetBeltBottomPos2`: the lower segment in world axes.
    pub fn belt_bottom(&self) -> [Vec3; 2] {
        [self.belt[2], self.belt[3]]
    }

    /// `GetShaftsDistance`, in metres.
    pub fn shafts_distance(&self) -> f64 {
        self.distance
    }

    /// `Update(time, flags)` at the body states. `visual_assets` is that flag of the C++ update, which a system sets at
    /// the end of a step: only then the markers move to the present belt. None, with the pulley unchanged, as
    /// [LinkLock::update], and for shafts closer than the difference of the radii, where no open belt exists.
    pub fn update(
        &mut self,
        time: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
        visual_assets: bool,
    ) -> Option<()> {
        if !body1.valid() || !body2.valid() {
            return None;
        }
        let mut next = self.clone();
        if visual_assets {
            next.place(body1, body2)?;
            impose(&mut next.link, next.hold?);
        }
        let hold = next.hold.filter(|_| !next.link.compiled_quirks);
        next.link.update_with(
            body1,
            body2,
            |l| {
                l.update_time(time)?;
                if let Some(pos) = hold {
                    impose(l, pos);
                }
                Some(())
            },
            LinkLock::update_forces,
        )?;
        *self = next;
        Some(())
    }

    /// Place the markers on the belt and measure the rotations.
    fn place(&mut self, body1: &LockBodyState, body2: &LockBodyState) -> Option<()> {
        let [s1, s2] = self.shafts_abs(body1, body2);
        let across = s2.position - s1.position;
        for (a, s) in self.rotations.iter_mut().zip([s1, s2]) {
            *a = unwrap(*a, s.rotation.conjugate().rotate(across));
        }
        let mut correction = 0.;
        if self.enforce_phase {
            let [a1, a2] = self.rotations;
            let mut delta = a1 - self.phase - a2 / self.transmission_ratio();
            if delta > PI {
                delta -= TAU;
            }
            correction = delta.clamp(-FRAC_PI_4, FRAC_PI_4) * self.radii[0];
        }
        let z1 = s1.rotation.rotate(Vec3::Z);
        let Belt {
            upper,
            lower,
            radial,
            distance,
        } = belt(s1.position, z1, s2.position, self.radii);
        let along = upper[1] - upper[0];
        let x = along.normalized();
        let z = x.cross(radial).normalized();
        let axes = Quat::from_axes(x, z.cross(x).normalized(), z);
        let local = |b: &LockBodyState, p: Vec3| Frame {
            position: b.rotation.conjugate().rotate(p - b.position),
            rotation: (b.rotation.conjugate() * axes).normalized(),
        };
        let markers = [local(body1, upper[0]), local(body2, upper[1])];
        let hold = Vec3::new(-(along.norm() + correction), 0., 0.);
        let points = [upper[0], upper[1], lower[0], lower[1], hold];
        if distance <= 0.
            || !points.iter().all(|p| p.is_finite())
            || !markers
                .iter()
                .all(|m| m.position.is_finite() && m.rotation.is_finite())
        {
            return None;
        }
        [self.link.marker1, self.link.marker2] = markers;
        self.belt = [upper[0], upper[1], lower[0], lower[1]];
        self.distance = distance;
        self.hold = Some(hold);
        Some(())
    }

    /// `SaveInternalState`, in the order of the C++ checkpoint: the rotations, the shaft distance, the belt points
    /// (upper 1 and 2, lower 1 and 2), the imposed position, then the position and rotation of markers 1 and 2.
    pub fn save_internal_state(&self) -> [f64; INTERNAL] {
        let mut v = [0.; INTERNAL];
        v[..3].copy_from_slice(&[self.rotations[0], self.rotations[1], self.distance]);
        for (i, p) in self
            .belt
            .iter()
            .chain([&self.link.state.delta_c.pos])
            .enumerate()
        {
            v[3 + 3 * i..6 + 3 * i].copy_from_slice(&[p.x, p.y, p.z]);
        }
        put_frames(&mut v[18..], &self.link.marker_frames());
        v
    }

    /// `LoadInternalState`: False, unchanged, for another length, a value that is not finite or a marker rotation that
    /// is not a unit quaternion.
    pub fn load_internal_state(&mut self, v: &[f64]) -> bool {
        if v.len() != INTERNAL || !v.iter().all(|x| x.is_finite()) {
            return false;
        }
        let Some([m1, m2]) = frames(&v[18..]) else {
            return false;
        };
        let vec = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
        self.rotations = [v[0], v[1]];
        self.distance = v[2];
        self.belt = std::array::from_fn(|i| vec(3 + 3 * i));
        self.hold = Some(vec(15));
        self.link.state.delta_c.pos = vec(15);
        (self.link.marker1, self.link.marker2) = (m1, m2);
        true
    }

    /// `ArchiveOut`: every setting, the internal state and the lock joint ([LinkLock::write_archive]).
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"PULY");
        let ok = (|| {
            for v in self.radii.iter().chain([&self.phase]) {
                w.f64(*v)?;
            }
            w.bool(self.enforce_phase)?;
            for f in self.shafts {
                write_frame(&mut w, f)?;
            }
            for v in self.save_internal_state() {
                w.f64(v)?;
            }
            w.bool(self.hold.is_some())?;
            w.vec3(self.hold.unwrap_or(Vec3::ZERO))?;
            w.bytes(&self.link.write_archive())
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// `ArchiveIn`: None for a damaged record or a value that a setter refuses.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"PULY")?;
        let mut p = Self::new();
        let ok = p.set_radius1(r.f64()?) && p.set_radius2(r.f64()?) && p.set_phase(r.f64()?);
        p.enforce_phase = r.bool()?;
        let shafts =
            p.set_frame_shaft(0, read_frame(&mut r)?) && p.set_frame_shaft(1, read_frame(&mut r)?);
        let mut state = [0.; INTERNAL];
        for v in &mut state {
            *v = r.f64()?;
        }
        let (held, hold) = (r.bool()?, r.vec3()?);
        p.link = LinkLock::read_archive(r.bytes()?)?;
        let loaded = p.load_internal_state(&state);
        p.hold = held.then_some(hold);
        (ok && shafts && loaded && r.done() && p.link.kind == LockType::Lock).then_some(p)
    }
}

/// Impose the relative position `pos` at rest, without a relative rotation.
pub(super) fn impose(link: &mut LinkLock, pos: Vec3) {
    link.state.delta_c = LockCoords {
        pos,
        rot: Quat::IDENTITY,
    };
    link.state.delta_c_dt = LockCoords::NULL;
    link.state.delta_c_dtdt = LockCoords::NULL;
}

pub(super) fn set_shaft(shafts: &mut [Frame; 2], which: usize, f: Frame) -> bool {
    let ok = which < 2
        && f.position.is_finite()
        && f.rotation.is_finite()
        && (f.rotation.norm() - 1.).abs() <= 1e-10;
    if ok {
        shafts[which] = f;
    }
    ok
}

pub(super) fn shafts_abs(
    shafts: &[Frame; 2],
    body1: &LockBodyState,
    body2: &LockBodyState,
) -> [Frame; 2] {
    let world = |b: &LockBodyState, f: Frame| Frame::new(b.position, b.rotation) * f;
    [world(body1, shafts[0]), world(body2, shafts[1])]
}

pub(super) fn put_frames(out: &mut [f64], frames: &[Frame]) {
    for (o, f) in out.as_chunks_mut::<7>().0.iter_mut().zip(frames) {
        let (p, q) = (f.position, f.rotation);
        *o = [p.x, p.y, p.z, q.w, q.x, q.y, q.z];
    }
}

/// Two frames of seven values, or None for a rotation that is not a unit quaternion.
pub(super) fn frames(v: &[f64]) -> Option<[Frame; 2]> {
    let frame = |v: &[f64]| {
        let rotation = Quat::new(v[3], v[4], v[5], v[6]);
        ((rotation.norm() - 1.).abs() <= 1e-10).then_some(Frame {
            position: Vec3::new(v[0], v[1], v[2]),
            rotation,
        })
    };
    Some([frame(&v[..7])?, frame(&v[7..14])?])
}

pub(super) fn write_frame(w: &mut Writer, f: Frame) -> Option<()> {
    w.vec3(f.position)?;
    w.quat(f.rotation)
}

pub(super) fn read_frame(r: &mut Reader) -> Option<Frame> {
    Some(Frame {
        position: r.vec3()?,
        rotation: r.quat()?,
    })
}
