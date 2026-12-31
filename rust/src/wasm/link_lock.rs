//! ChLinkLock, ChLinkMarkers and ChLinkLockLock: one standalone [LinkLock] and its two body states in the Wasm
//! instance. Arrays go in through the shared f64 buffer (`mesh_values`) and come back through `output_buffer`.

use super::{
    geometry::{index, DATA},
    links::{force_modulate, force_set, limit_modulate, limit_set, modulation, publish},
};
use crate::{
    joints::{
        BushingType, LinkBushing, LinkLock, LinkLockBrake, LinkLockClearance, LinkLockGear,
        LinkLockPulley, LinkLockScrew, LockBodyState, LockCoords, LockForceDof, LockLimitDof,
        LockType, RotRepresentation,
    },
    loads::Modulation,
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;

/// Values of one body state: position, rotation (scalar first), velocity, local angular velocity, acceleration and
/// local angular acceleration.
pub(super) const BODY_VALUES: usize = 19;
/// Values of one marker frame: position, then rotation.
pub(super) const FRAME_VALUES: usize = 7;

thread_local! {
    /// The standalone ChLinkBushing; it takes the body states of the lock joint (`link_lock_bodies`).
    static BUSHING: RefCell<LinkBushing> = RefCell::new(LinkBushing::new(BushingType::Mount));
    pub(super) static LOCK: RefCell<(AnyLock, [LockBodyState; 2])> = RefCell::new((
        AnyLock::Plain(LinkLock::with_type(LockType::Free)),
        [LockBodyState::at_rest(Frame::IDENTITY); 2],
    ));
}

/// The standalone lock joint: a plain one, or one with a law (`link_law_create`), whose exports are in `link_lock_law`.
/// The exports of this file work on the lock joint inside each of them.
#[derive(Clone)]
#[allow(clippy::large_enum_variant)]
pub(super) enum AnyLock {
    Plain(LinkLock),
    Pulley(LinkLockPulley),
    Gear(LinkLockGear),
    Clearance(LinkLockClearance),
    Brake(LinkLockBrake),
    Screw(LinkLockScrew),
}

impl std::ops::Deref for AnyLock {
    type Target = LinkLock;
    fn deref(&self) -> &LinkLock {
        match self {
            Self::Plain(l) => l,
            Self::Pulley(l) => l.link(),
            Self::Gear(l) => l.link(),
            Self::Clearance(l) => l.link(),
            Self::Brake(l) => l.link(),
            Self::Screw(l) => l.link(),
        }
    }
}

impl std::ops::DerefMut for AnyLock {
    fn deref_mut(&mut self) -> &mut LinkLock {
        match self {
            Self::Plain(l) => l,
            Self::Pulley(l) => l.link_mut(),
            Self::Gear(l) => l.link_mut(),
            Self::Clearance(l) => l.link_mut(),
            Self::Brake(l) => l.link_mut(),
            Self::Screw(l) => l.link_mut(),
        }
    }
}

impl AnyLock {
    /// `Update(time, flags)`; only a pulley and a gear read the flag VISUAL_ASSETS.
    pub(super) fn update_at(
        &mut self,
        time: f64,
        [b1, b2]: &[LockBodyState; 2],
        visual_assets: bool,
    ) -> Option<()> {
        match self {
            Self::Plain(l) => l.update(time, b1, b2),
            Self::Pulley(l) => l.update(time, b1, b2, visual_assets),
            Self::Gear(l) => l.update(time, b1, b2, visual_assets),
            Self::Clearance(l) => l.update(time, b1, b2),
            Self::Brake(l) => l.update(time, b1, b2),
            Self::Screw(l) => l.update(time, b1, b2),
        }
    }

    fn archive(&self) -> Vec<u8> {
        match self {
            Self::Plain(l) => l.write_archive(),
            Self::Pulley(l) => l.write_archive(),
            Self::Gear(l) => l.write_archive(),
            Self::Clearance(l) => l.write_archive(),
            Self::Brake(l) => l.write_archive(),
            Self::Screw(l) => l.write_archive(),
        }
    }

    /// The joint of an archive of the same class.
    fn restored(&self, bytes: &[u8]) -> Option<Self> {
        Some(match self {
            Self::Plain(_) => Self::Plain(LinkLock::read_archive(bytes)?),
            Self::Pulley(_) => Self::Pulley(LinkLockPulley::read_archive(bytes)?),
            Self::Gear(_) => Self::Gear(LinkLockGear::read_archive(bytes)?),
            Self::Clearance(_) => Self::Clearance(LinkLockClearance::read_archive(bytes)?),
            Self::Brake(_) => Self::Brake(LinkLockBrake::read_archive(bytes)?),
            Self::Screw(_) => Self::Screw(LinkLockScrew::read_archive(bytes)?),
        })
    }
}

pub(super) fn input(len: usize) -> Option<Vec<f64>> {
    DATA.with_borrow(|d| (d.len() == len && d.iter().all(|v| v.is_finite())).then(|| d.clone()))
}

pub(super) fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

pub(super) fn body(v: &[f64]) -> LockBodyState {
    LockBodyState {
        position: vec3(&v[0..3]),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
        velocity: vec3(&v[7..10]),
        angular_velocity: vec3(&v[10..13]),
        acceleration: vec3(&v[13..16]),
        angular_acceleration: vec3(&v[16..19]),
    }
}

pub(super) fn frame(v: &[f64]) -> Option<Frame> {
    let q = Quat::new(v[3], v[4], v[5], v[6]);
    ((q.norm() - 1.).abs() <= 1e-10).then(|| Frame {
        position: vec3(&v[0..3]),
        rotation: q,
    })
}

fn force_dof(i: f64) -> Option<LockForceDof> {
    use LockForceDof::*;
    [D, Rp, X, Y, Z, Rx, Ry, Rz].get(index(i)?).copied()
}

fn limit_dof(i: f64) -> Option<LockLimitDof> {
    use LockLimitDof::*;
    [X, Y, Z, Rx, Ry, Rz, Rp, D].get(index(i)?).copied()
}

/// Replace the joint by a new ChLinkLock of the C++ type value `kind` (`ChLinkLock::Type`), or by a ChLinkLockLock
/// with `motion` (then `kind` must be 0, LOCK). The body states are kept. False, unchanged, for another value.
#[no_mangle]
pub extern "C" fn link_lock_create(kind: f64, motion: bool) -> bool {
    let Some(kind) = index(kind).and_then(|k| LockType::from_code(u32::try_from(k).ok()?)) else {
        return false;
    };
    if motion && kind != LockType::Lock {
        return false;
    }
    LOCK.with_borrow_mut(|(link, _)| {
        *link = AnyLock::Plain(if motion {
            LinkLock::lock_lock()
        } else {
            LinkLock::with_type(kind)
        });
    });
    true
}

/// Take the two body states (19 values each, body 1 first) from the shared buffer. False, unchanged, for another
/// length, a non-finite value or a rotation that is not a unit quaternion.
#[no_mangle]
pub extern "C" fn link_lock_bodies() -> bool {
    let Some(v) = input(2 * BODY_VALUES) else {
        return false;
    };
    let pair = [body(&v[..BODY_VALUES]), body(&v[BODY_VALUES..])];
    if pair.iter().any(|b| (b.rotation.norm() - 1.).abs() > 1e-10) {
        return false;
    }
    LOCK.with_borrow_mut(|(_, bodies)| *bodies = pair);
    true
}

/// `Initialize(body1, body2, relative, frame1, frame2)` with the two frames (7 values each) from the shared buffer.
#[no_mangle]
pub extern "C" fn link_lock_initialize(relative: bool) -> bool {
    let Some(v) = input(2 * FRAME_VALUES) else {
        return false;
    };
    let (Some(f1), Some(f2)) = (frame(&v[..7]), frame(&v[7..])) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, [b1, b2])| link.initialize_frames(b1, b2, relative, f1, f2))
}

/// One setter of the force term of degree of freedom `dof` (0 D, 1 Rp, 2 X, 3 Y, 4 Z, 5 Rx, 6 Ry, 7 Rz); the fields
/// of `link_force_set`. The term is made on first use, as `ForceX` and the others make it.
#[no_mangle]
pub extern "C" fn link_lock_force(dof: f64, field: f64, value: f64) -> bool {
    let Some(dof) = force_dof(dof) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| {
        let mut f = link.force(dof).copied().unwrap_or_default();
        force_set(&mut f, field, value) && {
            *link.force_mut(dof) = f;
            true
        }
    })
}

/// A modulation of the force term of `dof`; the targets and kinds of `link_force_modulation`.
#[no_mangle]
pub extern "C" fn link_lock_force_modulation(
    dof: f64,
    target: f64,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> bool {
    let Some(dof) = force_dof(dof) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| {
        let mut f = link.force(dof).copied().unwrap_or_default();
        force_modulate(&mut f, target, modulation(kind, a, b, c, d)) && {
            *link.force_mut(dof) = f;
            true
        }
    })
}

/// One setter of the limit of degree of freedom `dof` (0 X, 1 Y, 2 Z, 3 Rx, 4 Ry, 5 Rz, 6 Rp, 7 D); the operations of
/// `link_limit_set`. The limit is made on first use, as `LimitX` and the others make it.
#[no_mangle]
pub extern "C" fn link_lock_limit(dof: f64, op: f64, value: f64) -> bool {
    let Some(dof) = limit_dof(dof) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| {
        let mut l = link.limit(dof).copied().unwrap_or_default();
        limit_set(&mut l, op, value) && {
            *link.limit_mut(dof) = l;
            true
        }
    })
}

/// A modulation of the limit of `dof`; the targets of `link_limit_modulation`.
#[no_mangle]
pub extern "C" fn link_lock_limit_modulation(
    dof: f64,
    target: f64,
    kind: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> bool {
    let Some(dof) = limit_dof(dof) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| {
        let mut l = link.limit(dof).copied().unwrap_or_default();
        limit_modulate(&mut l, target, modulation(kind, a, b, c, d)) && {
            *link.limit_mut(dof) = l;
            true
        }
    })
}

/// A motion function of a ChLinkLockLock: `which` 0 X, 1 Y, 2 Z, 3 angle 1, 4 angle 2, 5 angle 3; the kinds of
/// `link_force_modulation`.
#[no_mangle]
pub extern "C" fn link_lock_motion(which: f64, kind: f64, a: f64, b: f64, c: f64, d: f64) -> bool {
    let Some(f) = modulation(kind, a, b, c, d) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| match index(which) {
        Some(0) => link.set_motion_x(f),
        Some(1) => link.set_motion_y(f),
        Some(2) => link.set_motion_z(f),
        Some(3) => link.set_motion_ang1(f),
        Some(4) => link.set_motion_ang2(f),
        Some(5) => link.set_motion_ang3(f),
        _ => false,
    })
}

/// `SetMotionAxis` (a unit axis).
#[no_mangle]
pub extern "C" fn link_lock_motion_axis(x: f64, y: f64, z: f64) -> bool {
    LOCK.with_borrow_mut(|(link, _)| link.set_motion_axis(Vec3::new(x, y, z)))
}

/// `SetRotationRepresentation` with the C++ enum value `code`; see `LinkLock::set_rotation_representation`.
#[no_mangle]
pub extern "C" fn link_lock_representation(code: f64, compiled_quirks: bool) -> bool {
    let Some(rep) = index(code).and_then(|i| RotRepresentation::ALL.get(i).copied()) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| link.set_rotation_representation(rep, compiled_quirks))
}

/// The rest length of the distance force, in metres.
#[no_mangle]
pub extern "C" fn link_lock_rest_length(length: f64) -> bool {
    LOCK.with_borrow_mut(|(link, _)| link.set_rest_length(length))
}

/// Operations: 0 `SetDisabled(flag)`, 1 `SetBroken(flag)`, 2 `Lock(flag)` of the subclass at the stored body states,
/// 3 `ChangeType` to the C++ type value `value`, 4 `BuildLink` with the lock mask of bits x..e3 of `value` (bit 0 x),
/// 5 the compiled quirks (`LinkLock::set_compiled_quirks(flag)`).
#[no_mangle]
pub extern "C" fn link_lock_op(op: f64, flag: bool, value: f64) -> bool {
    LOCK.with_borrow_mut(|(link, [b1, b2])| match index(op) {
        Some(0) => {
            match link {
                AnyLock::Brake(brake) => brake.set_disabled(flag),
                link => link.set_disabled(flag),
            }
            true
        }
        Some(1) => {
            link.set_broken(flag);
            true
        }
        Some(2) => link.lock(flag, b1, b2),
        Some(3) => match index(value).and_then(|k| LockType::from_code(u32::try_from(k).ok()?)) {
            Some(kind) => {
                link.change_type(kind);
                true
            }
            None => false,
        },
        Some(4) => match index(value).filter(|&b| b < 128) {
            Some(bits) => {
                link.build_link_mask(std::array::from_fn(|i| bits >> i & 1 == 1));
                true
            }
            None => false,
        },
        Some(5) => {
            link.set_compiled_quirks(flag);
            true
        }
        _ => false,
    })
}

/// `Update(time)` at the stored body states. False, unchanged, for a non-finite time or result.
#[no_mangle]
pub extern "C" fn link_lock_update(time: f64) -> bool {
    LOCK.with_borrow_mut(|(link, bodies)| link.update_at(time, bodies, true).is_some())
}

fn coords(c: &LockCoords) -> [f64; 7] {
    [
        c.pos.x, c.pos.y, c.pos.z, c.rot.w, c.rot.x, c.rot.y, c.rot.z,
    ]
}

/// Writes the counts (constraints, bilateral, unilateral), relM, relM_dt, relM_dtdt (7 each), the relative angle,
/// axis (3), angle-axis (3), angular speed (3) and acceleration (3), distance and its rate, accumulated force (3) and
/// torque (3), marker 2 in body 2 (7), relC, relC_dt, relC_dtdt (7 each), then the type value, the representation
/// value (-1 without motion), disabled, broken, the lock modes of the seven rows (1 lock, 0 free), the visual model frame
/// (marker 2 in world axes at the stored pose of body 2, 7) and the compiled quirks flag: 92 values.
#[no_mangle]
pub extern "C" fn link_lock_state() -> usize {
    LOCK.with_borrow(|(link, [_, b2])| {
        let s = link.lock_state();
        let mut v = vec![
            link.num_constraints() as f64,
            link.num_constraints_bilateral() as f64,
            link.num_constraints_unilateral() as f64,
        ];
        for c in [&s.rel_m, &s.rel_m_dt, &s.rel_m_dtdt] {
            v.extend(coords(c));
        }
        v.push(s.rel_angle);
        for u in [s.rel_axis, s.rel_rotaxis, s.rel_wvel, s.rel_wacc] {
            v.extend([u.x, u.y, u.z]);
        }
        v.extend([s.dist, s.dist_dt]);
        for u in [s.c_force, s.c_torque] {
            v.extend([u.x, u.y, u.z]);
        }
        let m2 = link.marker_frames()[1];
        v.extend(coords(&LockCoords {
            pos: m2.position,
            rot: m2.rotation,
        }));
        for c in [&s.rel_c, &s.rel_c_dt, &s.rel_c_dtdt] {
            v.extend(coords(c));
        }
        v.push(f64::from(link.lock_type().code()));
        v.push(link.motion_representation().map_or(-1., |r| {
            RotRepresentation::ALL
                .iter()
                .position(|&x| x == r)
                .unwrap_or(0) as f64
        }));
        v.push(f64::from(link.is_disabled()));
        v.push(f64::from(link.is_broken()));
        for i in 0..7 {
            let lock = link
                .mask()
                .row(i)
                .is_some_and(|r| r.mode() == crate::physics::link_mask::ConstraintMode::Lock);
            v.push(f64::from(lock));
        }
        let visual = link.visual_model_frame(b2);
        v.extend(coords(&LockCoords {
            pos: visual.position,
            rot: visual.rotation,
        }));
        v.push(f64::from(link.compiled_quirks()));
        publish(&v)
    })
}

/// Writes the motion functions of a ChLinkLockLock (`GetMotionX`, `Y`, `Z`, `Ang1`, `Ang2`, `Ang3`: the kind and four
/// parameters of `link_force_modulation` each), then `GetMotionAxis` (3): 33 values; zero for another type.
#[no_mangle]
pub extern "C" fn link_lock_motion_state() -> usize {
    LOCK.with_borrow(|(link, _)| {
        let Some(m) = link.motion() else {
            return 0;
        };
        let mut v = [m.x, m.y, m.z, m.ang1, m.ang2, m.ang3]
            .map(Modulation::pack)
            .concat();
        v.extend([m.axis.x, m.axis.y, m.axis.z]);
        publish(&v)
    })
}

/// Writes 31 values for each active bilateral row: C, C_dt, C_dtdt, Ct, Qc, Cq1 (7), Cq2 (7), Cqw1 (6), Cqw2 (6).
/// Returns the value count; zero for a joint without active rows.
#[no_mangle]
pub extern "C" fn link_lock_rows() -> usize {
    LOCK.with_borrow(|(link, _)| {
        let mut v = Vec::new();
        for k in 0..link.constraint_violation().len() {
            v.extend([
                link.constraint_violation()[k],
                link.constraint_violation_dt()[k],
                link.constraint_violation_dt2()[k],
                link.ct()[k],
                link.qc()[k],
            ]);
            v.extend(link.cq1()[k]);
            v.extend(link.cq2()[k]);
            v.extend(link.cqw1()[k]);
            v.extend(link.cqw2()[k]);
        }
        if v.is_empty() {
            return 0;
        }
        publish(&v)
    })
}

/// Force and torque on marker 1 in its local axes after scattering the reactions.
#[no_mangle]
pub extern "C" fn link_lock_reaction1() -> usize {
    LOCK.with_borrow(|(link, _)| {
        let (f, t) = link.reaction1();
        publish(&[f.x, f.y, f.z, t.x, t.y, t.z])
    })
}

/// Take the multipliers of every row (the constraint count, at most 19: seven lock rows and two for each of six limits) from the shared buffer, scatter them
/// (`IntStateScatterReactions`) and write, for each row, `IntLoadConstraint_C` with `c_c` unclamped, with `c_clamp`
/// clamped at `recovery_clamp`, and `IntLoadConstraint_Ct` with `c_ct` (0 for a limit row); then `GetReaction2`
/// (force 3, torque 3), `IntLoadResidual_CqL` with `c_cql` (12) and `IntLoadResidual_F` with `c_f` (12). Returns the
/// value count; zero, with the joint unchanged, for a wrong length or a non-finite input or result.
#[no_mangle]
pub extern "C" fn link_lock_loads(
    c_c: f64,
    c_clamp: f64,
    recovery_clamp: f64,
    c_ct: f64,
    c_cql: f64,
    c_f: f64,
) -> usize {
    if ![c_c, c_clamp, recovery_clamp, c_ct, c_cql, c_f]
        .iter()
        .all(|v| v.is_finite())
    {
        return 0;
    }
    LOCK.with_borrow_mut(|(link, [b1, b2])| {
        let Some(l) = input(link.num_constraints()) else {
            return 0;
        };
        let (q1, q2) = match &*link {
            AnyLock::Gear(g) => (
                g.int_load_constraint_c(c_c, false, 0.),
                g.int_load_constraint_c(c_clamp, true, recovery_clamp),
            ),
            AnyLock::Clearance(l) => (
                l.int_load_constraint_c(c_c, false, 0.),
                l.int_load_constraint_c(c_clamp, true, recovery_clamp),
            ),
            link => (
                link.int_load_constraint_c(c_c, false, 0.),
                link.int_load_constraint_c(c_clamp, true, recovery_clamp),
            ),
        };
        let q3 = link.int_load_constraint_ct(c_ct);
        let (cql, load) = match &*link {
            AnyLock::Gear(g) => (
                g.int_load_residual_cql(&l, c_cql, b1, b2),
                g.int_load_residual_f(c_f, b1, b2),
            ),
            link => (
                link.int_load_residual_cql(&l, c_cql, b1, b2),
                link.int_load_residual_f(c_f, b1, b2),
            ),
        };
        let Some(cql) = cql else {
            return 0;
        };
        let mut next = link.clone();
        if !next.int_state_scatter_reactions(&l) {
            return 0;
        }
        let mut v = Vec::new();
        for j in 0..l.len() {
            v.extend([q1[j], q2[j], q3.get(j).copied().unwrap_or(0.)]);
        }
        let (force, torque) = next.reaction2();
        v.extend([force.x, force.y, force.z, torque.x, torque.y, torque.z]);
        v.extend(cql.concat());
        v.extend(load.concat());
        v.extend(next.int_state_gather_reactions());
        let count = publish(&v);
        if count > 0 {
            *link = next;
        }
        count
    })
}

/// Largest archive in bytes that `link_lock_restore` reads. A joint with every term, every modulation, motion functions
/// and 19 multipliers has 3512 bytes; the settings and the state of a gear add 430.
const MAX_ARCHIVE: usize = 4096;

/// `ArchiveOut`: writes the bytes of `LinkLock::write_archive` (one value per byte) and returns their count.
#[no_mangle]
pub extern "C" fn link_lock_checkpoint() -> usize {
    LOCK.with_borrow(|(link, _)| {
        let bytes: Vec<f64> = link.archive().into_iter().map(f64::from).collect();
        publish(&bytes)
    })
}

/// `ArchiveIn`: replace the joint by the archive in the shared buffer (one value per byte, `len` values, at most
/// 4096). False, unchanged, for a damaged archive or one of another class.
#[no_mangle]
pub extern "C" fn link_lock_restore(len: usize) -> bool {
    if len > MAX_ARCHIVE {
        return false;
    }
    let Some(bytes) = archive_bytes(len) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| match link.restored(&bytes) {
        Some(restored) => {
            *link = restored;
            true
        }
        None => false,
    })
}

/// `SupportsCheckpoint`: 1 unless a limit is active.
#[no_mangle]
pub extern "C" fn link_lock_supports_checkpoint() -> bool {
    LOCK.with_borrow(|(link, _)| link.supports_checkpoint())
}

/// The archive bytes in the shared buffer: `len` values, each a byte.
pub(super) fn archive_bytes(len: usize) -> Option<Vec<u8>> {
    DATA.with_borrow(|d| {
        (d.len() == len)
            .then(|| {
                d.iter()
                    .map(|&v| (index(v).filter(|&b| b < 256)).map(|b| b as u8))
                    .collect::<Option<Vec<u8>>>()
            })
            .flatten()
    })
}

/// Replace the bushing by a new `ChLinkBushing` of type 0 (Mount) or 1 (Spherical). False, unchanged, otherwise.
#[no_mangle]
pub extern "C" fn link_bushing_create(kind: f64) -> bool {
    let kind = match index(kind) {
        Some(0) => BushingType::Mount,
        Some(1) => BushingType::Spherical,
        _ => return false,
    };
    BUSHING.with_borrow_mut(|b| *b = LinkBushing::new(kind));
    true
}

/// `Initialize(body1, body2, frame, K, R)` at the body states of `link_lock_bodies`, with the frame (7 values), then
/// the stiffness and damping matrices (36 values each, row by row) from the shared buffer. False, unchanged, for
/// another length, a non-finite value or an invalid frame.
#[no_mangle]
pub extern "C" fn link_bushing_initialize() -> bool {
    let Some(v) = input(FRAME_VALUES + 72) else {
        return false;
    };
    let Some(f) = frame(&v[..FRAME_VALUES]) else {
        return false;
    };
    let matrix = |at: usize| -> [[f64; 6]; 6] {
        std::array::from_fn(|i| std::array::from_fn(|j| v[at + 6 * i + j]))
    };
    let (k, r) = (matrix(FRAME_VALUES), matrix(FRAME_VALUES + 36));
    let bodies = LOCK.with_borrow(|(_, b)| *b);
    BUSHING.with_borrow_mut(|b| b.initialize(&bodies[0], &bodies[1], f, &k, &r))
}

/// `Update(time)` of the bushing at the body states of `link_lock_bodies`. False, unchanged, if it fails.
#[no_mangle]
pub extern "C" fn link_bushing_update(time: f64) -> bool {
    let bodies = LOCK.with_borrow(|(_, b)| *b);
    BUSHING.with_borrow_mut(|b| b.update(time, &bodies[0], &bodies[1]).is_some())
}

/// The bushing after the last update (25 values): `GetForce`, `GetTorque`, the accumulated force and torque, the
/// number of constraints and `IntLoadResidual_F` with factor `c` (body 1, then body 2: six values each).
#[no_mangle]
pub extern "C" fn link_bushing_state(c: f64) -> usize {
    let bodies = LOCK.with_borrow(|(_, b)| *b);
    BUSHING.with_borrow(|b| {
        let s = b.link().lock_state();
        let mut v = Vec::with_capacity(25);
        for x in [b.force(), b.torque(), s.c_force, s.c_torque] {
            v.extend([x.x, x.y, x.z]);
        }
        v.push(b.link().num_constraints() as f64);
        v.extend(
            b.link()
                .int_load_residual_f(c, &bodies[0], &bodies[1])
                .into_iter()
                .flatten(),
        );
        publish(&v)
    })
}

/// `ArchiveOut` of the bushing: the bytes of `LinkBushing::write_archive`, one value per byte; returns their count.
#[no_mangle]
pub extern "C" fn link_bushing_checkpoint() -> usize {
    BUSHING.with_borrow(|b| {
        let bytes: Vec<f64> = b.write_archive().into_iter().map(f64::from).collect();
        publish(&bytes)
    })
}

/// `ArchiveIn` of the bushing from the shared buffer (`len` values, at most 4096). False, unchanged, for a damaged
/// archive.
#[no_mangle]
pub extern "C" fn link_bushing_restore(len: usize) -> bool {
    if len > MAX_ARCHIVE {
        return false;
    }
    let Some(restored) = archive_bytes(len).and_then(|bytes| LinkBushing::read_archive(&bytes))
    else {
        return false;
    };
    BUSHING.with_borrow_mut(|b| *b = restored);
    true
}
