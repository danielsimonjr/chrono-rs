//! ChLinkMateGeneric, ChLinkMateRevolute and ChLinkMotionImposed as standalone joints: one joint for each Wasm instance.

use super::{
    geometry::index,
    link_direct::frames,
    link_lock::{archive_bytes, input, vec3, FRAME_VALUES},
    links::publish,
};
use crate::{
    joints::{sequence_code, sequence_from_code, MateLink, MotionLaws},
    math::Frame,
    shaft::MotorFunction,
};
use std::cell::RefCell;

/// A sequence, then six laws of a kind and four parameters.
const LAW_VALUES: usize = 31;

thread_local! {
    static LINK: RefCell<Option<MateLink>> = const { RefCell::new(None) };
}

fn with(f: impl FnOnce(&mut MateLink) -> bool) -> bool {
    LINK.with_borrow_mut(|link| link.as_mut().is_some_and(f))
}

fn mask(bits: f64) -> Option<[bool; 6]> {
    let bits = index(bits).filter(|b| *b < 64)?;
    Some(std::array::from_fn(|i| bits >> i & 1 == 1))
}

fn laws(v: &[f64]) -> Option<MotionLaws> {
    let small = |v: f64| u8::try_from(index(v)?).ok();
    let law = |i: usize| {
        let v = &v[1 + 5 * i..6 + 5 * i];
        // The kinds of a setpoint hold a state that JavaScript does not give.
        let kind = small(v[0]).filter(|k| *k < 3)?;
        MotorFunction::unpack(kind, [v[1], v[2], v[3], v[4]])
    };
    Some(MotionLaws {
        position: [law(0)?, law(1)?, law(2)?],
        angles: [law(3)?, law(4)?, law(5)?],
        sequence: sequence_from_code(small(v[0])?)?,
    })
}

/// The values of [placed]: the bits of [link_mate_create], 1 for an imposed motion, the frames 1 and 2 in the axes of
/// their bodies (7 each) and the laws (zero without motion).
pub(super) const PLACED_VALUES: usize = 2 + 2 * FRAME_VALUES + LAW_VALUES;

/// A mate with its two frames on bodies at the origin, from [PLACED_VALUES] values.
pub(super) fn placed(v: &[f64]) -> Option<MateLink> {
    let (head, laws_at) = v.split_at_checked(2 + 2 * FRAME_VALUES)?;
    let mask = mask(head[0])?;
    let mut link = match head[1] {
        0. => MateLink::new(mask),
        1. => MateLink::motion_imposed(laws(laws_at.get(..LAW_VALUES)?)?)?,
        _ => return None,
    };
    link.set_constrained_coords(mask);
    let placed = link.initialize_frames([Frame::IDENTITY; 2], true, frames(&head[2..])?);
    placed.then_some(link)
}

/// Make the joint with the constrained coordinates in the bits of `coords` (x, y, z, rx, ry, rz from the lowest bit), or
/// a ChLinkMotionImposed with the laws of the shared buffer when `imposed`: the angle sequence (0 ZXZ, 1 ZXY, 2 ZYX, 3
/// XYZ), then the kind (0 constant, 1 ramp, 2 sine) and four parameters of x, y, z and the three angles. False,
/// with the last joint kept, for other input.
#[no_mangle]
pub extern "C" fn link_mate_create(coords: f64, imposed: bool) -> bool {
    let make = || {
        let mask = mask(coords)?;
        if !imposed {
            return Some(MateLink::new(mask));
        }
        let mut link = MateLink::motion_imposed(laws(&input(LAW_VALUES)?)?)?;
        if mask != link.constrained_coords() {
            link.set_constrained_coords(mask);
        }
        Some(link)
    };
    match make() {
        Some(link) => {
            LINK.set(Some(link));
            true
        }
        None => false,
    }
}

/// `SetConstrainedCoords` with the bits of [link_mate_create].
#[no_mangle]
pub extern "C" fn link_mate_coords(coords: f64) -> bool {
    let Some(mask) = mask(coords) else {
        return false;
    };
    with(|link| {
        link.set_constrained_coords(mask);
        true
    })
}

/// `SetPositionFunction` and `SetRotationFunction` with the laws of [link_mate_create]. False, unchanged, for a joint that
/// imposes no motion.
#[no_mangle]
pub extern "C" fn link_mate_set_laws() -> bool {
    let Some(laws) = input(LAW_VALUES).and_then(|v| laws(&v)) else {
        return false;
    };
    with(|link| link.laws().is_some() && link.set_laws(laws))
}

/// The laws in the layout of [link_mate_create]; zero without them.
#[no_mangle]
pub extern "C" fn link_mate_laws() -> usize {
    LINK.with_borrow(|link| {
        let Some(laws) = link.as_ref().and_then(MateLink::laws) else {
            return 0;
        };
        let mut v = vec![f64::from(sequence_code(laws.sequence))];
        for law in laws.position.iter().chain(&laws.angles) {
            let (kind, values) = law.packed();
            v.push(f64::from(kind));
            v.extend(values);
        }
        publish(&v)
    })
}

/// `SetDisabled` (`op` 0), the compiled quirks (1), `SetFlipped` (2) and `SetUseTangentStiffness` (3).
#[no_mangle]
pub extern "C" fn link_mate_flag(op: f64, on: bool) -> bool {
    with(|link| {
        match index(op) {
            Some(0) => link.set_disabled(on),
            Some(1) => link.set_compiled_quirks(on),
            Some(2) => link.set_flipped(on),
            Some(3) => link.set_use_tangent_stiffness(on),
            _ => return false,
        }
        true
    })
}

/// `Initialize` with the frames of the two bodies (7 values each) in the shared buffer, then for `form` 0 the two link
/// frames (7 each) or for 1 the points on body 1 and 2 and the directions of the Z axes (3 each), on the bodies when
/// `relative`, else in world axes. False, unchanged, as [MateLink::initialize_frames].
#[no_mangle]
pub extern "C" fn link_mate_initialize(form: f64, relative: bool) -> bool {
    let extra = match index(form) {
        Some(0) => 2 * FRAME_VALUES,
        Some(1) => 12,
        _ => return false,
    };
    let Some(v) = input(2 * FRAME_VALUES + extra) else {
        return false;
    };
    let (bodies, v) = v.split_at(2 * FRAME_VALUES);
    let Some(bodies) = frames(bodies) else {
        return false;
    };
    if extra == 12 {
        let points = [vec3(v), vec3(&v[3..])];
        let directions = [vec3(&v[6..]), vec3(&v[9..])];
        return with(|link| link.initialize_points(bodies, relative, points, directions));
    }
    frames(v).is_some_and(|f| with(|link| link.initialize_frames(bodies, relative, f)))
}

/// `Update` at `time` and the frames of the two bodies in the shared buffer (14 values). False, unchanged, as
/// [MateLink::update].
#[no_mangle]
pub extern "C" fn link_mate_update(time: f64) -> bool {
    input(2 * FRAME_VALUES)
        .and_then(|v| frames(&v))
        .is_some_and(|bodies| with(|link| link.update(time, bodies).is_some()))
}

/// `IntStateScatterReactions` with the `len` multipliers of the shared buffer. False, unchanged, for another count.
#[no_mangle]
pub extern "C" fn link_mate_scatter(len: usize) -> bool {
    len <= 6 && input(len).is_some_and(|l| with(|link| link.int_state_scatter_reactions(&l)))
}

/// Writes 59 values, then the rows, and returns the count (zero without a joint): the active rows, the bits of the
/// constrained coordinates, disabled, compiled quirks, flipped, the link frames in their bodies, then in world axes, the
/// visual model frame and the frame M in frame 2 (7 each), the reactions on body 1 and 2 (force and torque in their link
/// frame); then for each active row the violation, the multiplier and the Jacobian (12).
#[no_mangle]
pub extern "C" fn link_mate_state() -> usize {
    LINK.with_borrow(|link| {
        let Some(link) = link else {
            return 0;
        };
        let on = link.constrained_coords().into_iter().enumerate();
        let bits = on.fold(0u8, |m, (i, on)| m | u8::from(on) << i);
        let mut v = vec![
            link.num_constraints() as f64,
            f64::from(bits),
            f64::from(link.is_disabled()),
            f64::from(link.compiled_quirks()),
            f64::from(link.is_flipped()),
        ];
        let ([r1, r2], [a1, a2]) = (link.frames_rel(), link.frames_abs());
        for f in [r1, r2, a1, a2, link.visual_model_frame(), link.frame_m2()] {
            let Frame {
                position: p,
                rotation: q,
            } = f;
            v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        for w in [link.reaction1(), link.reaction2()] {
            for u in [w.force, w.torque] {
                v.extend([u.x, u.y, u.z]);
            }
        }
        let l = link.int_state_gather_reactions();
        let rows = link.constraint_violation().into_iter().zip(l);
        for ((c, l), jac) in rows.zip(link.jacobians()) {
            v.extend([c, l]);
            v.extend(jac);
        }
        publish(&v)
    })
}

/// The solver terms for the `len` multipliers in the shared buffer: `IntLoadResidual_CqL` with `c_cql` (12 values), then
/// for each active row `IntLoadConstraint_C` with `c`, within ±`clamp` when `clamp` is not negative, and for each active
/// row `IntLoadConstraint_Ct` with `c_ct`. Zero for another count or a factor that is not finite.
#[no_mangle]
pub extern "C" fn link_mate_loads(len: usize, c_cql: f64, c: f64, clamp: f64, c_ct: f64) -> usize {
    if len > 6 || ![c_cql, c, clamp, c_ct].iter().all(|v| v.is_finite()) {
        return 0;
    }
    let Some(l) = input(len) else {
        return 0;
    };
    LINK.with_borrow(|link| {
        let Some(link) = link else {
            return 0;
        };
        let Some(cql) = link.int_load_residual_cql(&l, c_cql) else {
            return 0;
        };
        let mut v = cql.concat();
        v.extend(link.int_load_constraint_c(c, clamp >= 0., clamp));
        v.extend(link.int_load_constraint_ct(c_ct));
        publish(&v)
    })
}

/// `LoadKRMMatrices`: writes the 144 values of the stiffness by rows, or returns zero when the joint has none.
#[no_mangle]
pub extern "C" fn link_mate_krm(kfactor: f64) -> usize {
    LINK.with_borrow(|link| {
        let krm = link.as_ref().and_then(|link| link.load_krm(kfactor));
        krm.map_or(0, |k| publish(&k.concat()))
    })
}

/// `ArchiveOut`: writes the bytes of the archive, one value for each byte, and returns their count.
#[no_mangle]
pub extern "C" fn link_mate_checkpoint() -> usize {
    LINK.with_borrow(|link| {
        link.as_ref().map_or(0, |link| {
            let bytes: Vec<f64> = link.write_archive().into_iter().map(f64::from).collect();
            publish(&bytes)
        })
    })
}

/// `ArchiveIn` of the `len` bytes in the shared buffer (at most 4096). False, with the last joint kept, for a damaged
/// archive.
#[no_mangle]
pub extern "C" fn link_mate_restore(len: usize) -> bool {
    match archive_bytes(len).and_then(|b| MateLink::read_archive(&b)) {
        Some(link) => {
            LINK.set(Some(link));
            true
        }
        None => false,
    }
}
