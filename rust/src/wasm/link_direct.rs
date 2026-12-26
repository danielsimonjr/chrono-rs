//! ChLinkRevolute, ChLinkRevoluteSpherical, ChLinkRevoluteTranslational and ChLinkUniversal as standalone joints: one joint
//! for each Wasm instance.

use super::{
    geometry::index,
    link_lock::{archive_bytes, frame, input, vec3, FRAME_VALUES},
    links::publish,
};
use crate::{
    joints::{DirectLink, DirectPoints, DirectType},
    math::Frame,
};
use std::cell::RefCell;

thread_local! {
    static LINK: RefCell<Option<DirectLink>> = const { RefCell::new(None) };
}

fn kind(value: f64) -> Option<DirectType> {
    Some(match index(value)? {
        0 => DirectType::Revolute,
        1 => DirectType::RevoluteSpherical,
        2 => DirectType::RevoluteTranslational,
        3 => DirectType::Universal,
        _ => return None,
    })
}

pub(super) fn frames(v: &[f64]) -> Option<[Frame; 2]> {
    Some([frame(&v[..FRAME_VALUES])?, frame(&v[FRAME_VALUES..])?])
}

fn with(f: impl FnOnce(&mut DirectLink) -> bool) -> bool {
    LINK.with_borrow_mut(|link| link.as_mut().is_some_and(f))
}

/// Make the joint of class `class` (0 revolute, 1 revolute-spherical, 2 revolute-translational, 3 universal) from the
/// shared buffer: the frames of the two bodies (7 values each), then for `form` 0 one world frame (7) with
/// `distance`; for 1 (on the bodies) and 2 (in world axes) two frames for class 0 and 3, else the points 1 and 2, the axis and
/// the guides X2 and Y2 (3 each), with a NaN `distance` for the distance of the points. False, with the last joint kept,
/// for an input that the constructors of [DirectLink] refuse.
#[no_mangle]
pub extern "C" fn link_direct_create(class: f64, form: f64, distance: f64) -> bool {
    let make = || {
        let (kind, form) = (kind(class)?, index(form).filter(|f| *f < 3)?);
        let slides = matches!(
            kind,
            DirectType::RevoluteSpherical | DirectType::RevoluteTranslational
        );
        let extra = match (form, slides) {
            (0, _) => FRAME_VALUES,
            (_, false) => 2 * FRAME_VALUES,
            (_, true) => 15,
        };
        let v = input(2 * FRAME_VALUES + extra)?;
        let (bodies, v) = v.split_at(2 * FRAME_VALUES);
        let bodies = frames(bodies)?;
        if form == 0 {
            DirectLink::from_frame(kind, bodies, frame(v)?, distance)
        } else if slides {
            let points = DirectPoints {
                points: [vec3(v), vec3(&v[3..])],
                axis: vec3(&v[6..]),
                guides: [vec3(&v[9..]), vec3(&v[12..])],
                distance: (!distance.is_nan()).then_some(distance),
            };
            DirectLink::from_points(kind, bodies, form == 1, points)
        } else {
            DirectLink::from_frames(kind, bodies, form == 1, frames(v)?)
        }
    };
    match make() {
        Some(link) => {
            LINK.set(Some(link));
            true
        }
        None => false,
    }
}

/// `SetDisabled` (`op` 0) and the compiled quirks (1).
#[no_mangle]
pub extern "C" fn link_direct_flag(op: f64, on: bool) -> bool {
    with(|link| {
        match index(op) {
            Some(0) => link.set_disabled(on),
            Some(1) => link.set_compiled_quirks(on),
            _ => return false,
        }
        true
    })
}

/// `Update` at the frames of the two bodies in the shared buffer (14 values). False, unchanged, as [DirectLink::update].
#[no_mangle]
pub extern "C" fn link_direct_update() -> bool {
    let Some(bodies) = input(2 * FRAME_VALUES).and_then(|v| frames(&v)) else {
        return false;
    };
    with(|link| link.update(bodies).is_some())
}

/// `IntStateScatterReactions` with the `len` multipliers of the shared buffer. False, unchanged, for another count.
#[no_mangle]
pub extern "C" fn link_direct_scatter(len: usize) -> bool {
    len <= 5 && input(len).is_some_and(|l| with(|link| link.int_state_scatter_reactions(&l)))
}

/// Writes 78 values, then the rows, and returns the count (zero without a joint): the row count, the affected coordinates,
/// disabled, compiled quirks, the imposed and the current distance, the link frames in their bodies, then in world axes (7
/// each), the reactions on body 1 and 2 (force and torque in their link frame), the points in their bodies and in
/// world axes, the axis on body 1 in its axes and in world axes, the directions X2 and Y2 in world axes, the visual model
/// frame (7) and the class; then for each row the violation, the multiplier and the Jacobian (12).
#[no_mangle]
pub extern "C" fn link_direct_state() -> usize {
    LINK.with_borrow(|link| {
        let Some(link) = link else {
            return 0;
        };
        let mut v = vec![
            link.num_constraints_bilateral() as f64,
            link.num_affected_coords() as f64,
            f64::from(link.is_disabled()),
            f64::from(link.compiled_quirks()),
            link.imposed_distance(),
            link.current_distance(),
        ];
        let frame = |v: &mut Vec<f64>, f: Frame| {
            let (p, q) = (f.position, f.rotation);
            v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        };
        for f in [link.frames_rel(), link.frames_abs()].concat() {
            frame(&mut v, f);
        }
        let (r1, r2) = (link.reaction1(), link.reaction2());
        let ([p1, p2], [a1, a2]) = (link.points_rel(), link.points_abs());
        let [x2, y2] = link.guides_abs();
        for u in [r1.force, r1.torque, r2.force, r2.torque, p1, p2, a1, a2]
            .into_iter()
            .chain([link.axis_rel(), link.axis_abs(), x2, y2])
        {
            v.extend([u.x, u.y, u.z]);
        }
        frame(&mut v, link.visual_model_frame());
        v.push(f64::from(link.kind() as u8));
        let mut l = link.int_state_gather_reactions().to_vec();
        l.resize(link.num_constraints_bilateral(), 0.);
        let rows = link.constraint_violation().into_iter().zip(l);
        for ((c, l), jac) in rows.zip(link.jacobians()) {
            v.extend([c, l]);
            v.extend(jac);
        }
        publish(&v)
    })
}

/// The solver terms for the `len` multipliers in the shared buffer: `IntLoadResidual_CqL` with `c_cql` (12 values), then
/// `IntLoadConstraint_C` with `c`, within ±`clamp` when `clamp` is not negative (one for each row, none when disabled).
/// Zero for another count or a factor that is not finite.
#[no_mangle]
pub extern "C" fn link_direct_loads(len: usize, c_cql: f64, c: f64, clamp: f64) -> usize {
    if len > 5 || !(c_cql.is_finite() && c.is_finite() && clamp.is_finite()) {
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
        publish(&v)
    })
}

/// `ArchiveOut`: writes the bytes of the archive, one value for each byte, and returns their count.
#[no_mangle]
pub extern "C" fn link_direct_checkpoint() -> usize {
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
pub extern "C" fn link_direct_restore(len: usize) -> bool {
    match archive_bytes(len).and_then(|b| DirectLink::read_archive(&b)) {
        Some(link) => {
            LINK.set(Some(link));
            true
        }
        None => false,
    }
}
