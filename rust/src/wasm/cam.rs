//! Cam profile with a host-sampled angular motion law.
use super::any_geometry::output;
use super::geometry::{DATA, INPUT};
use crate::cam::{Cam, Follower};
use crate::functions::ScalarFunction;
use std::cell::Cell;
thread_local! {
    static CAM: Cell<Option<Cam>> = const { Cell::new(None) };
}

const KINDS: [&str; 5] = [
    "TranslatingInline",
    "TranslatingOffset",
    "TranslatingFlat",
    "OscillatingRoller",
    "OscillatingFlat",
];

// Geometry scalars a..d follow the corresponding ChLineCam constructors.
fn follower(kind: u32, [a, b, c, d]: [f64; 4]) -> Option<Follower> {
    Some(match kind {
        0 => Follower::TranslatingInline {
            base_radius: a,
            roller_radius: b,
        },
        1 => Follower::TranslatingOffset {
            base_radius: a,
            roller_radius: b,
            offset: c,
        },
        2 => Follower::TranslatingFlat { base_radius: a },
        3 => Follower::OscillatingRoller {
            roller_radius: a,
            arm_length: b,
            distance: c,
            angle0: d,
        },
        4 => Follower::OscillatingFlat {
            offset: a,
            distance: b,
            angle0: c,
        },
        _ => return None,
    })
}

#[no_mangle]
pub extern "C" fn cam_new(
    kind: u32,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    x: f64,
    y: f64,
    phase: f64,
    negative: bool,
    internal: bool,
) -> f64 {
    let Some(cam) =
        follower(kind, [a, b, c, d]).and_then(|f| Cam::new(f, [x, y], phase, negative, internal))
    else {
        return f64::NAN;
    };
    CAM.set(Some(cam));
    cam.base_radius()
}

/// The default constructor of follower type `kind`. False for another kind.
#[no_mangle]
pub extern "C" fn cam_new_empty(kind: u32) -> bool {
    let cam = KINDS.get(kind as usize).and_then(|k| Cam::empty(k));
    let ok = cam.is_some();
    if ok {
        CAM.set(cam);
    }
    ok
}

fn edit(f: impl FnOnce(&mut Cam) -> bool) -> bool {
    let Some(mut cam) = CAM.get() else {
        return false;
    };
    let ok = f(&mut cam);
    if ok {
        CAM.set(Some(cam));
    }
    ok
}

/// `Initialize` with the scalars of `cam_new`. False, unchanged, for invalid
/// dimensions or without a cam.
#[no_mangle]
pub extern "C" fn cam_initialize(kind: u32, a: f64, b: f64, c: f64, d: f64) -> bool {
    follower(kind, [a, b, c, d]).is_some_and(|f| edit(|cam| cam.initialize(f)))
}

/// Set origin, phase, flags and complexity together. False, unchanged, for an
/// invalid value or without a cam.
#[no_mangle]
pub extern "C" fn cam_set(
    x: f64,
    y: f64,
    phase: f64,
    negative: bool,
    internal: bool,
    complexity: u32,
) -> bool {
    edit(|cam| {
        cam.set_negative(negative);
        cam.set_internal(internal);
        cam.set_origin([x, y]) && cam.set_phase(phase) && cam.set_complexity(complexity as usize)
    })
}

/// 13 values, or 0 without a cam: follower type, its four scalars as in
/// `cam_new`, origin x and y, phase, negative, internal, base radius,
/// complexity, closed.
#[no_mangle]
pub extern "C" fn cam_state() -> usize {
    let Some(cam) = CAM.get() else {
        return 0;
    };
    let (kind, dims) = match cam.follower() {
        Follower::TranslatingInline {
            base_radius,
            roller_radius,
        } => (0., [base_radius, roller_radius, 0., 0.]),
        Follower::TranslatingOffset {
            base_radius,
            roller_radius,
            offset,
        } => (1., [base_radius, roller_radius, offset, 0.]),
        Follower::TranslatingFlat { base_radius } => (2., [base_radius, 0., 0., 0.]),
        Follower::OscillatingRoller {
            roller_radius,
            arm_length,
            distance,
            angle0,
        } => (3., [roller_radius, arm_length, distance, angle0]),
        Follower::OscillatingFlat {
            offset,
            distance,
            angle0,
        } => (4., [offset, distance, angle0, 0.]),
    };
    let bit = |b: bool| f64::from(u8::from(b));
    let [x, y] = cam.origin();
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.push(kind);
        out.extend(dims);
        out.extend([x, y, cam.phase(), bit(cam.is_negative())]);
        out.extend([bit(cam.is_internal()), cam.base_radius()]);
        out.extend([cam.complexity() as f64, bit(cam.is_closed())]);
        out.len()
    })
}

struct Angle;
impl ScalarFunction for Angle {
    fn value(&self, _x: f64) -> f64 {
        0.
    }
    // The host evaluates its own weight function at this angle.
    fn weight(&self, x: f64) -> f64 {
        x
    }
}

/// The angle at which `GetWeight(u)` reads the weight of the motion law, or
/// NaN outside `[0,1]` or without a cam.
#[no_mangle]
pub extern "C" fn cam_weight_angle(u: f64) -> f64 {
    CAM.get()
        .and_then(|cam| cam.weight(u, &Angle))
        .unwrap_or(f64::NAN)
}

/// Replace the motion law text in the byte input, `{"function": {...}}`, by
/// the archive of the cam. Returns its length, or 0 for invalid text.
#[no_mangle]
pub extern "C" fn cam_archive() -> usize {
    let text = INPUT.with_borrow(|b| CAM.get()?.to_archive(std::str::from_utf8(b).ok()?));
    output(text)
}

/// Read a cam archive from the byte input and replace it by the motion law
/// text. Returns its length, or 0, with the previous cam kept, for text that
/// `Cam::from_archive` rejects.
#[no_mangle]
pub extern "C" fn cam_new_archive() -> usize {
    let value = INPUT.with_borrow(|b| Cam::from_archive(std::str::from_utf8(b).ok()?));
    value.map_or(0, |(cam, motion)| {
        CAM.set(Some(cam));
        output(Some(motion))
    })
}

#[no_mangle]
pub extern "C" fn cam_motion_angle(u: f64) -> f64 {
    CAM.get()
        .and_then(|cam| cam.motion_angle(u))
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn cam_evaluate(u: f64, y: f64, dy: f64, ddy: f64) -> usize {
    let Some(s) = CAM
        .get()
        .and_then(|cam| cam.evaluate(u, |_| [y, dy, ddy, 0.]))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            s.point.x,
            s.point.y,
            s.point.z,
            s.pressure_angle,
            s.curvature_radius,
        ]);
        data.len()
    })
}
