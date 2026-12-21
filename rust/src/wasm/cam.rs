//! Cam profile with a host-sampled angular motion law.
use super::geometry::DATA;
use crate::cam::{Cam, Follower};
use std::cell::Cell;
thread_local! {
    static CAM: Cell<Option<Cam>> = const { Cell::new(None) };
}

// Geometry scalars a..d follow the corresponding ChLineCam constructors.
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
    let follower = match kind {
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
        _ => return f64::NAN,
    };
    let Some(cam) = Cam::new(follower, [x, y], phase, negative, internal) else {
        return f64::NAN;
    };
    CAM.set(Some(cam));
    cam.base_radius()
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
