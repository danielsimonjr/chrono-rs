//! ChConstants and the helpers of ChUtils.h for JavaScript.
use super::geometry::{DATA, INPUT};
use crate::math::{
    utils::{
        clamp, closest_lines_points, point_line_distance, signum, to_lower, to_upper, wrap_angle,
        CONSTANTS,
    },
    Vec3,
};

/// Writes the fourteen constants of ChConstants.h and returns their count.
#[no_mangle]
pub extern "C" fn math_constants() -> usize {
    DATA.with(|d| d.replace(CONSTANTS.to_vec()));
    CONSTANTS.len()
}

/// ChWrapAngle.
#[no_mangle]
pub extern "C" fn math_wrap_angle(angle: f64, symmetric: bool) -> f64 {
    wrap_angle(angle, symmetric)
}

/// ChClamp.
#[no_mangle]
pub extern "C" fn math_clamp(value: f64, min: f64, max: f64) -> f64 {
    clamp(value, min, max)
}

/// ChSignum.
#[no_mangle]
pub extern "C" fn math_signum(x: f64) -> i32 {
    signum(x)
}

/// Longest text of [math_change_case], in bytes.
const MAX_TEXT: usize = 1 << 20;

/// ChToUpper (`upper`) or ChToLower of the UTF-8 input text, written back
/// to the input buffer; returns its length in bytes, or `u32::MAX` for
/// text that is not UTF-8 or longer than 1 MiB.
#[no_mangle]
pub extern "C" fn math_change_case(upper: bool) -> u32 {
    INPUT.with_borrow_mut(|bytes| {
        if bytes.len() > MAX_TEXT {
            return u32::MAX;
        }
        let Ok(text) = std::str::from_utf8(bytes) else {
            return u32::MAX;
        };
        let out = if upper {
            to_upper(text)
        } else {
            to_lower(text)
        };
        let n = out.len() as u32;
        *bytes = out.into_bytes();
        n
    })
}

/// ClosestLinesPoints of ChUtilsGeometry.h for the 12 coordinates of p1, p2, p3 and p4: writes
/// 1, pa, pb, ua and ub and returns 9, or writes 0 and returns 1 where the C++ returns false.
#[no_mangle]
pub extern "C" fn math_closest_lines_points(
    x1: f64,
    y1: f64,
    z1: f64,
    x2: f64,
    y2: f64,
    z2: f64,
    x3: f64,
    y3: f64,
    z3: f64,
    x4: f64,
    y4: f64,
    z4: f64,
) -> usize {
    let found = closest_lines_points(
        Vec3::new(x1, y1, z1),
        Vec3::new(x2, y2, z2),
        Vec3::new(x3, y3, z3),
        Vec3::new(x4, y4, z4),
    );
    let values = match found {
        Some((a, b, ua, ub)) => vec![1., a.x, a.y, a.z, b.x, b.y, b.z, ua, ub],
        None => vec![0.],
    };
    let n = values.len();
    DATA.with(|data| data.replace(values));
    n
}

/// PointLineDistance of ChUtilsGeometry.h: writes distance, u and
/// in_segment (1 or 0); returns 3.
#[no_mangle]
pub extern "C" fn math_point_line_distance(
    bx: f64,
    by: f64,
    bz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    cx: f64,
    cy: f64,
    cz: f64,
) -> usize {
    let (d, u, inside) = point_line_distance(
        Vec3::new(bx, by, bz),
        Vec3::new(ax, ay, az),
        Vec3::new(cx, cy, cz),
    );
    DATA.with(|data| data.replace(vec![d, u, f64::from(u8::from(inside))]));
    3
}
