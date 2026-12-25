//! The constants of `chrono/utils/ChConstants.h` and the scalar and string
//! helpers of `chrono/utils/ChUtils.h`, with the C++ results for every
//! input: no panic for an empty range or a NaN.
use super::Vec3;
use std::f64::consts;

/// CH_PI.
pub const PI: f64 = consts::PI;
/// CH_PI_2.
pub const PI_2: f64 = consts::FRAC_PI_2;
/// CH_PI_3, with the digits of the C++ literal: they stop being those of
/// π/3 after 1.0471975511965976, so the value is one unit in the last
/// place below `FRAC_PI_3`.
#[allow(clippy::excessive_precision)]
pub const PI_3: f64 = 1.047197551196597631317786181171;
/// CH_PI_4.
pub const PI_4: f64 = consts::FRAC_PI_4;
/// CH_2PI.
pub const TWO_PI: f64 = consts::TAU;
/// CH_RAD_TO_DEG: degrees per radian.
pub const RAD_TO_DEG: f64 = 180.0 / PI;
/// CH_DEG_TO_RAD: radians per degree.
pub const DEG_TO_RAD: f64 = PI / 180.0;
/// CH_RPM_TO_RAD_S: rad/s per revolution per minute.
pub const RPM_TO_RAD_S: f64 = TWO_PI / 60.0;
/// CH_RAD_S_TO_RPM: revolutions per minute per rad/s.
pub const RAD_S_TO_RPM: f64 = 60.0 / TWO_PI;
/// CH_SQRT_2.
pub const SQRT_2: f64 = consts::SQRT_2;
/// CH_1_3.
pub const ONE_THIRD: f64 = 1.0 / 3.0;
/// CH_1_6.
pub const ONE_SIXTH: f64 = 1.0 / 6.0;
/// CH_2_3.
pub const TWO_THIRDS: f64 = 2.0 / 3.0;
/// CH_4_3.
pub const FOUR_THIRDS: f64 = 4.0 / 3.0;

/// The fourteen constants in the order of ChConstants.h.
pub const CONSTANTS: [f64; 14] = [
    PI,
    PI_2,
    PI_3,
    PI_4,
    TWO_PI,
    RAD_TO_DEG,
    DEG_TO_RAD,
    RPM_TO_RAD_S,
    RAD_S_TO_RPM,
    SQRT_2,
    ONE_THIRD,
    ONE_SIXTH,
    TWO_THIRDS,
    FOUR_THIRDS,
];

/// ChClamp: `min` below it, then `max` above it, else the value. Unlike
/// `f64::clamp` it accepts `min > max` (the result is `max` above `max`,
/// else `min` below `min`) and returns a NaN value unchanged.
pub fn clamp(value: f64, min: f64, max: f64) -> f64 {
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

/// ChClampValue: [clamp] in place.
pub fn clamp_value(value: &mut f64, min: f64, max: f64) {
    *value = clamp(*value, min, max);
}

/// ChSignum: 1, -1, or 0 for zero of either sign and NaN.
pub fn signum(x: f64) -> i32 {
    (x > 0.0) as i32 - (x < 0.0) as i32
}

/// ChWrapAngle in radians: `[-π, π)` when `symmetric`, else `[0, 2π)`,
/// with the C++ floating point remainder.
pub fn wrap_angle(angle: f64, symmetric: bool) -> f64 {
    if symmetric {
        let w = (angle + PI) % TWO_PI;
        if w < 0.0 {
            w + PI
        } else {
            w - PI
        }
    } else {
        let w = angle % TWO_PI;
        if w < 0.0 {
            w + TWO_PI
        } else {
            w
        }
    }
}

/// ChToUpper: ASCII letters to upper case, other bytes kept.
pub fn to_upper(text: &str) -> String {
    text.to_ascii_uppercase()
}

/// ChToLower: ASCII letters to lower case, other bytes kept.
pub fn to_lower(text: &str) -> String {
    text.to_ascii_lowercase()
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

fn length(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// ClosestLinesPoints of ChUtilsGeometry.h: the closest points `pa` and `pb` of the infinite
/// lines through `p1`, `p2` and through `p3`, `p4`, and their parameters `ua` and `ub` (0 at the
/// first point, 1 at the second), as `(pa, pb, ua, ub)`. None, where the C++ returns false, for a
/// segment whose components are all below 1e-20 in magnitude and for parallel lines whose
/// determinant is below 1e-20. Nearly parallel lines above that threshold give large parameters,
/// as in C++.
pub fn closest_lines_points(
    p1: Vec3,
    p2: Vec3,
    p3: Vec3,
    p4: Vec3,
) -> Option<(Vec3, Vec3, f64, f64)> {
    const EPS: f64 = 1e-20;
    let small = |v: Vec3| v.x.abs() < EPS && v.y.abs() < EPS && v.z.abs() < EPS;
    let p12 = Vec3::new(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z);
    if small(p12) {
        return None;
    }
    let p34 = Vec3::new(p4.x - p3.x, p4.y - p3.y, p4.z - p3.z);
    if small(p34) {
        return None;
    }
    let p31 = Vec3::new(p1.x - p3.x, p1.y - p3.y, p1.z - p3.z);
    let d3134 = dot(p31, p34);
    let d3412 = dot(p34, p12);
    let d3112 = dot(p31, p12);
    let d3434 = dot(p34, p34);
    let d1212 = dot(p12, p12);
    let denom = d1212 * d3434 - d3412 * d3412;
    if denom.abs() < EPS {
        return None;
    }
    let numer = d3134 * d3412 - d3112 * d3434;
    let ua = numer / denom;
    let ub = (d3134 + d3412 * ua) / d3434;
    let pa = Vec3::new(p1.x + ua * p12.x, p1.y + ua * p12.y, p1.z + ua * p12.z);
    let pb = Vec3::new(p3.x + ub * p34.x, p3.y + ub * p34.y, p3.z + ub * p34.z);
    Some((pa, pb, ua, ub))
}

/// PointLineDistance of ChUtilsGeometry.h: the distance from `b` to the
/// line through `a1` and `a2`, the parameter `u` of the projection
/// (0 at `a1`, 1 at `a2`) and whether it falls in the segment. As in C++
/// a zero-length segment takes the X axis as its direction and gives an
/// infinite or NaN `u`.
pub fn point_line_distance(b: Vec3, a1: Vec3, a2: Vec3) -> (f64, f64, bool) {
    let seg = Vec3::new(a2.x - a1.x, a2.y - a1.y, a2.z - a1.z);
    let len = length(seg);
    // ChVector3::Normalize falls back to the X axis below the smallest
    // normal double, else scales by the reciprocal of the length.
    let dir = if len < f64::MIN_POSITIVE {
        Vec3::new(1., 0., 0.)
    } else {
        let s = 1. / len;
        Vec3::new(seg.x * s, seg.y * s, seg.z * s)
    };
    let ab = Vec3::new(b.x - a1.x, b.y - a1.y, b.z - a1.z);
    let proj = dot(ab, dir);
    let dist = length(Vec3::new(
        ab.x - proj * dir.x,
        ab.y - proj * dir.y,
        ab.z - proj * dir.z,
    ));
    let u = proj / len;
    (dist, u, (0.0..=1.0).contains(&u))
}
