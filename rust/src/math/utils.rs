//! The constants of `chrono/utils/ChConstants.h` and the scalar and string
//! helpers of `chrono/utils/ChUtils.h`, with the C++ results for every
//! input: no panic for an empty range or a NaN.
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
