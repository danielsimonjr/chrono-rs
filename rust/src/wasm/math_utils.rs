//! ChConstants and the helpers of ChUtils.h for JavaScript.
use super::geometry::{DATA, INPUT};
use crate::math::utils::{clamp, signum, to_lower, to_upper, wrap_angle, CONSTANTS};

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
