//! Numeric output in the classic locale used by the Chrono stream operators.

use super::{Coordsys, Frame, Quat, Vec2, Vec3};
use std::fmt::{self, Display, Formatter, Write};

/// C++ defaultfloat selects the notation from the exponent *after* rounding.
/// Even the smallest subnormal terminates within 1075 decimal places.
pub(crate) fn write_number(out: &mut impl Write, value: f64, precision: usize) -> fmt::Result {
    if !value.is_finite() {
        if value.is_sign_negative() {
            out.write_char('-')?;
        }
        return out.write_str(if value.is_nan() { "nan" } else { "inf" });
    }
    let digits = precision.clamp(1, 1075) - 1;
    let rounded = format!("{value:.digits$e}");
    let (mantissa, exponent) = rounded.split_once('e').ok_or(fmt::Error)?;
    let exponent: i32 = exponent.parse().map_err(|_| fmt::Error)?;
    fn trim(s: &str) -> &str {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.')
        } else {
            s
        }
    }
    if (-4..=digits as i32).contains(&exponent) {
        let decimals = (digits as i32 - exponent) as usize;
        out.write_str(trim(&format!("{value:.decimals$}")))
    } else {
        write!(out, "{}e{exponent:+03}", trim(mantissa))
    }
}

fn components(f: &mut Formatter<'_>, values: &[f64]) -> fmt::Result {
    let precision = f.precision().unwrap_or(6);
    for (i, value) in values.iter().enumerate() {
        if i > 0 {
            f.write_str("  ")?;
        }
        write_number(f, *value, precision)?;
    }
    Ok(())
}

impl Display for Vec2 {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        components(f, &[self.x, self.y])
    }
}

impl Display for Vec3 {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        components(f, &[self.x, self.y, self.z])
    }
}

impl Display for Quat {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        components(f, &self.components())
    }
}

impl Display for Coordsys {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        components(f, &self.components())
    }
}

impl Display for Frame {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        Display::fmt(&self.position, f)?;
        f.write_char('\n')?;
        Display::fmt(&self.rotation, f)
    }
}
