//! Helpers of `ChDemUtilities.h`: `materialPropertyCombine` and
//! `pretty_format_bytes`.

/// `materialPropertyCombine`: the effective Young's modulus E* and shear
/// modulus G* (Pa) of two materials of Young's moduli `y1`, `y2` (Pa) and
/// Poisson's ratios `nu1`, `nu2`, with
/// 1/E* = (1 - nu1²)/Y1 + (1 - nu2²)/Y2 and
/// 1/G* = 2 (2 - nu1)(1 + nu1)/Y1 + 2 (2 - nu2)(1 + nu2)/Y2.
/// Returns `None` where a modulus is not positive and finite, like the
/// validation of the material setters.
pub fn material_property_combine(y1: f64, y2: f64, nu1: f64, nu2: f64) -> Option<(f64, f64)> {
    let inv_e = (1. - nu1 * nu1) / y1 + (1. - nu2 * nu2) / y2;
    let inv_g = 2. * (2. - nu1) * (1. + nu1) / y1 + 2. * (2. - nu2) * (1. + nu2) / y2;
    let (e, g) = (1. / inv_e, 1. / inv_g);
    (e.is_finite() && g.is_finite() && e > 0. && g > 0.).then_some((e, g))
}

/// `pretty_format_bytes`: a byte count as the C++ prints it, in GiB, MiB or
/// KiB when the float quotient exceeds one unit, with the six significant
/// digits of `std::ostream << float`, else as an integer count of bytes.
pub fn pretty_format_bytes(bytes: u64) -> String {
    const KIBI: f32 = 1024.;
    let value = bytes as f32;
    for (unit, size) in [
        ("GiB", KIBI * KIBI * KIBI),
        ("MiB", KIBI * KIBI),
        ("KiB", KIBI),
    ] {
        let scaled = value / size;
        if scaled > 1. {
            return format!("{} {unit}", general(f64::from(scaled)));
        }
    }
    format!("{bytes} B")
}

// printf("%g") with six significant digits, as the default ostream format.
pub(super) fn general(v: f64) -> String {
    let scientific = format!("{v:.5e}");
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    let trim = |s: String| {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s
        }
    };
    if !(-4..6).contains(&exponent) {
        let sign = if exponent < 0 { '-' } else { '+' };
        format!("{}e{sign}{:02}", trim(mantissa.to_string()), exponent.abs())
    } else {
        let decimals = (5 - exponent).max(0) as usize;
        trim(format!("{v:.decimals$}"))
    }
}
