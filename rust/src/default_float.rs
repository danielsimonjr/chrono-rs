// std::defaultfloat selects notation from the rounded base-10 exponent.
// Pad signed exponents to at least two digits and strip fractional zeros.
pub(crate) fn general(value: f64) -> String {
    let scientific = format!("{value:.5e}");
    let Some((mantissa, power)) = scientific.split_once('e') else {
        return scientific.to_ascii_lowercase();
    };
    let exponent: i32 = power.parse().unwrap();
    let trim = |s: &str| s.trim_end_matches('0').trim_end_matches('.').to_owned();
    if !(-4..6).contains(&exponent) {
        return format!("{}e{exponent:+03}", trim(mantissa));
    }
    let precision = (5 - exponent) as usize;
    let fixed = format!("{value:.precision$}");
    if precision > 0 {
        trim(&fixed)
    } else {
        fixed
    }
}
