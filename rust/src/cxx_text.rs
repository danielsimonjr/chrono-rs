// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Floating-point text as the C++ standard library writes it.
//!
//! Chrono writes numbers in two ways. `std::ostream::operator<<` with the default
//! floating-point format prints like `printf("%.{precision}g")`. The default precision
//! is 6 significant digits. `std::to_chars` without a precision prints the shortest
//! text that reads back to the same value. The exporters in this crate share these two
//! functions so that their text equals the C++ text byte for byte.
//!
//! Both functions print `inf`, `-inf`, `nan` and `-nan` for nonfinite values and `0`
//! or `-0` for a signed zero, as the C++ library does.

use std::fmt::Write;

/// Split a value into decimal digits and the decimal exponent of the first digit.
/// `digits` has no trailing zeros except for the single digit of a zero.
fn decompose(text: &str) -> (String, i32) {
    // `text` is Rust `{:e}` output: `d[.ddd]e[-]x`, without a sign.
    let (mantissa, exponent) = text.split_once('e').unwrap_or((text, "0"));
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    let digits = digits.trim_end_matches('0');
    let digits = if digits.is_empty() { "0" } else { digits };
    (digits.to_owned(), exponent.parse().unwrap_or(0))
}

fn special(value: f64) -> Option<String> {
    if value.is_nan() {
        return Some(
            if value.is_sign_negative() {
                "-nan"
            } else {
                "nan"
            }
            .into(),
        );
    }
    if value.is_infinite() {
        return Some(if value < 0. { "-inf" } else { "inf" }.into());
    }
    if value == 0. {
        return Some(if value.is_sign_negative() { "-0" } else { "0" }.into());
    }
    None
}

fn scientific(out: &mut String, digits: &str, exponent: i32) {
    out.push_str(&digits[..1]);
    if digits.len() > 1 {
        out.push('.');
        out.push_str(&digits[1..]);
    }
    let _ = write!(
        out,
        "e{}{:02}",
        if exponent < 0 { '-' } else { '+' },
        exponent.unsigned_abs()
    );
}

fn fixed(out: &mut String, digits: &str, exponent: i32) {
    if exponent >= 0 {
        let integer = exponent as usize + 1;
        if digits.len() <= integer {
            out.push_str(digits);
            out.extend(std::iter::repeat_n('0', integer - digits.len()));
        } else {
            out.push_str(&digits[..integer]);
            out.push('.');
            out.push_str(&digits[integer..]);
        }
    } else {
        out.push_str("0.");
        out.extend(std::iter::repeat_n('0', (-exponent - 1) as usize));
        out.push_str(digits);
    }
}

/// Print like `ostream << value` with `std::setprecision(precision)` and the default
/// float format (`%g`). A precision of zero acts as one, as in C.
pub fn general(value: f64, precision: usize) -> String {
    if let Some(text) = special(value) {
        return text;
    }
    let precision = precision.clamp(1, 400);
    let sign = if value < 0. { "-" } else { "" };
    let (digits, exponent) = decompose(&format!("{:.*e}", precision - 1, value.abs()));
    let mut out = sign.to_owned();
    if exponent < -4 || exponent >= precision as i32 {
        scientific(&mut out, &digits, exponent);
    } else {
        fixed(&mut out, &digits, exponent);
    }
    out
}

/// Print like `ostream << value` with the stream default precision of 6.
pub fn stream(value: f64) -> String {
    general(value, 6)
}

/// Print like `ostream << std::fixed << std::setprecision(precision) << value` and like
/// `std::to_string(double)` for a precision of 6.
pub fn fixed_point(value: f64, precision: usize) -> String {
    if value.is_finite() {
        format!("{:.*}", precision.min(400), value)
    } else {
        special(value).unwrap_or_default()
    }
}

/// Print like `ostream << std::scientific << std::setprecision(precision) << value`.
pub fn scientific_point(value: f64, precision: usize) -> String {
    if let Some(text) = special(value) {
        return if value == 0. {
            // The zero keeps its digits and a two-digit exponent: 0.000000e+00.
            let zeros = "0".repeat(precision.min(400));
            let sign = if value.is_sign_negative() { "-" } else { "" };
            if zeros.is_empty() {
                format!("{sign}0e+00")
            } else {
                format!("{sign}0.{zeros}e+00")
            }
        } else {
            text
        };
    }
    let text = format!("{:.*e}", precision.min(400), value);
    let (mantissa, exponent) = text.split_once('e').unwrap_or((&text, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    format!(
        "{mantissa}e{}{:02}",
        if exponent < 0 { '-' } else { '+' },
        exponent.unsigned_abs()
    )
}

fn shortest_text(value: f64, digits_exponent: (String, i32)) -> String {
    let (digits, exponent) = digits_exponent;
    let sign = if value.is_sign_negative() { "-" } else { "" };
    let mut sci = sign.to_owned();
    scientific(&mut sci, &digits, exponent);
    let mut fix = sign.to_owned();
    if exponent >= 0 && digits.len() <= exponent as usize + 1 {
        // The libstdc++ fixed form of a large integer prints the exact value of
        // the double, not the shortest digits followed by zeros.
        let _ = write!(fix, "{:.0}", value.abs());
    } else {
        fixed(&mut fix, &digits, exponent);
    }
    // Measured on the reference toolchain: scientific wins when it is shorter,
    // and on a tie when the exponent is positive.
    if sci.len() < fix.len() || (sci.len() == fix.len() && exponent > 0) {
        sci
    } else {
        fix
    }
}

/// Print like `std::to_chars(double)`: the shortest text that reads back exactly.
pub fn shortest(value: f64) -> String {
    special(value).unwrap_or_else(|| shortest_text(value, decompose(&format!("{:e}", value.abs()))))
}

/// Print like `std::to_chars(float)`.
pub fn shortest_f32(value: f32) -> String {
    special(f64::from(value)).unwrap_or_else(|| {
        shortest_text(f64::from(value), decompose(&format!("{:e}", value.abs())))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn general_matches_printf_g() {
        let cases: [(f64, usize, &str); 16] = [
            (0.5, 6, "0.5"),
            (100000., 6, "100000"),
            (1000000., 6, "1e+06"),
            (123456.7, 6, "123457"),
            (0.0001, 6, "0.0001"),
            (0.00001, 6, "1e-05"),
            (1.5e-7, 6, "1.5e-07"),
            (-2.25, 6, "-2.25"),
            (1. / 3., 6, "0.333333"),
            (1. / 3., 17, "0.33333333333333331"),
            (0.1, 17, "0.10000000000000001"),
            (1e100, 6, "1e+100"),
            (299792458., 12, "299792458"),
            (9.9999995, 6, "10"),
            (123., 0, "1e+02"),
            (-0., 6, "-0"),
        ];
        for (value, precision, text) in cases {
            assert_eq!(general(value, precision), text, "{value} at {precision}");
        }
        assert_eq!(fixed_point(0., 6), "0.000000");
        assert_eq!(fixed_point(-1.5, 2), "-1.50");
        assert_eq!(scientific_point(12345., 2), "1.23e+04");
        assert_eq!(scientific_point(0., 3), "0.000e+00");
        assert_eq!(scientific_point(1e-7, 1), "1.0e-07");
        assert_eq!(stream(f64::NAN), "nan");
        assert_eq!(stream(f64::NEG_INFINITY), "-inf");
    }

    #[test]
    fn shortest_matches_to_chars() {
        // Each text was printed by std::to_chars of the reference toolchain.
        let cases: [(f64, &str); 22] = [
            (1., "1"),
            (0.1, "0.1"),
            (100., "100"),
            (1e5, "1e+05"),
            (123456., "123456"),
            (1e6, "1e+06"),
            (1e15, "1e+15"),
            (1e22, "1e+22"),
            (1e-4, "1e-04"),
            (1e-5, "1e-05"),
            (1.5e-7, "1.5e-07"),
            (123456789., "123456789"),
            (12345678901234567890., "12345678901234567168"),
            (5e-324, "5e-324"),
            (0., "0"),
            (-0., "-0"),
            (0.00012345, "0.00012345"),
            (3e-4, "3e-04"),
            (100000.5, "100000.5"),
            (1200000., "1.2e+06"),
            (-0.25, "-0.25"),
            (f64::MAX, "1.7976931348623157e+308"),
        ];
        for (value, text) in cases {
            assert_eq!(shortest(value), text);
            assert_eq!(shortest(value).parse::<f64>().unwrap(), value);
        }
        assert_eq!(shortest_f32(0.1), "0.1");
        assert_eq!(shortest_f32(1e10), "1e+10");
        assert_eq!(shortest_f32(1e5), "1e+05");
    }
}
