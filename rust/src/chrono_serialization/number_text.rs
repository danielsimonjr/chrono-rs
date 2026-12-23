// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The numbers that the C++ library reads at the start of a text, as `ChArchiveInXML`
//! uses them: `std::stoi`, `std::stoul` and `std::stoull` with a 64-bit `unsigned long`,
//! and `std::from_chars` for reals. What follows the number is ignored.

/// The sign and the magnitude of `strtol` in base 10: blanks and one sign may precede
/// the digits. None without a digit; the magnitude is None when it is over `u64::MAX`.
fn integer(text: &[u8]) -> Option<(bool, Option<u64>)> {
    let blanks = text
        .iter()
        .take_while(|c| matches!(c, b' ' | b'\t'..=b'\r'))
        .count();
    let text = &text[blanks..];
    let sign = usize::from(matches!(text.first(), Some(b'+' | b'-')));
    let digits = text[sign..].iter().take_while(|c| c.is_ascii_digit());
    let mut any = false;
    let mut value = Some(0u64);
    for c in digits {
        any = true;
        value = value
            .and_then(|v| v.checked_mul(10))
            .and_then(|v| v.checked_add(u64::from(c - b'0')));
    }
    any.then_some((text.first() == Some(&b'-'), value))
}

/// `std::stoi`: None for its exceptions.
pub fn stoi(text: &[u8]) -> Option<i32> {
    let (negative, value) = integer(text)?;
    let value = i64::try_from(value?).ok()?;
    i32::try_from(if negative { -value } else { value }).ok()
}

/// `std::stoull`, and `std::stoul` where `unsigned long` has 64 bits: a minus sign
/// negates the unsigned value. None for its exceptions.
pub fn stoull(text: &[u8]) -> Option<u64> {
    let (negative, value) = integer(text)?;
    value.map(|v| if negative { v.wrapping_neg() } else { v })
}

/// The text of the decimal number at the start: digits with a point, and an exponent
/// when it has a digit. Also whether a digit of the mantissa is not zero.
fn decimal(text: &[u8]) -> Option<(&str, bool)> {
    let digits = |from: usize| {
        text[from..]
            .iter()
            .take_while(|c| c.is_ascii_digit())
            .count()
    };
    let start = usize::from(text.first() == Some(&b'-'));
    let whole = digits(start);
    let mut end = start + whole;
    if text.get(end) == Some(&b'.') {
        let fraction = digits(end + 1);
        if whole + fraction == 0 {
            return None;
        }
        end += 1 + fraction;
    } else if whole == 0 {
        return None;
    }
    let nonzero = text[start..end].iter().any(|c| matches!(c, b'1'..=b'9'));
    if matches!(text.get(end), Some(b'e' | b'E')) {
        let sign = usize::from(matches!(text.get(end + 1), Some(b'+' | b'-')));
        let exponent = digits(end + 1 + sign);
        if exponent > 0 {
            end += 1 + sign + exponent;
        }
    }
    Some((std::str::from_utf8(&text[..end]).ok()?, nonzero))
}

/// `inf`, `infinity` or `nan` in any case, after an optional minus sign.
fn special(text: &[u8]) -> Option<f64> {
    let negative = text.first() == Some(&b'-');
    let name = text.get(usize::from(negative)..)?.get(..3)?;
    let value = if name.eq_ignore_ascii_case(b"inf") {
        f64::INFINITY
    } else if name.eq_ignore_ascii_case(b"nan") {
        f64::NAN
    } else {
        return None;
    };
    Some(if negative { -value } else { value })
}

/// `std::from_chars` of a `double`: no blank and no plus sign may precede the number.
/// None for an error: no number, or a number that rounds to infinity or to zero.
pub fn from_chars_f64(text: &[u8]) -> Option<f64> {
    if let Some(value) = special(text) {
        return Some(value);
    }
    let (number, nonzero) = decimal(text)?;
    let value: f64 = number.parse().ok()?;
    (value.is_finite() && (value != 0.0 || !nonzero)).then_some(value)
}

/// `std::from_chars` of a `float`: see [from_chars_f64].
pub fn from_chars_f32(text: &[u8]) -> Option<f32> {
    if let Some(value) = special(text) {
        return Some(value as f32);
    }
    let (number, nonzero) = decimal(text)?;
    let value: f32 = number.parse().ok()?;
    (value.is_finite() && (value != 0.0 || !nonzero)).then_some(value)
}
