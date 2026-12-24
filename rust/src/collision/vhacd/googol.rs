//! The 256-bit floating-point numbers with which the hull builders of V-HACD
//! and HACDv2 decide on which side of a face a point lies when double
//! precision cannot.

const N: usize = 4;

/// `Googol`: `sign * mantissa * 2^exponent`, with a binary point after the
/// top two bits of the 256-bit mantissa.
///
/// `QUIRK` gives `dgGoogol` of HACDv2 as compiled for x86-64. Its
/// `NormalizeMantissa` (dgGoogol.cpp) shifts by 64 bits, which is undefined
/// and leaves the word unshifted on that processor, where the top word is
/// already normalized. Each word is then or-ed with the one below it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Googol<const QUIRK: bool = false> {
    negative: bool,
    exponent: i32,
    mantissa: [u64; N],
}

/// The mantissa in `[0.5, 1)` and exponent of a finite value, as `frexp`.
pub(in crate::collision) fn frexp(value: f64) -> (f64, i32) {
    if value == 0. {
        return (value, 0);
    }
    let (scaled, shift) = if value.abs() < f64::MIN_POSITIVE {
        (value * 2f64.powi(64), 64)
    } else {
        (value, 0)
    };
    let bits = scaled.to_bits();
    let exponent = ((bits >> 52) & 0x7FF) as i32 - 1022;
    let mantissa = f64::from_bits((bits & !(0x7FF << 52)) | (1022 << 52));
    (mantissa, exponent - shift)
}

pub(in crate::collision) fn ldexp(value: f64, exponent: i32) -> f64 {
    // Two factors keep each power of two representable.
    let half = (exponent / 2).clamp(-1000, 1000);
    let rest = (exponent - half).clamp(-1000, 1000);
    value * 2f64.powi(half) * 2f64.powi(rest)
}

fn negate(m: &mut [u64; N]) {
    let mut carry = 1;
    for x in m.iter_mut().rev() {
        let a = (!*x).wrapping_add(carry);
        if a != 0 {
            carry = 0;
        }
        *x = a;
    }
}

fn shift_right(m: &mut [u64; N], mut bits: i32) {
    let mut carry = if (m[0] as i64) < 0 { u64::MAX } else { 0 };
    while bits >= 64 {
        m.copy_within(0..N - 1, 1);
        m[0] = carry;
        bits -= 64;
        if m.iter().all(|&x| x == carry) {
            return;
        }
    }
    if bits > 0 {
        carry <<= 64 - bits;
        for x in m.iter_mut() {
            let a = *x;
            *x = (a >> bits) | carry;
            carry = a << (64 - bits);
        }
    }
}

/// Shift the words left by `bits`, with the shift counts modulo 64 as on
/// x86-64.
fn shift_left(m: &mut [u64], bits: i32) {
    let mut carry = 0;
    for x in m.iter_mut().rev() {
        let a = *x;
        *x = a.wrapping_shl(bits as u32) | carry;
        carry = a.wrapping_shr((64 - bits) as u32);
    }
}

fn normalize<const QUIRK: bool>(m: &mut [u64; N]) -> i32 {
    let mut bits = 0;
    if ((m[0].wrapping_mul(2)) as i64) < 0 {
        shift_right(m, 1);
        return 1;
    }
    let lowest = -64 * N as i32;
    while m[0] == 0 && bits > lowest {
        bits -= 64;
        m.copy_within(1..N, 0);
        m[N - 1] = 0;
    }
    if bits > lowest {
        let n = m[0].leading_zeros() as i32 - 2;
        if QUIRK || n > 0 {
            shift_left(m, n);
            bits -= n;
        } else if n < 0 {
            let shift = -n;
            let mut carry = 0;
            for x in m.iter_mut() {
                let a = *x;
                *x = (a >> shift) | carry;
                carry = a << (64 - shift);
            }
            bits -= n;
        }
    }
    bits
}

impl<const QUIRK: bool> From<f64> for Googol<QUIRK> {
    fn from(value: f64) -> Self {
        let (mantissa, exponent) = frexp(value);
        Self {
            negative: value < 0.,
            exponent,
            mantissa: [((1u64 << 62) as f64 * mantissa.abs()) as u64, 0, 0, 0],
        }
    }
}

impl<const QUIRK: bool> From<Googol<QUIRK>> for f64 {
    fn from(value: Googol<QUIRK>) -> f64 {
        let mantissa = (1. / (1u64 << 62) as f64) * value.mantissa[0] as f64;
        ldexp(mantissa, value.exponent) * if value.negative { -1. } else { 1. }
    }
}

impl<const QUIRK: bool> std::ops::Neg for Googol<QUIRK> {
    type Output = Self;
    fn neg(mut self) -> Self {
        self.negative = !self.negative;
        self
    }
}

impl<const QUIRK: bool> std::ops::Add for Googol<QUIRK> {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        if self.mantissa[0] == 0 || other.mantissa[0] == 0 {
            return if other.mantissa[0] != 0 { other } else { self };
        }
        let signed = |g: &Self| {
            let mut m = g.mantissa;
            if g.negative {
                negate(&mut m);
            }
            m
        };
        let (mut a, mut b) = (signed(&self), signed(&other));
        let difference = self.exponent - other.exponent;
        let exponent = self.exponent.max(other.exponent);
        if difference > 0 {
            shift_right(&mut b, difference);
        } else if difference < 0 {
            shift_right(&mut a, -difference);
        }
        let mut sum = [0; N];
        let mut carry = false;
        for i in (0..N).rev() {
            let (partial, first) = a[i].overflowing_add(b[i]);
            let (total, second) = partial.overflowing_add(u64::from(carry));
            sum[i] = total;
            carry = first | second;
        }
        let negative = (sum[0] as i64) < 0;
        if negative {
            negate(&mut sum);
        }
        let bits = normalize::<QUIRK>(&mut sum);
        if bits <= -64 * N as i32 {
            Self {
                mantissa: sum,
                ..Self::default()
            }
        } else {
            Self {
                negative,
                exponent: exponent + bits,
                mantissa: sum,
            }
        }
    }
}

impl<const QUIRK: bool> std::ops::Sub for Googol<QUIRK> {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        self + -other
    }
}

impl<const QUIRK: bool> std::ops::Mul for Googol<QUIRK> {
    type Output = Self;
    fn mul(self, other: Self) -> Self {
        if self.mantissa[0] == 0 || other.mantissa[0] == 0 {
            return Self::from(0.);
        }
        let mut product = [0u64; 2 * N];
        for i in (0..N).rev() {
            let mut carry = 0u128;
            for j in (0..N).rev() {
                let term = u128::from(self.mantissa[i]) * u128::from(other.mantissa[j])
                    + u128::from(product[i + j + 1])
                    + carry;
                product[i + j + 1] = term as u64;
                carry = term >> 64;
            }
            product[i] = carry as u64;
        }
        let bits = product[0].leading_zeros().min(63) as i32 - 2;
        shift_left(&mut product, bits);
        let mut mantissa = [0; N];
        mantissa.copy_from_slice(&product[..N]);
        Self {
            negative: self.negative != other.negative,
            exponent: self.exponent + other.exponent - (bits - 2),
            mantissa,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_what_double_precision_drops() {
        let g = |x: f64| Googol::<false>::from(x);
        for x in [0., 1., -1.5, 1e-300, 3.75e200, 5e-324, 0.1] {
            assert_eq!(f64::from(g(x)), x);
        }
        // (1 + e)(1 - e) - 1 = -e^2, lost in double precision for this e.
        let e = 2f64.powi(-60);
        let small = (g(1.) + g(e)) * (g(1.) - g(e)) - g(1.);
        assert_eq!(f64::from(small), -e * e);
        assert_eq!(f64::from(g(0.1) - g(0.1)), 0.);
        assert_eq!(f64::from(g(1e20) + g(-1.) - g(1e20)), -1.);
        assert_eq!(f64::from(g(1e200) + g(1e-200)), 1e200);
        // One plus a number that fills the second word needs no shift.
        let q = |x: f64| Googol::<true>::from(x);
        let e = 2f64.powi(-1) - 2f64.powi(-54);
        let tail = 2f64.powi(-64);
        assert_eq!(f64::from(g(1.) + g(e * tail) - g(1.)), e * tail);
        assert_ne!(f64::from(q(1.) + q(e * tail) - q(1.)), e * tail);
    }
}
