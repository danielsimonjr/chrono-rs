//! The 256-bit floating-point numbers with which V-HACD decides on which side
//! of a face a point lies when double precision cannot.

const N: usize = 4;

/// `Googol`: `sign * mantissa * 2^exponent`, with a binary point after the
/// top two bits of the 256-bit mantissa.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Googol {
    negative: bool,
    exponent: i32,
    mantissa: [u64; N],
}

/// The mantissa in `[0.5, 1)` and exponent of a finite value, as `frexp`.
fn frexp(value: f64) -> (f64, i32) {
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

fn ldexp(value: f64, exponent: i32) -> f64 {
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

fn normalize(m: &mut [u64; N]) -> i32 {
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
        if n > 0 {
            let mut carry = 0;
            for x in m.iter_mut().rev() {
                let a = *x;
                *x = (a << n) | carry;
                carry = a >> (64 - n);
            }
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

impl From<f64> for Googol {
    fn from(value: f64) -> Self {
        let (mantissa, exponent) = frexp(value);
        Self {
            negative: value < 0.,
            exponent,
            mantissa: [((1u64 << 62) as f64 * mantissa.abs()) as u64, 0, 0, 0],
        }
    }
}

impl From<Googol> for f64 {
    fn from(value: Googol) -> f64 {
        let mantissa = (1. / (1u64 << 62) as f64) * value.mantissa[0] as f64;
        ldexp(mantissa, value.exponent) * if value.negative { -1. } else { 1. }
    }
}

impl std::ops::Neg for Googol {
    type Output = Self;
    fn neg(mut self) -> Self {
        self.negative = !self.negative;
        self
    }
}

impl std::ops::Add for Googol {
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
        let bits = normalize(&mut sum);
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

impl std::ops::Sub for Googol {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        self + -other
    }
}

impl std::ops::Mul for Googol {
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
        let bits = product[0].leading_zeros() - 2;
        let mut carry = 0;
        for x in product.iter_mut().rev() {
            let a = *x;
            *x = (a << bits) | carry;
            carry = a >> (64 - bits);
        }
        let mut mantissa = [0; N];
        mantissa.copy_from_slice(&product[..N]);
        Self {
            negative: self.negative != other.negative,
            exponent: self.exponent + other.exponent - (bits as i32 - 2),
            mantissa,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_what_double_precision_drops() {
        let g = |x: f64| Googol::from(x);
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
    }
}
