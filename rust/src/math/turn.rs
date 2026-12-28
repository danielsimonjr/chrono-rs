//! Host-independent circular sampling for tire shell nodes and lug attachments.
//! A one-ulp change in a node position can reverse the ordering of nearly equal triangle fits.

/// A leading value and its low-order correction. Intermediate arguments stay within a
/// single turn, so range reduction needs at most four quarter turns.
#[derive(Clone, Copy)]
struct Pair(f64, f64);

impl Pair {
    fn add(self, rhs: Self) -> Self {
        let s = self.0 + rhs.0;
        let b = s - self.0;
        let low = (self.0 - (s - b)) + (rhs.0 - b) + (self.1 + rhs.1);
        let hi = s + low;
        Self(hi, (s - hi) + low)
    }

    fn mul(self, rhs: Self) -> Self {
        let p = self.0 * rhs.0;
        let low = self.0.mul_add(rhs.0, -p) + (self.0 * rhs.1 + self.1 * rhs.0);
        Self(p, low)
    }

    fn div(self, divisor: f64) -> Self {
        let q = self.0 / divisor;
        Self(q, ((-q).mul_add(divisor, self.0) + self.1) / divisor)
    }
}

pub(crate) fn turn_sin_cos(angle: f64) -> (f64, f64) {
    use std::f64::consts::{FRAC_2_PI, FRAC_PI_2, TAU};
    if angle.abs() > TAU {
        return angle.sin_cos();
    }
    if angle == 0. {
        return (angle, 1.);
    }
    let quadrant = (angle * FRAC_2_PI).round();
    // The low part of π/2, added after subtracting its nearest binary64 value.
    let x = Pair(
        (-quadrant).mul_add(FRAC_PI_2, angle),
        -quadrant * 6.123_233_995_736_766e-17,
    );
    let neg_square = x.mul(Pair(-x.0, -x.1));
    // Taylor series on [-π/4,π/4]. After degree 24 the next cosine term is below 5e-30.
    let mut sine = x;
    let mut cosine = Pair(1., 0.);
    let (mut s, mut c) = (sine, cosine);
    for i in 1..=12 {
        let k = f64::from(2 * i);
        s = s.mul(neg_square).div(k * (k + 1.));
        c = c.mul(neg_square).div(k * (k - 1.));
        sine = sine.add(s);
        cosine = cosine.add(c);
    }
    match (quadrant as i32).rem_euclid(4) {
        0 => (sine.0, cosine.0),
        1 => (cosine.0, -sine.0),
        2 => (-sine.0, -cosine.0),
        _ => (-cosine.0, sine.0),
    }
}

#[cfg(test)]
mod tests {
    use super::turn_sin_cos;
    use std::f64::consts::{FRAC_PI_4, PI, TAU};

    #[test]
    fn tire_shell_samples_and_quadrants() {
        // The nodes on either side of HMMWV tire lug 128 use samples 27 and 28 of 90.
        for (angle, sin, cos) in [
            (FRAC_PI_4, 0x3fe6_a09e_667f_3bcc, 0x3fe6_a09e_667f_3bcd),
            (
                TAU * 27. / 90.,
                0x3fee_6f0e_1344_5500,
                0xbfd3_c6ef_372f_e94e,
            ),
            (
                TAU * 28. / 90.,
                0x3fed_ab7d_7997_cb58,
                0xbfd7_f98d_eee5_9682,
            ),
            (PI, 0x3ca1_a626_3314_5c07, 0xbff0_0000_0000_0000),
            (1.5 * PI, 0xbff0_0000_0000_0000, 0xbcaa_7939_4c9e_8a0a),
            (TAU, 0xbcb1_a626_3314_5c07, 0x3ff0_0000_0000_0000),
        ] {
            let (s, c) = turn_sin_cos(angle);
            assert_eq!(s.to_bits(), sin);
            assert_eq!(c.to_bits(), cos);
            assert_eq!(turn_sin_cos(-angle), (-s, c));
        }
        assert!(turn_sin_cos(-0.).0.is_sign_negative());
    }
}
