//! Host-independent angles for serialized Cardan rotations, tire shell nodes and lug attachments.
//! A one-ulp change in a node position can reverse the ordering of nearly equal triangle fits.

use std::f64::consts::TAU;

/// Each lug offset is a fraction of the spacing between copies. Keep the original
/// multiplication order for offsets through one revolution, including seam points.
/// Reduce larger offsets before scaling to avoid overflow and loss of the base angle.
pub(crate) fn lug_angle(phi: f64, copies: usize, offset: f64) -> f64 {
    let n = copies as f64;
    let fraction = if offset.abs() > n { offset % n } else { offset };
    phi + fraction * (TAU / n)
}

/// A leading value and its low-order correction.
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

/// Sine and cosine of an angle in radians. Through ten full turns in
/// either direction this uses a fixed evaluation order for replay inputs.
/// Larger angles use the platform sine and cosine.
pub fn turn_sin_cos(angle: f64) -> (f64, f64) {
    use std::f64::consts::{FRAC_2_PI, FRAC_PI_2};
    // The OP4 stiffness generator reaches 0.3 * 14 * 14 radians. Ten turns
    // keep the quadrant index bounded by 40 and cover every matrix entry.
    if !angle.is_finite() || angle.abs() > 10. * TAU {
        return angle.sin_cos();
    }
    if angle == 0. {
        return (angle, 1.);
    }
    let quadrant = (angle * FRAC_2_PI).round();
    // Subtract π/2 in three pieces. The small residual decides the rounding
    // when a seam lies one representable angle beyond a full turn.
    // Retain the product error in the correction. At 29 quarter turns the
    // remaining angle is only 6.2e-19 rad, much smaller than the correction.
    let low = Pair(6.123_233_995_736_766e-17, -1.497_384_904_859_169_8e-33);
    let x = Pair((-quadrant).mul_add(FRAC_PI_2, angle), 0.).add(Pair(-quadrant, 0.).mul(low));
    let (sine, cosine) = series(x);
    match (quadrant as i32).rem_euclid(4) {
        0 => (sine.0, cosine.0),
        1 => (cosine.0, -sine.0),
        2 => (-sine.0, -cosine.0),
        _ => (-cosine.0, sine.0),
    }
}

fn series(x: Pair) -> (Pair, Pair) {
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
    (sine, cosine)
}

/// Evaluate motor setpoints with the same angular grid as the compiled
/// reference. Keep the low parts of both grid values in the addition
/// formulas. A one-bit change can select another BB iterate.
pub(crate) fn motor_sin_cos(x: f64) -> (f64, f64) {
    if x.abs() <= 1. / 64. {
        return super::increment_sin_cos(x);
    }
    if !(0.125..=std::f64::consts::FRAC_PI_4).contains(&x.abs()) {
        return turn_sin_cos(x);
    }
    let k = (x * 128.).round() / 128.;
    let (sin, cos) = series(Pair(k, 0.));
    // |u| <= 1/256. Expand sin(u) and 1 - cos(u) separately so the
    // latter retains its leading digits near a grid point.
    let u = x - k;
    let z = u * u;
    let s = u + u * z * (-1. / 6. + z * (1. / 120. - z / 5040.));
    let d = z * (0.5 + z * (-1. / 24. + z / 720.));
    let ds = (-d).mul_add(sin.0, s.mul_add(cos.1, sin.1));
    let dc = (-d).mul_add(cos.0, (-s).mul_add(sin.1, cos.1));
    (
        sin.0 + s.mul_add(cos.0, ds),
        cos.0 + (-s).mul_add(sin.0, dc),
    )
}

/// Keep the middle XYZ angle independent of the host asin implementation.
/// The caller has checked and clamped the sine to [-1, 1].
pub(crate) fn cardan_asin(sine: f64) -> f64 {
    if sine.abs() < 1e-8 {
        return sine;
    }
    // For |s| > 1/2 use asin(s) = π/2 - 2 asin(sqrt((1-s)/2))
    // on the positive half-axis. Keep the square root's rounding residual.
    let a = sine.abs();
    let x = if a > 0.5 {
        let t = (1. - a) * 0.5;
        if t == 0. {
            return std::f64::consts::FRAC_PI_2.copysign(sine);
        }
        let root = t.sqrt();
        Pair(root, (-root).mul_add(root, t) / (2. * root))
    } else {
        Pair(a, 0.)
    };
    // Every term is at most a quarter of its predecessor on [0, 1/2].
    // Through degree 55 the remaining tail is below 2e-20.
    let square = x.mul(x);
    let mut term = x;
    let mut sum = x;
    for n in 1..=27 {
        let k = f64::from(2 * n);
        term = term
            .mul(square)
            .mul(Pair((k - 1.) * (k - 1.), 0.))
            .div(k * (k + 1.));
        sum = sum.add(term);
    }
    if a > 0.5 {
        sum = Pair(std::f64::consts::FRAC_PI_2, 6.123_233_995_736_766e-17)
            .add(Pair(-2. * sum.0, -2. * sum.1));
    }
    sum.0.copysign(sine)
}

/// Cardan XYZ angles appear as binary64 values in SERIES files. Use a fixed
/// atan2 evaluation order so a platform libm change cannot alter the file.
/// The arguments are finite products of components of a unit quaternion.
pub(crate) fn cardan_atan2(y: f64, x: f64) -> f64 {
    atan2_impl(y, x, true)
}

/// Camber feeds back into the next tire load. Carry both parts of the
/// residual through the last addition, including near a grid midpoint.
pub(crate) fn camber_atan2(y: f64, x: f64) -> f64 {
    atan2_impl(y, x, false)
}

fn atan2_impl(y: f64, x: f64, series: bool) -> f64 {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
    if y == 0. {
        return (if x.is_sign_negative() { PI } else { 0. }).copysign(y);
    }

    // atan(i / 16), rounded to binary64, followed by the rounded residual.
    const BASE: [Pair; 17] = [
        Pair(0.0, 0.0),
        Pair(0.06241880999595735, -1.5490756308295046e-18),
        Pair(0.12435499454676144, -3.1253241424539383e-18),
        Pair(0.18534794999569476, 4.180692268843079e-18),
        Pair(0.24497866312686414, 1.0698755618734451e-17),
        Pair(0.3028848683749714, -1.1010827903001369e-17),
        Pair(0.35877067027057225, -2.4623815582638635e-17),
        Pair(0.4124104415973873, -1.587652227770689e-17),
        Pair(0.4636476090008061, 2.2698777452961687e-17),
        Pair(0.5123894603107377, -2.5462781472855804e-17),
        Pair(0.5585993153435624, -5.4556305485916264e-18),
        Pair(0.6022873461349642, 2.950430737228402e-17),
        Pair(0.6435011087932844, 1.5834785051444286e-17),
        Pair(0.6823165548747481, 6.943223671560008e-18),
        Pair(0.7188299996216245, -2.1478388444456983e-17),
        Pair(0.7531512809621944, -2.4256934659182068e-17),
        Pair(FRAC_PI_4, 3.061616997868383e-17),
    ];
    let (a, b) = (y.abs(), x.abs());
    let (num, den) = (a.min(b), a.max(b));
    // Near gimbal lock both arguments can be tiny. Scale by a power of
    // two so the residual in Pair::div does not underflow before division.
    const SCALE: f64 = f64::from_bits((1023 + 512) << 52);
    let factor = if den < 1. / SCALE { SCALE } else { 1. };
    let ratio = Pair(num * factor, 0.).div(den * factor);
    let index = (ratio.0 * 16.).round() as usize;
    let k = index as f64 / 16.;
    let base = BASE[index];
    // atan(u) = atan(k) + atan((u - k) / (1 + k u)). Keep the
    // correction separate until the final addition to the grid value.
    let numerator = ratio.add(Pair(-k, 0.));
    let denominator = ratio.mul(Pair(k, 0.)).add(Pair(1., 0.));
    let mut t = numerator.div(denominator.0);
    t = t.add(Pair(-t.0 * denominator.1 / denominator.0, 0.));
    // |t| <= 1/32. The omitted degree-15 term is below 2e-24.
    let neg_square = t.mul(Pair(-t.0, -t.1));
    let mut correction = t.add(Pair(base.1, 0.));
    let mut term = t;
    for n in 1..=6 {
        term = term.mul(neg_square);
        correction = correction.add(term.div(f64::from(2 * n + 1)));
    }
    // SERIES uses the rounded correction in its byte-level fixture.
    if series {
        correction.1 = 0.;
    }
    let mut angle = Pair(base.0, 0.).add(correction);
    if a > b {
        angle = Pair(FRAC_PI_2, 6.123_233_995_736_766e-17).add(Pair(-angle.0, -angle.1));
    }
    if x < 0. {
        angle = Pair(PI, 1.224_646_799_147_353_2e-16).add(Pair(-angle.0, -angle.1));
    }
    angle.0.copysign(y)
}

/// Evaluate the rolling resistance factor without host tanh rounding.
/// Use expm1(-2|ω|) near zero and its positive counterpart above unity.
pub(crate) fn rolling_tanh(omega: f64) -> f64 {
    let speed = omega.abs();
    if speed < 1e-9 {
        return omega;
    }
    if speed >= 20. {
        return 1.0_f64.copysign(omega);
    }
    let x = if speed < 1. { -2. * speed } else { 2. * speed };
    // Split off whole powers of two, keeping the low part of ln(2).
    let k = (x * std::f64::consts::LOG2_E).round();
    let r = Pair(x, 0.).add(Pair(-k, 0.).mul(Pair(std::f64::consts::LN_2, 2.3190468138462996e-17)));
    let t = r.0;
    let h = t * 0.5;
    let q = t * h;
    // B = 3 (h coth(h) - 1)/h², q = 2h². Fit B(q) with a degree-five
    // minimax polynomial with constant term 1 on [0, 0.347²/2], covering
    // |t| <= ln(2)/2. Use Estrin's scheme to round the three pairs
    // independently and combine them in increasing powers of q.
    let lo = q.mul_add(-0.03333333333333313, 1.);
    let mid = q.mul_add(-7.936507578694872e-5, 0.0015873015872548183);
    let high = q.mul_add(-2.0109924575833114e-7, 4.008217831357606e-6);
    let sq = q * q;
    let b = (sq * sq).mul_add(high, sq.mul_add(mid, lo));
    // exp(t)-1 = 2/(coth(h)-1). Separate its leading t before rounding.
    // Round each denominator once, including the subtraction.
    let den = (-h).mul_add(b, 3.);
    let err = q * ((b - den) / (-t).mul_add(den, 6.));
    let extra = if k == 0. {
        (-t).mul_add(err, q)
    } else {
        q - t.mul_add(err - r.1, -r.1)
    };
    // Reconstruct expm1(x) = 2^k (1 + t + extra) - 1. Group the
    // subtractions with terms of similar size to limit cancellation.
    let scale = f64::from_bits(((1023 + k as i32) as u64) << 52);
    let z = if k == 0. {
        t + extra
    } else if k < -1. {
        // At scale <= 1/4 the exponential is far from one. Reconstruct it
        // before subtracting one, as in the native rolling resistance term.
        scale * (1. + (t + extra)) - 1.
    } else if k == -1. {
        scale * (t + extra) + (scale - 1.)
    } else if k >= 20. {
        scale * (1. + (t + (extra - 1. / scale)))
    } else {
        scale * ((t + extra) + (1. - 1. / scale))
    };
    let value = if speed < 1. {
        -z / (z + 2.)
    } else {
        1. - 2. / (z + 2.)
    };
    value.copysign(omega)
}

#[cfg(test)]
mod tests {
    use super::{cardan_asin, cardan_atan2, lug_angle, turn_sin_cos};
    use std::f64::consts::{FRAC_PI_4, PI, TAU};

    #[test]
    fn motor_half_angles_match_the_compiled_pitman_drive() {
        for (x, s, c) in [
            (0.14454968056419923, 0.14404682133369673, 0.9895708732898609),
            (0.14676404708290078, 0.14623773899178277, 0.9892494749528914),
            (0.13619914724606538, 0.1357784505576788, 0.9907392252071965),
            (0.15084257941057325, 0.15027119748100565, 0.988644813473284),
        ] {
            assert_eq!(super::motor_sin_cos(x), (s, c));
            assert_eq!(super::motor_sin_cos(-x), (-s, c));
        }
        for i in -2048..=2048 {
            let a = f64::from(i) / 2048.;
            let (s, c) = super::motor_sin_cos(a);
            assert!(s.to_bits().abs_diff(a.sin().to_bits()) <= 2);
            assert!(c.to_bits().abs_diff(a.cos().to_bits()) <= 2);
        }
    }

    #[test]
    fn tire_moments_retain_small_angles_and_signed_wheel_speeds() {
        use super::{camber_atan2, rolling_tanh};
        for i in -4096..=4096 {
            let speed = f64::from(i) / 200.;
            let angle = speed / 256.;
            assert!(
                camber_atan2(angle, 1.)
                    .to_bits()
                    .abs_diff(angle.atan2(1.).to_bits())
                    <= 1
            );
            assert!(
                rolling_tanh(speed)
                    .to_bits()
                    .abs_diff(speed.tanh().to_bits())
                    <= 4
            );
        }
        for x in [-0., 0., -1e-15, 1e-15, -20., 20.] {
            assert_eq!(rolling_tanh(x).to_bits(), x.tanh().to_bits());
        }
    }

    #[test]
    fn rolling_resistance_during_reverse_acceleration() {
        // Two wheel speeds before the shift to forward drive.
        for (speed, factor) in [
            (-0.10425290691995112, -0.10387684498704122),
            (-0.13008039905354216, -0.12935163825697057),
        ] {
            assert_eq!(super::rolling_tanh(speed), factor);
        }
    }

    #[test]
    fn rolling_resistance_at_parking_replay_speeds() {
        // TMeasy wheel speeds from the first two seconds of the parking brake
        // replay. Keep the Linux rounding on both sides of the scale change.
        for (omega, expected) in [
            (0.055503952988463605, 0.05544702633469648),
            (0.12422353218605353, 0.12358846733213237),
            (0.22981072683414938, 0.22584874117295445),
            (0.20834319444426605, 0.20538012113558227),
            (0.5276096434579063, 0.4835517706873971),
            (0.5247583323549228, 0.48136414947851214),
            (0.5393965788610996, 0.49253106341756037),
            (0.9454981529667523, 0.7377381739915904),
        ] {
            for sign in [-1., 1.] {
                assert_eq!(super::rolling_tanh(sign * omega), sign * expected);
            }
        }
    }

    #[test]
    fn cardan_pitch_matches_series() {
        // Beam node 9, frame 1. Windows asin rounds one step higher.
        assert_eq!(cardan_asin(0.644220987844438), 0.7000043154166969);
        for a in [
            0.,
            f64::from_bits(1),
            0.5_f64.next_down(),
            0.5,
            0.5_f64.next_up(),
            1_f64.next_down(),
            1.,
        ] {
            for x in [a, -a] {
                assert!(cardan_asin(x).to_bits().abs_diff(x.asin().to_bits()) <= 1);
                assert_eq!(cardan_asin(x).is_sign_negative(), x.is_sign_negative());
            }
        }
    }

    #[test]
    fn cardan_quadrants_and_series_rounding() {
        // Compiled output-hdf5.SERIES pendulum, frame 0. The Windows
        // system atan2 rounds this to the adjacent value 0.3.
        let angle = cardan_atan2(0.29552020666133955, 0.9553364891256059);
        assert_eq!(angle.to_bits(), 0.3_f64.next_up().to_bits());
        for y in [-0., 0., -1., 1.] {
            for x in [-0., 0., -1., 1.] {
                assert_eq!(cardan_atan2(y, x).to_bits(), y.atan2(x).to_bits());
            }
        }
        let tiny = f64::from_bits(1);
        assert_eq!(cardan_atan2(tiny, 3. * tiny), cardan_atan2(1., 3.));
        for i in -512..=512 {
            let u = f64::from(i) / 512.;
            for (y, x) in [(u, 1.), (u, -1.), (1., u), (-1., u)] {
                assert!(cardan_atan2(y, x).to_bits().abs_diff(y.atan2(x).to_bits()) <= 1);
            }
        }
    }

    #[test]
    fn last_lug_seam_and_multiple_turns() {
        let phi = TAU * 13. / 14.;
        let seam = lug_angle(phi, 14, 1.);
        assert_eq!(seam, TAU.next_up());
        let (sin, cos) = turn_sin_cos(seam);
        assert_eq!(sin.to_bits(), 0x3cc7_2cec_e675_d1fd);
        assert_eq!(cos, 1.);
        for offset in [29., 141., 14. * 1e9 + 1.] {
            assert_eq!(lug_angle(phi, 14, offset), seam);
            assert_eq!(lug_angle(phi, 14, -offset), lug_angle(phi, 14, -1.));
        }
        // A two-turn angle can occur when the base and the offset are both near one turn.
        assert_eq!(lug_angle(phi, 14, 14.), phi + TAU);
        for angle in [
            phi + TAU,
            lug_angle(phi, 14, f64::MAX),
            lug_angle(0., 1, -f64::MAX),
        ] {
            let (sin, cos) = turn_sin_cos(angle);
            assert!((sin * sin + cos * cos - 1.).abs() <= 2. * f64::EPSILON);
        }
    }

    #[test]
    fn imposed_motion_and_op4_angles() {
        // Cardan ZYX at the forward sample in link_mate case 11. The two
        // stiffness entries at (9, 12) and (12, 9) share the second angle.
        for (angle, sin, cos) in [
            (
                0.3 + 0.7 * (0.39 + 1e-4),
                0x3fe1_59d1_7698_8e34,
                0x3fea_e33f_b59d_5043,
            ),
            (0.3 * 9. * 12., 0x3fea_a5f7_385a_9526, 0x3fe1_b760_9bae_8b13),
            (
                0.3 * 14. * 14.,
                0x3fe8_df1d_4256_1ceb,
                0xbfe4_227c_4220_64a4,
            ),
            (
                29. * (PI / 2.),
                0x3ff0_0000_0000_0000,
                0xbc26_d61b_58c9_9c43,
            ),
            (10. * TAU, 0xbce6_0faf_bfd9_7309, 0x3ff0_0000_0000_0000),
        ] {
            let (s, c) = turn_sin_cos(angle);
            assert_eq!((s.to_bits(), c.to_bits()), (sin, cos));
            assert_eq!(turn_sin_cos(-angle), (-s, c));
        }
    }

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
