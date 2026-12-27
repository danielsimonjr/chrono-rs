//! The single-precision functions that the compiled shapes of Bullet call, with the results of glibc on every platform:
//! atanf and atan2f of fdlibm, and sinf and cosf of the Arm optimized routines. The functions of the standard library give
//! other last places in WebAssembly.
/*
Altered Rust port of s_atanf.c and e_atan2f.c:
Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
Developed at SunPro, a Sun Microsystems, Inc. business.
Permission to use, copy, modify, and distribute this software is freely granted, provided that this notice is preserved.
*/
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

pub(super) fn atan(x: f32) -> f32 {
    const HIGH: [f32; 4] = [
        f32::from_bits(0x3eed_6338),
        f32::from_bits(0x3f49_0fda),
        f32::from_bits(0x3f7b_985e),
        f32::from_bits(0x3fc9_0fda),
    ];
    const LOW: [f32; 4] = [
        5.012_158_2e-9,
        3.774_894_7e-8,
        3.447_321_7e-8,
        7.549_789_4e-8,
    ];
    const C: [f32; 11] = [
        3.333_333_4e-1,
        -2e-1,
        1.428_571_5e-1,
        -1.111_111_04e-1,
        9.090_887e-2,
        -7.691_876e-2,
        6.661_073e-2,
        -5.833_570_3e-2,
        4.976_878e-2,
        -3.653_157e-2,
        1.628_582e-2,
    ];
    let a = x.abs();
    let (part, t) = if a < 0.4375 {
        if a < f32::from_bits(0x3100_0000) {
            return x;
        }
        (None, x)
    } else if a < 0.6875 {
        (Some(0), (2. * a - 1.) / (2. + a))
    } else if a < 1.1875 {
        (Some(1), (a - 1.) / (a + 1.))
    } else if a < 2.4375 {
        (Some(2), (a - 1.5) / (1. + 1.5 * a))
    } else if a < 33_554_432. {
        (Some(3), -1. / a)
    } else if a.is_nan() {
        return x;
    } else {
        return (HIGH[3] + LOW[3]).copysign(x);
    };
    let z = t * t;
    let w = z * z;
    let even = z * (C[0] + w * (C[2] + w * (C[4] + w * (C[6] + w * (C[8] + w * C[10])))));
    let odd = w * (C[1] + w * (C[3] + w * (C[5] + w * (C[7] + w * C[9]))));
    match part {
        None => t - t * (even + odd),
        Some(k) => (HIGH[k] - ((t * (even + odd) - LOW[k]) - t)).copysign(x),
    }
}

pub(super) fn atan2(y: f32, x: f32) -> f32 {
    const PI: f32 = std::f32::consts::PI;
    const LOW: f32 = -8.742_278e-8;
    if x.is_nan() || y.is_nan() {
        return f32::NAN;
    }
    if y == 0. {
        return if x.is_sign_negative() { PI } else { 0. }.copysign(y);
    }
    let half = PI / 2.;
    let exponent = |v: f32| (v.to_bits() & 0x7fff_ffff) as i32;
    let apart = (exponent(y) - exponent(x)) >> 23;
    if x == 0. {
        return half.copysign(y);
    }
    let z = if apart > 60 {
        half + 0.5 * LOW
    } else if apart < -60 && x < 0. {
        0.
    } else {
        atan((y / x).abs())
    };
    if x > 0. {
        z.copysign(y)
    } else {
        (PI - (z - LOW)).copysign(y)
    }
}

/// Sine and cosine of an angle within a quarter turn.
pub(super) fn sin_cos(angle: f32) -> [f32; 2] {
    const S: [f64; 3] = [
        -0.16666654943701084,
        0.008332178146138854,
        -0.00019517298981385725,
    ];
    const C: [f64; 4] = [
        -0.49999999725108224,
        0.041666623324344516,
        -0.001388676379437604,
        2.4390450703564542e-05,
    ];
    if angle.abs() < 1. / 4096. {
        return [angle, 1.];
    }
    let x = f64::from(angle);
    let quarter = if x.abs() < f64::from(FRAC_PI_4 as f32) {
        0.
    } else {
        1f64.copysign(x)
    };
    let r = x - quarter * FRAC_PI_2;
    let q = r * r;
    let sine = |r: f64| {
        let cube = r * q;
        (r + cube * S[0] + cube * q * (S[1] + q * S[2])) as f32
    };
    let f = q * q;
    let cosine = (1. + q * C[0] + f * C[1] + f * q * (C[2] + q * C[3])) as f32;
    if quarter == 0. {
        [sine(r), cosine]
    } else {
        [cosine.copysign(angle), sine(-quarter * r)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Values of glibc 2.39, which the functions equal for every float (atan, and sin_cos up to a quarter turn).
    #[test]
    fn results_are_those_of_glibc() {
        for (x, tangent, sine, turned) in [
            (0.3f32, 0x3e9539d4, 0x3e974e6d, 0x402f261b),
            (-0.6, 0xbf0a58ef, 0xbf108c69, 0xc01bb5b8),
            (1.1, 0x3f553e43, 0x3f64262b, 0x4008cd38),
            (0.0001, 0x38d1b717, 0x38d1b717, 0x40490d83),
            (1.5, 0x3f7b985f, 0x3f7f5bd5, 0x400079a0),
        ] {
            assert_eq!(atan(x).to_bits(), tangent, "{x}");
            assert_eq!(sin_cos(x)[0].to_bits(), sine, "{x}");
            assert_eq!(atan2(x, -0.7).to_bits(), turned, "{x}");
        }
        assert_eq!(atan(-7.5).to_bits(), 0xbfb81868);
        assert_eq!(atan2(2., -0.7).to_bits(), 0x3ff42803);
        for x in [f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(atan(x), (std::f32::consts::PI / 2.).copysign(x));
        }
        assert_eq!(atan2(0., -1.), std::f32::consts::PI);
        assert_eq!(atan2(-0., -1.), -std::f32::consts::PI);
        assert_eq!(atan2(1., 0.), std::f32::consts::PI / 2.);
        assert_eq!(atan2(-1e30, 1e-10), -std::f32::consts::PI / 2.);
        assert_eq!(atan2(1e-30, -1e10), std::f32::consts::PI);
        assert!(atan(f32::NAN).is_nan() && atan2(f32::NAN, 1.).is_nan());
    }
}
