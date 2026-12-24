//! The double-to-text conversion of RapidJSON's `Writer` (`internal::dtoa` of rapidjson/internal/dtoa.h with the
//! `DiyFp` of internal/diyfp.h, bundled with Project Chrono under the MIT license): Grisu2 digits, which always read
//! back as the same double but are now and then longer than the shortest form, laid out by `Prettify` with the
//! default `maxDecimalPlaces` of 324.

// 10^-348, 10^-340, ..., 10^340: significands and binary exponents of `GetCachedPowerByIndex`.
const CACHED_POWERS_F: [u64; 87] = [
    0xfa8fd5a0_081c0288,
    0xbaaee17f_a23ebf76,
    0x8b16fb20_3055ac76,
    0xcf42894a_5dce35ea,
    0x9a6bb0aa_55653b2d,
    0xe61acf03_3d1a45df,
    0xab70fe17_c79ac6ca,
    0xff77b1fc_bebcdc4f,
    0xbe5691ef_416bd60c,
    0x8dd01fad_907ffc3c,
    0xd3515c28_31559a83,
    0x9d71ac8f_ada6c9b5,
    0xea9c2277_23ee8bcb,
    0xaecc4991_4078536d,
    0x823c1279_5db6ce57,
    0xc2109436_4dfb5637,
    0x9096ea6f_3848984f,
    0xd77485cb_25823ac7,
    0xa086cfcd_97bf97f4,
    0xef340a98_172aace5,
    0xb23867fb_2a35b28e,
    0x84c8d4df_d2c63f3b,
    0xc5dd4427_1ad3cdba,
    0x936b9fce_bb25c996,
    0xdbac6c24_7d62a584,
    0xa3ab6658_0d5fdaf6,
    0xf3e2f893_dec3f126,
    0xb5b5ada8_aaff80b8,
    0x87625f05_6c7c4a8b,
    0xc9bcff60_34c13053,
    0x964e858c_91ba2655,
    0xdff97724_70297ebd,
    0xa6dfbd9f_b8e5b88f,
    0xf8a95fcf_88747d94,
    0xb9447093_8fa89bcf,
    0x8a08f0f8_bf0f156b,
    0xcdb02555_653131b6,
    0x993fe2c6_d07b7fac,
    0xe45c10c4_2a2b3b06,
    0xaa242499_697392d3,
    0xfd87b5f2_8300ca0e,
    0xbce50864_92111aeb,
    0x8cbccc09_6f5088cc,
    0xd1b71758_e219652c,
    0x9c400000_00000000,
    0xe8d4a510_00000000,
    0xad78ebc5_ac620000,
    0x813f3978_f8940984,
    0xc097ce7b_c90715b3,
    0x8f7e32ce_7bea5c70,
    0xd5d238a4_abe98068,
    0x9f4f2726_179a2245,
    0xed63a231_d4c4fb27,
    0xb0de6538_8cc8ada8,
    0x83c7088e_1aab65db,
    0xc45d1df9_42711d9a,
    0x924d692c_a61be758,
    0xda01ee64_1a708dea,
    0xa26da399_9aef774a,
    0xf209787b_b47d6b85,
    0xb454e4a1_79dd1877,
    0x865b8692_5b9bc5c2,
    0xc83553c5_c8965d3d,
    0x952ab45c_fa97a0b3,
    0xde469fbd_99a05fe3,
    0xa59bc234_db398c25,
    0xf6c69a72_a3989f5c,
    0xb7dcbf53_54e9bece,
    0x88fcf317_f22241e2,
    0xcc20ce9b_d35c78a5,
    0x98165af3_7b2153df,
    0xe2a0b5dc_971f303a,
    0xa8d9d153_5ce3b396,
    0xfb9b7cd9_a4a7443c,
    0xbb764c4c_a7a44410,
    0x8bab8eef_b6409c1a,
    0xd01fef10_a657842c,
    0x9b10a4e5_e9913129,
    0xe7109bfb_a19c0c9d,
    0xac2820d9_623bf429,
    0x80444b5e_7aa7cf85,
    0xbf21e440_03acdd2d,
    0x8e679c2f_5e44ff8f,
    0xd433179d_9c8cb841,
    0x9e19db92_b4e31ba9,
    0xeb96bf6e_badf77d9,
    0xaf87023b_9bf0ee6b,
];
const CACHED_POWERS_E: [i16; 87] = [
    -1220, -1193, -1166, -1140, -1113, -1087, -1060, -1034, -1007, -980, -954, -927, -901, -874,
    -847, -821, -794, -768, -741, -715, -688, -661, -635, -608, -582, -555, -529, -502, -475, -449,
    -422, -396, -369, -343, -316, -289, -263, -236, -210, -183, -157, -130, -103, -77, -50, -24, 3,
    30, 56, 83, 109, 136, 162, 189, 216, 242, 269, 295, 322, 348, 375, 402, 428, 455, 481, 508,
    534, 561, 588, 614, 641, 667, 694, 720, 747, 774, 800, 827, 853, 880, 907, 933, 960, 986, 1013,
    1039, 1066,
];

const DP_SIGNIFICAND_SIZE: i32 = 52;
const DP_EXPONENT_BIAS: i32 = 0x3FF + DP_SIGNIFICAND_SIZE;
const DP_MIN_EXPONENT: i32 = -DP_EXPONENT_BIAS;
const DP_EXPONENT_MASK: u64 = 0x7FF0_0000_0000_0000;
const DP_SIGNIFICAND_MASK: u64 = 0x000F_FFFF_FFFF_FFFF;
const DP_HIDDEN_BIT: u64 = 0x0010_0000_0000_0000;
const POW10: [u32; 10] = [
    1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000,
];

/// `DiyFp`: a 64-bit significand and a binary exponent.
#[derive(Clone, Copy)]
struct DiyFp {
    f: u64,
    e: i32,
}

impl DiyFp {
    fn from_double(d: f64) -> Self {
        let u = d.to_bits();
        let biased_e = ((u & DP_EXPONENT_MASK) >> DP_SIGNIFICAND_SIZE) as i32;
        let significand = u & DP_SIGNIFICAND_MASK;
        if biased_e != 0 {
            Self {
                f: significand + DP_HIDDEN_BIT,
                e: biased_e - DP_EXPONENT_BIAS,
            }
        } else {
            Self {
                f: significand,
                e: DP_MIN_EXPONENT + 1,
            }
        }
    }

    // The rounded upper half of the 128-bit product.
    fn mul(self, rhs: Self) -> Self {
        let p = u128::from(self.f) * u128::from(rhs.f);
        let mut h = (p >> 64) as u64;
        if (p as u64) & (1 << 63) != 0 {
            h = h.wrapping_add(1);
        }
        Self {
            f: h,
            e: self.e + rhs.e + 64,
        }
    }

    fn normalize(self) -> Self {
        let s = self.f.leading_zeros() as i32;
        Self {
            f: self.f << s,
            e: self.e - s,
        }
    }

    fn normalize_boundary(self) -> Self {
        let mut res = self;
        while res.f & (DP_HIDDEN_BIT << 1) == 0 {
            res.f <<= 1;
            res.e -= 1;
        }
        res.f <<= 64 - DP_SIGNIFICAND_SIZE - 2;
        res.e -= 64 - DP_SIGNIFICAND_SIZE - 2;
        res
    }

    // (minus, plus) boundaries with the exponent of plus.
    fn normalized_boundaries(self) -> (Self, Self) {
        let pl = Self {
            f: (self.f << 1) + 1,
            e: self.e - 1,
        }
        .normalize_boundary();
        let mut mi = if self.f == DP_HIDDEN_BIT {
            Self {
                f: (self.f << 2) - 1,
                e: self.e - 2,
            }
        } else {
            Self {
                f: (self.f << 1) - 1,
                e: self.e - 1,
            }
        };
        mi.f <<= mi.e - pl.e;
        mi.e = pl.e;
        (mi, pl)
    }
}

// `GetCachedPower`: the cached power for a binary exponent and its decimal exponent K.
fn cached_power(e: i32) -> (DiyFp, i32) {
    let dk = f64::from(-61 - e) * 0.301_029_995_663_981_14 + 347.;
    let mut k = dk as i32;
    if dk - f64::from(k) > 0. {
        k += 1;
    }
    let index = ((k >> 3) + 1) as usize;
    let power = DiyFp {
        f: CACHED_POWERS_F[index],
        e: i32::from(CACHED_POWERS_E[index]),
    };
    (power, -(-348 + ((index as i32) << 3)))
}

fn grisu_round(buffer: &mut [u8], delta: u64, mut rest: u64, ten_kappa: u64, wp_w: u64) {
    while rest < wp_w
        && delta - rest >= ten_kappa
        && (rest + ten_kappa < wp_w || wp_w - rest > rest + ten_kappa - wp_w)
    {
        if let Some(last) = buffer.last_mut() {
            *last -= 1;
        }
        rest += ten_kappa;
    }
}

fn count_decimal_digit32(n: u32) -> usize {
    POW10[1..9].iter().take_while(|&&p| n >= p).count() + 1
}

fn digit_gen(w: DiyFp, mp: DiyFp, mut delta: u64, buffer: &mut Vec<u8>, k: &mut i32) {
    let shift = -mp.e;
    let one = 1u64 << shift;
    let wp_w = mp.f.wrapping_sub(w.f);
    let mut p1 = (mp.f >> shift) as u32;
    let mut p2 = mp.f & (one - 1);
    let mut kappa = count_decimal_digit32(p1);
    while kappa > 0 {
        let divisor = POW10[kappa - 1];
        let d = p1 / divisor;
        p1 %= divisor;
        if d != 0 || !buffer.is_empty() {
            buffer.push(b'0' + d as u8);
        }
        kappa -= 1;
        let tmp = (u64::from(p1) << shift) + p2;
        if tmp <= delta {
            *k += kappa as i32;
            grisu_round(buffer, delta, tmp, u64::from(POW10[kappa]) << shift, wp_w);
            return;
        }
    }
    let mut index = 0usize;
    loop {
        p2 = p2.wrapping_mul(10);
        delta = delta.wrapping_mul(10);
        let d = (p2 >> shift) as u8;
        if d != 0 || !buffer.is_empty() {
            buffer.push(b'0' + d);
        }
        p2 &= one - 1;
        index += 1;
        if p2 < delta {
            *k -= index as i32;
            let scale = POW10
                .get(index)
                .filter(|_| index < 9)
                .map_or(0, |&p| u64::from(p));
            grisu_round(buffer, delta, p2, one, wp_w.wrapping_mul(scale));
            return;
        }
    }
}

/// `Grisu2`: the decimal digits and the exponent `K` of a finite positive double, value = digits x 10^K.
fn grisu2(value: f64) -> (Vec<u8>, i32) {
    let v = DiyFp::from_double(value);
    let (w_m, w_p) = v.normalized_boundaries();
    let (c_mk, mut k) = cached_power(w_p.e);
    let w = v.normalize().mul(c_mk);
    let mut wp = w_p.mul(c_mk);
    let mut wm = w_m.mul(c_mk);
    wm.f += 1;
    wp.f -= 1;
    let mut buffer = Vec::with_capacity(20);
    digit_gen(w, wp, wp.f - wm.f, &mut buffer, &mut k);
    (buffer, k)
}

/// `internal::dtoa` with `maxDecimalPlaces` 324: a finite double as RapidJSON's `Writer::Double` prints it (`None`
/// for a nonfinite one, which RapidJSON refuses).
pub fn rapidjson_dtoa(value: f64) -> Option<String> {
    if !value.is_finite() {
        return None;
    }
    if value == 0. {
        return Some(
            if value.is_sign_negative() {
                "-0.0"
            } else {
                "0.0"
            }
            .to_owned(),
        );
    }
    let (digits, k) = grisu2(value.abs());
    let digits = String::from_utf8(digits).ok()?;
    let length = digits.len() as i32;
    // Prettify: 10^(kk-1) <= value < 10^kk.
    let kk = length + k;
    let mut out = String::from(if value < 0. { "-" } else { "" });
    if 0 <= k && kk <= 21 {
        out.push_str(&digits);
        out.extend(std::iter::repeat_n('0', k as usize));
        out.push_str(".0");
    } else if 0 < kk && kk <= 21 {
        out.push_str(&digits[..kk as usize]);
        out.push('.');
        out.push_str(&digits[kk as usize..]);
    } else if -6 < kk && kk <= 0 {
        out.push_str("0.");
        out.extend(std::iter::repeat_n('0', (-kk) as usize));
        out.push_str(&digits);
    } else {
        out.push_str(&digits[..1]);
        if length > 1 {
            out.push('.');
            out.push_str(&digits[1..]);
        }
        out.push('e');
        out.push_str(&(kk - 1).to_string());
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::rapidjson_dtoa;

    #[test]
    fn prints_as_rapidjson() {
        // Values from the compiled component document (fea-ffrf-component.json), including a Grisu2 form whose digits
        // differ from the shortest round-trip ones (-0.34830635403496996).
        for (x, text) in [
            (-0.34830635403496998, "-0.34830635403496998"),
            (980.25, "980.25"),
            (0.3, "0.3"),
            (20955.336489125606, "20955.336489125606"),
            (1e30, "1e30"),
            (1.5e-7, "1.5e-7"),
            (1e21, "1e21"),
            (123456789012345680000.0, "123456789012345680000.0"),
        ] {
            assert_eq!(rapidjson_dtoa(x).as_deref(), Some(text));
        }
        assert_eq!(rapidjson_dtoa(f64::NAN), None);
    }
}
