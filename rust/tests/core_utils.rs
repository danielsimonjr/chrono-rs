//! ChConstants and the helpers of ChUtils.h against
//! src/tests/rust/core-utils.sh, to the bit.
use chrono_rs::math::{
    utils::{
        clamp, clamp_value, closest_lines_points, point_line_distance, signum, to_lower, to_upper,
        wrap_angle, CONSTANTS, DEG_TO_RAD, FOUR_THIRDS, ONE_SIXTH, ONE_THIRD, PI, PI_2, PI_3, PI_4,
        RAD_S_TO_RPM, RAD_TO_DEG, RPM_TO_RAD_S, SQRT_2, TWO_PI, TWO_THIRDS,
    },
    Vec3,
};

const TABLE: &str = include_str!("core-utils.csv");

fn same(a: f64, e: f64) -> bool {
    a.to_bits() == e.to_bits()
}

#[test]
fn utils_match_chrono() {
    let mut counts = [0; 7];
    for line in TABLE.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let step = v[0] as usize;
        counts[step] += 1;
        match step {
            0 => {
                assert_eq!(v.len(), 15);
                // CONSTANTS holds the constants in the order of ChConstants.h.
                let named = [
                    PI,
                    PI_2,
                    PI_3,
                    PI_4,
                    TWO_PI,
                    RAD_TO_DEG,
                    DEG_TO_RAD,
                    RPM_TO_RAD_S,
                    RAD_S_TO_RPM,
                    SQRT_2,
                    ONE_THIRD,
                    ONE_SIXTH,
                    TWO_THIRDS,
                    FOUR_THIRDS,
                ];
                assert_eq!(CONSTANTS.map(f64::to_bits), named.map(f64::to_bits));
                for (a, e) in CONSTANTS.iter().zip(&v[1..]) {
                    assert!(same(*a, *e), "{a} vs {e}");
                }
            }
            1 => {
                assert!(same(wrap_angle(v[1], true), v[2]), "{line}");
                assert!(same(wrap_angle(v[1], false), v[3]), "{line}");
            }
            2 => {
                let mut x = v[1];
                clamp_value(&mut x, v[2], v[3]);
                assert!(same(clamp(v[1], v[2], v[3]), v[4]), "{line}");
                assert!(same(x, v[5]), "{line}");
            }
            3 => assert_eq!(signum(v[1]) as f64, v[2], "{line}"),
            5 => {
                let p = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
                let (d, u, inside) = point_line_distance(p(1), p(4), p(7));
                assert!(same(d, v[10]) && same(u, v[11]), "{line}: {d} {u}");
                assert_eq!(inside as u8 as f64, v[12], "{line}");
            }
            6 => {
                let p = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
                match closest_lines_points(p(1), p(4), p(7), p(10)) {
                    Some((a, b, ua, ub)) => {
                        assert_eq!(v[13], 1., "{line}");
                        let got = [a.x, a.y, a.z, b.x, b.y, b.z, ua, ub];
                        for (x, e) in got.iter().zip(&v[14..22]) {
                            assert!(same(*x, *e), "{line}: {got:?}");
                        }
                    }
                    None => assert_eq!(v[13], 0., "{line}"),
                }
            }
            _ => {
                let inputs = [
                    "Chrono Engine 9.0_x",
                    "MiXeD-case [a-z] {A-Z} été",
                    "12345 !@#$% `~",
                ];
                let k = counts[4] - 1;
                let text = inputs[k / 2];
                let out = if v[1] == 0.0 {
                    to_upper(text)
                } else {
                    to_lower(text)
                };
                let bytes: Vec<f64> = out.bytes().map(f64::from).collect();
                assert_eq!(bytes, v[2..], "{line}");
            }
        }
    }
    assert_eq!(counts, [1, 22, 11, 7, 6, 8, 11]);
}

#[test]
fn edge_inputs() {
    // NaN passes through ChClamp and has no sign; an empty range never panics.
    assert!(clamp(f64::NAN, 0.0, 1.0).is_nan());
    assert_eq!(signum(f64::NAN), 0);
    assert_eq!(clamp(0.5, 2.0, -1.0), 2.0);
    assert!(wrap_angle(f64::INFINITY, true).is_nan());
    assert_eq!(wrap_angle(-TWO_PI, false), -0.0 + 0.0);
    assert_eq!(RPM_TO_RAD_S * 60.0, TWO_PI);
    assert_eq!(to_upper(""), "");
    // A zero-length segment takes the X axis, so u is infinite.
    let a = Vec3::new(1., 1., 1.);
    let (d, u, inside) = point_line_distance(Vec3::new(0.3, 0.7, 0.1), a, a);
    assert_eq!((u, inside), (f64::NEG_INFINITY, false));
    assert!(d > 0.);
}
