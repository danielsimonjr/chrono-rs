//! ChConstants and the helpers of ChUtils.h against
//! src/tests/rust/core-utils.sh, to the bit.
use chrono_rs::math::utils::{
    clamp, clamp_value, signum, to_lower, to_upper, wrap_angle, CONSTANTS, RPM_TO_RAD_S, TWO_PI,
};

const TABLE: &str = include_str!("core-utils.csv");

fn same(a: f64, e: f64) -> bool {
    a.to_bits() == e.to_bits()
}

#[test]
fn utils_match_chrono() {
    let mut counts = [0; 5];
    for line in TABLE.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let step = v[0] as usize;
        counts[step] += 1;
        match step {
            0 => {
                assert_eq!(v.len(), 15);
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
    assert_eq!(counts, [1, 22, 11, 7, 6]);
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
}
