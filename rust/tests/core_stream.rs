//! ChVector2/3, ChQuaternion, ChCoordsys and ChFrame stream insertion.
use chrono_rs::math::{Coordsys, Frame, Quat, Vec2, Vec3};
use std::fmt::Write;

#[test]
fn defaultfloat_matches_component_layout_and_rounding() {
    let mut out = String::new();
    for line in include_str!("core-stream.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(r.len(), 8);
        let n = r[0] as usize;
        let a = Vec2::new(r[1], r[2]);
        let v = Vec3::new(r[1], r[2], r[3]);
        let raw = Quat::new(r[1], r[2], r[3], -0.);
        let c = Coordsys::new(v, raw);
        let f = Frame::new(v, Quat::new(r[4], r[5], r[6], r[7]));
        writeln!(out, "{a:.n$}\n{v:.n$}\n{raw:.n$}\n{c:.n$}\n{f:.n$}").unwrap();
        if n == 6 {
            assert_eq!(
                format!("{a}\n{v}\n{raw}\n{c}\n{f}"),
                format!("{a:.n$}\n{v:.n$}\n{raw:.n$}\n{c:.n$}\n{f:.n$}")
            );
        }
    }
    assert_eq!(out, include_str!("core-stream.txt"));
    assert_eq!(format!("{:.0}", Vec2::new(10., 0.)), "1e+01  0");
    assert_eq!(
        Vec3::new(f64::NAN, f64::INFINITY, f64::NEG_INFINITY).to_string(),
        "nan  inf  -inf"
    );
}
