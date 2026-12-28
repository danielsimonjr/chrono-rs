//! The six conversions of ChGPSUtils against gps-utils.sh (the compiled
//! ChGPSUtils.cpp): Cartesian2GPS, GPS2Cartesian, Cartesian2ENU, ENU2Cartesian,
//! ENU2GPS and GPS2ENU. Each output agrees within 1e-14 of max(1, |value|).
//! Where a GPS longitude and the reference longitude lie more than 180 degrees
//! apart, Rust takes the short way across the antimeridian and the compiled
//! function subtracts the raw longitudes: those GPS2Cartesian rows
//! are compared after shifting the Rust Cartesian x by the whole turns of
//! longitude between the two differences.
use chrono_rs::math::Vec3;
use chrono_rs::sensor::{
    cartesian_to_enu, cartesian_to_gps, enu_to_cartesian, enu_to_gps, gps_to_cartesian, gps_to_enu,
};

const EARTH_RADIUS: f64 = 6_371_000.0;

#[test]
fn conversions_match_chgpsutils() {
    let functions: [fn(Vec3, Vec3) -> Vec3; 6] = [
        cartesian_to_gps,
        gps_to_cartesian,
        cartesian_to_enu,
        enu_to_cartesian,
        enu_to_gps,
        gps_to_enu,
    ];
    let (mut largest, mut wrapped, mut rows) = (0f64, 0, 0);
    for line in include_str!("gps-utils.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let (k, p, r, want) = (
            v[0] as usize,
            Vec3::new(v[1], v[2], v[3]),
            Vec3::new(v[4], v[5], v[6]),
            [v[7], v[8], v[9]],
        );
        let got = functions[k](p, r);
        let got = [got.x, got.y, got.z];
        rows += 1;
        let mut got = got;
        if k == 1 && (p.x - r.x).abs() > 180. {
            // The compiled x is the raw longitude difference: a whole number
            // of turns of longitude at the latitude of the point away from
            // the short difference that Rust takes.
            let cartesian = gps_to_cartesian(p, r);
            let turn = 360f64.to_radians() * EARTH_RADIUS * p.y.to_radians().cos();
            let short = (cartesian.x / turn) * 360.;
            let turns = ((p.x - r.x - short) / 360.).round();
            assert!(turns != 0., "{line}");
            let compiled = cartesian + Vec3::new(turns * turn, 0., 0.);
            got = [compiled.x, compiled.y, compiled.z];
            wrapped += 1;
        }
        for (g, w) in got.iter().zip(want) {
            let e = (g - w).abs() / w.abs().max(1.);
            assert!(e <= 1e-14, "{line}: {got:?}");
            largest = largest.max(e);
        }
    }
    assert_eq!(rows, 216);
    assert!(wrapped > 0);
    assert_eq!(wrapped, 5);
    println!("largest relative error {largest:e}, {wrapped} rows across the antimeridian");
}

/// Replay the full archived fixture from before the ENU correction (#605).
#[test]
fn compiled_quirks_replay_every_row() {
    use chrono_rs::sensor::convert_gps;
    let mut largest = 0f64;
    for line in include_str!("gps-utils-legacy.txt").lines() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let got = convert_gps(
            v[0] as u32,
            Vec3::new(v[1], v[2], v[3]),
            Vec3::new(v[4], v[5], v[6]),
            true,
        )
        .unwrap();
        for (g, w) in [got.x, got.y, got.z].iter().zip(&v[7..10]) {
            let e = (g - w).abs() / w.abs().max(1.);
            assert!(e <= 1e-14, "{line}: {got:?}");
            largest = largest.max(e);
        }
    }
    println!("compiled quirks: largest relative error {largest:e}");
}

/// Cartesian2GPS adds or subtracts one turn only (ChGPSUtils.cpp:25-29):
/// near the pole a long east offset leaves a longitude above 180 degrees
/// under compiled_quirks, and a wrapped one by default.
#[test]
fn cartesian_to_gps_wraps_once_under_compiled_quirks() {
    use chrono_rs::sensor::convert_gps;
    let (p, r) = (Vec3::new(5.7e5, 0., 0.), Vec3::new(12.5, 89.5, 0.));
    let lat = 89.5f64;
    let raw = 12.5 + (5.7e5 / (EARTH_RADIUS * lat.to_radians().cos())).to_degrees();
    assert!(raw > 540. && raw < 720.);
    let compiled = convert_gps(0, p, r, true).unwrap();
    assert!((compiled.x - (raw - 360.)).abs() < 1e-9);
    let short = convert_gps(0, p, r, false).unwrap();
    assert!((-180. ..=180.).contains(&short.x));
    assert!((short.x - (raw - 720.)).abs() < 1e-9);
    assert_eq!(convert_gps(6, p, r, false), None);
    assert_eq!(convert_gps(0, Vec3::new(f64::NAN, 0., 0.), r, false), None);
}

#[test]
fn enu_origin_and_axes_are_local_in_both_hemispheres() {
    for r in [
        Vec3::new(-89.4, 43.07, 260.),
        Vec3::new(179.95, -33.5, 12.5),
    ] {
        assert_eq!(gps_to_enu(r, r), Vec3::ZERO);
        assert_eq!(enu_to_gps(Vec3::ZERO, r), r);
        assert_eq!(gps_to_enu(r + Vec3::Z * 5., r), Vec3::Z * 5.);
        let north = EARTH_RADIUS * 0.001_f64.to_radians();
        let east = north * r.y.to_radians().cos();
        for (axis, distance) in [(Vec3::X, east), (Vec3::Y, north)] {
            let point = r + axis * 0.001;
            assert!((gps_to_enu(point, r) - axis * distance).norm() < 1e-7);
            assert!((enu_to_gps(axis * distance, r) - point).norm() < 1e-10);
        }
    }
}
