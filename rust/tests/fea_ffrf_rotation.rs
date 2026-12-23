//! Replay ChFfrfRotation.h and ChFfrfTolerances.h from fea-ffrf-rotation.csv and .txt
//! (src/tests/rust/fea-ffrf-rotation.sh).
use chrono_rs::{
    ffrf::{inverse_left, left_coefficients, measured_limit, skew},
    math::Vec3,
};

/// Closed forms with one tangent; near |theta| = 2 pi the coefficients grow to about 1e3 and round accordingly.
const TOLERANCE: f64 = 1e-11;

#[test]
fn replays_compiled_rotation_maps() {
    let mut worst = 0f64;
    let mut rows = 0;
    for (i, line) in include_str!("fea-ffrf-rotation.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!((row.len(), row[0]), (24, i as f64));
        let t = Vec3::new(row[1], row[2], row[3]);
        let (a, b) = left_coefficients(t).unwrap();
        let mut actual = vec![a, b];
        actual.extend(skew(t).iter().flatten());
        actual.extend(inverse_left(t).unwrap().iter().flatten());
        for (k, (x, e)) in actual.iter().zip(&row[4..]).enumerate() {
            let error = (x - e).abs() / e.abs().max(1.);
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "row {i} column {}: {x} vs {e}", k + 4);
        }
        rows += 1;
    }
    assert_eq!(rows, 42);
    eprintln!("largest error {worst:e}");
}

#[test]
fn replays_compiled_tolerance_messages() {
    let mut count = 0;
    for line in include_str!("fea-ffrf-rotation.txt").lines() {
        let (numbers, text) = line.split_once('\t').unwrap();
        let (m, l) = numbers.split_once(',').unwrap();
        assert_eq!(measured_limit(m.parse().unwrap(), l.parse().unwrap()), text);
        count += 1;
    }
    assert_eq!(count, 8);
}

#[test]
fn rejects_non_finite_rotations() {
    assert!(left_coefficients(Vec3::new(f64::NAN, 0., 0.)).is_none());
    assert!(inverse_left(Vec3::X * f64::INFINITY).is_none());
    // At 2 pi the cotangent of pi is about -8e15, so the compiled coefficients are finite but meaningless.
    assert!(left_coefficients(Vec3::X * std::f64::consts::TAU).is_some());
}
