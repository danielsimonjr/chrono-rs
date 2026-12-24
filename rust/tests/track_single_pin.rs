//! Reproduce every shoe, adjacent pin and sprocket profile sector from
//! src/tests/rust/track-single-pin.sh, including Chrono's short-chain fallback.
use chrono_rs::{
    driveline::track::{m113_sprocket_profile, SinglePinSpec},
    math::Vec3,
};

fn compare(actual: &[f64], row: &[f64], case: usize, index: usize) {
    assert_eq!(row.len(), 15);
    assert_eq!(&row[..2], &[case as f64, index as f64]);
    assert_eq!(actual.len(), 13);
    for (j, (a, b)) in actual.iter().zip(&row[2..]).enumerate() {
        assert!(
            (a - b).abs() < 1e-12,
            "case {case} item {index} field {j}: {a} vs {b}"
        );
    }
}

#[test]
fn m113_chains_and_tooth_profile() {
    let mut rows = include_str!("track-single-pin.csv").lines().map(|line| {
        line.split(',')
            .map(|x| x.parse::<f64>().unwrap())
            .collect::<Vec<_>>()
    });
    for (case, count) in [63, 64, 63, 62].into_iter().enumerate() {
        let mut spec = SinglePinSpec::m113(case != 1).unwrap();
        if case == 2 {
            spec.idler.x *= -1.;
            for wheel in &mut spec.road_wheels {
                wheel.x *= -1.;
            }
            spec.road_wheels.reverse();
        } else if case == 3 {
            spec.count -= 1;
        }
        let chain = spec.assemble().unwrap();
        assert_eq!(chain.ccw, case != 2);
        assert_eq!(chain.shoes.len(), count);
        assert_eq!(chain.pins.len(), count + 1);
        let side = if chain.ccw { 1. } else { -1. };
        for (j, shoe) in chain.shoes.iter().enumerate() {
            let p = shoe.position;
            let q = shoe.rotation;
            let a = chain.pins[j];
            let b = chain.pins[j + 1];
            compare(
                &[
                    p.x, p.y, p.z, q.w, q.x, q.y, q.z, a.x, a.y, a.z, b.x, b.y, b.z,
                ],
                &rows.next().unwrap(),
                case,
                j,
            );
            let pin = Vec3::X * (side * spec.pitch * 0.5);
            assert!((shoe.transform_point(-pin) - a).norm() < 1e-13);
            assert!((shoe.transform_point(pin) - b).norm() < 1e-13);
            assert!(((b - a).norm() - spec.pitch).abs() < 1e-13);
        }
        for pin in &chain.pins[..6] {
            assert!(((*pin - spec.sprocket).norm() - 0.245).abs() < 1e-13);
        }
        if case == 3 {
            assert!((chain.missing_distance - 0.170279).abs() < 5e-7);
            assert!(chain.closure_error() > 0.31);
        } else {
            assert_eq!(chain.missing_distance, 0.);
            assert!(chain.closure_error() < 1e-13);
        }
    }
    let profile = m113_sprocket_profile();
    for (i, t) in profile.iter().enumerate() {
        let mut fields = t.points.into_iter().flatten().collect::<Vec<_>>();
        fields.extend(t.center);
        fields.push(t.radius);
        fields.extend(t.angles);
        compare(&fields, &rows.next().unwrap(), 4, i);
        for j in 0..2 {
            let a = t.angles[j];
            assert!((t.center[0] + t.radius * a.cos() - t.points[j + 1][0]).abs() < 1e-14);
            assert!((t.center[1] + t.radius * a.sin() - t.points[j + 1][1]).abs() < 1e-14);
            assert!((t.points[3][j] - profile[(i + 1) % 10].points[0][j]).abs() < 1e-14);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn reject_invalid_dimensions_and_bound_shoe_storage() {
    let good = SinglePinSpec::m113(true).unwrap();
    for count in [0, 4097, usize::MAX] {
        assert!(SinglePinSpec {
            count,
            ..good.clone()
        }
        .assemble()
        .is_none());
    }
    for pitch in [0., f64::from_bits(1), -0.1, 0.5, f64::NAN, f64::INFINITY] {
        assert!(SinglePinSpec {
            pitch,
            ..good.clone()
        }
        .assemble()
        .is_none());
    }
    let mut s = good.clone();
    s.idler_radius = 0.01;
    assert!(s.assemble().is_none());
    let mut s = good.clone();
    s.idler.x = s.sprocket.x;
    assert!(s.assemble().is_none());
    let mut s = good;
    s.road_wheels[2].z = f64::NAN;
    assert!(s.assemble().is_none());
    s.road_wheels.clear();
    assert!(s.assemble().is_none());
    s.road_wheels.resize(4097, Vec3::new(-1., 1., 0.));
    assert!(s.assemble().is_none());
}
