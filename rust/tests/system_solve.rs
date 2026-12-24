//! ChSystemNSC StateSolveA, StateSolve and mass-only corrections.
use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Error, System},
};

#[path = "common/free_bodies.rs"]
mod free_bodies;
use free_bodies::world;

fn near(got: &[f64], expected: &[f64]) {
    assert_eq!(got.len(), expected.len());
    for (a, b) in got.iter().zip(expected) {
        assert!((a - b).abs() < 2e-13, "{a} vs {b}");
    }
}

#[test]
fn acceleration_derivative_and_correction_match_sparse_and_lumped() {
    let mut rows = include_str!("system-solve.csv").lines();
    for model in 0..8 {
        let mut sys = world(model);
        for stage in 0..5 {
            let row: Vec<_> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse::<f64>().unwrap())
                .collect();
            assert_eq!(row.len(), 119);
            assert_eq!(row[..2], [f64::from(model), f64::from(stage)]);
            let scatter = row[2] != 0.;
            let (time, dt, factor) = (row[3], row[4], row[5]);
            let (x, v, y) = (&row[7..21], &row[21..33], &row[7..33]);
            let before = sys.checkpoint().unwrap();
            let a = sys.state_solve_a(x, v, time, dt, scatter).unwrap();
            let dydt = sys.state_solve(y, time, dt, scatter).unwrap();
            let correction = sys.state_solve_correction(&row[33..45], factor).unwrap();
            near(&correction, &row[45..57]);
            near(&a, &row[57..69]);
            near(&dydt, &row[69..93]);
            near(&sys.state_gather().unwrap().packed(), &row[93..]);
            assert_eq!(sys.time(), row[6]);
            assert_eq!(&dydt[..12], v);
            if !scatter {
                assert_eq!(sys.checkpoint().unwrap(), before);
            }
            // Independent equation checks at the resulting 3D pose.
            let mut balance = vec![0.; 12];
            sys.load_residual_mv(&mut balance, &a, 1.).unwrap();
            sys.load_residual_f(&mut balance, -1.).unwrap();
            near(&balance, &[0.; 12]);
            let mut product = vec![0.; 12];
            sys.load_residual_mv(&mut product, &correction, factor)
                .unwrap();
            near(&product, &row[33..45]);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn rollback_and_unsupported_constraints() {
    let mut sys = world(0);
    let mut y = sys.state_gather().unwrap().packed();
    y[0] = 7.;
    sys.gravity = Vec3::new(f64::MAX, 0., 0.);
    let before = sys.checkpoint().unwrap();
    assert!(sys.state_solve(&y, 1., 0.1, true).is_err());
    assert_eq!(before, sys.checkpoint().unwrap());
    sys.gravity = Vec3::ZERO;
    let before = sys.checkpoint().unwrap();
    assert!(sys.state_solve(&y[1..], 1., 0.1, true).is_err());
    assert!(sys.state_solve(&y, 1., f64::NAN, true).is_err());
    for factor in [0., -1., f64::NAN, f64::MAX] {
        assert!(sys.state_solve_correction(&[1.; 12], factor).is_err());
    }
    assert_eq!(before, sys.checkpoint().unwrap());
    sys.joints.push(Joint::Distance {
        a: 0,
        b: 2,
        length: 2.5,
        mode: Mode::MaxDistance,
    });
    assert_eq!(
        sys.state_solve(&y, 1., 0.1, true),
        Err(Error::ConstraintFailure)
    );
    assert_eq!(sys.time(), 0.);
    let mut empty = System::default();
    assert!(empty.state_solve(&[], 1., 0.01, true).unwrap().is_empty());
    assert_eq!(empty.time(), 1.);
}
