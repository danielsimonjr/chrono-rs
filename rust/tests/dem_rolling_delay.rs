//! Replays dem-rolling-delay.csv: evaluateRollingFriction of ChDemSMC.cuh
//! (grain pairs, PI_F) and EvaluateRollingFriction of
//! ChDemBoundaryConditions.cuh (boundaries, GPU_PI_F), compiled for the host
//! in double precision by src/tests/rust/dem-rolling-delay.sh, against
//! dem::record::rolling_acts and dem::record::collision_time.
//! Closed-form code: relative tolerance 1e-13 on the collision time.
use chrono_rs::dem::record::{collision_time, rolling_acts, BOUNDARY_PI, PAIR_PI};

const TOLERANCE: f64 = 1e-13;

#[test]
fn rolling_delay_matches_the_compiled_functions() {
    let text = include_str!("dem-rolling-delay.csv");
    let mut rows = 0;
    let (mut on, mut off, mut overdamped) = (0, 0, 0);
    let mut largest: f64 = 0.;
    for line in text.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(v.len(), 8);
        let (kind, e, r, beta, m, duration) = (v[0], v[1], v[2], v[3], v[4], v[5]);
        let pi = if kind == 0. { PAIR_PI } else { BOUNDARY_PI };
        let acts = rolling_acts(e, r, beta, m, duration, pi);
        assert_eq!(acts, v[6] == 1., "{line}");
        if acts {
            on += 1;
        } else {
            off += 1;
        }
        if kind == 0. {
            match collision_time(e, r, beta, m, PAIR_PI) {
                Some(t) => {
                    let error = (t - v[7]).abs() / v[7];
                    largest = largest.max(error);
                    assert!(error < TOLERANCE, "{line}: {t}");
                }
                None => {
                    overdamped += 1;
                    assert_eq!(v[7], -1., "{line}");
                }
            }
        }
        rows += 1;
    }
    assert_eq!(rows, 1512);
    // Every branch is reached: before, at and after the collision time, and
    // the overdamped law that sets none.
    assert_eq!((on, off, overdamped), (540, 972, 108));
    println!("largest relative error {largest:e}");
}
