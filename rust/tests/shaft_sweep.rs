//! Chrono ChSystemNSC descriptor and sweep results from shaft-sweep.sh.
use chrono_rs::{
    shaft::{
        checkpoint::{load, save_train, Train},
        Link, Shaft, ShaftSweep,
    },
    solver::{ChronoPsor, PJacobi},
};
fn setup() -> Train {
    let mut train = Train::default();
    for (id, inertia) in [2., 1., 0.5, 0.75, 1.5].into_iter().enumerate() {
        train.shafts.push(Shaft {
            inertia,
            fixed: id == 1,
            ..Shaft::default()
        });
        train.track_shaft(id).unwrap();
    }
    train.links = vec![
        Link::Gear {
            a: 0,
            b: 2,
            ratio: -0.75,
        },
        Link::Planetary {
            a: 2,
            b: 3,
            c: 4,
            ratios: [-1., 0.5, 0.5],
        },
        Link::Clutch {
            a: 3,
            b: 4,
            capacity: 2.5,
            modulation: 1.,
        },
        Link::Clutch {
            a: 4,
            b: 1,
            capacity: 1.5,
            modulation: 1.,
        },
    ];
    train
}
#[test]
fn coupled_sweeps_match_both_cpp_descriptor_paths() {
    let mut rows = include_str!("shaft-sweep.csv").lines();
    for case in 0..4 {
        let mut train = setup();
        let warm_start = case % 2 == 1;
        let solver = if case < 2 {
            ShaftSweep::Psor(ChronoPsor {
                max_iterations: 8,
                tolerance: 0.,
                warm_start,
                omega: 0.75,
                sharpness: 0.875,
            })
        } else {
            ShaftSweep::PJacobi(PJacobi {
                max_iterations: 8,
                tolerance: 0.,
                warm_start,
                omega: 0.25,
                sharpness: 0.875,
            })
        };
        for n in 1..=32 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 50);
            assert_eq!(&row[..2], &[case as f64, n as f64]);
            let dt = row[2];
            assert!(train.set_modulation(2, row[3]));
            assert!(train.set_modulation(3, row[4]));
            let vars = row[5..45].as_chunks::<10>().0;
            for v in vars {
                train.shafts[v[0] as usize].torque = v[3];
            }
            let result = train.step_sweep(dt, solver).unwrap();
            assert_eq!(result.iterations as f64, row[49]);
            assert!(result.max_delta.is_finite() && result.max_violation.is_finite());
            assert_eq!(result.variables.len(), 4);
            assert!(result.variable(1).is_none());
            let check = |got: f64, expected: f64| {
                assert!(
                    (got - expected).abs() < 1e-12,
                    "case {case}, step {n}: {got} vs {expected}"
                )
            };
            for v in vars {
                let id = v[0] as usize;
                let (offset, block) = result.variable(id).unwrap();
                assert_eq!(offset, v[1] as usize);
                assert_eq!(block.inertia, v[2]);
                check(block.angle, v[4]);
                check(block.speed, v[5]);
                check(block.rhs, v[6]);
                check(block.solved_speed, v[7]);
                check(train.shafts[id].speed, v[7]);
                check(block.increment(dt * block.solved_speed).unwrap(), v[8]);
                check(train.shafts[id].angle, v[8]);
                check(train.motion[&id].acceleration, v[9]);
            }
            assert_eq!(train.reactions.len(), 4);
            for (got, expected) in train.reactions.iter().zip(&row[45..49]) {
                check(*got, *expected);
            }
            if n == 16 || n == 24 {
                train = load(&save_train(&train).unwrap()).unwrap();
            }
        }
    }
    assert!(rows.next().is_none());
}
#[test]
fn sweep_failures_preserve_state_and_warm_seed() {
    let mut t = setup();
    t.shafts[0].torque = 2.;
    t.step_sweep(0.01, ShaftSweep::Psor(ChronoPsor::default()))
        .unwrap();
    let before = save_train(&t).unwrap();
    assert!(t
        .step_sweep(
            0.01,
            ShaftSweep::PJacobi(PJacobi {
                omega: f64::NAN,
                ..Default::default()
            })
        )
        .is_err());
    assert!(t
        .step_sweep(-1., ShaftSweep::Psor(ChronoPsor::default()))
        .is_err());
    assert_eq!(save_train(&t).unwrap(), before);
}

#[test]
fn descriptor_omits_sleeping_and_reports_solved_rate_before_speed_limit() {
    let mut t = Train {
        shafts: vec![Shaft::default(); 2],
        ..Train::default()
    };
    t.track_shaft(0).unwrap().sleeping = true;
    t.shafts[0].speed = 1.;
    t.shafts[1].speed = 2.;
    t.shafts[1].torque = 4.;
    let m = t.track_shaft(1).unwrap();
    m.limit_speed = true;
    m.max_speed = 0.5;
    let result = t
        .step_sweep(0.25, ShaftSweep::Psor(ChronoPsor::default()))
        .unwrap();
    assert!(result.variable(0).is_none());
    let (offset, b) = result.variable(1).unwrap();
    assert_eq!(offset, 0);
    assert_eq!(b.speed, 0.5);
    assert_eq!(b.solved_speed, 1.5);
    assert_eq!(b.increment(0.25 * b.solved_speed), Some(0.375));
    assert!(b.increment(f64::NAN).is_none());
    assert_eq!(t.shafts[1].angle, 0.375);
    assert_eq!(t.shafts[1].speed, 0.5);
    assert_eq!(t.motion[&1].acceleration, 4.);
    assert_eq!(t.shafts[0].speed, 1.);
}
