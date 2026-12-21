//! Original ChShaftsGear and ChShaftsPlanetary, see src/tests/rust/shaft-phase.sh.
use chrono_rs::shaft::{
    checkpoint::{load, save_train, Train},
    GearMode, Shaft,
};
const DT: f64 = 1. / 128.;

fn scene() -> Train {
    let rotor = |inertia, angle, speed| Shaft {
        inertia,
        angle,
        speed,
        ..Shaft::default()
    };
    Train {
        shafts: vec![
            rotor(2., 0.375, 0.25),
            rotor(0.5, -0.125, -0.125),
            rotor(1.25, 0.5, -0.5),
        ],
        ..Train::default()
    }
}

fn edit(t: &mut Train, case: usize, n: usize) -> bool {
    if case == 2 {
        return match n {
            5 => t.set_planetary_ordinary(0, -0.5),
            9 | 29 => t.set_phase_correction(0, n == 29),
            12 => t.set_planetary_ratios(0, [-2., 1., 1.]),
            17 | 25 => t.set_planetary_disabled(0, n == 17),
            37 => t.set_planetary_ratios(0, [3., -2., 0.5]),
            49 => t.set_planetary_ordinary(0, 0.75),
            _ => true,
        };
    }
    match (case, n) {
        (_, 5) => t.set_gear_ratio(0, -0.5),
        (_, 9 | 20) => t.set_phase_correction(0, n == 20),
        (_, 12) => t.set_gear_ratio(0, 1.5),
        (_, 33) => t.set_gear_ratio(0, -0.75),
        (_, 53) => t.set_gear_ratio(0, 0.25),
        (1, 25) => t.set_gear_mode(
            0,
            GearMode::Compliant {
                enabled: true,
                stiffness: 128.,
                damping: 2.,
            },
        ),
        (1, 29) => t.set_gear_mode(0, GearMode::Stiffness(256.)),
        (1, 37) => t.set_gear_mode(
            0,
            GearMode::Teeth {
                tangential: 1024.,
                radius: 0.25,
            },
        ),
        (1, 41) => t.set_gear_mode(0, GearMode::Damping(1.)),
        (1, 49) => t.set_gear_mode(0, GearMode::Rigid),
        (1, 57) => t.set_gear_mode(
            0,
            GearMode::Compliant {
                enabled: false,
                stiffness: 512.,
                damping: 0.5,
            },
        ),
        (3, 1) => t.set_gear_mode(
            0,
            GearMode::Compliant {
                enabled: true,
                stiffness: 64.,
                damping: 1.,
            },
        ),
        _ => true,
    }
}

#[test]
fn live_phase_and_tooth_edits_match_chrono() {
    assert_eq!(chrono_rs::shaft::PhasedGearState::BILATERAL_CONSTRAINTS, 1);
    let mut rows = include_str!("shaft-phase.csv").lines();
    for case in 0..4 {
        let mut t = scene();
        let triple = case == 2;
        let id = if triple {
            t.add_phased_planetary([0, 1, 2], [1.; 3])
        } else {
            t.add_phased_gear(0, 1, 1.)
        };
        assert_eq!(id, Some(0));
        for n in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 25);
            assert_eq!(&row[..3], &[case as f64, n as f64, n as f64 * DT]);
            assert!(edit(&mut t, case, n));
            let old = t.shafts.clone();
            for (s, &torque) in t.shafts.iter_mut().zip(&row[3..6]) {
                s.torque = torque;
            }
            t.step(DT).unwrap();
            let mut values: Vec<_> = t.shafts.iter().flat_map(|s| [s.angle, s.speed]).collect();
            let mut transmitted = [0.; 3];
            if triple {
                let s = t.phased_planetary_state(0).unwrap();
                assert_eq!(s.shafts, [0, 1, 2]);
                assert_eq!(s.disabled, (17..25).contains(&n));
                assert_eq!(s.avoid_phase_drift, !(9..29).contains(&n));
                assert_eq!(s.speeds, s.shafts.map(|i| t.shafts[i].speed));
                values.extend(s.ratios);
                values.push(s.ordinary.unwrap());
                values.extend(s.reactions);
                values.extend([s.violation, s.rate, 0., 0., 0., 0.]);
                transmitted = t.links[0].planetary_torques(t.reactions[0]).unwrap();
                if s.disabled {
                    assert_eq!(transmitted, [0.; 3]);
                    assert_ne!(s.reactions, [0.; 3]);
                }
            } else {
                let s = t.phased_gear_state(0).unwrap();
                assert_eq!(s.shafts, [0, 1]);
                assert_eq!(s.avoid_phase_drift, !(9..20).contains(&n));
                values.extend([
                    s.ratio,
                    -1.,
                    0.,
                    s.ratio,
                    s.reactions[0],
                    s.reactions[1],
                    0.,
                    s.violation,
                    s.rate,
                    s.tangential_force(0.25).unwrap(),
                    s.stiffness,
                    s.damping,
                    f64::from(s.compliant),
                ]);
                transmitted[0] = s.reactions[0] + s.loads[0];
                transmitted[1] = s.reactions[1] + s.loads[1];
            }
            for (i, &x) in values.iter().enumerate() {
                let expected = row[i + 6];
                assert!(
                    (x - expected).abs() < 1e-9,
                    "case {case} step {n}, column {}: {x} vs {expected}",
                    i + 6
                );
            }
            for ((s, prev), torque) in t.shafts.iter().zip(old).zip(transmitted) {
                let error = s.inertia * (s.speed - prev.speed) - (s.torque + torque) * DT;
                assert!(error.abs() < 1e-10);
            }
            let bytes = save_train(&t).unwrap();
            t = load(&bytes).unwrap();
            assert_eq!(save_train(&t).unwrap(), bytes);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_updates_are_atomic_and_a_zero_ring_weight_has_no_ordinary_ratio() {
    let mut t = scene();
    let g = t.add_phased_gear(0, 1, 1.).unwrap();
    let p = t.add_phased_planetary([2, 1, 0], [1., 2., 0.]).unwrap();
    assert_eq!(t.phased_planetary_state(p).unwrap().ordinary, None);
    let state = save_train(&t).unwrap();
    assert!(!t.set_gear_ratio(g, 0.));
    assert!(!t.set_gear_ratio(p, 2.));
    assert!(!t.set_planetary_ratios(p, [1., 0., 0.]));
    assert!(!t.set_planetary_ordinary(p, f64::NAN));
    assert!(!t.set_gear_mode(
        g,
        GearMode::Teeth {
            tangential: 2.,
            radius: 0.
        }
    ));
    assert!(!t.set_gear_mode(g, GearMode::Damping(-1.)));
    assert!(!t.set_planetary_disabled(g, true));
    assert!(t
        .phased_gear_state(g)
        .unwrap()
        .tangential_force(0.)
        .is_none());
    assert_eq!(save_train(&t).unwrap(), state);
}

#[test]
fn shared_shafts_keep_independent_history_and_restore_with_speed_controls() {
    let mut t = scene();
    t.track_shaft(0).unwrap();
    let gear = t.add_phased_gear(0, 1, -0.75).unwrap();
    let planetary = t.add_phased_planetary([1, 2, 0], [2., -1., -1.]).unwrap();
    assert!(t.set_gear_mode(
        gear,
        GearMode::Compliant {
            enabled: true,
            stiffness: 128.,
            damping: 2.
        }
    ));
    t.shafts[2].torque = 2.;
    for n in 0..24 {
        if n == 4 || n == 8 {
            assert!(t.set_planetary_disabled(planetary, n == 4));
        }
        if n == 5 {
            assert!(t.set_planetary_ordinary(planetary, -2.));
        }
        if n == 6 {
            assert!(t.set_gear_ratio(gear, 1.25));
        }
        if n == 12 {
            assert!(t.set_gear_mode(gear, GearMode::Rigid));
        }
        let prev = t.shafts.clone();
        t.step(DT).unwrap();
        let g = t.phased_gear_state(gear).unwrap();
        let p = t.links[planetary]
            .planetary_torques(t.reactions[planetary])
            .unwrap();
        let torques = [
            p[2] + g.reactions[0] + g.loads[0],
            p[0] + g.reactions[1] + g.loads[1],
            p[1],
        ];
        for ((s, old), torque) in t.shafts.iter().zip(prev).zip(torques) {
            let error = s.inertia * (s.speed - old.speed) - DT * (s.torque + torque);
            assert!(error.abs() < 1e-10);
        }
        let bytes = save_train(&t).unwrap();
        let mut trial = load(&bytes).unwrap();
        assert_eq!(trial.phased_gear_state(gear), Some(g));
        assert_eq!(
            trial.phased_planetary_state(planetary),
            t.phased_planetary_state(planetary)
        );
        if n == 6 {
            // Squaring this dt overflows in the implicit compliance term.
            assert!(trial.step(f64::MAX).is_err());
            assert_eq!(save_train(&trial).unwrap(), bytes);
        }
        t = trial;
    }
}
