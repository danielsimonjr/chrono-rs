//! ChShaftsTorsionSpring and ChShaftsAppliedTorque on a shared shaft.
//! Regenerate with src/tests/rust/shaft-torque.sh.
use chrono_rs::shaft::{
    checkpoint::{load, save_train, Train},
    Link, MotorMode, Shaft, TorqueState,
};

const DT: f64 = 1. / 128.;

fn scene(fixed: bool) -> Train {
    let shaft = |inertia, angle, speed| Shaft {
        inertia,
        angle,
        speed,
        ..Shaft::default()
    };
    let mut t = Train {
        shafts: vec![
            shaft(2., 0.375, 0.25),
            shaft(0.5, -0.125, -0.125),
            shaft(1.25, 0.5, if fixed { 0. } else { -0.5 }),
        ],
        ..Train::default()
    };
    t.shafts[2].fixed = fixed;
    t.links
        .push(Link::torsion_load(0, 1, 0., 0., &t.shafts).unwrap());
    t.links
        .push(Link::motor(1, 2, MotorMode::Torque, 0., None, &t.shafts).unwrap());
    assert_eq!(t.torque_state(0).unwrap().acceleration, None);
    for i in 0..3 {
        t.track_shaft(i).unwrap();
    }
    t
}

#[test]
fn free_and_grounded_torque_couples_follow_chrono() {
    let mut rows = include_str!("shaft-torque.csv").lines();
    assert_eq!(TorqueState::BILATERAL_CONSTRAINTS, 0);
    for fixed in [false, true] {
        let mut t = scene(fixed);
        for n in 1..=96 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 27);
            assert_eq!(
                row[..3],
                [f64::from(fixed), f64::from(n), f64::from(n) * DT]
            );
            if matches!(n, 2 | 13 | 33 | 49 | 65 | 81) {
                assert!(t.links[0].set_torsion_coefficients(row[3], row[4]));
            }
            t.shafts[0].torque = row[5];
            assert!(t.links[1].set_motor_target(row[7]));
            let initial = t.torque_state(0).unwrap();
            let old = t.shafts.clone();
            t.step(DT).unwrap();
            let spring = t.torque_state(0).unwrap();
            let motor = t.torque_state(1).unwrap();
            assert_eq!(spring.shafts, [0, 1]);
            assert_eq!(motor.shafts, [1, 2]);
            assert_eq!(motor.spring, None);
            assert_eq!(t.reactions[0], initial.reactions[0]);
            assert_eq!(t.reactions[1], motor.reactions[0]);
            let mut values = spring.spring.unwrap().to_vec();
            values.extend([t.shafts[0].torque, t.reactions[0], t.reactions[1]]);
            let torques = [
                t.reactions[0],
                t.reactions[1] - t.reactions[0],
                -t.reactions[1],
            ];
            for (i, s) in t.shafts.iter().enumerate() {
                values.extend([s.angle, s.speed, t.motion[&i].acceleration]);
                if !s.fixed {
                    assert!(
                        (s.inertia * (s.speed - old[i].speed) - (s.torque + torques[i]) * DT).abs()
                            < 1e-12
                    );
                }
            }
            for state in [spring, motor] {
                values.extend([state.angle, state.speed, state.acceleration.unwrap()]);
                values.extend(state.reactions);
            }
            for (i, x) in values.into_iter().enumerate() {
                assert!(
                    (x - row[i + 3]).abs() < 1e-10,
                    "fixed {fixed} step {n} column {}: {x} vs {}",
                    i + 3,
                    row[i + 3]
                );
            }
            let bytes = save_train(&t).unwrap();
            t = load(&bytes).unwrap();
            assert_eq!(save_train(&t).unwrap(), bytes);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn edits_preserve_integration_mode_and_invalid_edits_are_atomic() {
    let mut t = scene(false);
    let bytes = save_train(&t).unwrap();
    assert!(!t.links[0].set_torsion_coefficients(1., -1.));
    assert!(!t.links[0].set_torsion_coefficients(f64::NAN, 0.));
    assert!(!t.links[1].set_torsion_coefficients(1., 1.));
    assert_eq!(save_train(&t).unwrap(), bytes);
    let mut implicit = t.clone();
    implicit.links[0] = Link::torsion(0, 1, 0., 0., 0., &t.shafts).unwrap();
    for train in [&mut t, &mut implicit] {
        assert!(train.links[0].set_torsion_coefficients(256., 4.));
        train.step(DT).unwrap();
    }
    assert_ne!(t.reactions[0], implicit.reactions[0]);
    assert!(implicit.torque_state(0).is_none());
    assert!(
        (implicit.links[0]
            .torsion_state(&implicit.shafts)
            .unwrap()
            .torque
            - implicit.reactions[0])
            .abs()
            < 1e-10
    );
}
