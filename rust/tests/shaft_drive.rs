//! ChShaftsMotorSpeed, Position and Load. See src/tests/rust/shaft-drive.sh.
use chrono_rs::{
    joints::motor_angle_wrapped,
    shaft::{
        checkpoint::{load, save_train, Train},
        MotorFunction as Law,
        MotorMode::{Position, Speed, Torque},
        Shaft,
    },
};
use std::f64::consts::{PI, TAU};
const DT: f64 = 1. / 128.;
fn scene() -> Train {
    let rotor = |inertia, angle, speed| Shaft {
        inertia,
        angle,
        speed,
        ..Shaft::default()
    };
    Train {
        shafts: vec![rotor(2., -7., 0.25), rotor(0.5, 0.125, -0.125)],
        ..Train::default()
    }
}
#[test]
fn sampled_commands_reversals_and_phase_match_chrono() {
    let mut rows = include_str!("shaft-drive.csv").lines();
    let mut beyond_pi = 0;
    for (case, mode) in [Speed, Position, Torque].into_iter().enumerate() {
        let mut t = scene();
        for i in 0..2 {
            t.track_shaft(i).unwrap();
        }
        let mut law = Law::Sine {
            amplitude: if mode == Position { 0.5 } else { 4. },
            frequency_hz: 1.,
            phase: 0.25,
            shift: if mode == Speed { 11. } else { 0. },
        };
        let id = t.add_driven_motor(0, 1, mode, law).unwrap();
        let mut phase = 0.;
        for n in 1..=96 {
            if n == 41 || n == 65 {
                law = if n == 65 {
                    Law::Constant(if mode == Position { 0.75 } else { -8. })
                } else if mode == Position {
                    Law::Ramp {
                        intercept: -1.,
                        slope: 4.,
                    }
                } else {
                    Law::Ramp {
                        intercept: 4.,
                        slope: -12.,
                    }
                };
                assert!(t.set_motor_function(id, law));
            }
            if mode == Speed && matches!(n, 9 | 25) {
                assert!(t.set_motor_avoid_drift(id, n == 25));
            }
            if mode != Torque && matches!(n, 1 | 17) {
                assert!(t.set_motor_offset(id, if n == 1 { -7.125 } else { -7.0625 }));
            }
            t.shafts[0].torque = if n <= 48 { 1.25 } else { -2. };
            t.shafts[1].torque = if n <= 48 { -2. } else { 3. };
            let input = t.driven_motor_state(id).unwrap().command[0];
            phase += DT * input;
            let prior = [t.shafts[0].speed, t.shafts[1].speed];
            t.step(DT).unwrap();
            let m = t.driven_motor_state(id).unwrap();
            assert_eq!(m.shafts, [0, 1]);
            assert_eq!(m.mode, mode);
            assert_eq!(m.function, law);
            assert_eq!(
                m.avoid_drift,
                mode != Torque && !(mode == Speed && (9..25).contains(&n))
            );
            assert_eq!(m.integrated, (mode == Speed).then_some(phase));
            let applied = if mode == Torque { input } else { m.load };
            assert_eq!(t.reactions[id], applied);
            for (i, old) in prior.into_iter().enumerate() {
                let s = t.shafts[i];
                let expected = (s.torque + if i == 0 { applied } else { -applied }) * DT;
                assert!((s.inertia * (s.speed - old) - expected).abs() < 1e-10);
            }
            let [a, b] = [t.shafts[0], t.shafts[1]];
            let actual = [
                case as f64,
                n as f64,
                m.time,
                a.torque,
                b.torque,
                a.angle,
                a.speed,
                t.motion[&0].acceleration,
                b.angle,
                b.speed,
                t.motion[&1].acceleration,
                m.angle,
                m.speed,
                m.acceleration.unwrap(),
                m.turns as f64,
                motor_angle_wrapped(m.angle, true).unwrap(),
                m.load,
                m.reactions[0],
                m.reactions[1],
                m.offset,
                m.command[0],
                m.command[1],
                m.violation.unwrap_or_default(),
            ];
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(actual.len(), row.len());
            // ChShaftsMotor.h:44 documents [-pi, pi], which the compiled fmod of column 15 leaves.
            assert!((-PI..=PI).contains(&m.wrapped), "{mode:?} step {n}");
            let turns = (m.angle - m.wrapped) / TAU;
            assert!((turns - turns.round()).abs() < 1e-12);
            beyond_pi += usize::from(row[15].abs() > PI);
            for (i, (got, want)) in actual.into_iter().zip(row).enumerate() {
                assert!(
                    (got - want).abs() < 1e-9,
                    "{mode:?} step {n}, column {i}: {got} != {want}"
                );
            }
            let data = save_train(&t).unwrap();
            t = load(&data).unwrap();
            assert_eq!(t.driven_motor_state(id), Some(m));
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(beyond_pi, 148);
}
#[test]
fn invalid_edits_and_overflow_leave_command_and_clock_intact() {
    let mut t = scene();
    let bad = Law::Constant(f64::NAN);
    assert!(t.add_driven_motor(0, 1, Torque, bad).is_none());
    let id = t
        .add_driven_motor(
            0,
            1,
            Torque,
            Law::Ramp {
                intercept: 0.,
                slope: f64::MAX,
            },
        )
        .unwrap();
    assert_eq!(t.driven_motor_state(id).unwrap().acceleration, None);
    let bytes = save_train(&t).unwrap();
    assert!(!t.set_motor_function(id, bad));
    assert!(!t.set_motor_avoid_drift(id, false));
    assert!(!t.set_motor_offset(id, 1.));
    assert!(t.step(2.).is_err());
    assert_eq!(save_train(&t).unwrap(), bytes);
}
