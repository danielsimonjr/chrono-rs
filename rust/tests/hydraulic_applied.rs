//! C++ supplies the spool and pressures only. Both bodies evolve under
//! the mounted actuator with no pose or velocity corrections.
#[path = "common/hydraulic.rs"]
mod hydraulic;
use chrono_rs::{hydraulic::State, math::Vec3, physics::System};
use hydraulic::{measure, setup, DT};

#[test]
fn scattered_circuit_drives_both_anchor_poses_and_applied_residuals() {
    let mut rows = include_str!("hydraulic-applied.csv").lines();
    for throttle in [false, true] {
        let mut world = setup(throttle);
        for step in 1..=24 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|n| n.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 48);
            assert_eq!(&row[..2], &[throttle as u8 as f64, step as f64]);
            assert!(world.set_hydraulic_command(0, row[2]));
            world.step(DT).unwrap();
            let state = State {
                spool: row[3],
                pressure: row[4..7].try_into().unwrap(),
            };
            assert!(world.set_hydraulic_state(0, state));
            let values = measure(&world);
            assert_eq!(values.len(), row.len() - 3);
            for (i, (&value, &reference)) in values.iter().zip(&row[3..]).enumerate() {
                let tol = if i < 4 {
                    0.
                } else if i == 6 || (i >= 7 && (i - 7) % 19 >= 13) {
                    1e-9
                } else {
                    1e-12
                };
                assert!(
                    (value - reference).abs() <= tol,
                    "throttle={throttle}, step {step} field {}: {value} vs {reference}",
                    i + 3
                );
            }
            if step == 12 {
                let before = world.checkpoint().unwrap();
                assert!(!world.set_hydraulic_state(1, state));
                for bad in [
                    State {
                        spool: f64::MAX,
                        ..state
                    },
                    State {
                        pressure: [0., 0., f64::NAN],
                        ..state
                    },
                ] {
                    assert!(!world.set_hydraulic_state(0, bad));
                }
                assert!(world.step(f64::MAX).is_err());
                assert_eq!(measure(&world), values);
                assert_eq!(world.checkpoint().unwrap(), before);
                world = System::from_checkpoint(&before).unwrap();
                assert_eq!(world.hydraulic_state(0).unwrap().0, state);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn default_rk4_also_reports_the_accepted_pressure_force() {
    let mut world = setup(true);
    assert!(world.set_hydraulic_command(0, 0.625));
    let before = world.hydraulic_state(0).unwrap().3.force;
    world.step(DT).unwrap();
    let after = world.hydraulic_state(0).unwrap().3.force;
    assert!((after - before).abs() > 1.);
    let applied = world.applied_load(1).unwrap().force + Vec3::Z * 800.;
    assert!((applied.norm() - after.abs()).abs() < 1e-9);
}
