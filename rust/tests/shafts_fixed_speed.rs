//! The stored speed of a fixed shaft, replayed against src/tests/rust/shafts-fixed-speed.sh (row layout there): a fixed
//! ChShaft keeps the speed that it was given, and ChShaftsTorsionSpring, ChShaftsThermalEngine, ChShaftsTorqueConverter
//! and the clutch law of ChShaftsClutch with a linear solver read it through ChShaft::GetPosDt. A [Train] steps each
//! scene with a fixed shaft 1 and the stored speed of the table.
use chrono_rs::shaft::{checkpoint::Train, converter::Converter, engine::Engine, Link, Shaft};

// Declared before the comparison: the steps are closed-form updates of one or two free shafts (the clutch scenes solve
// one row), so the values agree to rounding; 1e-11 relative to the larger of one and the value.
const TOLERANCE: f64 = 1e-11;
const DT: f64 = 1e-3;

fn rows() -> Vec<Vec<f64>> {
    include_str!("shafts-fixed-speed.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn shaft(inertia: f64, speed: f64, fixed: bool) -> Shaft {
    Shaft {
        inertia,
        angle: 0.,
        speed,
        torque: 0.,
        fixed,
    }
}

/// The train of a scene of the table.
fn scene(scene: usize) -> Train {
    let stored = [2., 2., 0.5, 3., 0.][scene];
    let mut train = Train {
        shafts: vec![shaft(0.5, 3., false), shaft(0.2, stored, true)],
        ..Train::default()
    };
    match scene {
        0 => train
            .links
            .push(Link::torsion_load(0, 1, 50., 2., &train.shafts).unwrap()),
        1 => {
            let mut engine = Engine::new([0, 1]);
            assert!(engine.set_torque_curve(vec![[-1., 50.], [0., 100.], [2., 200.], [5., 300.]]));
            assert!(engine.set_throttle(0.5));
            train.engines.push(engine);
        }
        2 => {
            train.shafts.push(shaft(0.3, 1., false));
            let mut converter = Converter::new([0, 2, 1]);
            assert!(converter.set_capacity_curve(vec![[0., 10.], [1., 20.]]));
            assert!(converter.set_torque_ratio_curve(vec![[0., 2.], [1., 1.]]));
            train.converters.push(converter);
        }
        _ => {
            let clutch = train.add_controlled_clutch(0, 1).unwrap();
            assert!(train.set_clutch_torque_limits(clutch, -5., 5.));
            assert!(train.set_linear_clutch(clutch, true));
        }
    }
    train
}

/// The element values of a row after the step.
fn values(scene: usize, train: &Train) -> Vec<f64> {
    match scene {
        0 => vec![train.torque_state(0).unwrap().reactions[0]],
        1 => vec![train.engines[0].evaluate(&train.shafts).unwrap().torque],
        2 => {
            let state = train.converters[0].evaluate(&train.shafts).unwrap();
            let [pump, turbine, stator] = state.torques;
            vec![pump, turbine, stator, state.speed_ratio]
        }
        _ => vec![train.linear_clutch_state(0).unwrap().reaction],
    }
}

fn close(a: f64, e: f64) -> bool {
    (a - e).abs() <= TOLERANCE * e.abs().max(1.)
}

#[test]
fn fixed_shafts_keep_the_stored_speed_as_the_compiled_elements() {
    let rows = rows();
    assert_eq!(rows.len(), 25);
    let mut worst = 0f64;
    for s in 0..5 {
        let mut train = scene(s);
        for row in rows.iter().filter(|r| r[0] as usize == s) {
            train.step(DT).unwrap();
            let mut state = vec![
                train.shafts[0].angle,
                train.shafts[0].speed,
                train.shafts[1].angle,
                train.shafts[1].speed,
            ];
            state.extend(train.shafts.get(2).map_or([0.; 2], |c| [c.angle, c.speed]));
            state.extend(values(s, &train));
            assert_eq!(state.len(), row.len() - 3, "scene {s}");
            for (k, (&a, &e)) in state.iter().zip(&row[3..]).enumerate() {
                assert!(
                    close(a, e),
                    "scene {s} step {} field {k}: {a} vs {e}",
                    row[1]
                );
                worst = worst.max((a - e).abs() / e.abs().max(1.));
            }
        }
    }
    eprintln!("shafts-fixed-speed: 25 rows, largest relative error {worst:e}");
}

/// A fixed shaft at rest reads zero: the clutch of scene 4 slips at its limit, and with the stored speed of shaft 0 the
/// clutch of scene 3 sticks and holds shaft 0 at the fixed angle of shaft 1 (its speed at the end of the step is that
/// of the solve, zero).
#[test]
fn a_clutch_sticks_when_a_fixed_shaft_stores_the_same_speed() {
    let mut stuck = scene(3);
    let mut slipping = scene(4);
    stuck.step(DT).unwrap();
    slipping.step(DT).unwrap();
    assert!(!stuck.linear_clutch_state(0).unwrap().slipping);
    assert!(slipping.linear_clutch_state(0).unwrap().slipping);
    assert_eq!(slipping.linear_clutch_state(0).unwrap().reaction, -5.);
    assert!(stuck.shafts[0].speed.abs() < 1e-7);
    // The stored speed stays.
    assert_eq!((stuck.shafts[1].speed, stuck.shafts[1].angle), (3., 0.));
}
