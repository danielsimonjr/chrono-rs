//! FEDA_DoubleWishboneFront and FEDA_DoubleWishboneRear, as `feda-suspension.tsv` and
//! [chrono_rs::vehicle_models::feda::suspension_json] describe them for the ride heights and damper modes, against the
//! compiled classes with the passive shocks: installed on a tilted chassis with every getter of the header by its C++
//! name, and the air spring with each shock under a moving mass. Mode 1 uses models-feda-shock.sh.
//! Generator: src/tests/rust/models-feda-suspension.sh.
#[path = "common/installed.rs"]
mod installed;
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
    tsda::ForceLaw,
    vehicle_models::{
        compiled_json,
        feda::{suspension_json, Axle},
        json,
    },
};
use installed::{compare, dump, getters, one_number_changed, stand, table};

/// Ride height and damper mode of the variants of each axle; the ride height is clamped.
const MODES: [(i32, i32); 5] = [(2, 2), (0, 2), (1, 3), (-3, 3), (7, 2)];
/// Relative to max(1, |value|), a force of a spring row to 1 kN: closed forms of the same numbers.
const TOLERANCE: f64 = 1e-13;
/// First length [m], mass [kg] and speed [m/s] of the runs of the moving mass.
const RUNS: [[f64; 3]; 3] = [[0.5, 2500., -1.2], [0.7, 2500., -1.2], [0.66, 300., -8.]];
/// The height [m], the speed [m/s] and the two forces [N] of the moving mass, whose forces pass through zero.
const UNITS: [f64; 4] = [1., 1., 1e3, 1e3];
/// Relative to max(unit, |value|) after the ten steps between two samples, from the sample before.
const STRUT_TOLERANCE: f64 = 5e-14;
/// The same after up to 200 steps from the first state: the rounding of every step adds to that of the steps before.
const FREE_RUN_TOLERANCE: f64 = 1e-12;

fn variants() -> impl Iterator<Item = (usize, Axle, i32, i32)> {
    [Axle::Front, Axle::Rear]
        .into_iter()
        .flat_map(|axle| MODES.map(|(ride, mode)| (axle, ride, mode)))
        .enumerate()
        .map(|(variant, (axle, ride, mode))| (variant, axle, ride, mode))
}

fn rows(variant: usize) -> Vec<(String, Vec<f64>)> {
    table(include_str!("models-feda-suspension.csv"), variant)
}

#[test]
fn installed_classes_match_cpp() {
    let mut count = 0;
    for (variant, axle, ride, mode) in variants() {
        let context = format!("{axle:?} {ride} {mode}");
        let expected = rows(variant);
        let names = getters(&expected);
        assert_eq!(names.len(), 25, "{context}");
        let text = suspension_json(axle, ride, mode).unwrap();
        let ours = dump(&stand(&text).unwrap(), &names);
        let error =
            compare(&ours, &expected, TOLERANCE).unwrap_or_else(|e| panic!("{context}: {e}"));
        eprintln!("{context}: {} rows, largest error {error:.1e}", ours.len());
        count += expected.len();
    }
    let lines = include_str!("models-feda-suspension.csv").lines().count();
    assert_eq!(count, lines);
}

/// The table holds the arguments (2, 2). Modes outside 1 to 3 are invalid.
#[test]
fn other_damper_modes_are_refused() {
    for axle in [Axle::Front, Axle::Rear] {
        let text = json(axle.class()).unwrap();
        assert_eq!(suspension_json(axle, 2, 2).unwrap(), text);
        assert_eq!(compiled_json(axle.class(), true).unwrap(), text);
        for mode in [i32::MIN, -1, 0, 4, i32::MAX] {
            assert_eq!(suspension_json(axle, 1, mode), None);
        }
    }
}

/// With any number changed the replay fails or the description is refused. The moving mass reaches both
/// stops.
#[test]
fn every_number_counts() {
    for (variant, axle, ride, mode) in variants() {
        let expected = rows(variant);
        let names = getters(&expected);
        let text = suspension_json(axle, ride, mode).unwrap();
        for (place, changed) in one_number_changed(&text) {
            let Some(stand) = stand(&changed) else {
                continue;
            };
            let installed = compare(&dump(&stand, &names), &expected, TOLERANCE).is_err();
            let moving = || strut(variant, &changed, false).is_err();
            assert!(installed || moving(), "{axle:?} {ride} {mode}: {place}");
        }
    }
}

fn part(text: &str, name: &str) -> String {
    let start = text.find(&format!("\"{name}\":{{")).unwrap() + name.len() + 3;
    text[start..start + text[start..].find('}').unwrap() + 1].to_owned()
}

// The mass of `run` at a height and a speed.
fn strut_system(text: &str, run: usize, [height, speed]: [f64; 2]) -> System {
    let kg = RUNS[run][1];
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    let ground = world.add_body(ground);
    let mut mass = Body::new(kg, Vec3::new(0., 0., height)).unwrap();
    mass.velocity = Vec3::new(0., 0., speed);
    let mass = world.add_body(mass);
    for name in ["Spring", "Shock"] {
        let law = ForceLaw::from_json(&part(text, name)).unwrap();
        world
            .add_tsda(ground, mass, Vec3::ZERO, Vec3::ZERO, law)
            .unwrap();
    }
    world
}

/// The largest error over the samples of a variant, or the first one past the tolerance. Each sample starts from the
/// compiled state of the sample before, or in a free run from the state of the port.
fn strut(variant: usize, text: &str, free: bool) -> Result<f64, String> {
    let tolerance = if free {
        FREE_RUN_TOLERANCE
    } else {
        STRUT_TOLERANCE
    };
    let samples: Vec<Vec<f64>> = include_str!("models-feda-strut.csv")
        .lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let (mut worst, mut count) = (0_f64, 0);
    for (run, [length, _, speed]) in RUNS.into_iter().enumerate() {
        let mut start = [length, speed];
        let key = [variant as f64, run as f64];
        for (sample, row) in samples.iter().filter(|r| r[..2] == key).enumerate() {
            assert_eq!(row[2], 10. * (sample + 1) as f64);
            let mut world = strut_system(text, run, start);
            for _ in 0..10 {
                world.step(1e-3).map_err(|e| format!("{e:?}"))?;
            }
            let body = world.body(1).unwrap();
            let force = |id| world.spring_state(id).map(|s| s.force);
            let ours = [
                body.position.z,
                body.velocity.z,
                force(0).ok_or("no spring force")?,
                force(1).ok_or("no shock force")?,
            ];
            for ((a, b), unit) in ours.iter().zip(&row[3..]).zip(UNITS) {
                let error = (a - b).abs() / b.abs().max(unit);
                if error > tolerance || error.is_nan() {
                    return Err(format!("run {run}: {ours:?} against {row:?}"));
                }
                worst = worst.max(error);
            }
            start = if free {
                [ours[0], ours[1]]
            } else {
                [row[3], row[4]]
            };
            count += 1;
        }
    }
    assert_eq!(count, 60);
    Ok(worst)
}

#[test]
fn air_spring_and_shocks_match_the_steps_of_cpp() {
    for (variant, axle, ride, mode) in variants() {
        let text = suspension_json(axle, ride, mode).unwrap();
        let error =
            strut(variant, &text, false).unwrap_or_else(|e| panic!("{axle:?} {ride} {mode}: {e}"));
        eprintln!("strut {axle:?} {ride} {mode}: largest error {error:.1e}");
    }
}

/// A smoke test of 200 steps from the first state only.
#[test]
fn a_free_run_of_the_strut_stays_near_cpp() {
    for (variant, axle, ride, mode) in variants() {
        let text = suspension_json(axle, ride, mode).unwrap();
        let error =
            strut(variant, &text, true).unwrap_or_else(|e| panic!("{axle:?} {ride} {mode}: {e}"));
        eprintln!("free run {axle:?} {ride} {mode}: largest error {error:.1e}");
    }
}

/// 0.16 m below the free length the air spring is closed: the step fails and changes nothing.
#[test]
fn a_closed_air_spring_fails_the_step() {
    let mut world = strut_system(&suspension_json(Axle::Front, 2, 2).unwrap(), 0, [0.5, -1.2]);
    world.body_mut(1).unwrap().position.z = 0.44;
    let before = world.checkpoint().unwrap();
    assert!(world.step(1e-3).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
    world.body_mut(1).unwrap().position.z = 0.45;
    world.step(1e-3).unwrap();
}

/// FEDA_ShockODE and FEDA_ShockForce from models-feda-shock.sh. Feed the compiled velocity sequence to a free
/// mass, preserving both states across every step. The other side of the installed axle must have its own state.
#[test]
fn frequency_selective_shocks_match_cpp() {
    for axle in [Axle::Front, Axle::Rear] {
        let text = suspension_json(axle, 1, 1).unwrap();
        let mut installed = stand(&text).unwrap().world;
        for id in [0, 2] {
            assert_eq!(installed.spring_states(id).unwrap(), &[0., 0.]);
        }
        installed.set_spring_states(0, &[0.5, 123.]).unwrap();
        assert_eq!(installed.spring_state(0).unwrap().force, -123.);
        assert_eq!(installed.spring_states(2).unwrap(), &[0., 0.]);
        let mut world = System::new(Vec3::ZERO);
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        let ground = world.add_body(ground);
        let mass = world.add_body(Body::new(300., Vec3::Z).unwrap());
        let shock = ForceLaw::from_json(&part(&text, "Shock")).unwrap();
        let id = world
            .add_tsda(ground, mass, Vec3::ZERO, Vec3::ZERO, shock)
            .unwrap();
        for row in include_str!("models-feda-shock.csv").lines() {
            let values: Vec<f64> = row.split(',').map(|s| s.parse().unwrap()).collect();
            world.body_mut(mass).unwrap().velocity = Vec3::Z * values[0];
            world.step(0.0005).unwrap();
            let states = world.spring_states(id).unwrap();
            let got = [states[0], states[1], world.spring_state(id).unwrap().force];
            for (a, b) in got.into_iter().zip(&values[1..]) {
                assert!(
                    (a - b).abs() <= 1e-12 * b.abs().max(1.),
                    "{axle:?} {a} vs {row}"
                );
            }
        }
    }
    for other in ["false", "1", "true, \"Damping Coefficient\": 1"] {
        assert!(ForceLaw::from_json(&format!(r#"{{"FEDA Shock ODE":{other}}}"#)).is_none());
    }
}
