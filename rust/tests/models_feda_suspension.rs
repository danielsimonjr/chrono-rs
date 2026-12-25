//! FEDA_DoubleWishboneFront and FEDA_DoubleWishboneRear, as `feda-suspension.tsv` and
//! [chrono_rs::vehicle_models::feda::suspension_json] describe them for the ride heights and damper modes, against the
//! compiled classes with the passive shocks: installed on a tilted chassis with every getter of the header by its C++
//! name, and the air spring with each shock under a moving mass. The frequency selective shock is not ported.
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
/// Relative to max(unit, |value|) after up to 200 steps without a constraint.
const STRUT_TOLERANCE: f64 = 1e-12;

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

/// The table holds the arguments (2, 2). The mode 1 waits for springs with internal states.
#[test]
fn other_damper_modes_are_refused() {
    for axle in [Axle::Front, Axle::Rear] {
        let text = json(axle.class()).unwrap();
        assert_eq!(suspension_json(axle, 2, 2).unwrap(), text);
        assert_eq!(compiled_json(axle.class(), true).unwrap(), text);
        for mode in [i32::MIN, -1, 0, 1, 4, i32::MAX] {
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
            let moving = || strut(variant, &changed).is_err();
            assert!(installed || moving(), "{axle:?} {ride} {mode}: {place}");
        }
    }
}

fn part(text: &str, name: &str) -> String {
    let start = text.find(&format!("\"{name}\":{{")).unwrap() + name.len() + 3;
    text[start..start + text[start..].find('}').unwrap() + 1].to_owned()
}

fn strut_system(text: &str, run: usize) -> System {
    let [length, kg, speed] = RUNS[run];
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    let ground = world.add_body(ground);
    let mut mass = Body::new(kg, Vec3::new(0., 0., length)).unwrap();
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

/// The largest error over the samples of a variant, or the first one past the tolerance.
fn strut(variant: usize, text: &str) -> Result<f64, String> {
    let mut world = strut_system(text, 0);
    let (mut worst, mut step, mut run) = (0_f64, 0, 0);
    let samples = include_str!("models-feda-strut.csv").lines().map(|line| {
        line.split(',')
            .map(|v| v.parse().unwrap())
            .collect::<Vec<f64>>()
    });
    for row in samples.filter(|r| r[0] == variant as f64) {
        if row[1] as usize != run {
            run = row[1] as usize;
            (world, step) = (strut_system(text, run), 0);
        }
        while step < row[2] as usize {
            world.step(1e-3).map_err(|e| format!("{e:?}"))?;
            step += 1;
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
            if error > STRUT_TOLERANCE || error.is_nan() {
                return Err(format!("run {run} step {step}: {ours:?} against {row:?}"));
            }
            worst = worst.max(error);
        }
    }
    assert_eq!((step, run), (200, 2));
    Ok(worst)
}

#[test]
fn air_spring_and_shocks_match_the_steps_of_cpp() {
    for (variant, axle, ride, mode) in variants() {
        let text = suspension_json(axle, ride, mode).unwrap();
        let error = strut(variant, &text).unwrap_or_else(|e| panic!("{axle:?} {ride} {mode}: {e}"));
        eprintln!("strut {axle:?} {ride} {mode}: largest error {error:.1e}");
    }
}

/// 0.16 m below the free length the air spring is closed: the step fails and changes nothing.
#[test]
fn a_closed_air_spring_fails_the_step() {
    let mut world = strut_system(&suspension_json(Axle::Front, 2, 2).unwrap(), 0);
    world.body_mut(1).unwrap().position.z = 0.44;
    let before = world.checkpoint().unwrap();
    assert!(world.step(1e-3).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
    world.body_mut(1).unwrap().position.z = 0.45;
    world.step(1e-3).unwrap();
}
