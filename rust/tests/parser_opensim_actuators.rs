//! Replays `parser-opensim-actuators.csv`: point and torque actuators of the
//! actual ChParserOpenSim on a universal-joint lever with a welded weight,
//! with excitation functions and with activated actuators.
use chrono_rs::{
    math::{Frame, Vec3},
    opensim::{ActuatorLoad, Model},
    solver::ChronoPsor,
};

const DECK: &str = include_str!("parser-opensim-actuators.osim");
const CSV: &str = include_str!("parser-opensim-actuators.csv");
// The difference is 2.8e-13 after the first step and grows smoothly with the
// ramped loads, doubling about every four steps, to 4.9e-11 at step 32: the
// round-off of the load vectors carried through the 2048-sweep PSOR solves.
const TOLERANCE: f64 = 1e-10;

// Case 2: the twist and spin reactions act on the other moving body.
fn deck(case: usize) -> String {
    if case < 2 {
        return DECK.to_string();
    }
    DECK.replacen(
        "<bodyB>ground</bodyB>\n        <torque_is_global>false",
        "<bodyB>weight</bodyB>\n        <torque_is_global>false",
        1,
    )
    .replacen(
        "<bodyB>ground</bodyB>\n        <torque_is_global>true",
        "<bodyB>lever</bodyB>\n        <torque_is_global>true",
        1,
    )
}

fn excitations(case: usize, t: f64) -> [f64; 4] {
    if case == 0 {
        [0.5 + 20. * t, 0.75, -1. + 40. * t, 0.]
    } else {
        [1.; 4]
    }
}

#[test]
fn replays_actuated_motion() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let mut worst = 0f64;
    let mut samples = 0;
    for case in 0..3 {
        let mut model = Model::parse(&deck(case)).unwrap();
        model.compiled_quirks = true;
        assert_eq!(
            model
                .actuators
                .iter()
                .map(|a| a.name.as_str())
                .collect::<Vec<_>>(),
            ["push", "pull", "twist", "spin"]
        );
        let mut world = model.system().unwrap();
        assert!(world.set_chrono_psor_settings(ChronoPsor {
            max_iterations: 2048,
            ..Default::default()
        }));
        let steps = if case == 0 { 32 } else { 16 };
        for step in 0..=steps {
            if step > 0 {
                let modulation = excitations(case, world.time());
                assert!(model.apply_actuators(&mut world, &modulation));
                world.step(0.002).unwrap();
            }
            for (i, body) in world.bodies().iter().enumerate() {
                let row = rows
                    .iter()
                    .find(|r| r[0] == case as f64 && r[1] == step as f64 && r[2] == i as f64)
                    .unwrap();
                let (p, q, v, w) = (
                    body.position,
                    body.orientation,
                    body.velocity,
                    body.angular_velocity,
                );
                let actual = [
                    world.time(),
                    p.x,
                    p.y,
                    p.z,
                    q.w,
                    q.x,
                    q.y,
                    q.z,
                    v.x,
                    v.y,
                    v.z,
                    w.x,
                    w.y,
                    w.z,
                ];
                for (k, (a, b)) in actual.iter().zip(&row[3..]).enumerate() {
                    worst = worst.max((a - b).abs());
                    assert!(
                        (a - b).abs() < TOLERANCE,
                        "case {case} step {step} body {i} field {k}: {a} vs {b}"
                    );
                }
                samples += 1;
            }
        }
    }
    assert_eq!(samples, rows.len());
    println!("parser-opensim-actuators: {samples} samples, largest error {worst:e}");
}

#[test]
fn local_points_follow_the_documented_reference_frame() {
    // The lever's mass center is 0.125 0 -0.25 from its reference frame. A
    // local point of the documented frame and of the compiled center-of-mass
    // frame differ by that offset, so their moments differ by offset x force.
    let model = Model::parse(DECK).unwrap();
    let mut quirk = model.clone();
    quirk.compiled_quirks = true;
    let torques = |m: &Model| {
        let mut world = m.system().unwrap();
        assert!(m.apply_actuators(&mut world, &[1., 0., 0., 0.]));
        world.step(1e-6).unwrap();
        world.bodies()[1].angular_velocity
    };
    assert_ne!(torques(&model), torques(&quirk));
    let ActuatorLoad::Point {
        body, point, force, ..
    } = model.actuators[0].load
    else {
        panic!("push is a point actuator");
    };
    let world = model.system().unwrap();
    let b = &world.bodies()[body];
    let reference = b.reference_moving_frame().frame;
    let com = Frame::new(b.position, b.orientation);
    let offset = reference.transform_point(point) - com.transform_point(point);
    let expected = reference.rotation.rotate(Vec3::new(0.125, 0., -0.25));
    assert!((offset + expected).norm() < 1e-14, "{offset:?}");
    assert!((force.norm() - 12.).abs() < 1e-14);
}

#[test]
fn rejects_invalid_actuators_and_excitations() {
    for (a, b) in [
        ("<body>lever</body>", "<body>nowhere</body>"),
        ("<point_is_global>false", "<point_is_global>no"),
        ("<optimal_force>12", "<optimal_force>inf"),
        (
            "<bodyB>ground</bodyB>\n        <torque_is_global>false",
            "<bodyB>lever</bodyB>\n        <torque_is_global>false",
        ),
        (
            "<TorqueActuator name=\"spin\">",
            "<TorqueActuator name=\"push\">",
        ),
        (
            "<axis>1 1 0</axis>",
            "<axis>1 1 0</axis><isDisabled>maybe</isDisabled>",
        ),
    ] {
        assert!(DECK.contains(a), "{a}");
        assert!(Model::parse(&DECK.replacen(a, b, 1)).is_none(), "{b}");
    }
    // An actuator of another type is skipped, as "Unknown actuator type"
    // (ChParserOpenSim.cpp:300): the other actuators stay.
    let path = DECK
        .replacen(
            "<PointActuator name=\"pull\">",
            "<PathActuator name=\"pull\">",
            1,
        )
        .replacen(
            "</PointActuator>\n      <TorqueActuator name=\"twist\">",
            "</PathActuator>\n      <TorqueActuator name=\"twist\">",
            1,
        );
    let skipped = Model::parse(&path).unwrap();
    assert_eq!(
        skipped.skipped,
        [("PathActuator".to_owned(), "pull".to_owned())]
    );
    assert_eq!(
        skipped.actuators.len(),
        Model::parse(DECK).unwrap().actuators.len() - 1
    );
    let model = Model::parse(DECK).unwrap();
    let mut world = model.system().unwrap();
    let before = world.bodies().to_vec();
    assert!(!model.apply_actuators(&mut world, &[1.; 3]));
    assert!(!model.apply_actuators(&mut world, &[1., f64::NAN, 0., 0.]));
    world.step(0.002).unwrap();
    let mut idle = model.system().unwrap();
    assert!(model.apply_actuators(&mut idle, &[0.; 4]));
    idle.step(0.002).unwrap();
    for (a, b) in world.bodies().iter().zip(idle.bodies()) {
        assert_eq!(a.velocity, b.velocity);
    }
    assert_eq!(before.len(), 3);
}
