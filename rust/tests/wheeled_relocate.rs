//! `WheeledVehicle::relocate` (ChVehicle::Relocate) on the JSON HMMWV of
//! wheeled_sync.rs, against the compiled vehicle (src/tests/rust/wheeled-relocate.sh,
//! wheeled-relocate.csv): 1.5 s in steps of 1 ms with throttle 0.5 and steering
//! 0.3 from 0.3 s; at 0.8 s the vehicle moves to (10, -5) m with yaw 1 rad.
//!
//! The row right after the relocation (step -1) checks the transform itself;
//! the rows after it check that the vehicle drives on from the new place.
//! Tolerances, declared before the comparison, by column after step and
//! time: x, y, z (m), quaternion (1), speed (m/s), spindle omegas (rad/s), COM
//! velocity (m/s): 1e-3, 1e-3, 5e-4, 1e-3 each, 5e-3, 1 front and 0.1 rear,
//! 0.01 each. The Pitman idler takes the plane-row Jacobian of the compiled
//! ChLinkRevoluteSpherical (see wheeled_sync.rs); measured, native or Wasm,
//! 6.0e-4, 9.8e-4, 1.3e-4, 2.5e-4 at most, 2.5e-3, 0.37, 0.31, 0.036, 0.027,
//! 3.2e-3 at most. The run is a free run with a step of the steering at
//! 0.3 s, so it amplifies the last bit: y keeps a margin of 2 % only, and
//! with the exact Jacobian last-bit changes (1e-14 after the steering step) move the
//! vertical COM velocity from 1.9e-3 to 1.4e-2 m/s. At step -1 the frame lands exactly on the target
//! and the height, speed, wheel speeds and COM velocity in the reference axes
//! keep the values of the row before to 1e-9.
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, System},
    powertrain::ShaftPowertrainSpec,
    shaft::checkpoint::Train,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::TMeasyTire,
    wheeled::{VehicleSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

fn data(path: &str) -> String {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/hmmwv/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
}

const PARTS: [&str; 8] = [
    "chassis/HMMWV_Chassis",
    "steering/HMMWV_PitmanArm",
    "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
    "driveline/HMMWV_Driveline4WD",
];

/// Tolerance of each CSV column after step and time.
const TOLERANCE: [f64; 15] = [
    1e-3, 1e-3, 5e-4, 1e-3, 1e-3, 1e-3, 1e-3, 5e-3, 1., 1., 0.1, 0.1, 0.01, 0.01, 0.01,
];

fn scene() -> (System, Train, Couplings, WheeledVehicle) {
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("hmmwv/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let spec = VehicleSpec::from_json(&data("vehicle/HMMWV_Vehicle_4WD"), &parts).unwrap();
    let power = ShaftPowertrainSpec::from_json(
        &data("powertrain/HMMWV_EngineShafts"),
        &data("powertrain/HMMWV_AutomaticTransmissionShafts"),
    )
    .unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 150,
        ..Default::default()
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let car = WheeledVehicle::install(
        &spec,
        Some(&power),
        (&mut world, &mut train, &mut links),
        Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY),
        0.,
    )
    .unwrap();
    let tire = TMeasyTire::from_json(&data("tire/HMMWV_TMeasyTire")).unwrap();
    for &wheel in &car.car.wheels {
        world.fit_tmeasy(wheel, tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
    }
    // The Pitman idler takes the plane-row Jacobian of the compiled ChLinkRevoluteSpherical (see wheeled_sync.rs).
    let idlers = world
        .joints
        .iter_mut()
        .map(|j| j.set_compiled_jacobian(true))
        .filter(|&on| on)
        .count();
    assert_eq!(idlers, 1);
    (world, train, links, car)
}

fn row(world: &System, train: &Train, car: &WheeledVehicle, i: i32) -> Vec<f64> {
    let f = car.ref_frame(world).unwrap().frame;
    let q = f.rotation;
    let mut r = vec![
        f64::from(i),
        f.position.x,
        f.position.y,
        f.position.z,
        q.w,
        q.x,
        q.y,
        q.z,
    ];
    r.push(car.speed(world).unwrap());
    r.extend(car.spindle_omegas(train).unwrap());
    let v = world.bodies()[car.car.chassis.body].velocity;
    r.extend([v.x, v.y, v.z]);
    r
}

fn run() -> Vec<Vec<f64>> {
    let (mut world, mut train, mut links, car) = scene();
    let mut rows = Vec::new();
    let (mut t, mut moved) = (0., false);
    for i in 0..=1500 {
        if i % 20 == 0 {
            rows.push(row(&world, &train, &car, i));
        }
        if i == 1500 {
            break;
        }
        if !moved && t >= 0.8 {
            car.relocate(&mut world, [10., -5.], 1.).unwrap();
            moved = true;
            rows.push(row(&world, &train, &car, -1));
        }
        let mut d = DriverCommands::default();
        assert!(d.set_throttle(0.5));
        assert!(d.set_steering(if t >= 0.3 { 0.3 } else { 0. }));
        car.synchronize(&mut world, &mut train, &d).unwrap();
        t += 1e-3;
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
    }
    rows
}

#[test]
fn relocation_matches_the_compiled_vehicle() {
    let cpp: Vec<Vec<f64>> = include_str!("wheeled-relocate.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .map(|r: Vec<f64>| [&r[..1], &r[2..]].concat())
        .collect();
    let rust = run();
    assert_eq!(cpp.len(), 77);
    assert_eq!(rust.len(), cpp.len());
    let mut worst = [0f64; 16];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[0], c[0]);
        for k in 1..16 {
            worst[k] = worst[k].max((r[k] - c[k]).abs());
        }
    }
    eprintln!("largest errors by column: {worst:?}");
    for (r, c) in rust.iter().zip(&cpp) {
        for k in 1..16 {
            let error = (r[k] - c[k]).abs();
            assert!(
                error <= TOLERANCE[k - 1],
                "column {k} at {}: {} vs {}",
                c[0],
                r[k],
                c[k]
            );
        }
    }
    // The relocation itself: the frame lands on (10, -5) with yaw 1 rad, and
    // the pose departs from the compiled one only by the departure the row
    // before carried (no more than the body pose differences already there).
    let at = cpp.iter().position(|r| r[0] == -1.).unwrap();
    assert_eq!((rust[at][1], rust[at][2]), (10., -5.));
    let yaw = |r: &[f64]| Quat::new(r[4], r[5], r[6], r[7]).cardan_zyx().unwrap().z;
    assert!((yaw(&rust[at]) - 1.).abs() < 1e-12 && (yaw(&cpp[at]) - 1.).abs() < 1e-12);
    // Speed and wheel speeds do not depend on the frame: the relocation keeps
    // their departure.
    // The COM velocity in the axes of the reference frame does not change.
    let local = |r: &[f64]| {
        Quat::new(r[4], r[5], r[6], r[7])
            .conjugate()
            .rotate(Vec3::new(r[13], r[14], r[15]))
    };
    let same = |a: f64, b: f64| (a - b).abs() <= 1e-9;
    for r in [&rust, &cpp] {
        assert!((local(&r[at]) - local(&r[at - 1])).norm() <= 1e-9);
    }
    for k in 8..13 {
        assert!(
            same(rust[at][k] - cpp[at][k], rust[at - 1][k] - cpp[at - 1][k]),
            "column {k}"
        );
    }
    assert!(same(
        rust[at][3] - cpp[at][3],
        rust[at - 1][3] - cpp[at - 1][3]
    ));
}

#[test]
fn relocation_refuses_bad_values_and_a_changed_world() {
    let (mut world, _, _, car) = scene();
    let before = format!("{world:?}");
    assert!(car.relocate(&mut world, [f64::NAN, 0.], 0.).is_none());
    assert!(car.relocate(&mut world, [0., 0.], f64::INFINITY).is_none());
    let mut empty = System::new(-9.81 * Vec3::Z);
    assert!(car.relocate(&mut empty, [0., 0.], 0.).is_none());
    // A target so far away that the bodies would lose their spacing in the
    // reference frame: at 1e308 m every body lands on the same point.
    assert!(car.relocate(&mut world, [1e308, 1e308], 0.).is_none());
    assert!(car.relocate(&mut world, [1e17, 0.], 0.).is_none());
    assert_eq!(format!("{world:?}"), before);
    // Far, but within reach of the spacing: and back again, with the poses
    // in the reference frame kept to rounding.
    car.relocate(&mut world, [1e5, -1e5], 2.5).unwrap();
    car.relocate(&mut world, [0., 0.], 0.).unwrap();
    // Relocating to the present place and yaw changes the poses by rounding only.
    let f = car.ref_frame(&world).unwrap().frame;
    let yaw = f.rotation.cardan_zyx().unwrap().z;
    car.relocate(&mut world, [f.position.x, f.position.y], yaw)
        .unwrap();
    let g = car.ref_frame(&world).unwrap().frame;
    assert!((g.position - f.position).norm() < 1e-12);
    let _ = Frame::IDENTITY;
}
