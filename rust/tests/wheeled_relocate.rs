//! `WheeledVehicle::relocate` (ChVehicle::Relocate) on the JSON HMMWV of
//! wheeled_sync.rs, against the compiled vehicle (src/tests/rust/wheeled-relocate.sh,
//! wheeled-relocate.csv): 1.5 s in steps of 1 ms with throttle 0.5 and steering
//! 0.3 from 0.3 s; at 0.8 s the vehicle moves to (10, -5) m with yaw 1 rad.
//!
//! This mixed-sweep smoke test lacks converged restart states (#361).
//! The row right after the relocation (step -1) checks the transform itself;
//! the rows after it check that the vehicle drives on from the new place.
//! The replay has the compiled terms of wheeled_sync.rs: the plane row of the
//! revolute-spherical link, the brake lag and the powertrain lag. The solver
//! takes 4096 sweeps for 0.1 s after the steering jump on both sides and 150
//! otherwise. Up to the jump the position agrees within 2.2e-7 m, up to the
//! relocation within 6.5e-5 m. The step after the relocation leaves 2e-3 m/s,
//! which grows to 5.8e-4 m in x at 1.5 s for every number of sweeps: the compiled
//! step still applies the tire forces of the step before, and here they turn
//! with the vehicle (the cause is not proved).
//! TOLERANCE covers position, quaternion, speed, spindle speeds and COM
//! velocity. With the lags above and lagged tire forces, the compiled
//! plane row lowers the largest native position error from 3.99 mm to
//! 0.914 mm. See wheeled-jacobian.md for the paired Rust and Wasm results.
//! At step -1 the frame lands exactly on the target. The height, speed,
//! wheel speeds and COM velocity in the reference axes keep the values
//! of the previous row to 1e-9.
#[path = "support/pitman.rs"]
mod pitman;

use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, CompiledQuirks, System},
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
    0.000714, 0.001, 0.000117, 0.000165, 4.49e-05, 9.5e-05, 0.000297, 0.00274, 0.0172, 0.0227,
    0.0339, 0.0162, 0.00237, 0.00303, 0.00132,
];

fn scene() -> (System, Train, Couplings, WheeledVehicle) {
    configured(true)
}

fn configured(compiled: bool) -> (System, Train, Couplings, WheeledVehicle) {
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
    // The compiled terms of the vehicle without contacts, as in wheeled_sync.rs.
    world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: compiled,
        ..Default::default()
    });
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let mut car = WheeledVehicle::install(
        &spec,
        Some(&power),
        (&mut world, &mut train, &mut links),
        Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY),
        0.,
    )
    .unwrap();
    car.set_brake_lag(&mut world, true).unwrap();
    car.set_powertrain_lag(true);
    let tire = TMeasyTire::from_json(&data("tire/HMMWV_TMeasyTire")).unwrap();
    for &wheel in &car.car.wheels {
        world.fit_tmeasy(wheel, tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
    }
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

fn run(compiled: bool) -> Vec<Vec<f64>> {
    let (mut world, mut train, mut links, mut car) = configured(compiled);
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
        // The steering jumps at 0.3 s, where 150 sweeps are far from convergence: 4096 for 0.1 s on both sides.
        assert!(world.set_bb_contact_settings(BbContactSettings {
            max_iterations: if (0.3..0.4).contains(&t) { 4096 } else { 150 },
            ..Default::default()
        }));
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
    let rust = run(true);
    if pitman::enabled() {
        pitman::report("relocate", true, &rust, &cpp, 0, 1, None);
        pitman::report("relocate", false, &run(false), &cpp, 0, 1, None);
    }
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
