//! The spindle, steering, brake locking and collision queries of
//! `WheeledVehicle` on the JSON HMMWV of wheeled_sync.rs, against the
//! compiled ChWheeledVehicle (src/tests/rust/wheeled-queries.sh,
//! wheeled-queries.csv): 0.34 s at 5 m/s with steering and a braking input of
//! 1 that locks the hubs from 0.1 s to 0.18 s.
//!
//! With lagged tire forces, selecting the compiled plane row reduces
//! peak native spindle position error from 1.38 mm to 0.000934 mm.
//! See wheeled-jacobian.md for the paired measurements.
//! The steering angle is also compared for the compiled orientations. The
//! rotation of a spindle is compared by its axis and by its spin angle about
//! that axis, which integrates the difference of the spindle speeds over the
//! run and so has a bound of its own.
use chrono_rs::{
    coupled::Couplings,
    joints::{Joint, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, CompiledQuirks, System},
    powertrain::ShaftPowertrainSpec,
    shaft::checkpoint::Train,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::{Side, TMeasyTire},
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

/// Tolerances of a spindle: position (m), axis, spin angle (rad), velocity
/// (m/s), angular velocity and GetSpindleOmega (rad/s) and
/// GetSteeringAngle (rad).
const TOLERANCE: [(usize, f64); 7] = [
    (3, 1.17e-06),
    (3, 6.38e-07),
    (1, 3.64e-06),
    (3, 0.000244),
    (3, 0.00184),
    (1, 0.000395),
    (1, 3.99e-07),
];
/// GetSteeringAngle for the compiled orientations.
const EXACT: f64 = 1e-12;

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
        max_iterations: 2000,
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
        5.,
    )
    .unwrap();
    let tire = TMeasyTire::from_json(&data("tire/HMMWV_TMeasyTire")).unwrap();
    for &wheel in &car.car.wheels {
        world.fit_tmeasy(wheel, tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
    }
    (world, train, links, car)
}

const SIDES: [Side; 2] = [Side::Left, Side::Right];

fn table() -> Vec<Vec<f64>> {
    include_str!("wheeled-queries.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

#[test]
fn compiled_queries() {
    let (mut world, mut train, mut links, mut car) = scene();
    world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: true,
        ..Default::default()
    });
    let rows = table();
    assert_eq!(car.axle_count() as f64, rows[0][0]);
    assert!((car.wheelbase() - rows[0][1]).abs() < 1e-12);
    car.enable_brake_locking(&mut world, true).unwrap();
    let mut worst = [0_f64; 7];
    let mut next = rows[1..].iter();
    for i in 0..=340 {
        let t = i as f64 * 1e-3;
        if i % 10 == 0 {
            let row = next.next().unwrap();
            assert_eq!(row[0], f64::from(i));
            assert!((world.time() - row[1]).abs() < 1e-12);
            let omegas = car.spindle_omegas(&train).unwrap();
            for (k, want) in row[6..].as_chunks::<15>().0.iter().enumerate() {
                let (axle, side) = (k / 2, SIDES[k % 2]);
                let s = car.spindle(&world, axle, side).unwrap();
                let (p, q, v, w) = (
                    s.frame.position,
                    s.frame.rotation,
                    s.velocity,
                    s.angular_velocity,
                );
                // The rotation from the compiled to the found orientation.
                let turn = q * quat(&want[3..]).conjugate();
                let axis = q.rotate(Vec3::Y);
                let spin = 2. * (turn.vector().dot(axis) / turn.w).atan();
                let mut found = vec![p.x, p.y, p.z, axis.x, axis.y, axis.z, spin];
                found.extend([v.x, v.y, v.z, w.x, w.y, w.z, omegas[k]]);
                found.push(car.steering_angle(&world, axle, side).unwrap());
                let axis = quat(&want[3..]).rotate(Vec3::Y);
                let mut expected = vec![want[0], want[1], want[2], axis.x, axis.y, axis.z, 0.];
                expected.extend(&want[7..]);
                let mut at = 0;
                for (group, (size, limit)) in TOLERANCE.into_iter().enumerate() {
                    for c in at..at + size {
                        let error = (found[c] - expected[c]).abs();
                        worst[group] = worst[group].max(error);
                        assert!(error <= limit, "step {i} wheel {k} column {c}: {error}");
                    }
                    at += size;
                }
            }
        }
        let mut driver = DriverCommands::default();
        assert!(driver.set_steering((5. * t).min(0.5)));
        let braking = if t > 0.0995 && t < 0.1795 { 1. } else { 0. };
        assert!(driver.set_braking(braking));
        car.synchronize(&mut world, &mut train, &driver).unwrap();
        let locked = car
            .car
            .brakes
            .iter()
            .all(|&id| chrono_rs::brake::brake_state(&world, id).unwrap().locked);
        assert_eq!(locked, braking == 1.);
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
    }
    eprintln!("largest errors {worst:?}");
}

#[test]
fn steering_angle_of_compiled_orientations() {
    let (mut world, _, _, car) = scene();
    let mut worst = 0_f64;
    for row in &table()[1..] {
        world.body_mut(car.car.chassis.body).unwrap().orientation = quat(&row[2..]);
        for (k, want) in row[6..].as_chunks::<15>().0.iter().enumerate() {
            let axle = if k < 2 { &car.car.front } else { &car.car.rear };
            world.body_mut(axle.spindles()[k % 2]).unwrap().orientation = quat(&want[3..]);
            let angle = car.steering_angle(&world, k / 2, SIDES[k % 2]).unwrap();
            worst = worst.max((angle - want[14]).abs());
        }
    }
    eprintln!("steering angle {worst:e}");
    assert!(worst < EXACT);
    assert!(car.steering_angle(&world, 2, Side::Left).is_none());
    assert!(car.spindle(&world, 2, Side::Left).is_none());
}

#[test]
fn locking_and_collision_switches() {
    let (mut world, mut train, _, mut car) = scene();
    let mut driver = DriverCommands::default();
    assert!(driver.set_braking(1.));
    car.synchronize(&mut world, &mut train, &driver).unwrap();
    let locked = |world: &System, car: &WheeledVehicle| {
        let state = |&id| chrono_rs::brake::brake_state(world, id).unwrap().locked;
        car.car.brakes.iter().map(state).collect::<Vec<_>>()
    };
    assert_eq!(locked(&world, &car), [false; 4]);
    // The present input acts at once under the new setting.
    car.enable_brake_locking(&mut world, true).unwrap();
    assert_eq!(locked(&world, &car), [true; 4]);
    car.enable_brake_locking(&mut world, false).unwrap();
    assert_eq!(locked(&world, &car), [false; 4]);
    // The capacity follows the input without locking.
    let state = chrono_rs::brake::brake_state(&world, car.car.brakes[0]).unwrap();
    assert_eq!((state.modulation, state.capacity > 0.), (1., true));
    let hinge = |j: &Joint| {
        matches!(
            j,
            Joint::Anchored {
                rotation: Rotation::LockFixed { .. },
                ..
            }
        )
    };
    assert!(!world.joints.iter().any(hinge));

    let chassis = car.car.chassis.body;
    let mask = |world: &System, id: usize| world.body(id).unwrap().mask;
    let spindle = car.car.rear.spindles()[1];
    let (tire, wheel) = (1 << 1, 1 << 2);
    car.set_chassis_vehicle_collide(&mut world, false).unwrap();
    assert_eq!(mask(&world, chassis), !(tire | wheel));
    // Both chassis switches are independent, as in the C++ collision model.
    car.set_chassis_collide(&mut world, false).unwrap();
    assert_eq!(mask(&world, chassis), 0);
    car.set_chassis_collide(&mut world, true).unwrap();
    assert_eq!(mask(&world, chassis), !(tire | wheel));
    let saved = car.save_state().unwrap();
    car.set_chassis_vehicle_collide(&mut world, true).unwrap();
    assert_eq!(mask(&world, chassis), u16::MAX);
    car.restore_state(&saved, &world, &train).unwrap();
    car.set_chassis_collide(&mut world, true).unwrap();
    assert_eq!(mask(&world, chassis), !(tire | wheel));
    car.set_wheel_collide(&mut world, false).unwrap();
    assert_eq!(
        (mask(&world, spindle), mask(&world, chassis)),
        (0, !(tire | wheel))
    );
    car.set_wheel_collide(&mut world, true).unwrap();
    assert_eq!(mask(&world, spindle), u16::MAX);

    // Another world: every switch is refused and the vehicle keeps its state.
    let kept = car.clone();
    let mut empty = System::default();
    assert!(car.enable_brake_locking(&mut empty, true).is_none());
    assert!(car.set_chassis_collide(&mut empty, false).is_none());
    assert!(car.set_chassis_vehicle_collide(&mut empty, true).is_none());
    assert!(car.set_wheel_collide(&mut empty, false).is_none());
    assert_eq!(car, kept);
}

#[test]
fn fixed_chassis_and_inertia() {
    let (mut world, mut train, mut links, mut car) = scene();
    // The mass sums the vehicle bodies, the inertia is that of the same sum.
    let sum = car.inertia(&world).unwrap();
    let bodies = car.body_range().map(|id| world.body(id).unwrap().mass());
    assert!((sum.mass - bodies.sum::<f64>()).abs() < 1e-9);
    assert!(sum.mass > world.body(car.car.chassis.body).unwrap().mass());
    let body = world.body_mut(car.car.chassis.body).unwrap();
    body.fixed = true;
    let before = body.position;
    car.synchronize(&mut world, &mut train, &DriverCommands::default())
        .unwrap();
    car.advance(&mut world, &mut train, &mut links, 1e-3)
        .unwrap();
    assert_eq!(world.body(car.car.chassis.body).unwrap().position, before);
}
