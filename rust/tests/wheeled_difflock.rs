//! `WheeledVehicle::lock_axle_differential`, `lock_central_differential` and
//! `disconnect_driveline` (ChWheeledVehicle::LockAxleDifferential,
//! LockCentralDifferential and DisconnectDriveline) on the JSON HMMWV of
//! wheeled_sync.rs, against the compiled vehicle
//! (src/tests/rust/wheeled-difflock.sh, wheeled-difflock.csv): 0.6 s in steps
//! of 1 ms with throttle 0.5 and, from 0.1 s, a steering ramp up to 0.5. Variant 0 locks the
//! rear, then the central, then both axle differentials and releases them all;
//! variant 1 disconnects the driveline, then locks both axle differentials,
//! which are disabled and transmit nothing, and the central one, which
//! Disconnect leaves enabled.
//!
//! The replay has the compiled terms of wheeled_sync.rs: the plane row of the
//! revolute-spherical link, the brake lag and the powertrain lag. Both sides
//! take 4096 sweeps: with the 150 of the ChVehicle default the solver stops
//! unconverged, and a compiled run of 2 s whose steering link starts 1e-11 m
//! off can end 3 m away.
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

/// Tolerance of each CSV column after variant, step and time: x, y, z (m), speed (m/s), spindle omegas FL FR RL RR,
/// transmission motorshaft and driveshaft speeds (rad/s). Measured natively or in
/// Wasm: 9.2e-10, 1.5e-9, 2.4e-10, 7.5e-9, 1.9e-7, 1.3e-7, 2.4e-8, 2.3e-8, 6.6e-10, 3.8e-8.
/// The compiled run whose steering link starts 3e-9 m off, about the length error of the steering quaternion in
/// HMMWV_Vehicle_4WD.json, which the port normalizes, moves by 1.1e-11 m and 2e-7 rad/s.
const TOLERANCE: [f64; 10] = [
    2e-9, 3e-9, 5e-10, 1.5e-8, 4e-7, 2.6e-7, 5e-8, 5e-8, 1.4e-9, 8e-8,
];

fn scene(sweeps: usize) -> (System, Train, Couplings, WheeledVehicle) {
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
        max_iterations: sweeps,
        ..Default::default()
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    // The compiled terms of the vehicle without contacts, as in wheeled_sync.rs.
    world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: true,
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

fn run(variant: usize, events: bool, sweeps: usize) -> Vec<Vec<f64>> {
    let (mut world, mut train, mut links, mut car) = scene(sweeps);
    let p = car.power.unwrap();
    let mut rows = Vec::new();
    let (mut t, mut phase) = (0., 0);
    for i in 0..=600 {
        if i % 6 == 0 {
            let x = car.ref_frame(&world).unwrap().frame.position;
            let mut r = vec![
                variant as f64,
                i as f64,
                x.x,
                x.y,
                x.z,
                car.speed(&world).unwrap(),
            ];
            r.extend(car.spindle_omegas(&train).unwrap());
            r.extend([
                train.shafts[p.motor].speed,
                train.shafts[car.car.line.drive].speed,
            ]);
            rows.push(r);
        }
        if i == 600 {
            break;
        }
        if events && phase < 4 && t >= [0.2, 0.3, 0.4, 0.5][phase] {
            match (variant, phase) {
                (0, 0) => car
                    .lock_axle_differential(&mut train, Some(1), true)
                    .unwrap(),
                (0, 1) => car
                    .lock_central_differential(&mut train, Some(0), true)
                    .unwrap(),
                (0, 2) => car.lock_axle_differential(&mut train, None, true).unwrap(),
                (0, _) => {
                    car.lock_axle_differential(&mut train, None, false).unwrap();
                    car.lock_central_differential(&mut train, Some(0), false)
                        .unwrap();
                }
                (_, 0) => car.disconnect_driveline(&mut train).unwrap(),
                (_, 1) => car.lock_axle_differential(&mut train, None, true).unwrap(),
                (_, 2) => car
                    .lock_central_differential(&mut train, Some(0), true)
                    .unwrap(),
                _ => {}
            }
            phase += 1;
        }
        let mut d = DriverCommands::default();
        assert!(d.set_throttle(0.5));
        assert!(d.set_steering(if t >= 0.1 {
            f64::min(0.5, 2.5 * (t - 0.1))
        } else {
            0.
        }));
        car.synchronize(&mut world, &mut train, &d).unwrap();
        t += 1e-3;
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
    }
    rows
}

fn compiled() -> Vec<Vec<f64>> {
    include_str!("wheeled-difflock.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .map(|r: Vec<f64>| [&r[..2], &r[3..]].concat())
        .collect()
}

fn follows_the_compiled_vehicle(variant: usize) {
    let cpp = compiled();
    assert_eq!(cpp.len(), 202);
    let cpp = &cpp[variant * 101..(variant + 1) * 101];
    let rust = run(variant, true, 4096);
    assert_eq!(rust.len(), cpp.len());
    let mut worst = [0f64; 12];
    for (r, c) in rust.iter().zip(cpp) {
        assert_eq!(r[..2], c[..2]);
        for k in 2..12 {
            worst[k] = worst[k].max((r[k] - c[k]).abs());
        }
    }
    eprintln!("variant {variant}: largest errors by column: {worst:?}");
    for (r, c) in rust.iter().zip(cpp) {
        for k in 2..12 {
            let error = (r[k] - c[k]).abs();
            assert!(
                error <= TOLERANCE[k - 2],
                "column {k} at {} {}: {} vs {}",
                c[0],
                c[1],
                r[k],
                c[k]
            );
        }
    }
    // The events change the run: without them the wheel speeds and the driveshaft leave the table by more than a run of
    // 1024 sweeps with them does.
    let depart = |events| {
        let rows = run(variant, events, 1024);
        rows.iter()
            .zip(cpp)
            .flat_map(|(r, c)| [6, 7, 8, 9, 11].map(|k| (r[k] - c[k]).abs()))
            .fold(0., f64::max)
    };
    let [with, without] = [depart(true), depart(false)];
    eprintln!(
        "variant {variant}, 1024 sweeps: {with:.1e} rad/s with the events, {without:.1e} without"
    );
    assert!(without > 0.01 && without > 10. * with);
}

#[test]
fn axle_and_central_locks_match_the_compiled_vehicle() {
    follows_the_compiled_vehicle(0);
}

#[test]
fn locks_after_a_disconnect_match_the_compiled_vehicle() {
    follows_the_compiled_vehicle(1);
}

#[test]
fn locks_refuse_an_undriven_axle_and_stay_disabled_after_disconnect() {
    let (_, mut train, _, mut car) = scene(150);
    let line = car.car.line.clone();
    let modulation = |train: &Train, id: usize| train.clutch_state(id).unwrap().modulation;
    // Central, front and rear clutches of ChShaftsDriveline4WD, open at start.
    assert_eq!(line.locks.len(), 3);
    assert!(line.locks.iter().all(|&id| modulation(&train, id) == 0.));
    let state = |train: &Train| {
        line.locks
            .iter()
            .map(|&id| modulation(train, id))
            .collect::<Vec<_>>()
    };
    car.lock_axle_differential(&mut train, Some(0), true)
        .unwrap();
    assert_eq!(state(&train), [0., 1., 0.]);
    car.lock_axle_differential(&mut train, Some(1), true)
        .unwrap();
    car.lock_central_differential(&mut train, Some(0), true)
        .unwrap();
    assert_eq!(state(&train), [1., 1., 1.]);
    car.lock_axle_differential(&mut train, None, false).unwrap();
    assert_eq!(state(&train), [1., 0., 0.]);

    // An axle that is not driven, or a train of other IDs, changes nothing.
    let before = format!("{train:?}");
    assert!(car
        .lock_axle_differential(&mut train, Some(2), true)
        .is_none());
    let mut empty = Train::default();
    assert!(car.lock_axle_differential(&mut empty, None, true).is_none());
    assert!(car
        .lock_central_differential(&mut empty, Some(0), true)
        .is_none());
    assert_eq!(format!("{train:?}"), before);
    assert_eq!(format!("{empty:?}"), format!("{:?}", Train::default()));

    // Disconnect disables the axle clutches, as ChShaftsClutch::SetDisabled
    // does: a later modulation, from a lock or set on the train directly,
    // is stored but transmits nothing. The central clutch stays enabled and
    // can still be locked.
    car.lock_axle_differential(&mut train, Some(1), true)
        .unwrap();
    car.disconnect_driveline(&mut train).unwrap();
    let disabled = |train: &Train| {
        line.locks
            .iter()
            .map(|&id| train.clutch_state(id).unwrap().disabled)
            .collect::<Vec<_>>()
    };
    assert_eq!(disabled(&train), [false, true, true]);
    car.lock_axle_differential(&mut train, None, true).unwrap();
    assert!(train.set_clutch_modulation(line.locks[1], 1.));
    assert_eq!(disabled(&train), [false, true, true]);
    car.lock_central_differential(&mut train, Some(0), false)
        .unwrap();
    assert_eq!(state(&train), [0., 1., 1.]);

    // A single driven axle: any index addresses its one differential, and
    // there is no central differential.
    let (_, mut train, _, mut single) = scene(150);
    single.car.driven = vec![1];
    single.car.line.carriers.truncate(1);
    single.car.line.differentials = vec![line.differentials[2]];
    single.car.line.locks = vec![line.locks[2]];
    assert!(single
        .lock_central_differential(&mut train, Some(0), true)
        .is_none());
    single
        .lock_axle_differential(&mut train, Some(0), true)
        .unwrap();
    assert_eq!(modulation(&train, line.locks[2]), 1.);
}
