//! `WheeledVehicle::lock_axle_differential`, `lock_central_differential` and
//! `disconnect_driveline` (ChWheeledVehicle::LockAxleDifferential,
//! LockCentralDifferential and DisconnectDriveline) on the JSON HMMWV of
//! wheeled_sync.rs, against the compiled vehicle
//! (src/tests/rust/wheeled-difflock.sh, wheeled-difflock.csv): 2 s in steps of
//! 1 ms with throttle 0.5 and, from 0.3 s, steering 0.5. Variant 0 locks the
//! rear, then the central, then both axle differentials and releases them all;
//! variant 1 disconnects the driveline, then locks both axle differentials,
//! which are disabled and transmit nothing, and the central one, which
//! Disconnect leaves enabled.
//!
//! The replay has the compiled terms of wheeled_sync.rs: the plane row of the
//! revolute-spherical link, the brake lag and the powertrain lag. With 4096
//! sweeps on both sides it stays within 1.2e-4 m, 3.8e-4 m/s and 8e-3 rad/s;
//! the rest is the stop of the solver at 150 sweeps, which moves the compiled
//! vehicle by 3 m and 37 rad/s when its sweeps change by up to 15. Tolerances,
//! by column after variant, step and time: x, y, z (m), speed (m/s), spindle
//! omegas FL FR RL RR (rad/s), transmission motorshaft and driveshaft speeds
//! (rad/s): 2e-3, 4e-4, 3e-4, 0.02, 0.8, 0.6, 0.3, 0.25, 0.75, 0.5 (measured
//! natively or in Wasm 9.6e-4, 1.6e-4, 1.3e-4, 0.012, 0.36, 0.26, 0.14, 0.11,
//! 0.36, 0.43).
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

/// Tolerance of each CSV column after variant, step and time.
const TOLERANCE: [f64; 10] = [2e-3, 4e-4, 3e-4, 0.02, 0.8, 0.6, 0.3, 0.25, 0.75, 0.5];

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

fn run(variant: usize, events: bool) -> Vec<Vec<f64>> {
    let (mut world, mut train, mut links, mut car) = scene();
    let p = car.power.unwrap();
    let mut rows = Vec::new();
    let (mut t, mut phase) = (0., 0);
    for i in 0..=2000 {
        if i % 20 == 0 {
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
        if i == 2000 {
            break;
        }
        if events && phase < 4 && t >= [0.8, 1.1, 1.4, 1.7][phase] {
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
        assert!(d.set_steering(if t >= 0.3 { 0.5 } else { 0. }));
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

#[test]
fn differential_locks_match_the_compiled_vehicle() {
    let cpp = compiled();
    let rust: Vec<Vec<f64>> = [run(0, true), run(1, true)].concat();
    assert_eq!(cpp.len(), 202);
    assert_eq!(rust.len(), cpp.len());
    let mut worst = [0f64; 12];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[..2], c[..2]);
        for k in 2..12 {
            worst[k] = worst[k].max((r[k] - c[k]).abs());
        }
    }
    eprintln!("largest errors by column: {worst:?}");
    for (r, c) in rust.iter().zip(&cpp) {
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
    // The events change the run by more than the tolerances: the same run
    // without them leaves at least one column out of bounds in each variant.
    for variant in [0, 1] {
        let free = run(variant, false);
        let rows = &cpp[variant * 101..(variant + 1) * 101];
        let excess = free
            .iter()
            .zip(rows)
            .flat_map(|(r, c)| (2..12).map(move |k| (r[k] - c[k]).abs() / TOLERANCE[k - 2]))
            .fold(0., f64::max);
        eprintln!("variant {variant} without events: {excess:.1} times the tolerance");
        assert!(excess > 2.);
    }
}

#[test]
fn locks_refuse_an_undriven_axle_and_stay_disabled_after_disconnect() {
    let (_, mut train, _, mut car) = scene();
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
    let (_, mut train, _, mut single) = scene();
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
