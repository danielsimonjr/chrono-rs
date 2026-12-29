//! The JSON HMMWV of wheeled_sync.rs driven in reverse and forward again by
//! `WheeledVehicle::set_drive_mode` (ChAutomaticTransmission::SetDriveMode)
//! between Synchronize and Advance calls, against the compiled vehicle
//! (src/tests/rust/wheeled-reverse.sh, wheeled-reverse.csv), 2 s in steps of 1 ms.
//!
//! Neutral is checked here without the compiled table: its shaft gearbox
//! leaves the turbine free, where ChShaftsGearbox with the neutral ratio 1e20
//! holds the turbine to the transmission block.
//!
//! The drive mode is set before Synchronize and must stay through the
//! following Synchronize calls: the gear is compared exactly on every row.
//! The replay has the compiled terms of wheeled_sync.rs: the plane row of the
//! revolute-spherical link, the brake lag and the powertrain lag. With 4096
//! sweeps on both sides the whole run stays within 9e-9 m, 4.1e-8 m/s, 3.6e-6
//! rad/s and 1e-3 N·m. The rest is the stop of the solver at 150 sweeps, which
//! moves the output torque of the compiled vehicle by 72 N·m between runs of
//! 135 to 165 sweeps.
//! With the lags above and lagged tire forces the compiled plane row
//! lowers the peak native position error from 7.42 mm to 0.676 mm but
//! raises the peak torque error from 32 to 35 N·m. Keep the existing
//! 60 N·m limit. See wheeled-jacobian.md for paired Rust and Wasm results.
#[path = "support/pitman.rs"]
mod pitman;

use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, CompiledQuirks, System},
    powertrain::{DriveMode, ShaftPowertrainSpec},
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
const TOLERANCE: [f64; 12] = [
    0.000845, 7.42e-05, 3.6e-05, 0.00613, 0.052, 0.0668, 0.0212, 0.0216, 0., 0.0093, 0.127, 60.,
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

fn run(compiled: bool) -> Vec<Vec<f64>> {
    let (mut world, mut train, mut links, mut car) = configured(compiled);
    let p = car.power.unwrap();
    let mut rows = Vec::new();
    let (mut t, mut phase) = (0., 0);
    for i in 0..=2000 {
        if chrono_rs::math::ROLLING_PROBE.get().is_some() {
            chrono_rs::math::REVERSE_STEP.set(i);
            for body in world.bodies() {
                chrono_rs::math::sample_reverse("body", body);
            }
            for shaft in &train.shafts {
                chrono_rs::math::sample_reverse("shaft", shaft);
            }
        }
        if i % 20 == 0 {
            let x = car.ref_frame(&world).unwrap().frame.position;
            let mut r = vec![i as f64, x.x, x.y, x.z, car.speed(&world).unwrap()];
            r.extend(car.spindle_omegas(&train).unwrap());
            r.push(f64::from(car.gear(&train).unwrap()));
            r.extend([
                train.shafts[p.motor].speed,
                train.shafts[car.car.line.drive].speed,
            ]);
            r.push(p.output_torque(&train).unwrap());
            if chrono_rs::math::ROLLING_PROBE.get().is_some() {
                use std::fmt::Write;
                chrono_rs::math::ROLLING_LOG
                    .with_borrow_mut(|log| writeln!(log, "state {r:?}").unwrap());
            }
            rows.push(r);
        }
        if i == 2000 {
            break;
        }
        for (from, start, mode) in [(0, 0.3, DriveMode::Reverse), (1, 1.2, DriveMode::Forward)] {
            if phase == from && t >= start {
                car.set_drive_mode(&mut train, mode).unwrap();
                phase += 1;
            }
        }
        let mut d = DriverCommands::default();
        assert!(d.set_throttle(if phase == 0 { 0. } else { 0.5 }));
        car.synchronize(&mut world, &mut train, &d).unwrap();
        t += 1e-3;
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
    }
    rows
}

#[test]
fn reverse_and_forward_match_the_compiled_vehicle() {
    let cpp: Vec<Vec<f64>> = include_str!("wheeled-reverse.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .map(|r: Vec<f64>| [&r[..1], &r[2..]].concat())
        .collect();
    let rust = run(true);
    if pitman::enabled() {
        pitman::report("reverse", true, &rust, &cpp, 0, 1, Some(9));
        pitman::report("reverse", false, &run(false), &cpp, 0, 1, Some(9));
    }
    assert_eq!(cpp.len(), 101);
    assert_eq!(rust.len(), cpp.len());
    let mut worst = [0f64; 13];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[0], c[0]);
        assert_eq!(r[9], c[9], "gear at step {}", c[0]);
        for k in 1..13 {
            let error = (r[k] - c[k]).abs();
            worst[k] = worst[k].max(error);
            assert!(
                error <= TOLERANCE[k - 1],
                "column {k} at step {}: {} vs {}",
                c[0],
                r[k],
                c[k]
            );
        }
    }
    // Both modes are reached: reverse with a negative speed, then forward with a positive one.
    let gears: Vec<f64> = cpp.iter().map(|r| r[9]).collect();
    assert!(gears.contains(&-1.) && gears.last() == Some(&1.));
    assert!(cpp[60][4] < -1. && cpp[100][4] > 1.);
    eprintln!("largest errors by column: {worst:?}");
}

#[test]
fn neutral_and_manual_gears_stay_through_synchronize() {
    let (mut world, mut train, mut links, mut car) = scene();
    let id = car.power.unwrap().transmission;
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(0.5));
    car.set_drive_mode(&mut train, DriveMode::Neutral).unwrap();
    for _ in 0..50 {
        car.synchronize(&mut world, &mut train, &d).unwrap();
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
        assert_eq!(car.gear(&train), Some(0));
    }
    // A fixed forward gear in manual shift mode stays too: no automatic shift.
    assert!(train.transmissions[id].select(3, false));
    for _ in 0..50 {
        car.synchronize(&mut world, &mut train, &d).unwrap();
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
        assert_eq!(car.gear(&train), Some(3));
        assert!(!train.transmissions[id].automatic);
    }
}

#[test]
fn drive_mode_is_refused_without_an_automatic_transmission() {
    let (world, mut train, mut links, mut car) = scene();
    let _ = (&world, &mut links);
    // The same mode again changes nothing, even after a direct shift to neutral.
    let id = car.power.unwrap().transmission;
    assert!(train.transmissions[id].select(0, true));
    let before = format!("{train:?}");
    car.set_drive_mode(&mut train, DriveMode::Forward).unwrap();
    assert_eq!(format!("{train:?}"), before);
    assert_eq!(car.drive_mode(), DriveMode::Forward);
    car.set_drive_mode(&mut train, DriveMode::Reverse).unwrap();
    assert_eq!(
        (car.gear(&train), car.drive_mode()),
        (Some(-1), DriveMode::Reverse)
    );
    // A vehicle without a powertrain, or IDs of another train, change nothing.
    let mut bare = car.clone();
    bare.power = None;
    let before = format!("{train:?}");
    assert!(bare
        .set_drive_mode(&mut train, DriveMode::Forward)
        .is_none());
    let mut empty = Train::default();
    assert!(car.set_drive_mode(&mut empty, DriveMode::Forward).is_none());
    assert_eq!(format!("{train:?}"), before);
    assert_eq!(format!("{empty:?}"), format!("{:?}", Train::default()));
}

#[test]
fn reverse_never_shifts_at_full_throttle() {
    // ChAutomaticTransmissionShafts shifts only in the forward drive mode:
    // 3 s of full throttle in reverse stay in gear -1.
    let (mut world, mut train, mut links, mut car) = scene();
    let p = car.power.unwrap();
    car.set_drive_mode(&mut train, DriveMode::Reverse).unwrap();
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(1.));
    let mut fastest = 0f64;
    for _ in 0..3000 {
        car.synchronize(&mut world, &mut train, &d).unwrap();
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
        assert_eq!(car.gear(&train), Some(-1));
        fastest = fastest.max(train.shafts[p.motor].speed.abs());
    }
    // Backing up at 2.5 m/s with the motorshaft at 273 rad/s, above the
    // 2500 rpm (262 rad/s) upshift speed of the file.
    assert!(car.speed(&world).unwrap() < -2.);
    assert!(
        fastest > 2500. * std::f64::consts::TAU / 60.,
        "motorshaft {fastest} rad/s"
    );
}

/// `SetDriveMode` changes the ratio through `ChTransmission::SetGear`,
/// which leaves the shift mode, the latency clock of the automatic shifts
/// and the last output torque of ChAutomaticTransmissionShafts as they are.
#[test]
fn drive_mode_keeps_the_shift_clock_and_the_output_torque() {
    let (mut world, mut train, mut links, mut car) = scene();
    let p = car.power.unwrap();
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(0.6));
    for _ in 0..400 {
        car.synchronize(&mut world, &mut train, &d).unwrap();
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
    }
    let kept = |t: &Train| {
        let g = &t.transmissions[p.transmission];
        (g.automatic, g.elapsed, g.output_torque)
    };
    let before = kept(&train);
    assert!(before.1 > 0. && before.2 != 0.);
    for mode in [DriveMode::Reverse, DriveMode::Neutral, DriveMode::Forward] {
        car.set_drive_mode(&mut train, mode).unwrap();
        assert_eq!(kept(&train), before, "{mode:?}");
    }
}

// Diagnostic only. Keep the ordinary test and all its assertions enabled.
#[test]
fn rolling_controls() {
    use chrono_rs::math::{ROLLING_LOG, ROLLING_PROBE};
    if std::env::var_os("CHRONO_ROLLING_PROBE").is_none() {
        return;
    }
    let dir = std::path::PathBuf::from(std::env::var_os("CHRONO_PORTABILITY_DIR").unwrap());
    for mode in [7] {
        ROLLING_PROBE.set(Some(mode));
        let result = std::panic::catch_unwind(reverse_and_forward_match_the_compiled_vehicle);
        ROLLING_PROBE.set(None);
        let status = match &result {
            Ok(_) => "pass",
            Err(e) => e
                .downcast_ref::<String>()
                .map(String::as_str)
                .unwrap_or("failed"),
        };
        let mut log = ROLLING_LOG.take();
        log.push_str(&format!("reverse {mode} {status}"));
        std::fs::write(dir.join(format!("reverse-{mode}.txt")), log).unwrap();
    }
}
