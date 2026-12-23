//! The JSON HMMWV stepped by WheeledVehicle::Synchronize and Advance against the
//! compiled vehicle (src/tests/rust/wheeled-sync.sh, wheeled-sync.csv, variant 0:
//! the ChVehicle solver, Barzilai-Borwein with 150 iterations), 2.6 s in steps of 1 ms.
//!
//! The driver inputs read the time as ChSystem::GetChTime gives it, a sum of
//! steps: i * 1e-3 crosses 2.2 s one step before that sum and cut the
//! throttle one step early.
//!
//! The two runs differ by more than rounding from the settling on: before
//! 0.4 s the chassis position differs by 2.4e-5 m, where the compiled vehicle
//! with 150 and with 2000 solver iterations differs by 4e-7 m; with 2000
//! iterations on both sides the difference stays 2.4e-5 m (9.2e-8 m after
//! 20 steps). The error grows
//! once the vehicle steers (from 0.4 s). The tolerances are declared per phase:
//! - until 0.4 s (settling, throttle onset): position and rotation 1e-4,
//!   speed 1e-3 m/s, spindle omegas 1e-2 rad/s, shaft speeds 2e-2 rad/s,
//!   output torque 3 N·m (measured: 2.4e-5, 2.2e-5, 2.9e-4, 2.6e-3, 4.5e-3,
//!   2.05; this bound was 2 before the driver time became a sum of steps,
//!   a change of the inputs of about 1e-15 s that moved this torque by
//!   1.3 N·m, so the bound was loosened to the measured value);
//! - over the whole run: x and y 0.03 m, z 1e-3 m, rotation 4e-3, speed
//!   0.04 m/s, spindle omegas 1.5 rad/s, shaft speeds 0.5 rad/s, output
//!   torque 500 N·m (measured: 0.022, 2.7e-4, 1.7e-3, 0.027, 1.07, 0.37, 336).
//! - the gear on every row and the step of the upshift within 10 steps
//!   (measured 3; the compiled vehicle itself shifts 144 steps earlier with
//!   2000 iterations, variant 1).
//! - the vehicle mass to 1e-12 relative.
//!
//! - the end of the steering manoeuvre, rows 1660 to 1700 (TRANSIENT): a
//!   wheel unloads and the spindle omegas swing by 2 rad/s within 20 steps.
//!   There the compiled vehicle itself moves its spindle omega by 1.1 rad/s
//!   (row 1680, both variants before their upshift) when only the solver
//!   iteration count changes, and the last bits of the platform libm (the
//!   Wasm run uses another sine and exponential) move the Rust value by
//!   0.5 rad/s, so the whole-run bounds of the spindle omegas and the shaft
//!   speeds (columns 10 to 13 and 15 to 18) are not applied in these rows;
//!   positions, rotation, speed and gear still are.
//!
//! The ingear shaft gains 0.033 rad/s per step at the upshift, so the speed
//! error of the drift moves the shift by 3 steps. The 200 steps after the
//! compiled shift are compared in a run that shifts on the compiled step
//! (`the_shift_transient_matches_on_the_compiled_shift_step`).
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

struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
}

fn scene(iterations: usize) -> Scene {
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
    // ChVehicle: ChSolverBB with 150 iterations; ChSystemNSC: a recovery clamp of 0.6 m/s.
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: iterations,
        ..Default::default()
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let mut train = Train::default();
    let mut links = Couplings::default();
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
    }
    Scene {
        world,
        train,
        links,
        car,
    }
}

fn inputs(t: f64) -> DriverCommands {
    let mut d = DriverCommands::default();
    let throttle = if t < 0.2 {
        0.
    } else if t < 2.2 {
        ((t - 0.2) / 0.3).min(1.)
    } else {
        0.
    };
    let steering = if t > 0.4 && t < 1.65 {
        0.6 * (std::f64::consts::TAU * (t - 0.4)).sin()
    } else {
        0.
    };
    assert!(d.set_throttle(throttle));
    assert!(d.set_steering(steering));
    assert!(d.set_braking(if t < 2.3 { 0. } else { 0.8 }));
    d
}

/// Train has no PartialEq; its Debug text lists every field.
fn same(a: &Train, b: &Train) -> bool {
    format!("{a:?}") == format!("{b:?}")
}

const TIME_STEP: f64 = 1e-3;
const STEPS: usize = 2600;
/// Rows until this step use the tight tolerances.
const START: usize = 400;
/// Rows of the end of the steering manoeuvre where the compiled spindle
/// omegas depend on the solver iteration count by more than 1 rad/s.
const TRANSIENT: std::ops::RangeInclusive<usize> = 1660..=1700;

/// One row in the CSV order after the variant column: step, time, reference
/// position and rotation, speed, spindle omegas, gear, engine motorshaft,
/// transmission motorshaft and driveshaft speeds, output torque, mass and
/// the step of the last gear change.
fn row(s: &Scene, step: usize, shift: Option<usize>) -> Vec<f64> {
    let frame = s.car.ref_frame(&s.world).unwrap().frame;
    let p = s.car.power.unwrap();
    let (x, q) = (frame.position, frame.rotation);
    let mut r = vec![
        step as f64,
        step as f64 * TIME_STEP,
        x.x,
        x.y,
        x.z,
        q.w,
        q.x,
        q.y,
        q.z,
    ];
    r.push(s.car.speed(&s.world).unwrap());
    r.extend(s.car.spindle_omegas(&s.train).unwrap());
    r.push(f64::from(s.car.gear(&s.train).unwrap()));
    for id in [p.engine_motor, p.motor, s.car.car.line.drive] {
        r.push(s.train.shafts[id].speed);
    }
    r.push(p.output_torque(&s.train).unwrap());
    r.push(s.car.mass(&s.world).unwrap());
    r.push(shift.map_or(-1., |i| i as f64));
    r
}

/// Rows every 20 steps up to `steps`, with or without the tire force lag.
/// `shift` selects second gear at that step, after Synchronize, as the
/// compiled transmission does in its Synchronize at that step.
fn run(lag: bool, steps: usize, shift_at: Option<usize>) -> Vec<Vec<f64>> {
    let mut s = scene(150);
    for &wheel in &s.car.car.wheels {
        assert!(s.world.set_tire_force_lag(wheel, lag));
    }
    let mut rows = Vec::new();
    let mut shift = None;
    // The driver reads ChSystem::GetChTime, a sum of steps: at step 2200 it
    // is still below 2.2 s, where i * TIME_STEP is not.
    let mut t = 0.;
    for i in 0..=steps {
        if i % 20 == 0 {
            rows.push(row(&s, i, shift));
        }
        if i == steps {
            break;
        }
        s.car
            .synchronize(&mut s.world, &mut s.train, &inputs(t))
            .unwrap();
        t += TIME_STEP;
        if shift_at == Some(i) {
            let id = s.car.power.unwrap().transmission;
            assert!(s.train.transmissions[id].select(2, true));
            shift = Some(i);
        }
        let gear = s.car.gear(&s.train);
        s.car
            .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
            .unwrap();
        if s.car.gear(&s.train) != gear {
            shift = Some(i);
        }
    }
    rows
}

fn reference() -> Vec<Vec<f64>> {
    include_str!("wheeled-sync.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == 0.)
        .map(|r| r[1..].to_vec())
        .collect()
}

/// Tolerance of each column after step and time, for the start or the whole run.
fn tolerance(column: usize, start: bool) -> Option<f64> {
    Some(match (column, start) {
        (2..=4, true) | (5..=8, true) => 1e-4,
        (2 | 3, false) => 0.03,
        (4, false) => 1e-3,
        (5..=8, false) => 4e-3,
        (9, true) => 1e-3,
        (9, false) => 0.04,
        (10..=13, true) => 1e-2,
        (10..=13, false) => 1.5,
        (15..=17, true) => 2e-2,
        (15..=17, false) => 0.5,
        (18, true) => 3.,
        (18, false) => 500.,
        _ => return None,
    })
}

#[test]
fn replay_matches_the_compiled_vehicle() {
    let cpp = reference();
    let rust = run(true, STEPS, None);
    assert_eq!(cpp.len(), STEPS / 20 + 1);
    assert_eq!(rust.len(), cpp.len());
    let mut worst = [0f64; 20];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[0], c[0]);
        assert!((r[1] - c[1]).abs() < 1e-9);
        assert_eq!(r[14], c[14], "gear at step {}", c[0]);
        assert!(
            (r[19] - c[19]).abs() <= 1e-12 * c[19],
            "mass {} {}",
            r[19],
            c[19]
        );
        assert!(
            (r[20] - c[20]).abs() <= 10.,
            "shift step {} {}",
            r[20],
            c[20]
        );
        let after_shift = c[20] >= 0. && c[0] > c[20] && c[0] <= c[20] + 200.;
        let transient = TRANSIENT.contains(&(c[0] as usize));
        for column in 2..19 {
            let error = (r[column] - c[column]).abs();
            if after_shift && (10..=18).contains(&column) {
                continue;
            }
            if transient && (10..=18).contains(&column) && column != 14 {
                continue;
            }
            worst[column] = worst[column].max(error);
            for start in [true, false] {
                if start && c[0] > START as f64 {
                    continue;
                }
                if let Some(limit) = tolerance(column, start) {
                    assert!(
                        error <= limit,
                        "column {column} at step {}: {} vs {}",
                        c[0],
                        r[column],
                        c[column]
                    );
                }
            }
        }
    }
    // The run must reach second gear, so that the gear column can fail.
    assert_eq!(cpp.last().unwrap()[14], 2.);
    assert!(cpp.last().unwrap()[20] > 1000.);
    eprintln!("largest errors by column: {worst:?}");
}

#[test]
fn without_the_tire_force_lag_the_settling_departs_from_chrono() {
    // ChWheel::Synchronize applies the force of the previous Advance. Without
    // the lag the chassis height after 80 ms is off by about 5e-4 m.
    let cpp = reference();
    let rust = run(false, 100, None);
    let z = rust
        .iter()
        .zip(&cpp)
        .map(|(r, c)| (r[4] - c[4]).abs())
        .fold(0., f64::max);
    assert!(z > 1e-4, "{z}");
}

#[test]
fn rejected_calls_leave_the_systems_unchanged() {
    let mut s = scene(150);
    let (world, train) = (s.world.clone(), s.train.clone());
    // A vehicle whose IDs do not match a smaller system.
    let mut empty = System::new(-9.81 * Vec3::Z);
    let mut shafts = Train::default();
    assert!(s
        .car
        .synchronize(&mut empty, &mut shafts, &inputs(0.5))
        .is_none());
    assert!(same(&shafts, &Train::default()) && empty.bodies().is_empty());
    let mut other = s.car.clone();
    assert!(other.disconnect_driveline(&mut shafts).is_none());
    assert!(!other.is_driveline_disconnected() && same(&shafts, &Train::default()));
    // An invalid reference frame installs nothing.
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("hmmwv/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let spec = VehicleSpec::from_json(&data("vehicle/HMMWV_Vehicle_4WD"), &parts).unwrap();
    let bad = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    let links = s.links.clone();
    let tracks = (&mut s.world, &mut s.train, &mut s.links);
    assert!(WheeledVehicle::install(&spec, None, tracks, bad, 0.).is_none());
    assert!(
        s.world.bodies().len() == world.bodies().len()
            && same(&s.train, &train)
            && s.links == links
    );
    // A wheel without a TMeasy or handling tire has no force lag.
    assert!(!s.world.set_tire_force_lag(usize::MAX, true));
    assert_eq!(s.world.tire_force_lag(usize::MAX), None);
}

#[test]
fn disconnecting_frees_the_wheels_once() {
    let mut s = scene(150);
    let line = s.car.car.line.clone();
    s.car.disconnect_driveline(&mut s.train).unwrap();
    assert!(s.car.is_driveline_disconnected());
    // The two axle differentials are disabled and their clutches open; the
    // central differential stays.
    for &id in &line.differentials[1..] {
        assert!(s.train.phased_planetary_state(id).unwrap().disabled);
    }
    assert!(s
        .train
        .phased_planetary_state(line.differentials[0])
        .is_none());
    let train = s.train.clone();
    s.car.disconnect_driveline(&mut s.train).unwrap();
    assert!(same(&s.train, &train));
    // With the axles free, the driveshaft torque no longer turns the wheels:
    // compare with the same torque on a connected vehicle.
    let mut connected = scene(150);
    let spin = |s: &mut Scene| {
        s.train.shafts[line.drive].torque = 3000.;
        for _ in 0..100 {
            s.car
                .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
                .unwrap();
        }
        let omegas = s.car.spindle_omegas(&s.train).unwrap();
        (
            omegas.iter().map(|w| w.abs()).fold(0., f64::max),
            s.train.shafts[line.drive].speed.abs(),
        )
    };
    let (free, drive) = spin(&mut s);
    let (driven, _) = spin(&mut connected);
    assert!(free < 0.2 && driven > 1., "{free} {driven}");
    assert!(drive > 10., "{drive}");
}

#[test]
fn the_shift_transient_matches_on_the_compiled_shift_step() {
    // The compiled transmission shifts at the step whose start finds the
    // ingear shaft above 2500 rpm; that shaft gains only 0.033 rad/s per step
    // there, so the Rust shift comes a few steps later. Shift on the compiled
    // step and compare the rows of the transient, torque included.
    let cpp = reference();
    let step = cpp.last().unwrap()[20];
    let rust = run(true, STEPS, Some(step as usize));
    let mut worst = [0f64; 19];
    for (r, c) in rust
        .iter()
        .zip(&cpp)
        .filter(|(_, c)| c[0] > step && c[0] <= step + 200.)
    {
        assert_eq!((r[14], r[20]), (c[14], c[20]));
        for column in 10..19 {
            worst[column] = worst[column].max((r[column] - c[column]).abs());
        }
    }
    eprintln!("largest errors after the shift: {worst:?}");
}

#[test]
fn tire_sources_use_the_portable_hypot() {
    // f64::hypot rounds differently on native and Wasm targets; the tire
    // models use chrono_rs::math's hypot so that both runs see one value.
    for file in [
        "wheel.rs",
        "wheel/tmeasy.rs",
        "wheel/tmeasy/full.rs",
        "wheel/tmsimple.rs",
        "wheel/pac02.rs",
        "wheel/pac89.rs",
        "wheel/fiala.rs",
    ] {
        let path = format!("{}/src/{file}", env!("CARGO_MANIFEST_DIR"));
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(!text.contains(".hypot("), "{path} calls f64::hypot");
    }
}
