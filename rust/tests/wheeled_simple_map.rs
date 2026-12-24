//! The JSON Sedan with a ChEngineSimpleMap and a ChAutomaticTransmissionSimpleMap in a ChPowertrainAssembly,
//! synchronized by WheeledVehicle (`initialize_simple_powertrain`) against the compiled vehicle
//! (src/tests/rust/wheeled-simple-map.sh, wheeled-simple-map.csv): the throttle onset, the upshift from first to second
//! gear and the braking onset, each step restarted from the reference state of the row before it.
//!
//! Each restart takes the driveline driveshaft speed and the powertrain state (gear, engine motor speed and motorshaft
//! torque, transmission motorshaft speed and driveshaft torque) of row k, synchronizes with the driver inputs of row k
//! and compares with row k + 1. The torque that the driveline receives is GetOutputTorque before the powertrain
//! synchronizes, that of row k. These columns are closed-form functions of the row before: the bound is 1e-11 relative
//! to the magnitude of the value (at least 1), declared before the comparison.
use chrono_rs::{
    brake::brake_state,
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, System},
    powertrain::{ConfiguredPowertrain, DriveMode, PowertrainQueries},
    shaft::checkpoint::Train,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::TMeasyTire,
    wheeled::{VehicleSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

const TOLERANCE: f64 = 1e-11;

fn data(path: &str) -> String {
    let file = format!(
        "{}/../data/vehicle/sedan/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

const PARTS: [&str; 6] = [
    "chassis/Sedan_Chassis",
    "suspension/Sedan_DoubleWishbone",
    "steering/Sedan_RackPinion",
    "wheel/Sedan_Wheel",
    "brake/Sedan_BrakeSimple",
    "driveline/Sedan_Driveline2WD",
];

fn powertrain() -> ConfiguredPowertrain {
    ConfiguredPowertrain::from_json(
        &data("powertrain/Sedan_EngineSimpleMap"),
        &data("powertrain/Sedan_AutomaticTransmissionSimpleMap"),
    )
    .unwrap()
}

#[derive(Clone)]
struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
}

/// The vehicle of the generator without a powertrain: NSC with ChSolverBB (150 iterations), the recovery clamp of
/// 0.6 m/s, TMeasy tires on a flat road of friction 0.9f.
fn scene() -> Scene {
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("sedan/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let spec = VehicleSpec::from_json(&data("vehicle/Sedan_Vehicle"), &parts).unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 150,
        ..Default::default()
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let mut train = Train::default();
    let mut links = Couplings::default();
    let car = WheeledVehicle::install(
        &spec,
        None,
        (&mut world, &mut train, &mut links),
        Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY),
        0.,
    )
    .unwrap();
    let tire = TMeasyTire::from_json(&data("tire/Sedan_TMeasyTire")).unwrap();
    for &wheel in &car.car.wheels {
        world.fit_tmeasy(wheel, tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
    }
    Scene {
        world,
        train,
        links,
        car,
    }
}

fn table() -> Vec<Vec<f64>> {
    include_str!("wheeled-simple-map.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The powertrain columns of a state row: step, time, throttle, braking, gear, engine GetMotorSpeed and
/// GetOutputMotorshaftTorque, transmission GetOutputMotorshaftSpeed and GetOutputDriveshaftTorque, driveline
/// GetOutputDriveshaftSpeed.
struct Row {
    step: usize,
    throttle: f64,
    braking: f64,
    gear: i32,
    motor_speed: f64,
    motor_torque: f64,
    motorshaft_speed: f64,
    driveshaft_torque: f64,
    driveshaft_speed: f64,
}

fn row(r: &[f64]) -> Row {
    assert_eq!(r[0], 1.);
    Row {
        step: r[1] as usize,
        throttle: r[3],
        braking: r[4],
        gear: r[5] as i32,
        motor_speed: r[6],
        motor_torque: r[7],
        motorshaft_speed: r[8],
        driveshaft_torque: r[9],
        driveshaft_speed: r[10],
    }
}

fn close(actual: f64, expected: f64, what: &str, worst: &mut f64) {
    let error = (actual - expected).abs() / expected.abs().max(1.);
    *worst = worst.max(error);
    assert!(error <= TOLERANCE, "{what}: {actual} against {expected}");
}

/// The state of row `r` restored on a copy of `base`: the driveshaft speed and the powertrain.
fn restored(base: &Scene, r: &Row) -> Scene {
    let mut s = base.clone();
    s.train.shafts[s.car.car.line.drive].speed = r.driveshaft_speed;
    s.car.initialize_simple_powertrain(powertrain()).unwrap();
    let last = PowertrainQueries {
        motor_speed: r.motor_speed,
        motorshaft_torque: r.motor_torque,
        driveshaft_torque: r.driveshaft_torque,
        motorshaft_speed: r.motorshaft_speed,
        gear: r.gear,
        ..PowertrainQueries::default()
    };
    s.car.set_simple_powertrain_state(r.gear, last).unwrap();
    s
}

fn driver(r: &Row) -> DriverCommands {
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(r.throttle) && d.set_braking(r.braking));
    d
}

#[test]
fn the_vehicle_of_the_generator() {
    let s = scene();
    let rows = table();
    let head = &rows[0];
    assert_eq!(head[0], 0.);
    let n = head[1] as usize;
    // Mass, fixed flag, COM position and rotation per body; the terrain patch is fixed.
    let bodies: Vec<&[f64]> = head[2..2 + 9 * n].chunks(9).collect();
    let moving: f64 = bodies.iter().filter(|b| b[1] == 0.).map(|b| b[0]).sum();
    let mass = s.car.mass(&s.world).unwrap();
    assert!((mass - moving).abs() <= 1e-9 * moving, "{mass} {moving}");
    let shafts = &head[3 + 9 * n..3 + 9 * n + head[2 + 9 * n] as usize];
    let line = &s.car.car.line;
    let ids = [
        s.car.car.front.shafts(),
        s.car.car.rear.shafts(),
        [line.drive, line.carriers[0]],
    ]
    .concat();
    let rust: f64 = ids.iter().map(|&id| s.train.shafts[id].inertia).sum();
    let compiled: f64 = shafts.iter().sum();
    assert_eq!(shafts.len(), ids.len());
    assert!((rust - compiled).abs() <= 1e-12, "{rust} {compiled}");
    // The upshift and the braking steps of the generator.
    let (shift, brake) = (head[head.len() - 2] as usize, head[head.len() - 1] as usize);
    assert_eq!(brake, shift + 300);
}

#[test]
fn each_step_from_the_compiled_state_matches() {
    let base = scene();
    let rows = table();
    let states: Vec<Row> = rows[1..].iter().map(|r| row(r)).collect();
    let mut worst = 0_f64;
    let (mut pairs, mut shifts, mut braked) = (0, 0, 0);
    for pair in states.windows(2) {
        let (before, after) = (&pair[0], &pair[1]);
        if after.step != before.step + 1 {
            continue;
        }
        let mut s = restored(&base, before);
        let drive = s.car.car.line.drive;
        // The rows hold the values before the synchronization.
        assert_eq!(
            s.car.powertrain_output_torque(&s.train),
            Some(before.driveshaft_torque)
        );
        s.car
            .synchronize(&mut s.world, &mut s.train, &driver(before))
            .unwrap();
        let k = before.step;
        // ChWheeledVehicle::Synchronize hands the torque of the update before to the driveline.
        assert_eq!(
            s.train.shafts[drive].torque, before.driveshaft_torque,
            "step {k}"
        );
        let p = s.car.simple_powertrain().unwrap();
        let q = p.queries();
        assert_eq!(p.gear(), after.gear, "step {k}");
        assert_eq!(s.car.gear(&s.train), Some(after.gear));
        close(q.motor_speed, after.motor_speed, "motor speed", &mut worst);
        close(
            q.motorshaft_torque,
            after.motor_torque,
            "motorshaft torque",
            &mut worst,
        );
        close(
            q.motorshaft_speed,
            after.motorshaft_speed,
            "motorshaft speed",
            &mut worst,
        );
        close(
            q.driveshaft_torque,
            after.driveshaft_torque,
            "driveshaft torque",
            &mut worst,
        );
        assert_eq!(
            s.car.powertrain_output_torque(&s.train),
            Some(q.driveshaft_torque)
        );
        for &id in &s.car.car.brakes {
            assert_eq!(
                brake_state(&s.world, id).unwrap().modulation,
                before.braking
            );
        }
        // The coupled step runs with the restored state.
        s.car
            .advance(&mut s.world, &mut s.train, &mut s.links, 1e-3)
            .unwrap();
        pairs += 1;
        shifts += usize::from(after.gear != before.gear);
        braked += usize::from(before.braking > 0. && before.throttle == 0.);
    }
    // The upshift, the throttle ramp and the braking with the zero-throttle map are all in the table.
    assert_eq!(shifts, 1);
    assert!(braked == 16 && pairs == 62, "{pairs} {braked}");
    assert!(states.iter().any(|r| r.throttle > 0. && r.throttle < 1.));
    eprintln!("{pairs} restarted steps, largest relative error {worst:.2e}");
}

#[test]
fn the_simple_powertrain_follows_the_vehicle_api() {
    let mut s = scene();
    // InitializePowertrain once: a second powertrain is refused.
    s.car.initialize_simple_powertrain(powertrain()).unwrap();
    let before = s.car.clone();
    assert!(s.car.initialize_simple_powertrain(powertrain()).is_none());
    assert_eq!(s.car, before);
    // First gear with zero outputs, then SetDriveMode at once.
    assert_eq!(s.car.gear(&s.train), Some(1));
    assert_eq!(s.car.powertrain_output_torque(&s.train), Some(0.));
    s.car
        .set_drive_mode(&mut s.train, DriveMode::Reverse)
        .unwrap();
    assert_eq!(s.car.gear(&s.train), Some(-1));
    s.car
        .set_drive_mode(&mut s.train, DriveMode::Neutral)
        .unwrap();
    assert_eq!(s.car.gear(&s.train), Some(0));
    s.car
        .set_drive_mode(&mut s.train, DriveMode::Forward)
        .unwrap();
    assert_eq!(s.car.gear(&s.train), Some(1));
    // A refused state leaves the powertrain as it was.
    let good = PowertrainQueries {
        gear: 2,
        motorshaft_speed: 300.,
        motorshaft_torque: 200.,
        ..PowertrainQueries::default()
    };
    let before = s.car.clone();
    for (gear, last) in [
        (7, PowertrainQueries { gear: 7, ..good }),
        (2, PowertrainQueries { gear: 3, ..good }),
        (
            2,
            PowertrainQueries {
                motor_speed: f64::NAN,
                ..good
            },
        ),
        (-2, PowertrainQueries { gear: -2, ..good }),
    ] {
        assert!(s.car.set_simple_powertrain_state(gear, last).is_none());
        assert_eq!(s.car, before);
    }
    // The second gear of the map: 0.489.
    s.car.set_simple_powertrain_state(2, good).unwrap();
    assert_eq!(
        s.car.simple_powertrain().unwrap().queries().gear_ratio,
        0.489
    );
    // A synchronization that the world refuses changes neither the powertrain nor the systems.
    let car = s.car.clone();
    let saved = s.links.checkpoint(&s.world, &s.train).unwrap();
    let mut broken = s.car.clone();
    broken.car.brakes[0] = usize::MAX;
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(1.));
    assert!(broken.synchronize(&mut s.world, &mut s.train, &d).is_none());
    assert_eq!(broken.simple_powertrain(), car.simple_powertrain());
    assert!(s.links.checkpoint(&s.world, &s.train).unwrap() == saved);
    // The shaft powertrain query of the train stays apart.
    assert!(s.car.power.is_none());
}

#[test]
fn a_checkpoint_carries_the_simple_powertrain() {
    let mut s = scene();
    s.car.initialize_simple_powertrain(powertrain()).unwrap();
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(1.));
    for _ in 0..30 {
        s.car.synchronize(&mut s.world, &mut s.train, &d).unwrap();
        s.car
            .advance(&mut s.world, &mut s.train, &mut s.links, 1e-3)
            .unwrap();
    }
    let saved = s.links.checkpoint(&s.world, &s.train).unwrap();
    let state = s.car.save_state().unwrap();
    let mut reference = s.clone();
    for _ in 0..30 {
        reference
            .car
            .synchronize(&mut reference.world, &mut reference.train, &d)
            .unwrap();
        reference
            .car
            .advance(
                &mut reference.world,
                &mut reference.train,
                &mut reference.links,
                1e-3,
            )
            .unwrap();
    }
    // A detour, then the restore.
    s.car
        .set_drive_mode(&mut s.train, DriveMode::Reverse)
        .unwrap();
    s.car.synchronize(&mut s.world, &mut s.train, &d).unwrap();
    let (links, world, train) = Couplings::restore(&saved).unwrap();
    let (mut links, mut world, mut train) = (links, world, train);
    // Bytes without the powertrain state, or with a gear that the box has not, are refused unchanged.
    let before = s.car.clone();
    assert!(s
        .car
        .restore_state(&state[..state.len() - 8], &world, &train)
        .is_none());
    assert_eq!(s.car, before);
    s.car.restore_state(&state, &world, &train).unwrap();
    assert_eq!(s.car.drive_mode(), DriveMode::Forward);
    for _ in 0..30 {
        s.car.synchronize(&mut world, &mut train, &d).unwrap();
        s.car
            .advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
    }
    assert!(
        links.checkpoint(&world, &train).unwrap()
            == reference
                .links
                .checkpoint(&reference.world, &reference.train)
                .unwrap()
    );
    assert_eq!(s.car.simple_powertrain(), reference.car.simple_powertrain());
}
