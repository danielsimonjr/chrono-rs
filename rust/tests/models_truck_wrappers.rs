//! The truck wrapper classes of `vehicle_models::trucks::WRAPPERS` (`uaz::UAZBUS`, `uaz::UAZBUS_SAE`, `fmtv::LMTV`,
//! `mrole::mrole_Full`, `mrole::mrole_Reduced`) against the compiled wrappers
//! (src/tests/rust/models-truck-wrappers.sh): the constructor defaults, the classes that `Initialize` builds for each
//! option value, and `mrole_Reduced` stepped by `Synchronize` and `Advance`. The compiled `mrole_Reduced::Initialize`
//! puts tires on two axles that the vehicle does not have and crashes, so the generator takes its steps one by one
//! with tires on the two real axles, which is what the port builds. It also removes the contact boxes that
//! `mrole_Chassis` adds for `CollisionType::NONE` (mrole_Chassis.cpp:97-98).
//!
//! The defaults, the classes, the tire masses and the largest tire speeds are compared exactly. The replay restarts
//! from the compiled state of every row ([WheeledVehicle::restart_from]) and compares the row 20 steps of 1 ms later,
//! with 4096 Barzilai-Borwein sweeps on both sides; each bound of [BOUNDS] stands beside the largest error measured.
//! As in tests/wheeled_sync.rs, a compiled step without contacts applies the brake, engine and converter torques of
//! the update before it ([WheeledVehicle::set_brake_lag], [WheeledVehicle::set_powertrain_lag]). The rack is late in
//! the same way, so it gets the steering of the step before; the drag load is updated by the generator.
use chrono_rs::{
    coupled::Couplings,
    json::Value,
    math::{Frame, Quat, Vec3},
    physics::{contact_material::ContactMethod, BbContactSettings, Body, System},
    shaft::checkpoint::Train,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    vehicle_models::{
        self,
        trucks::WRAPPERS,
        wrapper::{
            BrakeType, ChassisCollision, DriveKind, EngineKind, ModelError, ModelVehicle,
            SteeringKind, TireKind, TireOperation, TransmissionKind, VehicleModel,
        },
    },
    wheeled::{BodyMotion, TireHistory, VehicleState},
};

const NAMES: [&str; 5] = [
    "UAZBUS",
    "UAZBUS_SAE",
    "LMTV",
    "mrole_Full",
    "mrole_Reduced",
];

fn words(text: &str) -> Vec<Vec<&str>> {
    text.lines().map(|l| l.split(',').collect()).collect()
}

fn numbers(text: &str) -> Vec<Vec<f64>> {
    let row = |l: &str| l.split(',').map(|v| v.parse().unwrap()).collect();
    text.lines().map(row).collect()
}

fn tire(name: &str) -> TireKind {
    match name {
        "rigid" => TireKind::Rigid,
        "rigidMesh" => TireKind::RigidMesh,
        "fiala" => TireKind::Fiala,
        "tmeasy" => TireKind::TMeasy,
        "tmsimple" => TireKind::TMsimple,
        "pac89" => TireKind::Pac89,
        "pac02" => TireKind::Pac02,
        "ancf" => TireKind::Ancf,
        "ancfLumped" => TireKind::Ancf4Lumped,
        "reissner" => TireKind::Reissner,
        _ => panic!("{name}"),
    }
}

fn engine(name: &str) -> EngineKind {
    match name {
        "shafts" => EngineKind::Shafts,
        "simpleMap" => EngineKind::SimpleMap,
        "simple" => EngineKind::Simple,
        _ => panic!("{name}"),
    }
}

fn transmission(name: &str) -> TransmissionKind {
    match name {
        "automaticShafts" => TransmissionKind::AutomaticShafts,
        "automaticSimpleMap" => TransmissionKind::AutomaticSimpleMap,
        "automaticSimpleCvt" => TransmissionKind::AutomaticSimpleCvt,
        "manualShafts" => TransmissionKind::ManualShafts,
        _ => panic!("{name}"),
    }
}

fn brake(name: &str) -> BrakeType {
    match name {
        "simple" => BrakeType::Simple,
        "shafts" => BrakeType::Shafts,
        _ => panic!("{name}"),
    }
}

fn steering(name: &str) -> SteeringKind {
    match name {
        "pitmanArm" => SteeringKind::PitmanArm,
        "pitmanArmShafts" => SteeringKind::PitmanArmShafts,
        "rackPinion" => SteeringKind::RackPinion,
        _ => panic!("{name}"),
    }
}

#[test]
fn constructor_defaults_match_the_compiled_wrappers() {
    let rows = words(include_str!("models-truck-wrappers-defaults.csv"));
    assert_eq!(rows.iter().map(|r| r[0]).collect::<Vec<_>>(), NAMES);
    // The two rows of tests/models_trucks.rs come first.
    assert_eq!(
        WRAPPERS[2..].iter().map(|w| w.name).collect::<Vec<_>>(),
        NAMES
    );
    for r in &rows {
        let model = VehicleModel::new(r[0]).unwrap();
        let o = model.options();
        assert_eq!((r[1], r[2]), ("nsc", "none"));
        assert_eq!(o.contact_method, ContactMethod::Nsc);
        assert_eq!(o.chassis_collision, ChassisCollision::None);
        assert_eq!(o.chassis_fixed, r[3] == "1");
        assert_eq!(o.engine, engine(r[4]), "{}", r[0]);
        assert_eq!(o.transmission, transmission(r[5]), "{}", r[0]);
        assert_eq!(o.tire, tire(r[6]), "{}", r[0]);
        // A wrapper without the member builds one kind of brake, steering or locking.
        if r[7] != "-" {
            assert_eq!(o.brake, brake(r[7]), "{}", r[0]);
        }
        if r[8] != "-" {
            assert_eq!(o.steering, steering(r[8]), "{}", r[0]);
        }
        assert!(!o.brake_locking && r[9] != "1");
        let v: Vec<f64> = r[10..].iter().map(|v| v.parse().unwrap()).collect();
        let (p, q) = (o.init_position.position, o.init_position.rotation);
        let mine = [
            o.tire_step_size,
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            o.init_fwd_vel,
        ];
        assert_eq!(v[..9], mine, "{}", r[0]);
        assert_eq!(v[9..13], o.init_wheel_ang_vel);
        assert_eq!(v[13] == 1., o.aerodynamic_drag.is_some());
        assert_eq!(o.operation, TireOperation::Road);
    }
}

// The model of a row of models-truck-wrappers-choices.csv.
fn chosen(r: &[&str]) -> VehicleModel {
    let mut m = VehicleModel::new(r[0]).unwrap();
    m.set_tire_type(tire(r[1]));
    if r[2] != "-" {
        m.set_engine_type(engine(r[2]));
        m.set_transmission_type(transmission(r[3]));
    }
    if r[4] != "-" {
        m.set_brake_type(brake(r[4]));
    }
    if r[5] != "-" {
        m.set_steering_type(steering(r[5]));
    }
    match r[6] {
        "-" | "road" => {}
        "soil" => m.select_operation(TireOperation::Soil),
        "sand" => m.select_operation(TireOperation::Sand),
        other => panic!("{other}"),
    }
    m
}

// The class names of the left brakes of the vehicle description as compiled, front to rear: UAZBUS_Vehicle puts the
// front brakes on the rear axle (UAZBUS_Vehicle.cpp:89-96), and the documented description has the rear class there.
fn brakes(class: &str) -> Vec<String> {
    let text = vehicle_models::compiled_json(class, true).unwrap();
    let json = Value::parse(&text).unwrap();
    let axles = json.get("Axles").unwrap().as_array().unwrap();
    let name = |a: &Value| {
        a.get("Left Brake Input File")
            .unwrap()
            .as_str()
            .unwrap()
            .to_owned()
    };
    axles.iter().map(name).collect()
}

fn steerings(class: &str) -> Vec<String> {
    let json = Value::parse(&vehicle_models::json(class).unwrap()).unwrap();
    let list = json.get("Steering Subsystems").unwrap();
    let name = |a: &Value| a.get("Input File").unwrap().as_str().unwrap().to_owned();
    list.as_array().unwrap().iter().map(name).collect()
}

fn tire_mass(class: &str) -> f64 {
    let json = Value::parse(&vehicle_models::json(class).unwrap()).unwrap();
    let design = json.get("Design");
    let mass = design.and_then(|d| d.get("Mass [kg]")).or(json.get("Mass"));
    mass.unwrap().as_f64().unwrap()
}

#[test]
fn options_choose_the_compiled_classes() {
    let rows = words(include_str!("models-truck-wrappers-choices.csv"));
    for r in &rows {
        let m = chosen(r);
        let parts = m.parts().unwrap();
        let vehicle = parts
            .vehicle
            .strip_suffix("_Shafts")
            .unwrap_or(parts.vehicle);
        assert_eq!(vehicle, r[7], "{r:?}");
        let power = parts.engine.zip(parts.transmission).unwrap_or(("-", "-"));
        assert_eq!(power, (r[8], r[9]), "{r:?}");
        assert_eq!(parts.tire, r[10], "{r:?}");
        assert_eq!(brakes(parts.vehicle).join("|"), r[11], "{r:?}");
        assert_eq!(steerings(parts.vehicle).join("|"), r[12], "{r:?}");
        assert_eq!(
            tire_mass(parts.tire),
            r[13].parse::<f64>().unwrap(),
            "{r:?}"
        );
        let speed = r[14].parse::<f64>().unwrap();
        assert_eq!(m.max_tire_speed().unwrap_or(0.), speed, "{r:?}");
    }
    assert_eq!(rows.len(), ROWS);
    // Every tire of every operation mode and a missing powertrain are among the rows.
    for name in [
        "mrole_TMeasyTire",
        "mrole_TMeasyTireSoil",
        "mrole_TMeasyTireSand",
    ] {
        assert!(rows.iter().any(|r| r[10] == name));
    }
    assert!(rows.iter().any(|r| r[8] == "-") && rows.iter().any(|r| r[8] == "FMTV_EngineSimple"));
    // The compiled LMTV and mrole call the null tires of a type that they do not handle.
    for name in &NAMES[2..] {
        let mut m = VehicleModel::new(name).unwrap();
        m.set_tire_type(TireKind::Pac02);
        assert_eq!(m.parts(), Err(ModelError::NoTireClass));
        m.set_tire_type(TireKind::TMeasy);
        m.set_drive_type(DriveKind::Awd8);
        assert_eq!(m.parts(), Err(ModelError::NoVehicleClass));
    }
    // mrole_Reduced takes the classes of mrole_Full; the descriptions hold it with simple brakes only.
    let mut m = VehicleModel::new("mrole_Reduced").unwrap();
    m.set_tire_type(TireKind::TMeasy);
    let parts = m.parts().unwrap();
    assert_eq!(parts.vehicle, "mrole_VehicleReduced");
    assert_eq!(brakes(parts.vehicle), ["mrole_BrakeSimple"; 2]);
    assert_eq!(parts.engine, Some("mrole_EngineShafts"));
    assert_eq!(
        parts.transmission,
        Some("mrole_AutomaticTransmissionShafts")
    );
    assert_eq!(parts.tire, "mrole_TMeasyTire");
    m.set_brake_type(BrakeType::Shafts);
    assert_eq!(m.parts(), Err(ModelError::NoVehicleClass));
    // The operation modes are options of mrole only.
    let mut lmtv = VehicleModel::new("LMTV").unwrap();
    lmtv.set_tire_type(TireKind::TMeasy);
    let road = lmtv.parts();
    lmtv.select_operation(TireOperation::Sand);
    assert_eq!((lmtv.parts(), lmtv.max_tire_speed()), (road, None));
}

/// Rows of models-truck-wrappers-choices.csv.
const ROWS: usize = 72;

#[test]
fn vehicles_that_the_wheeled_vehicle_does_not_build_are_refused() {
    let refusal = |name: &str, edit: &dyn Fn(&mut VehicleModel)| {
        let mut m = VehicleModel::new(name).unwrap();
        m.set_tire_type(TireKind::TMeasy);
        m.set_engine_type(EngineKind::Shafts);
        edit(&mut m);
        m.initialize().err()
    };
    let layout = Some(ModelError::Unsupported(
        "more than two axles or a jointed chassis",
    ));
    let shafts = Some(ModelError::Unsupported(
        "shaft brakes on the wheels of a vehicle",
    ));
    assert_eq!(refusal("LMTV", &|_| {}), layout);
    assert_eq!(refusal("mrole_Full", &|_| {}), layout);
    assert_eq!(refusal("UAZBUS", &|_| {}), shafts);
    assert_eq!(refusal("UAZBUS_SAE", &|_| {}), shafts);
    let map = refusal("mrole_Reduced", &|m| {
        m.set_engine_type(EngineKind::SimpleMap)
    });
    assert_eq!(map, Some(ModelError::Unsupported("simple-map powertrain")));
    assert_eq!(refusal("mrole_Reduced", &|_| {}), None);
}

const TIME_STEP: f64 = 1e-3;
const ROW_STEPS: usize = 20;

/// The inputs of the generator at the time `t` with the steering of the step before, at the time `before`:
/// ChRackPinion::Synchronize sets a ChFunctionConst that the actuator of the rack reads at its next Update, which in a
/// system without contacts follows the step.
fn inputs(t: f64, before: f64) -> DriverCommands {
    let mut d = DriverCommands::default();
    let throttle = if !(0.05..=0.3).contains(&t) {
        0.
    } else {
        ((t - 0.05) / 0.1).min(1.)
    };
    let steering = if before > 0.1 {
        0.6 * (2. * std::f64::consts::TAU * (before - 0.1)).sin()
    } else {
        0.
    };
    assert!(d.set_throttle(throttle));
    assert!(d.set_steering(steering));
    assert!(d.set_braking(if t > 0.32 { 0.8 } else { 0. }));
    d
}

/// The vehicle of a case of the generator: 0 without options; 1 with 20 m/s, drag and two locked differentials; 2 with
/// a fixed chassis.
fn mrole(case: usize) -> ModelVehicle {
    let mut model = VehicleModel::new("mrole_Reduced").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    assert!(model.set_init_position(Frame::new(Vec3::new(0., 0., 0.64), Quat::IDENTITY)));
    if case == 1 {
        assert!(model.set_init_fwd_vel(20.));
        assert!(model.set_aerodynamic_drag(0.5, 5., 1.2));
    }
    model.set_chassis_fixed(case == 2);
    let mut m = model.initialize().unwrap();
    if case == 1 {
        m.lock_axle_differential(Some(0), true).unwrap();
        m.lock_central_differential(true).unwrap();
    }
    *m.world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    assert!(m.world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 4096,
        ..Default::default()
    }));
    m.vehicle.set_brake_lag(&mut m.world, true).unwrap();
    m.vehicle.set_powertrain_lag(true);
    m
}

/// A row of models-truck-wrappers-run.csv from the reference position on.
fn row(m: &ModelVehicle) -> Vec<f64> {
    let frame = m.ref_frame().unwrap().frame;
    let (x, q) = (frame.position, frame.rotation);
    let p = m.vehicle.power.unwrap();
    let mut r = vec![x.x, x.y, x.z, q.w, q.x, q.y, q.z];
    r.push(m.vehicle.speed(&m.world).unwrap());
    r.extend(m.vehicle.spindle_omegas(&m.train).unwrap());
    r.push(f64::from(m.vehicle.gear(&m.train).unwrap()));
    for id in [p.engine_motor, p.motor, m.vehicle.car.line.drive] {
        r.push(m.train.shafts[id].speed);
    }
    r.push(p.output_torque(&m.train).unwrap());
    r.push(m.mass().unwrap());
    r
}

/// The Rust shaft of each compiled shaft: the compiled ChShaftsDriveline4WD adds the rear differential box first.
const SHAFTS: [usize; 15] = [0, 1, 2, 3, 4, 5, 6, 8, 7, 9, 10, 11, 12, 13, 14];
/// `Maximum Torque` of mrole_BrakeSimple in N·m.
const MAX_BRAKE_TORQUE: f64 = 10000.;

/// The state of a row of models-truck-wrappers-states.csv for the bodies `map`.
fn state(r: &[f64], map: &[usize]) -> VehicleState {
    let v = |s: &[f64], i: usize| Vec3::new(s[i], s[i + 1], s[i + 2]);
    let (bodies, rest) = r[6..].split_at(13 * map.len());
    let (shafts, rest) = rest.split_at(2 * SHAFTS.len());
    let (tires, brakes) = rest.split_at(8 * 4);
    assert_eq!(brakes.len(), 4);
    let motion = |b: &[f64]| BodyMotion {
        position: v(b, 0),
        rotation: Quat::new(b[3], b[4], b[5], b[6]),
        velocity: v(b, 7),
        angular_velocity: v(b, 10),
    };
    let history = |t: &[f64]| TireHistory {
        bristles: [t[0], t[1]],
        lagged: Some([v(t, 2), v(t, 5)]),
    };
    VehicleState {
        bodies: map
            .iter()
            .copied()
            .zip(bodies.chunks(13).map(motion))
            .collect(),
        shafts: SHAFTS
            .into_iter()
            .zip(shafts.chunks(2).map(|s| [s[0], s[1]]))
            .collect(),
        tires: tires.chunks(8).map(history).collect(),
        brakes: brakes.iter().map(|t| t / MAX_BRAKE_TORQUE).collect(),
        gear: r[2] as i32,
        shift_elapsed: r[1] - r[3],
        output_torque: r[4],
        throttle: r[5],
        // The rack takes its travel from a ChFunctionConst that Synchronize sets.
        steering: None,
    }
}

/// Bounds of the restarted replay for each column of [row], with the largest error measured; None for the gear and the
/// mass, which are compared exactly and to 1e-12.
const BOUNDS: [Option<f64>; 18] = [
    Some(2e-13), // x (m), 3.2e-14
    Some(3e-13), // y, 5.8e-14
    Some(6e-13), // z, 1.2e-13
    Some(5e-15), // e0, 8.9e-16
    Some(5e-14), // e1, 8.7e-15
    Some(8e-14), // e2, 1.6e-14
    Some(8e-14), // e3, 1.4e-14
    Some(2e-11), // speed (m/s), 3.1e-12
    Some(3e-9),  // omega FL (rad/s), 5.5e-10
    Some(3e-9),  // omega FR, 4.7e-10
    Some(5e-10), // omega RL, 8.0e-11
    Some(5e-10), // omega RR, 8.1e-11
    None,
    Some(2e-11), // engine motorshaft (rad/s), 2.6e-12
    Some(2e-11), // transmission motorshaft, 3.6e-12
    Some(1e-8),  // driveshaft, 1.8e-9
    Some(7e-7),  // output torque (N·m), 1.9e-7
    None,
];

/// The rows of `text` that belong to `case`, without their first column.
fn of_case(text: &str, case: usize) -> Vec<Vec<f64>> {
    let mut rows = numbers(text);
    rows.retain(|r| r[0] == case as f64);
    rows.iter().map(|r| r[1..].to_vec()).collect()
}

/// The restarted replay of a case against [BOUNDS]; returns the compiled rows and the last brake torque.
fn replay_case(case: usize, windows: usize, moving: usize) -> (Vec<Vec<f64>>, f64) {
    let rows = of_case(include_str!("models-truck-wrappers-run.csv"), case);
    let states = of_case(include_str!("models-truck-wrappers-states.csv"), case);
    let (head, states) = states.split_first().unwrap();
    assert_eq!((rows.len(), states.len()), (windows + 1, windows + 1));
    let base = mrole(case);
    let bodies = head[1] as usize;
    assert_eq!(head[..4], [-1., moving as f64, 15., 4.]);
    let inertias = &head[4 + bodies..];
    for (&id, &j) in SHAFTS.iter().zip(inertias) {
        assert_eq!(base.train.shafts[id].inertia, j);
    }
    // The Rust body of each compiled body: the same mass at the same place after Initialize.
    let map: Vec<usize> = (0..bodies)
        .map(|c| {
            let (mass, b) = (head[4 + c], &states[0][6 + 13 * c..]);
            let p = Vec3::new(b[0], b[1], b[2]);
            let all = base.world.bodies();
            let near = |i: &usize| {
                (all[*i].mass() - mass).abs() <= 1e-12 * mass
                    && (all[*i].position - p).norm() < 1e-9
            };
            let found: Vec<usize> = (0..all.len()).filter(near).collect();
            assert_eq!(found.len(), 1, "body {c} of mass {mass}");
            found[0]
        })
        .collect();
    let first = row(&base);
    for (a, b) in first.iter().zip(&rows[0][2..]) {
        assert!((a - b).abs() <= 1e-12 * b.abs().max(1.), "{a} {b}");
    }
    let mut worst = [0f64; 18];
    // The row that the port reaches 20 steps after the compiled state `from`.
    let replay = |base: &ModelVehicle, from: &[f64]| {
        let mut m = base.clone();
        m.vehicle
            .restart_from(&mut m.world, &mut m.train, &state(from, &map))
            .unwrap();
        let (mut before, mut t) = (from[1] - TIME_STEP, from[1]);
        for _ in 0..ROW_STEPS {
            m.synchronize(&inputs(t, before)).unwrap();
            before = t;
            m.advance(TIME_STEP).unwrap();
            t += TIME_STEP;
        }
        row(&m)
    };
    // The windows do not depend on each other: four threads, each with its own vehicle.
    let starts = &states[..windows];
    let reached: Vec<Vec<f64>> = std::thread::scope(|scope| {
        let threads: Vec<_> = starts
            .chunks(windows.div_ceil(4))
            .map(|part| {
                scope.spawn(|| {
                    let base = mrole(case);
                    part.iter().map(|s| replay(&base, s)).collect::<Vec<_>>()
                })
            })
            .collect();
        threads
            .into_iter()
            .flat_map(|t| t.join().unwrap())
            .collect()
    });
    assert_eq!(reached.len(), windows);
    for (r, next) in reached.iter().zip(&rows[1..]) {
        let c = &next[2..];
        assert_eq!(r[12], c[12], "gear at step {}", next[0]);
        assert!((r[17] - c[17]).abs() <= 1e-12 * c[17]);
        for (k, bound) in BOUNDS.iter().enumerate() {
            let Some(bound) = bound else { continue };
            let error = (r[k] - c[k]).abs();
            worst[k] = worst[k].max(error);
            assert!(
                error <= *bound,
                "column {k} at step {}: {} {}",
                next[0],
                r[k],
                c[k]
            );
        }
    }
    println!("mrole_Reduced case {case}: largest errors {worst:?}");
    let brake = states[windows][from_brakes(bodies)];
    (rows, brake)
}

#[test]
fn mrole_reduced_steps_as_the_compiled_wrapper() {
    let (rows, brake) = replay_case(0, 20, 10);
    // The run loads, drives, steers and brakes the vehicle, so that the columns can fail.
    assert!(rows.iter().any(|r| r[15] > 5.) && rows.iter().any(|r| r[18] > 300.));
    assert!(rows.iter().any(|r| (r[10] - r[11]).abs() > 0.1));
    assert!(brake > 1000.);
}

/// `SetInitFwdVel`, `SetAerodynamicDrag`, `LockAxleDifferential` and `LockCentralDifferential`.
#[test]
fn mrole_reduced_with_speed_drag_and_locks_steps_as_the_compiled_wrapper() {
    let (rows, _) = replay_case(1, 8, 10);
    assert_eq!(rows[0][9], 20.);
    // The locked front axle turns as one (2.3e-12 rad/s apart) before the steering while the open rear one does not.
    // Without either lock the replay misses the spindle speeds by 0.05 rad/s or more, without the drag by 6e-6 rad/s
    // and the speed by 3.5e-4 m/s.
    assert!((rows[6][10] - rows[6][11]).abs() < 1e-11);
    assert!((rows[6][12] - rows[6][13]).abs() > 0.1);
}

/// `SetChassisFixed`.
#[test]
fn mrole_reduced_with_a_fixed_chassis_steps_as_the_compiled_wrapper() {
    let (rows, _) = replay_case(2, 8, 9);
    assert!(rows.iter().all(|r| r[4] == 0.64 && r[9] == 0.));
}

fn from_brakes(bodies: usize) -> usize {
    6 + 13 * bodies + 2 * SHAFTS.len() + 8 * 4
}

#[test]
fn mrole_reduced_forwards_the_options_and_the_locks() {
    let mut model = VehicleModel::new("mrole_Reduced").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    model.select_operation(TireOperation::Soil);
    model.set_chassis_fixed(true);
    let mut m = model.initialize().unwrap();
    assert!(m.world.body(m.chassis_body()).unwrap().fixed);
    // The constructor with a system adds the vehicle to it.
    let mut given = System::new(Vec3::new(0., 0., -9.81));
    let ground = given.add_body(Body::new(10., Vec3::Z).unwrap());
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let car = model
        .initialize_in(&mut given, &mut train, &mut links)
        .unwrap();
    assert_eq!(given.bodies().len(), m.world.bodies().len() + 1);
    assert!(car.car.chassis.body > ground);
    let line = m.vehicle.car.line.clone();
    let modulation = |m: &ModelVehicle, c: usize| m.train.clutch_state(c).unwrap().modulation;
    m.lock_axle_differential(Some(1), true).unwrap();
    m.lock_central_differential(true).unwrap();
    let locked: Vec<f64> = line.locks.iter().map(|&c| modulation(&m, c)).collect();
    assert_eq!(locked, [1., 0., 1.]);
    m.lock_axle_differential(None, false).unwrap();
    m.lock_central_differential(false).unwrap();
    assert!(line.locks.iter().all(|&c| modulation(&m, c) == 0.));
}
