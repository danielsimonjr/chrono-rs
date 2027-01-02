//! The car wrapper classes of `vehicle_models::car_wrappers::WRAPPERS` (Sedan, BMW_E90, ARTcar, G500, Gator, CityBus and
//! Cherokee) against the compiled wrappers (src/tests/rust/models-car-wrappers.sh): the defaults of both constructors, the
//! classes that `Initialize` builds for each option value, and `SetChassisFixed`, with the truck wrappers. Defaults,
//! classes and tire masses are compared exactly. tests/models_fleet_wrappers.rs replays the motion.
#[path = "common/ci_thread_limit.rs"]
mod ci_thread_limit;

use chrono_rs::{
    json::Value,
    math::{Frame, Quat, Vec3},
    physics::contact_material::ContactMethod,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    vehicle_models::{
        self,
        car_wrappers::rear_tire,
        wrapper::{
            BrakeType, ChassisCollision, DriveKind, EngineKind, ModelError, ModelVehicle,
            SteeringKind, TireKind, TransmissionKind, VehicleModel,
        },
    },
};

const TIRES: [(&str, TireKind); 10] = [
    ("rigid", TireKind::Rigid),
    ("rigidMesh", TireKind::RigidMesh),
    ("fiala", TireKind::Fiala),
    ("tmeasy", TireKind::TMeasy),
    ("tmsimple", TireKind::TMsimple),
    ("pac89", TireKind::Pac89),
    ("pac02", TireKind::Pac02),
    ("ancf", TireKind::Ancf),
    ("ancfLumped", TireKind::Ancf4Lumped),
    ("reissner", TireKind::Reissner),
];
const ENGINES: [(&str, EngineKind); 3] = [
    ("shafts", EngineKind::Shafts),
    ("simpleMap", EngineKind::SimpleMap),
    ("simple", EngineKind::Simple),
];
const TRANSMISSIONS: [(&str, TransmissionKind); 4] = [
    ("automaticShafts", TransmissionKind::AutomaticShafts),
    ("automaticSimpleMap", TransmissionKind::AutomaticSimpleMap),
    ("automaticSimpleCvt", TransmissionKind::AutomaticSimpleCvt),
    ("manualShafts", TransmissionKind::ManualShafts),
];
const BRAKES: [(&str, BrakeType); 2] =
    [("simple", BrakeType::Simple), ("shafts", BrakeType::Shafts)];
const DRIVES: [(&str, DriveKind); 4] = [
    ("fwd", DriveKind::Fwd),
    ("rwd", DriveKind::Rwd),
    ("awd", DriveKind::Awd),
    ("simple", DriveKind::Simple),
];

/// The value of the option name `name`; None for "-", an option that the wrapper does not have.
fn option<T: Copy>(list: &[(&str, T)], name: &str) -> Option<T> {
    let found = list.iter().find(|e| e.0 == name).map(|e| e.1);
    assert!(found.is_some() || name == "-", "{name}");
    found
}

fn words(text: &'static str) -> Vec<Vec<&'static str>> {
    text.lines().map(|l| l.split(',').collect()).collect()
}

/// The defaults of the constructor without arguments. The one with a `ChSystem*` gives G500 simple brakes (G500.cpp:55)
/// and CityBus rigid tires (CityBus.cpp:55) instead; [VehicleModel::new] has the defaults of the first for both.
#[test]
fn constructor_defaults_match_the_compiled_wrappers() {
    let rows = words(include_str!("models-car-wrappers-defaults.csv"));
    assert_eq!(rows.len(), 14);
    let mut differences = Vec::new();
    for r in &rows {
        let model = VehicleModel::new(r[0]).unwrap();
        let o = model.options();
        assert_eq!((r[2], r[3], r[4]), ("nsc", "none", "0"));
        assert_eq!(o.contact_method, ContactMethod::Nsc);
        assert_eq!(o.chassis_collision, ChassisCollision::None);
        assert!(!o.chassis_fixed && !o.brake_locking && r[11] != "1");
        assert!(option(&ENGINES, r[5]).is_none_or(|e| e == o.engine));
        assert!(option(&TRANSMISSIONS, r[6]).is_none_or(|t| t == o.transmission));
        if option(&TIRES, r[7]) != Some(o.tire) {
            differences.push((r[0], r[1], r[7]));
        }
        if option(&BRAKES, r[8]).is_some_and(|b| b != o.brake) {
            differences.push((r[0], r[1], r[8]));
        }
        // No code reads the steering type of G500, which holds a Pitman arm and builds a rotary arm.
        assert_eq!(r[9], if r[0] == "G500" { "pitmanArm" } else { "-" });
        assert!(option(&DRIVES, r[10]).is_none_or(|d| d == o.drive));
        let v: Vec<f64> = r[12..].iter().map(|v| v.parse().unwrap()).collect();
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
        assert_eq!(v[13..], [f64::from(u8::from(o.aerodynamic_drag.is_some()))]);
    }
    assert_eq!(
        differences,
        [("G500", "1", "simple"), ("CityBus", "1", "rigid")]
    );
}

/// The names under `key` of the entries of the list `list` of a description, "-" for an entry without it.
fn names(json: &Value, list: &str, key: &str) -> String {
    let entries = json.get(list).unwrap().as_array().unwrap();
    let name = |a: &Value| match a.get(key) {
        Some(v) => v.as_str().unwrap().to_owned(),
        None => "-".to_owned(),
    };
    entries.iter().map(name).collect::<Vec<_>>().join("|")
}

fn tire_mass(class: &str) -> f64 {
    let json = Value::parse(&vehicle_models::json(class).unwrap()).unwrap();
    let mass = json.get("Design").and_then(|d| d.get("Mass [kg]"));
    mass.or(json.get("Mass")).unwrap().as_f64().unwrap()
}

#[test]
fn options_choose_the_compiled_classes() {
    let rows = words(include_str!("models-car-wrappers-choices.csv"));
    assert_eq!(rows.len(), 85);
    for r in &rows {
        let mut m = VehicleModel::new(r[0]).unwrap();
        m.set_tire_type(option(&TIRES, r[1]).unwrap());
        if let Some(engine) = option(&ENGINES, r[2]) {
            m.set_engine_type(engine);
            m.set_transmission_type(option(&TRANSMISSIONS, r[3]).unwrap());
        }
        if let Some(brake) = option(&BRAKES, r[4]) {
            m.set_brake_type(brake);
        }
        if let Some(drive) = option(&DRIVES, r[5]) {
            m.set_drive_type(drive);
        }
        let parts = m.parts().unwrap();
        // The descriptions name a vehicle class once for each driveline and brake type.
        let vehicle = parts.vehicle.trim_end_matches("_Shafts");
        assert_eq!(vehicle.trim_end_matches("_RWD"), r[6], "{r:?}");
        let power = parts.engine.zip(parts.transmission).unwrap_or(("-", "-"));
        assert_eq!(power, (r[7], r[8]), "{r:?}");
        let tires = [parts.tire, rear_tire(parts.tire)];
        assert_eq!(tires.join("|"), r[9], "{r:?}");
        let json = Value::parse(&vehicle_models::json(parts.vehicle).unwrap()).unwrap();
        let brakes = names(&json, "Axles", "Left Brake Input File");
        assert_eq!(brakes, r[10], "{r:?}");
        assert_eq!(names(&json, "Steering Subsystems", "Input File"), r[11]);
        let masses: Vec<f64> = r[12].split('|').map(|v| v.parse().unwrap()).collect();
        assert_eq!(tires.map(tire_mass), masses[..], "{r:?}");
        let line = json.get("Driveline").and_then(|d| d.get("Input File"));
        assert_eq!(line.unwrap().as_str(), Some(r[13]), "{r:?}");
    }
    // The compiled Gator calls the null tires of a type that it does not handle.
    let mut gator = VehicleModel::new("Gator").unwrap();
    gator.set_tire_type(TireKind::Pac02);
    assert_eq!(gator.parts(), Err(ModelError::NoTireClass));
    // The rest of the driveline types take the default case too (Gator_Vehicle.cpp:100).
    gator.set_tire_type(TireKind::TMeasy);
    for drive in [DriveKind::Awd6, DriveKind::Awd8, DriveKind::SimpleXwd] {
        gator.set_drive_type(drive);
        assert_eq!(gator.parts().unwrap().vehicle, "Gator_Vehicle");
    }
    // A wrapper without SetSteeringType builds one kind.
    gator.set_steering_type(SteeringKind::PitmanArm);
    assert_eq!(gator.parts(), Err(ModelError::NoVehicleClass));
}

/// A wrapper with TMeasy tires after one step of 1 ms from (1, 2, 0.6) m.
fn step(name: &str, fixed: bool, quirks: bool) -> ModelVehicle {
    let mut m = VehicleModel::new(name).unwrap();
    m.set_tire_type(TireKind::TMeasy);
    m.set_chassis_fixed(fixed);
    m.set_compiled_quirks(quirks);
    assert!(m.set_init_position(Frame::new(Vec3::new(1., 2., 0.6), Quat::IDENTITY)));
    let mut m = m.initialize().unwrap();
    *m.world.wheel_terrain_mut() = Terrain::flat(0., 0.8).unwrap();
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(1.));
    m.synchronize(&d).unwrap();
    m.advance(1e-3).unwrap();
    m
}

/// The bound in m of the compiled Kraz after the step; measured: 1.1e-9 m native, 1.4e-9 m in Wasm.
const KRAZ_STEP: f64 = 1e-8;

/// `SetChassisFixed`: the pose and the speed of the chassis after a step, to the rounding of the pose.
#[test]
fn a_fixed_chassis_stays_as_compiled() {
    let rows = words(include_str!("models-car-wrappers-fixed.csv"));
    assert_eq!(rows.len(), 15);
    for r in &rows {
        let mut v: Vec<f64> = r[1..].iter().map(|v| v.parse().unwrap()).collect();
        if r[0] == "Kraz" {
            // Kraz_tractor_Chassis.cpp:39-40 drops the argument: the compiled chassis moves, as under the switch.
            let moved = step(r[0], true, true).ref_frame().unwrap().frame.position;
            let gap = (moved - Vec3::new(v[0], v[1], v[2])).norm();
            println!("compiled Kraz with a fixed chassis: {gap:.1e} m");
            assert!(gap <= KRAZ_STEP && (moved - Vec3::new(1., 2., 0.6)).norm() > 1e-6);
            v = vec![1., 2., 0.6, 0.];
        }
        for fixed in [true, false] {
            let m = step(r[0], fixed, false);
            let p = m.ref_frame().unwrap().frame.position;
            let same = [p.x - v[0], p.y - v[1], p.z - v[2]]
                .iter()
                .all(|d| d.abs() <= 1e-15);
            assert_eq!(same, fixed, "{} {p:?}", r[0]);
            if fixed {
                assert_eq!(m.world.bodies()[m.chassis_body()].velocity, Vec3::ZERO);
                assert_eq!(v[3], 0.);
            }
        }
    }
}
