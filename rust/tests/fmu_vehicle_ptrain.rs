//! `fmu-powertrain.csv` and `fmu-vehicle-ptrain.csv`: the C++ units
//! `FMU_Powertrain` and `FMU_WheeledVehiclePtrain` stepped by an FMI 2.0 master
//! (src/tests/rust/fmu-powertrain.sh).
//!
//! The powertrain is compared in torque and motor speed within [POWER] and in
//! the gear on every row; largest errors 4.0e-10 N m and 1.5e-12 rad/s. The
//! vehicle runs 4096 sweeps against the direct solver of the reference and is
//! compared within [VEHICLE]; largest errors 1.4e-15 (vehicle frame, m), 2.8e-12
//! (its rates, m/s), 5.4e-13 (wheels, m) and 3.4e-9 (their rates, rad/s).
use chrono_rs::{
    fmi2::{
        powertrain::{Powertrain, Resources, MAX_FILES, MAX_FILES_TEXT},
        units::{Component, Model},
        vehicle_ptrain::{WheeledVehiclePtrain, WHEELS},
    },
    fmi3::Value,
    physics::BbContactSettings,
};

const POWERTRAIN: &str = include_str!("fmu-powertrain.csv");
const VEHICLE_ROWS: &str = include_str!("fmu-vehicle-ptrain.csv");
/// Torques (N m) and motor speed (rad/s).
const POWER: [f64; 2] = [2e-9, 1e-11];
/// Vehicle frame, its rates, wheel frames, their rates.
const VEHICLE: [f64; 4] = [1e-14, 2e-11, 4e-12, 2e-8];

fn data(folder: &str, names: &[&str]) -> Vec<(String, String)> {
    let read = |n: &&str| {
        let path = format!(
            "{}/../data/vehicle/{folder}/{n}",
            env!("CARGO_MANIFEST_DIR")
        );
        (n.to_string(), std::fs::read_to_string(path).unwrap())
    };
    names.iter().map(read).collect()
}

fn put<M: Model>(c: &mut Component<M>, name: &str, value: Value) -> Option<()> {
    let (ty, reference) = c.reference(name).unwrap();
    c.set(ty, reference, value)
}

fn real<M: Model>(c: &Component<M>, name: &str) -> f64 {
    let (ty, reference) = c.reference(name).unwrap();
    match c.get(ty, reference) {
        Some(Value::Real(x)) => x,
        v => panic!("{name}: {v:?}"),
    }
}

fn rows(csv: &str) -> Vec<Vec<f64>> {
    let line = |l: &str| l.split(',').map(|v| v.parse().unwrap()).collect();
    csv.lines().map(line).collect()
}

fn powertrain(scene: usize, quirks: bool) -> Component<Powertrain> {
    let mut files = data(
        "fmi/powertrain",
        &["EngineShafts.json", "AutomaticTransmissionShafts.json"],
    );
    files.extend(data(
        "hmmwv/powertrain",
        &[
            "HMMWV_EngineSimpleMap.json",
            "HMMWV_EngineSimple.json",
            "HMMWV_AutomaticTransmissionSimpleMap.json",
        ],
    ));
    let mut unit = Powertrain::new(Resources::new(files).unwrap());
    unit.compiled_quirks = quirks;
    let mut c = Component::new(unit).unwrap();
    c.enter_initialization_mode().unwrap();
    if scene > 2 {
        let engine = ["HMMWV_EngineSimpleMap.json", "HMMWV_EngineSimple.json"][scene - 3];
        put(&mut c, "engine_JSON", Value::Text(engine.into())).unwrap();
        let gears = "HMMWV_AutomaticTransmissionSimpleMap.json";
        put(&mut c, "transmission_JSON", Value::Text(gears.into())).unwrap();
    }
    c.exit_initialization_mode().unwrap();
    c
}

#[test]
fn powertrain_unit_against_the_compiled_unit() {
    let table = rows(POWERTRAIN);
    let mut worst = [[0_f64; 4]; 5];
    for (scene, worst) in worst.iter_mut().enumerate() {
        for quirks in [false, true] {
            // The compiled unit leaves the shafts at rest; the scenes with a
            // stepped system are the default. The simple templates have none.
            if quirks != (scene == 0) && scene < 3 {
                continue;
            }
            let mut c = powertrain(scene, quirks);
            for r in table.iter().filter(|r| r[0] == scene as f64) {
                for (name, v) in ["throttle", "clutch", "driveshaft_speed"]
                    .iter()
                    .zip(&r[5..])
                {
                    put(&mut c, name, Value::Real(*v)).unwrap();
                }
                c.do_step(r[2], r[3]).unwrap();
                let q = c.model().queries().unwrap();
                assert_eq!(f64::from(q.gear), r[11], "scene {scene} step {}", r[1]);
                let got = [
                    real(&c, "driveshaft_torque"),
                    real(&c, "engine_reaction"),
                    real(&c, "transmission_reaction"),
                    q.motor_speed,
                ];
                for (w, (g, e)) in worst
                    .iter_mut()
                    .zip(got.iter().zip([r[8], r[9], r[10], r[12]]))
                {
                    *w = w.max((g - e).abs());
                }
            }
        }
    }
    println!("{worst:?}");
    for w in worst {
        assert!(
            w[..3].iter().all(|e| *e <= POWER[0]) && w[3] <= POWER[1],
            "{w:?}"
        );
    }
}

// The compiled doStepIMPL never steps the system of the shafts (FMU_Powertrain.cpp:231): full
// throttle gives no torque. The default integrates them.
#[test]
fn compiled_powertrain_leaves_the_shafts_at_rest() {
    let torque = |quirks| {
        let mut c = powertrain(0, quirks);
        put(&mut c, "throttle", Value::Real(1.)).unwrap();
        put(&mut c, "driveshaft_speed", Value::Real(5.)).unwrap();
        (0..400).for_each(|k| c.do_step(f64::from(k) * 1e-3, 1e-3).unwrap());
        real(&c, "driveshaft_torque")
    };
    assert_eq!(torque(true), 0.);
    assert!(torque(false) > 100., "{}", torque(false));
}

// A refused call keeps the unit, and the resource limits hold on both sides.
#[test]
fn powertrain_rejections_keep_the_unit() {
    let file = |i: usize, n: usize| (format!("{i:03}"), "x".repeat(n));
    assert!(Resources::new((0..MAX_FILES).map(|i| file(i, 1)).collect()).is_some());
    assert!(Resources::new((0..=MAX_FILES).map(|i| file(i, 1)).collect()).is_none());
    assert!(Resources::new(vec![file(0, MAX_FILES_TEXT - 3)]).is_some());
    assert!(Resources::new(vec![file(0, MAX_FILES_TEXT - 2)]).is_none());
    assert!(Resources::new(vec![file(0, 1), file(0, 2)]).is_none());
    assert!(Resources::new(vec![(String::new(), String::new())]).is_none());

    let mut c = Component::new(Powertrain::new(Resources::default())).unwrap();
    c.enter_initialization_mode().unwrap();
    assert!(c.exit_initialization_mode().is_none() && c.do_step(0., 1e-3).is_none());

    let (mut c, mut twin) = (powertrain(1, false), powertrain(1, false));
    for (name, v) in [
        ("throttle", 1.1),
        ("clutch", -0.1),
        ("driveshaft_speed", f64::NAN),
    ] {
        assert!(put(&mut c, name, Value::Real(v)).is_none(), "{name}");
    }
    assert!(put(&mut c, "driveshaft_torque", Value::Real(1.)).is_none());
    for interval in [f64::NAN, f64::INFINITY, -1.] {
        assert!(c.do_step(0., interval).is_none(), "{interval}");
    }
    put(&mut c, "driveshaft_speed", Value::Real(f64::MAX)).unwrap();
    assert!(c.do_step(0., 1e-3).is_none());
    assert_eq!(c.time(), 0.);
    for u in [&mut c, &mut twin] {
        put(u, "driveshaft_speed", Value::Real(1.)).unwrap();
        put(u, "throttle", Value::Real(0.5)).unwrap();
        u.do_step(0., 5e-3).unwrap();
    }
    assert_eq!(c.model().torques, twin.model().torques);
}

fn vehicle(quirks: bool) -> Component<WheeledVehiclePtrain> {
    let files = data(
        "fmi/wheeled_vehicle_ptrain",
        &[
            "AutomaticTransmissionShafts.json",
            "BrakeSimple_Front.json",
            "BrakeSimple_Rear.json",
            "Chassis.json",
            "DoubleWishboneFront.json",
            "DoubleWishboneRear.json",
            "Driveline2WD.json",
            "EngineShafts.json",
            "PitmanArm.json",
            "Vehicle.json",
            "Wheel.json",
        ],
    );
    let mut unit = WheeledVehiclePtrain::new(Resources::new(files).unwrap());
    unit.compiled_quirks = quirks;
    let mut c = Component::new(unit).unwrap();
    c.enter_initialization_mode().unwrap();
    c
}

const XYZ: [&str; 3] = ["x", "y", "z"];

fn output_names() -> Vec<(String, usize)> {
    let q = ["e0", "e1", "e2", "e3"];
    let mut names = Vec::new();
    let mut add = |path: &str, parts: &[&str], kind: usize| {
        names.extend(parts.iter().map(|p| (format!("{path}.{p}"), kind)));
    };
    add("ref_frame.pos", &XYZ, 0);
    add("ref_frame.rot", &q, 0);
    add("ref_frame.pos_dt", &XYZ, 1);
    add("ref_frame.rot_dt", &q, 1);
    for w in WHEELS {
        add(&format!("wheel_{w}.pos"), &XYZ, 2);
        add(&format!("wheel_{w}.rot"), &q, 2);
        add(&format!("wheel_{w}.lin_vel"), &XYZ, 3);
        add(&format!("wheel_{w}.ang_vel"), &XYZ, 3);
    }
    names
}

#[test]
fn vehicle_unit_against_the_compiled_unit() {
    let names = output_names();
    let mut unit = None;
    let mut worst = [[0_f64; 4]; 2];
    for line in VEHICLE_ROWS.lines() {
        let (kind, rest) = line.split_once(',').unwrap();
        let r = rows(rest).remove(0);
        let scene = r[0] as usize;
        let outputs = if kind == "0" {
            let mut c = vehicle(true);
            put(&mut c, "system_SMC", Value::Boolean(scene == 0)).unwrap();
            put(&mut c, "init_yaw", Value::Real(r[5])).unwrap();
            for i in 0..3 {
                put(
                    &mut c,
                    &format!("init_loc.{}", XYZ[i]),
                    Value::Real(r[2 + i]),
                )
                .unwrap();
                put(&mut c, &format!("g_acc.{}", XYZ[i]), Value::Real(r[6 + i])).unwrap();
            }
            c.exit_initialization_mode().unwrap();
            let settings = BbContactSettings {
                max_iterations: 4096,
                ..Default::default()
            };
            assert!(c.model_mut().set_bb_contact_settings(settings));
            unit = Some(c);
            &r[9..]
        } else {
            let c = unit.as_mut().unwrap();
            for (name, v) in ["steering", "throttle", "braking", "clutch"]
                .iter()
                .zip(&r[4..])
            {
                put(c, name, Value::Real(*v)).unwrap();
            }
            for (w, wheel) in WHEELS.iter().enumerate() {
                for (f, field) in ["point", "force", "moment"].iter().enumerate() {
                    for (i, x) in XYZ.iter().enumerate() {
                        let v = Value::Real(r[8 + 9 * w + 3 * f + i]);
                        put(c, &format!("wheel_{wheel}.{field}.{x}"), v).unwrap();
                    }
                }
            }
            c.do_step(r[2], r[3]).unwrap();
            &r[44..]
        };
        let c = unit.as_ref().unwrap();
        assert_eq!(outputs.len(), names.len());
        for ((name, part), want) in names.iter().zip(outputs) {
            let e = (real(c, name) - want).abs();
            worst[scene][*part] = worst[scene][*part].max(e);
        }
    }
    println!("{worst:?}");
    for w in worst.concat().iter().zip([VEHICLE; 2].concat()) {
        assert!(*w.0 <= w.1, "{worst:?}");
    }
}

/// The unit at the origin after its first step without wheel loads.
fn first_step(quirks: bool, steering: f64) -> Component<WheeledVehiclePtrain> {
    let mut c = vehicle(quirks);
    c.exit_initialization_mode().unwrap();
    put(&mut c, "steering", Value::Real(steering)).unwrap();
    c.do_step(0., 1e-3).unwrap();
    c
}

// The quirks select the compiled row of the Pitman arm link, which turns the wheels otherwise
// from the first step; the replay above needs them.
#[test]
fn the_default_vehicle_takes_the_documented_link_row() {
    let yaw = |quirks| real(&first_step(quirks, 0.), "wheel_FL.ang_vel.z");
    assert!(
        (yaw(true) - yaw(false)).abs() > 1e-4,
        "{} {}",
        yaw(true),
        yaw(false)
    );
}

#[test]
fn vehicle_rejections_keep_the_unit() {
    let mut c = vehicle(false);
    put(&mut c, "vehicle_JSON", Value::Text("other.json".into())).unwrap();
    assert!(c.exit_initialization_mode().is_none());
    put(&mut c, "vehicle_JSON", Value::Text("Vehicle.json".into())).unwrap();
    assert!(!c
        .model_mut()
        .set_bb_contact_settings(BbContactSettings::default()));
    c.exit_initialization_mode().unwrap();
    let sweeps = |max_iterations| BbContactSettings {
        max_iterations,
        ..Default::default()
    };
    assert!(!c.model_mut().set_bb_contact_settings(sweeps(0)));
    assert!(!c.model_mut().set_bb_contact_settings(sweeps(4097)));
    for (name, v) in [
        ("steering", 1.01),
        ("throttle", -0.1),
        ("braking", 1.1),
        ("clutch", 2.),
    ] {
        assert!(put(&mut c, name, Value::Real(v)).is_none(), "{name}");
    }
    assert!(put(&mut c, "wheel_FL.force.x", Value::Real(f64::INFINITY)).is_none());
    assert!(put(&mut c, "ref_frame.pos.x", Value::Real(1.)).is_none());
    assert!(c.do_step(0., f64::NAN).is_none());
    put(&mut c, "wheel_FL.force.x", Value::Real(1e308)).unwrap();
    put(&mut c, "wheel_FL.point.z", Value::Real(1e308)).unwrap();
    assert!(c.do_step(0., 1e-3).is_none());
    assert_eq!(c.time(), 0.);
    put(&mut c, "wheel_FL.force.x", Value::Real(0.)).unwrap();
    put(&mut c, "wheel_FL.point.z", Value::Real(0.)).unwrap();
    c.do_step(0., 1e-3).unwrap();
    assert_eq!(c.model().frames, first_step(false, 0.).model().frames);
}
