//! WheeledVehicle manifests with a `Powertrain` object and axle `Tire Input File` keys:
//! WheeledVehicle::from_manifest with create_powertrain and create_tires, as WheeledVehicle::Create reads them
//! (WheeledVehicle.cpp lines 189-197 and 292-297). The manifest wheeled-sedan-manifest.json is Sedan_Vehicle.json with
//! the simple-map engine and transmission and the TMeasy tire of the Sedan, the parts of the compiled vehicle of
//! wheeled-simple-map.csv: the masses and shaft inertias of its first row match that vehicle, and the vehicle steps
//! exactly as the one composed by hand (install, initialize_simple_powertrain, fit_tmeasy with the force lag).
use chrono_rs::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    powertrain::ConfiguredPowertrain,
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    wheel::TMeasyTire,
    wheeled::{ManifestFiles, VehicleSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

const MANIFEST: &str = include_str!("wheeled-sedan-manifest.json");

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

const PARTS: [&str; 9] = [
    "sedan/chassis/Sedan_Chassis.json",
    "sedan/suspension/Sedan_DoubleWishbone.json",
    "sedan/steering/Sedan_RackPinion.json",
    "sedan/wheel/Sedan_Wheel.json",
    "sedan/brake/Sedan_BrakeSimple.json",
    "sedan/driveline/Sedan_Driveline2WD.json",
    "sedan/powertrain/Sedan_EngineSimpleMap.json",
    "sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json",
    "sedan/tire/Sedan_TMeasyTire.json",
];

fn texts() -> Vec<(&'static str, String)> {
    PARTS.iter().map(|&p| (p, data(p))).collect()
}

fn catalog<'a>(texts: &'a [(&'static str, String)]) -> BTreeMap<&'a str, &'a str> {
    texts.iter().map(|(k, v)| (*k, v.as_str())).collect()
}

struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
}

fn empty() -> (System, Train, Couplings) {
    (
        System::new(-9.81 * Vec3::Z),
        Train::default(),
        Couplings::default(),
    )
}

const FRAME: Frame = Frame {
    position: Vec3::new(0., 0., 0.5),
    rotation: Quat::IDENTITY,
};

fn manifest_scene(manifest: &str, power: bool, tires: bool) -> Option<Scene> {
    let texts = texts();
    let (mut world, mut train, mut links) = empty();
    let car = WheeledVehicle::from_manifest(
        manifest,
        &catalog(&texts),
        power,
        tires,
        (&mut world, &mut train, &mut links),
        FRAME,
        0.,
    )?;
    Some(Scene {
        world,
        train,
        links,
        car,
    })
}

fn by_hand() -> Scene {
    let texts = texts();
    let parts = catalog(&texts);
    let spec = VehicleSpec::from_json(&data("sedan/vehicle/Sedan_Vehicle.json"), &parts).unwrap();
    let (mut world, mut train, mut links) = empty();
    let mut car =
        WheeledVehicle::install(&spec, None, (&mut world, &mut train, &mut links), FRAME, 0.)
            .unwrap();
    let power = ConfiguredPowertrain::from_json(
        parts["sedan/powertrain/Sedan_EngineSimpleMap.json"],
        parts["sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json"],
    )
    .unwrap();
    car.initialize_simple_powertrain(power).unwrap();
    let tire = TMeasyTire::from_json(parts["sedan/tire/Sedan_TMeasyTire.json"]).unwrap();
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

fn step(s: &mut Scene, throttle: f64) {
    let mut driver = DriverCommands::default();
    assert!(driver.set_throttle(throttle));
    s.car
        .synchronize(&mut s.world, &mut s.train, &driver)
        .unwrap();
    s.car
        .advance(&mut s.world, &mut s.train, &mut s.links, 1e-3)
        .unwrap();
}

#[test]
fn the_manifest_files_are_read_in_axle_order() {
    let files = ManifestFiles::from_json(MANIFEST).unwrap();
    assert_eq!(
        files.powertrain,
        Some([
            "sedan/powertrain/Sedan_EngineSimpleMap.json".to_owned(),
            "sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json".to_owned()
        ])
    );
    assert_eq!(
        files.tires,
        vec![Some("sedan/tire/Sedan_TMeasyTire.json".to_owned()); 2]
    );
    let plain = ManifestFiles::from_json(&data("sedan/vehicle/Sedan_Vehicle.json")).unwrap();
    assert_eq!(
        plain,
        ManifestFiles {
            powertrain: None,
            tires: vec![None, None]
        }
    );
}

#[test]
fn the_created_powertrain_and_tires_step_as_the_vehicle_composed_by_hand() {
    let mut a = manifest_scene(MANIFEST, true, true).unwrap();
    let mut b = by_hand();
    assert_eq!(a.car.car, b.car.car);
    assert_eq!(a.car.simple_powertrain(), b.car.simple_powertrain());
    for &wheel in &a.car.car.wheels {
        assert_eq!(a.world.tmeasy_model(wheel), b.world.tmeasy_model(wheel));
        assert_eq!(a.world.tire_force_lag(wheel), Some(true));
    }
    for k in 0..400 {
        let throttle = if k < 100 { 0. } else { 0.3 };
        step(&mut a, throttle);
        step(&mut b, throttle);
    }
    assert!(
        a.car
            .simple_powertrain()
            .unwrap()
            .queries()
            .motorshaft_speed
            > 0.
    );
    assert!(
        a.links.checkpoint(&a.world, &a.train).unwrap()
            == b.links.checkpoint(&b.world, &b.train).unwrap()
    );
}

#[test]
fn the_vehicle_matches_the_compiled_vehicle_of_wheeled_simple_map() {
    let s = manifest_scene(MANIFEST, true, true).unwrap();
    let first: Vec<f64> = include_str!("wheeled-simple-map.csv")
        .lines()
        .next()
        .unwrap()
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
    let n = first[1] as usize;
    let masses: f64 = (0..n)
        .filter(|&i| first[3 + 9 * i] == 0.)
        .map(|i| first[2 + 9 * i])
        .sum();
    let rust: f64 = s
        .world
        .bodies()
        .iter()
        .filter(|b| !b.fixed)
        .map(|b| b.mass())
        .sum();
    assert!(
        (rust - masses).abs() <= 1e-9 * masses,
        "{rust} against {masses}"
    );
    let m = first[2 + 9 * n] as usize;
    let inertias = &first[3 + 9 * n..3 + 9 * n + m];
    let shafts: Vec<f64> = s.train.shafts.iter().map(|x| x.inertia).collect();
    assert_eq!(shafts, inertias);
}

#[test]
fn without_the_flags_the_keys_are_ignored() {
    let s = manifest_scene(MANIFEST, false, false).unwrap();
    assert!(s.car.simple_powertrain().is_none() && s.car.power.is_none());
    for &wheel in &s.car.car.wheels {
        assert!(s.world.tmeasy_model(wheel).is_none());
    }
    let texts = texts();
    let spec = VehicleSpec::from_json(MANIFEST, &catalog(&texts)).unwrap();
    let (mut world, mut train, mut links) = empty();
    let plain =
        WheeledVehicle::install(&spec, None, (&mut world, &mut train, &mut links), FRAME, 0.)
            .unwrap();
    assert_eq!(plain.car, s.car.car);
    assert!(
        links.checkpoint(&world, &train).unwrap()
            == s.links.checkpoint(&s.world, &s.train).unwrap()
    );
    // Only one of the flags.
    let tires = manifest_scene(MANIFEST, false, true).unwrap();
    assert!(
        tires.car.simple_powertrain().is_none()
            && tires.world.tmeasy_model(tires.car.car.wheels[0]).is_some()
    );
    let power = manifest_scene(MANIFEST, true, false).unwrap();
    assert!(
        power.car.simple_powertrain().is_some()
            && power.world.tmeasy_model(power.car.car.wheels[0]).is_none()
    );
}

#[test]
fn invalid_manifests_and_missing_files_leave_the_systems_unchanged() {
    let pac = MANIFEST.replace(
        "sedan/tire/Sedan_TMeasyTire.json",
        "sedan/tire/Sedan_Pac02Tire.json",
    );
    let half = MANIFEST.replace(
        "\"Transmission Input File\": \"sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json\"",
        "\"Clutch\": 1",
    );
    let output = MANIFEST.replace("\"Output\": false", "\"Output\": 0");
    let tire_number = MANIFEST.replace(
        "\"Tire Input File\": \"sedan/tire/Sedan_TMeasyTire.json\"",
        "\"Tire Input File\": 3",
    );
    let shafts = MANIFEST.replace(
        "Sedan_AutomaticTransmissionSimpleMap.json",
        "Sedan_ManualTransmissionShafts.json",
    );
    let mut texts = texts();
    texts.push((
        "sedan/tire/Sedan_Pac02Tire.json",
        data("sedan/tire/Sedan_Pac02Tire.json"),
    ));
    texts.push((
        "sedan/powertrain/Sedan_ManualTransmissionShafts.json",
        data("sedan/powertrain/Sedan_ManualTransmissionShafts.json"),
    ));
    let full = catalog(&texts);
    let mut no_engine = full.clone();
    no_engine.remove("sedan/powertrain/Sedan_EngineSimpleMap.json");
    for (manifest, parts, power, tires) in [
        (pac.as_str(), &full, true, true),
        (half.as_str(), &full, false, false),
        (output.as_str(), &full, false, false),
        (tire_number.as_str(), &full, false, false),
        (shafts.as_str(), &full, true, false),
        (MANIFEST, &no_engine, true, false),
    ] {
        let (mut world, mut train, mut links) = empty();
        let before = links.checkpoint(&world, &train).unwrap();
        let car = WheeledVehicle::from_manifest(
            manifest,
            parts,
            power,
            tires,
            (&mut world, &mut train, &mut links),
            FRAME,
            0.,
        );
        assert!(car.is_none());
        assert!(links.checkpoint(&world, &train).unwrap() == before);
    }
    // The other tire template and the missing engine are no error when their flag is false.
    assert!(manifest_scene(&pac, true, false).is_some());
    let (mut world, mut train, mut links) = empty();
    assert!(WheeledVehicle::from_manifest(
        MANIFEST,
        &no_engine,
        false,
        true,
        (&mut world, &mut train, &mut links),
        FRAME,
        0.
    )
    .is_some());
}
