//! `WheeledVehicle::save_state` and `restore_state` with a checkpoint of the
//! coupled scene (`Couplings::checkpoint` and `restore`): the drive mode, the
//! parking flag, the disconnect flag and the chassis loads, which the world
//! and the train do not hold, come back with it, and the restored vehicle
//! continues bit for bit. The C++ vehicle checkpoint
//! (`ChVehicle::WriteCheckpoint`) holds component states only. The scene is
//! the HMMWV of wheeled_parking.rs, whose HMMWV_ThreeLinkIRS rear suspension
//! the parking brake locks.
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, System},
    powertrain::{DriveMode, ShaftPowertrainSpec},
    shaft::checkpoint::Train,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::TMeasyTire,
    wheeled::{ChassisLoad, VehicleSpec, WheeledVehicle},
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
    "suspension/HMMWV_ThreeLinkIRS",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
    "driveline/HMMWV_Driveline4WD",
];

fn scene(gravity: Vec3) -> (System, Train, Couplings, WheeledVehicle) {
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("hmmwv/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let file = data("vehicle/HMMWV_Vehicle_4WD").replace(
        "hmmwv/suspension/HMMWV_DoubleWishboneRear.json",
        "hmmwv/suspension/HMMWV_ThreeLinkIRS.json",
    );
    let spec = VehicleSpec::from_json(&file, &parts).unwrap();
    let power = ShaftPowertrainSpec::from_json(
        &data("powertrain/HMMWV_EngineShafts"),
        &data("powertrain/HMMWV_AutomaticTransmissionShafts"),
    )
    .unwrap();
    let mut world = System::new(gravity);
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 150,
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
        0.,
    )
    .unwrap();
    let tire = TMeasyTire::from_json(&data("tire/HMMWV_TMeasyTire")).unwrap();
    for &wheel in &car.car.wheels {
        world.fit_tmeasy(wheel, tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
    }
    (world, train, links, car)
}

fn run(
    world: &mut System,
    train: &mut Train,
    links: &mut Couplings,
    car: &mut WheeledVehicle,
    steps: usize,
    throttle: f64,
) {
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(throttle) && d.set_steering(0.2));
    for _ in 0..steps {
        car.synchronize(world, train, &d).unwrap();
        car.advance(world, train, links, 1e-3).unwrap();
    }
}

#[test]
fn a_restored_vehicle_continues_bit_for_bit() {
    let (mut world, mut train, mut links, mut car) = scene(-9.81 * Vec3::Z);
    run(&mut world, &mut train, &mut links, &mut car, 200, 0.5);
    car.set_drive_mode(&mut train, DriveMode::Reverse).unwrap();
    car.set_aerodynamic_drag(&mut world, 0.5, 5., 1.2).unwrap();
    let side = ChassisLoad {
        force: Vec3::new(0., 300., 0.),
        point: Vec3::new(0.5, 0., 0.2),
        torque: Vec3::new(0., 0., 40.),
    };
    assert_eq!(
        car.add_named_external_load(&mut world, "côté", side),
        Some(1)
    );
    car.apply_parking_brake(&mut world, true).unwrap();
    run(&mut world, &mut train, &mut links, &mut car, 30, 0.3);
    let saved = links.checkpoint(&world, &train).unwrap();
    let state = car.save_state().unwrap();
    let (mut w2, mut t2, mut l2, mut c2) =
        (world.clone(), train.clone(), links.clone(), car.clone());
    run(&mut w2, &mut t2, &mut l2, &mut c2, 150, 0.3);
    let reference = l2.checkpoint(&w2, &t2).unwrap();

    // A detour changes every flag and adds a load; the restore takes it back.
    car.apply_parking_brake(&mut world, false).unwrap();
    car.set_drive_mode(&mut train, DriveMode::Forward).unwrap();
    car.add_external_load(&mut world, ChassisLoad::default())
        .unwrap();
    car.disconnect_driveline(&mut train).unwrap();
    run(&mut world, &mut train, &mut links, &mut car, 40, 0.8);
    let (links, world, train) = Couplings::restore(&saved).unwrap();
    let (mut links, mut world, mut train) = (links, world, train);
    car.restore_state(&state, &world, &train).unwrap();
    assert_eq!(car.external_load_name(0), Some("Chassis_drag"));
    assert_eq!(car.external_load_name(1), Some("côté"));
    assert_eq!(car.external_load_name(2), None);
    assert!(car.parking_brake() && car.drive_mode() == DriveMode::Reverse);
    assert!(!car.is_driveline_disconnected());
    run(&mut world, &mut train, &mut links, &mut car, 150, 0.3);
    assert!(links.checkpoint(&world, &train).unwrap() == reference);
    car.set_external_load(1, ChassisLoad::default()).unwrap();
    assert_eq!(car.external_load_name(1), Some("côté"));
    assert!(car
        .add_named_external_load(&mut world, &"é".repeat(2049), side)
        .is_none());
    assert_eq!(car.add_external_load(&mut world, side), Some(2));
    assert_eq!(car.external_load_name(2), Some(""));
    car.apply_parking_brake(&mut world, false).unwrap();
}

#[test]
fn restore_state_refuses_a_state_that_does_not_match() {
    let (mut world, mut train, _, mut car) = scene(-9.81 * Vec3::Z);
    let free = car.save_state().unwrap();
    car.apply_parking_brake(&mut world, true).unwrap();
    car.set_drive_mode(&mut train, DriveMode::Reverse).unwrap();
    car.set_aerodynamic_drag(&mut world, 0.5, 5., 1.2).unwrap();
    let parked = car.save_state().unwrap();
    let before = format!("{car:?}");
    // The free state against a locked world in reverse, the parked state
    // against the world at installation, damaged and trailing bytes.
    assert!(car.restore_state(&free, &world, &train).is_none());
    let (fresh_world, fresh_train, _, _) = scene(-9.81 * Vec3::Z);
    assert!(car
        .restore_state(&parked, &fresh_world, &fresh_train)
        .is_none());
    let mut damaged = parked.clone();
    damaged[13] ^= 1;
    assert!(car.restore_state(&damaged, &world, &train).is_none());
    assert!(car.restore_state(&[], &world, &train).is_none());
    assert_eq!(format!("{car:?}"), before);
    car.restore_state(&parked, &world, &train).unwrap();
    assert_eq!(format!("{car:?}"), before);
}

/// A gear selected on the train directly keeps the drive mode, as
/// ChTransmission::SetGear does, and such a state restores.
#[test]
fn a_gear_selected_directly_restores() {
    let (world, mut train, _, mut car) = scene(-9.81 * Vec3::Z);
    let p = car.power.unwrap();
    assert!(train.transmissions[p.transmission].select(0, false));
    let state = car.save_state().unwrap();
    car.restore_state(&state, &world, &train).unwrap();
    assert_eq!(car.drive_mode(), DriveMode::Forward);
}
