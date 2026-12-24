//! Shaft powertrains assembled from Chrono vehicle component files.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    math::Vec3,
    physics::{Body, System},
    powertrain::{ShaftPowertrain, ShaftPowertrainSpec},
    shaft::{checkpoint::Train, Link, Shaft},
};
use std::f64::consts::PI;

macro_rules! vehicle {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/", $path))
    };
}
const ENGINE: &str = vehicle!("hmmwv/powertrain/HMMWV_EngineShafts.json");
const AUTO: &str = vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json");
const SEDAN: &str = vehicle!("sedan/powertrain/Sedan_EngineShafts.json");
const MANUAL: &str = vehicle!("sedan/powertrain/Sedan_ManualTransmissionShafts.json");
const DT: f64 = 0.01;

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-7, "{actual} vs {expected}");
}
fn setup(fixed: bool) -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    let mut body = Body::new(100., Vec3::ZERO).unwrap();
    body.inertia = Vec3::new(40., 50., 60.);
    body.fixed = fixed;
    world.add_body(body);
    let train = Train {
        shafts: vec![Shaft {
            inertia: 2.,
            angle: 0.,
            speed: 0.,
            torque: 0.,
            fixed: false,
        }],
        ..Train::default()
    };
    (world, train, Couplings::default())
}
fn installed(
    engine: &str,
    transmission: &str,
    fixed: bool,
) -> (System, Train, Couplings, ShaftPowertrain) {
    let (world, mut train, mut couplings) = setup(fixed);
    let spec = ShaftPowertrainSpec::from_json(engine, transmission)
        .unwrap_or_else(|| panic!("{engine}\n{transmission}"));
    let p = spec
        .install(&world, &mut train, &mut couplings, 0, 0)
        .unwrap();
    (world, train, couplings, p)
}

#[test]
fn nineteen_bundled_components_assemble_and_step() {
    let fixtures = [
        (
            vehicle!("M113/powertrain/M113_EngineShafts.json"),
            vehicle!("M113/powertrain/M113_AutomaticTransmissionShafts.json"),
            false,
        ),
        (
            vehicle!("M113_RS/powertrain/M113_EngineShafts.json"),
            vehicle!("M113_RS/powertrain/M113_AutomaticTransmissionShafts.json"),
            false,
        ),
        (
            vehicle!("Nissan_Patrol/json/suv_EngineShafts.json"),
            vehicle!("Nissan_Patrol/json/suv_AutomaticTransmissionShafts.json"),
            false,
        ),
        (
            SEDAN,
            vehicle!("audi/json/audi_ManualTransmissionShafts.json"),
            true,
        ),
        (
            vehicle!("fmi/powertrain/EngineShafts.json"),
            vehicle!("fmi/powertrain/AutomaticTransmissionShafts.json"),
            false,
        ),
        (
            vehicle!("fmi/wheeled_vehicle_ptrain/EngineShafts.json"),
            vehicle!("fmi/wheeled_vehicle_ptrain/AutomaticTransmissionShafts.json"),
            false,
        ),
        (
            vehicle!("generic/powertrain/EngineShafts.json"),
            vehicle!("generic/powertrain/AutomaticTransmissionShafts.json"),
            false,
        ),
        (
            vehicle!("hmmwv/powertrain/HMMWV_EngineShafts.json"),
            vehicle!("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"),
            false,
        ),
        (
            vehicle!("mtv/powertrain/FMTV_EngineShafts.json"),
            vehicle!("mtv/powertrain/FMTV_AutomaticTransmissionShafts.json"),
            false,
        ),
        (
            vehicle!("sedan/powertrain/Sedan_EngineShafts.json"),
            vehicle!("sedan/powertrain/Sedan_ManualTransmissionShafts.json"),
            true,
        ),
    ];
    for (engine, transmission, manual) in fixtures {
        let (mut world, mut train, mut c, p) = installed(engine, transmission, true);
        assert_eq!(train.shafts.len(), 4);
        let e = &train.engines[p.engine];
        assert_eq!(e.shafts, [p.motor, p.block]);
        close(e.throttle, 0.);
        let t = &train.transmissions[p.transmission];
        assert_eq!(t.shafts, [p.input, 0, p.block]);
        assert_eq!(t.gear, 1);
        assert_eq!(t.automatic, !manual);
        assert_eq!(p.clutch.is_some(), manual);
        assert_eq!(p.converter.is_some(), !manual);
        if let Some(id) = p.converter {
            assert_eq!(train.converters[id].shafts, [p.motor, p.input, p.block]);
        }
        let Coupling::Rotation { body, shaft, axis } = c.links[p.coupling] else {
            panic!()
        };
        assert_eq!((body, shaft, axis), (0, p.block, Vec3::X));
        train.engines[p.engine].throttle = 0.5;
        c.step(&mut world, &mut train, DT).unwrap();
        assert!(c.checkpoint(&world, &train).is_some());
    }
}

#[test]
fn converter_stall_torque_drives_first_gear_and_reacts_on_a_free_chassis() {
    let (mut world, mut train, mut c, p) = installed(ENGINE, AUTO, false);
    close(train.shafts[p.motor].inertia, 1.6);
    close(train.shafts[p.block].inertia, 21.);
    close(train.shafts[p.input].inertia, 0.3);
    close(train.shafts[0].inertia, 2.5);
    let t = &train.transmissions[p.transmission];
    close(t.upshift, 2500. * PI / 30.);
    close(t.downshift, 1200. * PI / 30.);
    close(t.latency, 1.);
    train.engines[p.engine].throttle = 1.;
    let speed = 1000. * PI / 30.;
    train.shafts[p.motor].speed = speed;
    let pump = (speed / 15.).powi(2);
    let before = c.checkpoint(&world, &train).unwrap();
    c.step(&mut world, &mut train, DT).unwrap();
    let s = &train.shafts;
    close(s[p.motor].speed, speed + DT * (579. - 50. - pump) / 1.6);
    let block = world.body(0).unwrap().angular_velocity.x;
    assert!(block < 0.);
    close(s[p.block].speed, block);
    close(s[0].speed - block, 0.2 * (s[p.input].speed - block));
    let output = train.transmissions[p.transmission].output_torque;
    close(s[0].speed * 2.5, DT * output);
    close(s[p.input].speed * 0.3, DT * (2. * pump - 0.2 * output));
    close(
        40. * block + s.iter().map(|x| x.inertia * x.speed).sum::<f64>(),
        1.6 * speed,
    );
    let (mut replay, mut w, mut tr) = Couplings::restore(&before).unwrap();
    replay.step(&mut w, &mut tr, DT).unwrap();
    assert_eq!(
        replay.checkpoint(&w, &tr).unwrap(),
        c.checkpoint(&world, &train).unwrap()
    );
}

#[test]
fn manual_clutch_reflects_drive_inertia_then_disconnects_the_engine() {
    let (mut world, mut train, mut c, p) = installed(SEDAN, MANUAL, true);
    let id = p.clutch.unwrap();
    let Link::Clutch {
        capacity,
        modulation,
        ..
    } = train.links[id]
    else {
        panic!()
    };
    close(capacity, 500.);
    close(modulation, 1.);
    train.engines[p.engine].throttle = 1.;
    c.step(&mut world, &mut train, DT).unwrap();
    let speed = 104.64 * DT / (0.075 + 0.05 + 0.05 + 2.05 * 0.265 * 0.265);
    close(train.shafts[p.motor].speed, speed);
    close(train.shafts[p.input].speed, speed);
    close(train.shafts[0].speed, 0.265 * speed);
    let Link::Clutch { modulation, .. } = &mut train.links[id] else {
        panic!()
    };
    *modulation = 0.;
    c.step(&mut world, &mut train, DT).unwrap();
    close(train.reactions[id], 0.);
    assert!(train.shafts[p.motor].speed > speed);
    close(train.shafts[0].speed, 0.265 * speed);
    assert!(train.transmissions[p.transmission].select(-1, false));
    c.step(&mut world, &mut train, DT).unwrap();
    close(train.shafts[0].speed, -0.333 * train.shafts[p.input].speed);
}

#[test]
fn invalid_parameters_and_installation_leave_the_train_unchanged() {
    for bad in [
        ENGINE.replace("1.1,", "0,"),
        ENGINE.replace("Torque Map", "Unknown"),
        AUTO.to_owned(),
    ] {
        assert!(ShaftPowertrainSpec::from_json(&bad, AUTO).is_none());
    }
    for bad in [
        MANUAL.replace("500", "-1"),
        AUTO.replace("2500", "900"),
        AUTO.replace("15.00", "0"),
        AUTO.replace("0.3,", "-1,"),
        ENGINE.to_owned(),
    ] {
        assert!(
            ShaftPowertrainSpec::from_json(ENGINE, &bad).is_none(),
            "{bad}"
        );
    }
    let (mut world, mut train, mut c) = setup(false);
    let before = c.checkpoint(&world, &train).unwrap();
    let spec = ShaftPowertrainSpec::from_json(ENGINE, AUTO).unwrap();
    for (body, drive) in [(0, 1), (1, 0)] {
        assert!(spec
            .install(&world, &mut train, &mut c, body, drive)
            .is_none());
        assert_eq!(c.checkpoint(&world, &train).unwrap(), before);
    }
    let p = spec.install(&world, &mut train, &mut c, 0, 0).unwrap();
    train.engines[p.engine].throttle = 0.8;
    let saved = c.checkpoint(&world, &train).unwrap();
    assert!(c.step(&mut world, &mut train, f64::NAN).is_err());
    assert_eq!(c.checkpoint(&world, &train).unwrap(), saved);
}

#[test]
fn automatic_shift_waits_for_latency_and_reads_turbine_speed() {
    let (mut world, mut train, mut c, p) = installed(ENGINE, AUTO, true);
    // At stall on the pump side there is no converter torque. Both gearbox
    // shafts coast at first-gear speeds until the shift clock reaches 1 s.
    train.shafts[p.input].speed = 300.;
    train.shafts[0].speed = 60.;
    train.transmissions[p.transmission].elapsed = 1. - DT;
    c.step(&mut world, &mut train, DT).unwrap();
    assert_eq!(train.transmissions[p.transmission].gear, 1);
    close(train.shafts[p.input].speed, 300.);
    c.step(&mut world, &mut train, DT).unwrap();
    assert_eq!(train.transmissions[p.transmission].gear, 2);
    close(train.transmissions[p.transmission].elapsed, DT);
    close(train.shafts[0].speed, 0.4 * train.shafts[p.input].speed);
}

#[test]
fn rotating_chassis_and_loaded_drive_initialize_first_gear_without_slip() {
    for (engine, transmission, ratio) in [(ENGINE, AUTO, 0.2), (SEDAN, MANUAL, 0.265)] {
        let (mut world, mut train, mut c) = setup(false);
        world.body_mut(0).unwrap().angular_velocity = Vec3::new(2., 3., 4.);
        train.shafts[0].speed = 12.;
        let p = ShaftPowertrainSpec::from_json(engine, transmission)
            .unwrap()
            .install(&world, &mut train, &mut c, 0, 0)
            .unwrap();
        close(train.shafts[p.block].speed, 2.);
        close(train.shafts[p.input].speed, 2. + 10. / ratio);
        close(train.shafts[p.motor].speed, train.shafts[p.input].speed);
    }
}

#[test]
fn controls_select_modes_and_guard_against_stale_component_handles() {
    let (world, mut train, c, p) = installed(ENGINE, AUTO, true);
    assert!(p.set_controls(&mut train, 0.8, Some(-1), 0.));
    close(train.engines[p.engine].throttle, 0.8);
    assert!(!train.transmissions[p.transmission].automatic);
    assert_eq!(train.transmissions[p.transmission].gear, -1);
    assert!(p.set_controls(&mut train, 0.5, None, 0.));
    assert!(train.transmissions[p.transmission].automatic);
    // ChAutomaticTransmissionShafts::Synchronize does not read the clutch input.
    let mut pressed = train.clone();
    assert!(p.set_controls(&mut pressed, 0.25, None, 0.5));
    assert!(p.set_controls(&mut train, 0.25, None, 0.));
    let before = c.checkpoint(&world, &train).unwrap();
    assert_eq!(c.checkpoint(&world, &pressed).unwrap(), before);
    for (throttle, gear, pedal) in [
        (0., None, 1.5),
        (0., Some(-2), 0.),
        (0., Some(4), 0.),
        (1.1, Some(1), 0.),
        (f64::NAN, None, 0.),
    ] {
        assert!(!p.set_controls(&mut train, throttle, gear, pedal));
        assert_eq!(c.checkpoint(&world, &train).unwrap(), before);
    }
    let (world, mut manual, c, m) = installed(SEDAN, MANUAL, true);
    let id = m.clutch.unwrap();
    for (gear, pedal, expected) in [(1, 0.25, 0.75), (0, 0., 0.), (-1, 0.6, 0.4), (6, 1., 0.)] {
        assert!(m.set_controls(&mut manual, 0.2, Some(gear), pedal));
        assert_eq!(manual.transmissions[m.transmission].gear, gear);
        let Link::Clutch { modulation, .. } = manual.links[id] else {
            panic!()
        };
        close(modulation, expected);
    }
    // ChManualTransmissionShafts::Synchronize keeps the gear and sets the clutch.
    assert!(m.set_controls(&mut manual, 0.3, None, 0.25));
    assert_eq!(manual.transmissions[m.transmission].gear, 6);
    assert!(!manual.transmissions[m.transmission].automatic);
    let Link::Clutch { modulation, .. } = manual.links[id] else {
        panic!()
    };
    close(modulation, 0.75);
    let before = c.checkpoint(&world, &manual).unwrap();
    assert!(!m.set_controls(&mut manual, 0.3, Some(2), -0.1));
    assert!(!m.set_controls(&mut manual, 0.3, Some(2), 1.1));
    assert!(!p.set_controls(&mut manual, 0.3, Some(1), 0.));
    assert_eq!(c.checkpoint(&world, &manual).unwrap(), before);
}
