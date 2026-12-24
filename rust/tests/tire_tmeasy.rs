//! Prescribed spindle states and tire loads from tire-tmeasy.sh.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    wheel::{TMeasyTire, WheelSpec},
};

const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const TRUCK: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json");
fn passenger() -> String {
    TRUCK
        .replace(
            "\"Vehicle Type\": \"Truck\"",
            "\"Vehicle Type\": \"Passenger\"",
        )
        .replace(
            "\"Load Index\": 108,",
            "\"Inflation Pressure Design [Pa]\": 200000, \"Inflation Pressure Use [Pa]\": 180000,",
        )
        .replace("17167.5", "9000")
}
fn setup(car: bool) -> System {
    let mut world = System::new(Vec3::ZERO);
    let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    let truck = TMeasyTire::from_json(TRUCK).unwrap();
    assert_eq!(truck.nominal_load, 0.5 * 1000. * 9.81);
    if car {
        let id = world.add_wheel(id, rim, 0., None).unwrap();
        assert_eq!(world.tmeasy_bristles(id), None);
        world
            .fit_tmeasy(id, TMeasyTire::from_json(&passenger()).unwrap())
            .unwrap();
    } else {
        world.add_tmeasy_wheel(id, rim, 0., truck).unwrap();
    }
    let before = world.checkpoint().unwrap();
    assert!(world.fit_tmeasy(0, truck).is_none());
    assert_eq!(world.checkpoint().unwrap(), before);
    assert!((world.bodies()[0].mass() - 66.4).abs() < 1e-13);
    world
}

#[test]
fn loads_and_history_match_chrono() {
    let mut rows = include_str!("tire-tmeasy.csv").lines();
    for pattern in 0..2 {
        let mut world = setup(pattern == 1);
        for step in 0..48 {
            let r: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(r.len(), 19);
            assert_eq!(&r[..2], &[f64::from(pattern), f64::from(step)]);
            let dt = r[2];
            let v = Vec3::new(r[5], r[6], r[7]);
            let body = world.body_mut(0).unwrap();
            body.position = Vec3::Z * r[3];
            body.orientation = Quat::from_axis_angle(Vec3::X, r[4]);
            body.velocity = v;
            body.angular_velocity = body.orientation.rotate(r[8] * Vec3::Y);
            assert!(world.set_wheel_road(0, Vec3::ZERO, Vec3::Z, r[9]));
            let saved = world.checkpoint().unwrap();
            let s = world.wheel_state(0).unwrap();
            assert_eq!(world.wheel_state(0), Some(s));
            if step == 9 {
                assert!(world.step(f64::MAX).is_err());
            }
            assert_eq!(world.checkpoint().unwrap(), saved);
            let mut replay = System::from_checkpoint(&saved).unwrap();
            replay.step(dt).unwrap();
            world.step(dt).unwrap();
            assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
            let b = world.tmeasy_bristles(0).unwrap();
            let actual = [
                s.depth, s.force.x, s.force.y, s.force.z, s.moment.x, s.moment.y, s.moment.z, b[0],
                b[1],
            ];
            for (i, (&a, &e)) in actual.iter().zip(&r[10..]).enumerate() {
                let tolerance = if i == 0 || i >= 7 { 1e-13 } else { 1e-9 };
                assert!(
                    (a - e).abs() < tolerance,
                    "pattern {pattern}, step {step} column {i}: {a} vs {e}"
                );
            }
            let body = &world.bodies()[0];
            assert!(((body.velocity - v) * body.mass() - s.force * dt).norm() < 1e-11);
            if step == 14 {
                assert_eq!(b, [0.; 2]);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_parameters_do_not_mount() {
    for bad in [
        TRUCK.replace("108,", "108.5,"),
        TRUCK.replace("108,", "4294967296,"),
        TRUCK.replace("0.2095", "0.48"),
        TRUCK.replace("108,", "108, \"Parameters\": {},"),
        TRUCK.replace("0.8,", "0,"),
    ] {
        assert!(TMeasyTire::from_json(&bad).is_none());
    }
    let mut world = setup(false);
    let saved = world.checkpoint().unwrap();
    let mut t = TMeasyTire::from_json(TRUCK).unwrap();
    t.stiffness = f64::NAN;
    assert!(world
        .add_tmeasy_wheel(0, WheelSpec::from_json(WHEEL).unwrap(), 0., t)
        .is_none());
    assert_eq!(world.checkpoint().unwrap(), saved);
}

#[test]
fn bristles_commit_together_and_invalid_mounts_are_rejected() {
    let mut world = setup(false);
    let tire = TMeasyTire::from_json(TRUCK).unwrap();
    let second = world
        .add_tmeasy_wheel(0, WheelSpec::from_json(WHEEL).unwrap(), 0., tire)
        .unwrap();
    let body = world.body_mut(0).unwrap();
    body.position = Vec3::Z * 0.45;
    body.velocity = Vec3::X * 0.1;
    body.angular_velocity = Vec3::Y * 0.05;
    let before = world.tmeasy_kinematics(0).unwrap();
    // The second wheel's road sample overflows the terrain's float
    // friction output after the first wheel has evaluated a trial update.
    assert!(world.set_wheel_road(second, Vec3::ZERO, Vec3::Z, f64::MAX));
    assert!(world.step(0.001).is_err());
    assert_eq!(world.tmeasy_bristles(0), Some([0.; 2]));
    assert_eq!(world.tmeasy_kinematics(0), Some(before));
    assert!(world.set_wheel_road(second, -Vec3::Z, Vec3::Z, 0.8));
    world.step(0.001).unwrap();
    assert!(world.tmeasy_bristles(0).unwrap()[0] > 0.);
    assert_eq!(world.tmeasy_bristles(second), Some([0.; 2]));
    let bytes = world.checkpoint().unwrap();
    // WH01, count, spindle, offset, tire tag, override flag, 11 doubles,
    // passenger flag, two bristle displacements, then compressed radius.
    let tag = bytes.windows(4).position(|s| s == b"WH01").unwrap() + 4 + 4 + 4 + 8;
    assert_eq!(bytes[tag], 2 | 0x10);
    // Give every synthetic record a valid envelope to test the wheel
    // reader itself, including records written before radius tracking.
    let seal = |bytes: &mut [u8]| {
        let (payload, checksum) = bytes.split_at_mut(bytes.len() - 4);
        let mut crc = u32::MAX;
        for &value in payload.iter() {
            crc ^= u32::from(value);
            for _ in 0..8 {
                crc = (crc >> 1) ^ if crc & 1 != 0 { 0xedb88320 } else { 0 };
            }
        }
        checksum.copy_from_slice(&(!crc).to_le_bytes());
    };
    let mut corrupt = bytes.clone();
    corrupt[tag] = 3;
    seal(&mut corrupt);
    assert!(System::from_checkpoint(&corrupt).is_none());
    let start = tag + 2 + 11 * 8 + 1;
    let radius = start + 2 * 8;
    for bad in [0., -1., f64::INFINITY, f64::NAN, 1.] {
        let mut corrupt = bytes.clone();
        corrupt[radius..radius + 8].copy_from_slice(&bad.to_le_bytes());
        seal(&mut corrupt);
        assert!(System::from_checkpoint(&corrupt).is_none());
    }
    // Malformed retained contact directions must not survive a restart.
    for bad in [0., f64::NAN, f64::INFINITY, 1.1] {
        let mut corrupt = bytes.clone();
        corrupt[tag] |= 0x40;
        let heading = radius + 8;
        corrupt.splice(
            heading..heading,
            [bad, 0., 0.].into_iter().flat_map(f64::to_le_bytes),
        );
        seal(&mut corrupt);
        assert!(System::from_checkpoint(&corrupt).is_none());
    }
    let mut legacy = bytes.clone();
    legacy[tag] = 2;
    legacy.drain(radius..radius + 8);
    seal(&mut legacy);
    let old = System::from_checkpoint(&legacy).unwrap();
    assert_eq!(legacy, old.checkpoint().unwrap());
    assert_eq!(old.tmeasy_bristles(0), world.tmeasy_bristles(0));
    assert_ne!(old.tmeasy_kinematics(0), world.tmeasy_kinematics(0));
    let mut corrupt = bytes;
    corrupt[start..start + 8].copy_from_slice(&f64::NAN.to_le_bytes());
    seal(&mut corrupt);
    assert!(System::from_checkpoint(&corrupt).is_none());
}

#[test]
fn nominal_slip_uses_committed_radius_and_resets_on_separation() {
    let mut world = setup(false);
    let radius = 0.4699;
    let pose = |world: &mut System, depth, vx, vz| {
        let body = world.body_mut(0).unwrap();
        body.position = (radius - depth) * Vec3::Z;
        body.velocity = Vec3::new(vx, 0., vz);
        body.orientation = Quat::IDENTITY;
        body.angular_velocity = 4. * Vec3::Y;
    };
    // A rapid rise suppresses force, but a geometric overlap still updates
    // the radius used on the next step.
    pose(&mut world, 0.03, 2., 10.);
    assert_eq!(world.wheel_state(0).unwrap().force, Vec3::ZERO);
    let unloaded = world.tmeasy_kinematics(0).unwrap();
    assert!((unloaded.longitudinal_slip - (2. * radius - 1.)).abs() < 1e-14);
    world.step(0.001).unwrap();
    let saved = world.checkpoint().unwrap();
    let mut copy = System::from_checkpoint(&saved).unwrap();
    for system in [&mut world, &mut copy] {
        pose(system, 0.06, -2., 0.);
        let loaded = system.tmeasy_kinematics(0).unwrap();
        assert!((loaded.longitudinal_slip - (2. * unloaded.effective_radius + 1.)).abs() < 1e-14);
        assert_ne!(loaded.effective_radius, unloaded.effective_radius);
        pose(system, 0.06, 1e-4, 0.);
        assert_eq!(system.tmeasy_kinematics(0).unwrap().longitudinal_slip, 0.);
        pose(system, -0.1, 2., 0.);
        assert_eq!(system.tmeasy_kinematics(0).unwrap().longitudinal_slip, 0.);
        system.step(0.001).unwrap();
        pose(system, 0.03, 2., 10.);
        assert_eq!(system.tmeasy_kinematics(0).unwrap(), unloaded);
    }
    assert_eq!(world.checkpoint().unwrap(), copy.checkpoint().unwrap());
}

#[test]
fn reported_slip_uses_last_accepted_contact_in_flight() {
    let mut world = setup(false);
    assert_eq!(world.tmeasy_reported_slip(1), None);
    let body = world.body_mut(0).unwrap();
    body.position = 0.45 * Vec3::Z;
    body.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
    body.velocity = Vec3::Y;
    // Previewing contact must not commit a new heading.
    assert_eq!(world.tmeasy_reported_slip(0), Some(-1.));
    world.body_mut(0).unwrap().position = Vec3::Z;
    assert_eq!(world.tmeasy_reported_slip(0), Some(0.));
    world.body_mut(0).unwrap().position = 0.45 * Vec3::Z;
    world.step(0.001).unwrap();
    let body = world.body_mut(0).unwrap();
    body.position = Vec3::Z;
    body.orientation = Quat::IDENTITY;
    body.angular_velocity = Vec3::ZERO;
    body.velocity = Vec3::Y;
    assert_eq!(world.tmeasy_kinematics(0).unwrap().longitudinal_slip, 0.);
    assert_eq!(world.tmeasy_reported_slip(0), Some(-1.));
    world.step(0.001).unwrap();
    // A failed contact at a different yaw must leave the stored axis alone.
    world.body_mut(0).unwrap().position = 0.45 * Vec3::Z;
    let before = world.checkpoint().unwrap();
    assert!(world.step(f64::MAX).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
    world.body_mut(0).unwrap().position = Vec3::Z;
    assert_eq!(world.tmeasy_reported_slip(0), Some(-1.));
}

#[test]
fn a_load_index_beyond_the_table_takes_the_last_load() {
    // ChTMeasyTire::GetTireMaxLoad uses the last entry, 136000 kg, for an
    // index past the end of its table (ChTMeasyTire.cpp:475-479).
    let tire = |index: &str| TMeasyTire::from_json(&TRUCK.replace("\"Load Index\": 108", index));
    for index in [
        "\"Load Index\": 279",
        "\"Load Index\": 280",
        "\"Load Index\": 4000000000",
    ] {
        assert_eq!(
            tire(index).unwrap().nominal_load,
            0.5 * 136000. * 9.81,
            "{index}"
        );
    }
    assert_eq!(
        tire("\"Load Index\": 278").unwrap().nominal_load,
        0.5 * 132000. * 9.81
    );
    // GetUint takes neither a fraction, a negative value nor one above u32.
    for index in [
        "\"Load Index\": 108.5",
        "\"Load Index\": -1",
        "\"Load Index\": 4294967296",
    ] {
        assert!(tire(index).is_none(), "{index}");
    }
}
