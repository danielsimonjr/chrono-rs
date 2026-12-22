//! The tracked vehicle model classes of chrono_models/vehicle (M113 and Marder)
//! against their descriptions in [chrono_rs::vehicle_models], read by the
//! existing track readers. Generator: src/tests/rust/models-tracked.sh, which
//! prints the getters of the real classes and samples their force functors.
//! The rows follow the table order of the m113 and marder descriptions. Columns:
//! index, group, then the numbers of the group (see the generator):
//! 0 shoe, 1 sprocket, 2 track assembly, 3 brake (the `to_numbers` of the
//! readers); 4 track wheel; 5 idler with tensioner forces; 6 suspension with
//! spring torques and shock forces; 7 driveline; 8 chassis; 9 vehicle (track
//! offsets, chassis mass, shoe counts and the sprocket and idler wheel positions
//! after Initialize at the origin).
//!
//! Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
//! The parameters are copied; the forces are linear laws evaluated at the same
//! inputs, and the chassis inertia is combined as CompositeInertia does.
use chrono_rs::{
    chassis::ChassisSpec,
    driveline::track::{
        BandShoe, DamperSuspension, Idler, TrackAssemblyDescription, TrackBrake, TrackDriveline,
        TrackShoe, TrackSprocket, TrackWheel, TrackedVehicleDescription,
    },
    math::{Frame, Quat, Vec3},
    vehicle_models,
};

const TOLERANCE: f64 = 1e-12;

fn read(name: &str) -> Option<String> {
    vehicle_models::json(name)
}

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn material(m: &chrono_rs::physics::Material) -> [f64; 4] {
    let single = |v: Option<f64>| f64::from(v.unwrap() as f32);
    [
        single(m.friction),
        single(m.restitution),
        single(m.stiffness),
        single(m.damping),
    ]
}

/// The numbers of one description, in the layout of the generator.
fn values(group: usize, text: &str) -> Vec<f64> {
    match group {
        0 => match TrackShoe::from_json(text) {
            Some(shoe) => shoe.to_numbers(),
            None => TrackShoe::Band(Box::new(BandShoe::from_json(text).unwrap())).to_numbers(),
        },
        1 => TrackSprocket::from_json(text).unwrap().to_numbers(),
        2 => TrackAssemblyDescription::from_json(text)
            .unwrap()
            .load(read)
            .unwrap()
            .to_numbers(),
        3 => TrackBrake::from_json(text).unwrap().to_numbers().to_vec(),
        4 => {
            let w = TrackWheel::from_json(text).unwrap();
            assert!(w.double);
            let mut v = vec![w.mass];
            v.extend(v3(w.inertia));
            v.extend([w.radius, w.width, w.gap]);
            v.extend(material(&w.material));
            v
        }
        5 => {
            let i = Idler::from_json(text).unwrap();
            let mut v = vec![i.carrier_mass];
            v.extend(v3(i.carrier_inertia));
            v.extend([i.carrier_vis_radius, i.pitch_angle]);
            let chrono_rs::driveline::track::Tensioner::Spring {
                free_length,
                carrier,
                chassis,
                ..
            } = i.tensioner
            else {
                panic!("not a spring tensioner")
            };
            for p in [
                i.carrier_com,
                i.carrier_wheel,
                i.carrier_chassis,
                carrier,
                chassis,
            ] {
                v.extend(v3(p));
            }
            v.push(free_length);
            for dl in [-0.1, 0., 0.05] {
                for rate in [-1., 0., 2.] {
                    v.push(i.tension(free_length + dl, rate).unwrap());
                }
            }
            v
        }
        6 => {
            let s = DamperSuspension::from_json(text).unwrap();
            let mut v = vec![s.arm_mass];
            v.extend(v3(s.arm_inertia));
            v.extend([s.arm_radius, s.rest_angle]);
            let chrono_rs::driveline::track::Shock::Translational { chassis, arm, .. } = s.shock
            else {
                panic!("not a translational shock")
            };
            for p in [s.arm_com, s.arm_chassis, s.arm_wheel, chassis, arm] {
                v.extend(v3(p));
            }
            for angle in [-0.3, 0., 0.2] {
                for rate in [-1., 0., 2.] {
                    v.push(s.loads(angle, rate, 0.).spring_torque);
                }
            }
            for rate in [-0.5, 0., 0.8] {
                v.push(s.loads(0., 0., rate).shock);
            }
            v
        }
        7 => TrackDriveline::from_json(text).unwrap().to_numbers(),
        8 => {
            let c = ChassisSpec::from_json(text).unwrap();
            let p = c.properties;
            let d = c.driver.unwrap();
            let mut v = vec![p.mass, p.com.x, p.com.y, p.com.z];
            v.extend(p.inertia.iter().flatten());
            let q = d.rotation;
            v.extend([d.position.x, d.position.y, d.position.z, q.w, q.x, q.y, q.z]);
            v
        }
        9 => {
            let parts = TrackedVehicleDescription::from_json(text)
                .unwrap()
                .load(read)
                .unwrap();
            let mut v = parts.description.offsets.to_vec();
            v.push(parts.chassis.properties.mass);
            let placed = parts
                .placed(Frame::new(Vec3::ZERO, Quat::IDENTITY))
                .unwrap();
            for (side, [gear, idler]) in placed.into_iter().enumerate() {
                v.push(parts.tracks[side].description.shoes.count as f64);
                v.extend(v3(gear));
                v.extend(v3(idler));
            }
            v
        }
        _ => panic!("unknown group {group}"),
    }
}

/// The tracked descriptions in table order, which is the order of the CSV rows.
fn tracked() -> Vec<&'static str> {
    vehicle_models::classes()
        .into_iter()
        .filter(|(vehicle, class)| {
            // The engines and transmissions have their own replay, models_tracked_powertrain.rs.
            matches!(*vehicle, "m113" | "marder")
                && !class.contains("Engine")
                && !class.contains("Transmission")
        })
        .map(|(_, class)| class)
        .collect()
}

#[test]
fn tracked_models_match_cpp() {
    let text = include_str!("models-tracked.csv");
    let names = tracked();
    assert_eq!(text.lines().count(), names.len());
    let mut worst = 0_f64;
    let mut count = 0;
    let mut groups = [0; 10];
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row[0] as usize, n);
        let group = row[1] as usize;
        groups[group] += 1;
        let name = names[n];
        let actual = values(group, &vehicle_models::json(name).unwrap());
        let expected = &row[2..];
        // A band shoe reader adds its derived geometry after the class numbers.
        if group == 0 && actual[0] == 2. {
            assert!(actual.len() > expected.len(), "{name}");
        } else {
            assert_eq!(actual.len(), expected.len(), "{name}");
        }
        for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
            let err = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(err);
            assert!(err < TOLERANCE, "{name} value {i}: {a} against {e}");
            count += 1;
        }
    }
    // Every group has a row.
    assert!(groups.iter().all(|&g| g > 0), "{groups:?}");
    eprintln!("{count} values, largest relative error {worst:e}");
}

#[test]
fn sides_and_variants_differ() {
    // The right M113 single-pin chain has one more shoe and its road wheels sit
    // further back, so each side has its own description.
    let left =
        TrackAssemblyDescription::from_json(&read("M113_TrackAssemblySinglePinLeft").unwrap())
            .unwrap();
    let right =
        TrackAssemblyDescription::from_json(&read("M113_TrackAssemblySinglePinRight").unwrap())
            .unwrap();
    assert_eq!((left.shoes.count, right.shoes.count), (63, 64));
    assert!(left.suspensions[0].location.x > right.suspensions[0].location.x);
    assert!(left.shoes.bushing.is_none() && left.shoes.rsda.is_none());
    let rsda = TrackAssemblyDescription::from_json(
        &read("M113_TrackAssemblySinglePinBushingsRSDALeft").unwrap(),
    )
    .unwrap();
    assert!(rsda.shoes.bushing.is_some() && rsda.shoes.rsda.is_some());
    // The Marder chain has support rollers.
    let marder =
        TrackAssemblyDescription::from_json(&read("Marder_TrackAssemblySinglePinLeft").unwrap())
            .unwrap();
    assert!(!marder.rollers.is_empty());
}

#[test]
fn unknown_and_broken_parts_are_rejected() {
    assert_eq!(read("M113_TrackAssemblySinglePin"), None);
    assert_eq!(read("M113_Idler"), None);
    // An assembly whose part names a missing description does not load.
    let text = read("M113_TrackAssemblySinglePinLeft").unwrap();
    let description = TrackAssemblyDescription::from_json(&text).unwrap();
    assert!(description
        .load(|f| (f != "M113_Idler_Left").then(|| read(f)).flatten())
        .is_none());
    // A sprocket of the other pin layout is rejected by the single-pin chain.
    assert!(description
        .load(|f| match f {
            "M113_SprocketSinglePinLeft" => read("M113_SprocketDoublePinLeft"),
            _ => read(f),
        })
        .is_none());
}
