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
        10 => {
            let description = TrackAssemblyDescription::from_json(text).unwrap();
            let layers = description.web.unwrap();
            // The steel of the class is the default steel, so the compiled reader, which loses the
            // steel of a file, gives the same belt.
            assert_eq!(layers, layers.compiled());
            let mut numbers = layers.to_numbers();
            for v in &mut numbers[24..] {
                *v = f64::from(*v as f32);
            }
            // The belt of the class has the triangles of its shells for contact.
            numbers.push(1.);
            numbers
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
    let layers = text.lines().filter(|l| l.split(',').nth(1) == Some("10"));
    assert_eq!(text.lines().count(), names.len() + layers.count());
    let mut worst = 0_f64;
    let mut count = 0;
    let mut next = 0;
    let mut groups = [0; 11];
    for line in text.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let n = row[0] as usize;
        let group = row[1] as usize;
        // The layers follow the row of their assembly.
        next += usize::from(group != 10);
        assert_eq!(n + 1, next);
        groups[group] += 1;
        let name = names[n];
        let actual = values(group, &vehicle_models::json(name).unwrap());
        let mut expected = &row[2..];
        // The numbers of an ANCF web end the list of the reader, after its derived geometry.
        if group == 0 && name == "M113_TrackShoeBandANCF" {
            let (shoe, web) = expected.split_at(expected.len() - 4);
            assert_eq!(actual[actual.len() - 5..], [web, &[0.]].concat());
            expected = shoe;
        }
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
    // The table names the brake of BrakeType::SIMPLE, the default type; the
    // M113 classes build it, the Marder classes build the shafts brake whatever
    // the type (the generator checks the classes); the other brake loads in its place.
    let brake = |d: &TrackAssemblyDescription| {
        TrackBrake::from_json(&read(&d.brake).unwrap())
            .unwrap()
            .to_numbers()[0]
    };
    assert_eq!(brake(&left), 0.);
    let shafts = left
        .load(|f| {
            read(if f == "M113_BrakeSimple" {
                "M113_BrakeShafts"
            } else {
                f
            })
        })
        .unwrap();
    assert_eq!(shafts.brake.to_numbers()[0], 1.);
    // The Marder chain has support rollers.
    let marder =
        TrackAssemblyDescription::from_json(&read("Marder_TrackAssemblySinglePinLeft").unwrap())
            .unwrap();
    assert!(!marder.rollers.is_empty());
    assert_eq!(brake(&marder), 0.);
}

/// BrakeType: the M113 and Marder track assemblies take a brake type and build
/// the same brake for both (M113_TrackAssemblySinglePin.cpp:62, Marder_TrackAssemblySinglePin.cpp:74).
/// [vehicle_models::tracked_json] gives the brake of the requested type, and with
/// `compiled_quirks` the brake that the classes build.
#[test]
fn brake_type_selects_the_brake() {
    use vehicle_models::BrakeType::{Shafts, Simple};
    let kind = |name: &str, brake, quirks| {
        let text = vehicle_models::tracked_json(name, brake, quirks).unwrap();
        let assembly = TrackAssemblyDescription::from_json(&text).unwrap();
        let parts = assembly
            .load(|f| vehicle_models::tracked_json(f, brake, quirks))
            .unwrap();
        parts.brake.to_numbers()
    };
    for name in [
        "M113_TrackAssemblySinglePinLeft",
        "M113_TrackAssemblyDoublePinRight",
        "M113_TrackAssemblyBandBushingLeft",
    ] {
        assert_eq!(kind(name, Simple, false), [0., 10000., 0.], "{name}");
        assert_eq!(kind(name, Shafts, false)[0], 1., "{name}");
        assert_eq!(
            kind(name, Shafts, true),
            kind(name, Simple, false),
            "{name}"
        );
        assert_eq!(
            kind(name, Simple, true),
            kind(name, Simple, false),
            "{name}"
        );
    }
    let marder = "Marder_TrackAssemblySinglePinRight";
    assert_eq!(kind(marder, Simple, false)[0], 0.);
    assert_eq!(kind(marder, Shafts, false)[0], 1.);
    assert_eq!(kind(marder, Simple, true), kind(marder, Shafts, false));
    // The brakes are those of the table.
    let brake = |n: &str| {
        TrackBrake::from_json(&read(n).unwrap())
            .unwrap()
            .to_numbers()
    };
    assert_eq!(kind(marder, Simple, false), brake("Marder_BrakeSimple"));
    assert_eq!(
        kind("M113_TrackAssemblySinglePinLeft", Shafts, false),
        brake("M113_BrakeShafts")
    );
    // Other descriptions are unchanged, and unknown names are rejected.
    for quirks in [false, true] {
        assert_eq!(
            vehicle_models::tracked_json("M113_Idler_Left", Shafts, quirks),
            read("M113_Idler_Left")
        );
        assert_eq!(
            vehicle_models::tracked_json("M113_Idler", Shafts, quirks),
            None
        );
    }
    // A whole vehicle follows the brake type on both sides.
    for (brake, quirks, expected) in [(Shafts, false, 1.), (Simple, false, 0.), (Simple, true, 1.)]
    {
        let parts = TrackedVehicleDescription::from_json(&read("Marder_Vehicle").unwrap())
            .unwrap()
            .load(|f| vehicle_models::tracked_json(f, brake, quirks))
            .unwrap();
        for track in &parts.tracks {
            assert_eq!(track.brake.to_numbers()[0], expected);
        }
    }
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

/// The 127 shoes of M113_Vehicle_SinglePin after Initialize at the origin
/// (models-tracked-shoes.csv: side, index, position, rotation e0..e3) against
/// the single-pin chain that the track descriptions of the table lay out at the
/// track offsets. Tolerance, declared before the comparison: 1e-12 m and 1e-12
/// on the quaternion, with the sign of the quaternion fixed by e0.
#[test]
fn m113_single_pin_shoes_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("models-tracked-shoes.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let parts = TrackedVehicleDescription::from_json(&read("M113_Vehicle_SinglePin").unwrap())
        .unwrap()
        .load(read)
        .unwrap();
    let mut worst = 0_f64;
    let mut n = 0;
    for side in 0..2 {
        let origin = Vec3::new(0., parts.description.offsets[side], 0.);
        let chain = parts.tracks[side]
            .single_pin_spec(origin)
            .unwrap()
            .assemble()
            .unwrap();
        assert!(chain.missing_distance <= 0.);
        for (i, shoe) in chain.shoes.iter().enumerate() {
            let row = &rows[n];
            n += 1;
            assert_eq!((row[0] as usize, row[1] as usize), (side, i));
            let q = shoe.rotation;
            let sign = if (q.w >= 0.) == (row[5] >= 0.) {
                1.
            } else {
                -1.
            };
            let actual = [
                shoe.position.x,
                shoe.position.y,
                shoe.position.z,
                sign * q.w,
                sign * q.x,
                sign * q.y,
                sign * q.z,
            ];
            for (j, (a, e)) in actual.iter().zip(&row[2..]).enumerate() {
                worst = worst.max((a - e).abs());
                assert!(
                    (a - e).abs() < 1e-12,
                    "side {side} shoe {i} field {j}: {a} against {e}"
                );
            }
        }
    }
    assert_eq!(n, rows.len());
    assert_eq!(n, 63 + 64);
    eprintln!("{n} shoes, largest difference {worst:e}");
}

/// Every body of the five vehicles after Initialize at the origin
/// (models-tracked-bodies.csv: vehicle, side, kind, index, mass, centre of mass,
/// reference position and rotation e0..e3) against
/// [TrackedVehicleParts::bodies](chrono_rs::driveline::track::TrackedVehicleParts::bodies)
/// of the vehicle read from the table. Tolerance, declared before the
/// comparison: 1e-12 relative to max(1, |value|), with the sign of the
/// quaternion fixed by its largest component.
#[test]
fn vehicle_bodies_match_cpp() {
    use chrono_rs::driveline::track::BodyKind;
    const VEHICLES: [&str; 5] = [
        "M113_Vehicle_SinglePin",
        "M113_Vehicle_DoublePin",
        "M113_Vehicle_BandBushing",
        "Marder_Vehicle",
        "M113_Vehicle_BandANCF",
    ];
    let rows: Vec<Vec<f64>> = include_str!("models-tracked-bodies.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let kind = |k: BodyKind| k as usize as f64;
    let mut worst = 0_f64;
    let mut compared = 0;
    let mut band = 0;
    for (v, name) in VEHICLES.iter().enumerate() {
        let parts = TrackedVehicleDescription::from_json(&read(name).unwrap())
            .unwrap()
            .load(read)
            .unwrap();
        let bodies = parts
            .bodies(Frame::new(Vec3::ZERO, Quat::IDENTITY))
            .unwrap_or_else(|| panic!("{name}: bodies not placed"));
        let mine: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == v as f64).collect();
        let mut next = bodies.iter();
        for row in &mine {
            band += usize::from([2, 4].contains(&v) && (row[2] == 7. || row[2] == 10.));
            let b = next
                .next()
                .unwrap_or_else(|| panic!("{name}: no body for {row:?}"));
            let side = b.side.map_or(-1., |s| s as f64);
            assert_eq!(
                [side, kind(b.kind), b.index as f64],
                [row[1], row[2], row[3]],
                "{name}"
            );
            let q = b.frame.rotation;
            let big = (0..4)
                .max_by(|&i, &j| row[11 + i].abs().total_cmp(&row[11 + j].abs()))
                .unwrap();
            let sign = if ([q.w, q.x, q.y, q.z][big] >= 0.) == (row[11 + big] >= 0.) {
                1.
            } else {
                -1.
            };
            let p = b.frame.position;
            let actual = [
                b.mass,
                b.com.x,
                b.com.y,
                b.com.z,
                p.x,
                p.y,
                p.z,
                sign * q.w,
                sign * q.x,
                sign * q.y,
                sign * q.z,
            ];
            for (j, (a, e)) in actual.iter().zip(&row[4..]).enumerate() {
                let err = (a - e).abs() / e.abs().max(1.);
                worst = worst.max(err);
                assert!(
                    err < TOLERANCE,
                    "{name} body {row:?} field {j}: {a} against {e}"
                );
            }
            compared += 1;
        }
        assert!(next.next().is_none(), "{name}: more bodies than C++");
    }
    eprintln!("{compared} bodies, largest relative error {worst:e}; {band} band bodies");
    // The 211 band shoes of M113_Vehicle_BandBushing and their 211 web segments, and
    // the 211 treads of M113_Vehicle_BandANCF.
    assert_eq!(band, 3 * 211);
}

/// The M113 tracks, sprocket, shoe and powertrain of the port are read from
/// the table: they equal the descriptions that the C++ classes wrote.
#[test]
fn m113_parts_come_from_the_table() {
    use chrono_rs::driveline::track::{
        DoublePinShoe, DoublePinSpec, DoublePinSprocket, SinglePinSpec,
    };
    use chrono_rs::powertrain::ConfiguredPowertrain;
    let double = TrackedVehicleDescription::from_json(&read("M113_Vehicle_DoublePin").unwrap())
        .unwrap()
        .load(read)
        .unwrap();
    let spec = DoublePinSpec::m113(false).unwrap();
    assert_eq!(
        Some(spec.clone()),
        double.tracks[1].double_pin_spec(Vec3::new(0., double.description.offsets[1], 0.))
    );
    assert_eq!(DoublePinSprocket::m113(), Some(spec.gear));
    assert_eq!(DoublePinShoe::m113(), Some(spec.shoe));
    let right = SinglePinSpec::m113(false).unwrap();
    assert_eq!(
        (right.count, right.road_wheels.len(), right.pitch),
        (64, 5, 0.154)
    );
    // The road wheels sit at the suspension locations, as the wheel bodies.
    assert_eq!(right.road_wheels[0], Vec3::new(-0.74, -1.0795, -0.215));
    assert!(ConfiguredPowertrain::m113().is_some());
}
