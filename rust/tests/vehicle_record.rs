// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Part and vehicle records against the compiled ChPart, ChAxle, ChVehicle
//! and ChWheeledVehicle (src/tests/rust/vehicle-record.sh).
use chrono_rs::{
    chrono_io::output::{Components, OutputFormat, OutputMode},
    json::Value,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::{Body, System},
    vehicle_core::{
        next_vehicle_tag, part_tag,
        record::{
            any_output, AxleRecord, BodyItem, OutputTarget, PartRecord, VehicleCheckpoint,
            VehicleRecord, WheelLocation,
        },
        StepClock,
    },
    wheel::{Side, SpindleShape, SpindleVisual, TireVisual, WheelVisual},
};

const DATA: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");

/// Bound of every exported number (m, kg, kg m², N/m).
const TOLERANCE: f64 = 1e-12;
/// The C++ log prints violations with six significant digits.
const LOG_DIGITS: f64 = 1e-5;

const CSV: &str = include_str!("vehicle-record.csv");

type Row = (&'static str, &'static str);

fn rows(case: u32, table: &str) -> Vec<Row> {
    let prefix = format!("{case},{table},");
    CSV.lines()
        .filter_map(|l| l.strip_prefix(&prefix)?.split_once(','))
        .collect()
}

fn leaf(value: &str) -> Value {
    match value {
        "[]" => Value::Array(vec![]),
        "{}" => Value::Object(vec![]),
        _ => Value::parse(value).unwrap_or_else(|| panic!("{value}")),
    }
}

/// Insert a leaf at a JSON path; a numeric key indexes an array.
fn insert(at: &mut Value, path: &[&str], value: Value) {
    let Some((key, rest)) = path.split_first() else {
        *at = value;
        return;
    };
    if let Ok(i) = key.parse::<usize>() {
        if !matches!(at, Value::Array(_)) {
            *at = Value::Array(vec![]);
        }
        let Value::Array(items) = at else {
            unreachable!()
        };
        if i == items.len() {
            items.push(Value::Null);
        }
        insert(&mut items[i], rest, value);
    } else {
        if !matches!(at, Value::Object(_)) {
            *at = Value::Object(vec![]);
        }
        let Value::Object(fields) = at else {
            unreachable!()
        };
        let i = fields
            .iter()
            .position(|(k, _)| k == key)
            .unwrap_or_else(|| {
                fields.push((key.to_string(), Value::Null));
                fields.len() - 1
            });
        insert(&mut fields[i].1, rest, value);
    }
}

fn input(case: u32) -> Value {
    let mut out = Value::Object(vec![]);
    for (path, value) in rows(case, "in") {
        let path: Vec<_> = path[1..].split('/').collect();
        insert(&mut out, &path, leaf(value));
    }
    out
}

fn leaves(path: &str, value: &Value, out: &mut Vec<(String, Value)>) {
    match value {
        Value::Object(fields) if !fields.is_empty() => {
            for (k, v) in fields {
                leaves(&format!("{path}/{k}"), v, out);
            }
        }
        Value::Array(items) if !items.is_empty() => {
            for (i, v) in items.iter().enumerate() {
                leaves(&format!("{path}/{i}"), v, out);
            }
        }
        v => out.push((path.to_owned(), v.clone())),
    }
}

/// Every leaf in order. Returns the largest difference of a number.
fn compare(case: u32, value: &Value) -> f64 {
    let mut found = Vec::new();
    leaves("", value, &mut found);
    let expected = rows(case, "out");
    assert_eq!(found.len(), expected.len());
    let mut worst = 0_f64;
    for ((path, value), (want_path, want)) in found.iter().zip(expected) {
        assert_eq!(path, want_path);
        match (value.as_f64(), leaf(want).as_f64()) {
            (Some(a), Some(b)) => {
                worst = worst.max((a - b).abs());
                assert!((a - b).abs() <= TOLERANCE, "{path}: {a} {b}");
            }
            _ => assert_eq!(*value, leaf(want), "{path}"),
        }
    }
    worst
}

fn vehicle(case: u32) -> VehicleRecord {
    VehicleRecord::from_value(&input(case)).unwrap()
}

#[test]
fn part_export() {
    let mut part = PartRecord::from_value(&input(0)).unwrap();
    assert_eq!(part.name, "before");
    let file = r#"{"Type":"T","Template":"U","Name":"after","Output":true}"#;
    part.create(&Value::parse(file).unwrap()).unwrap();
    assert!(part.output_enabled());
    part.set_visualization(VisualizationType::Mesh);
    part.set_visualization(VisualizationType::Primitives);
    part.remove_visualization_asset(0, 1).unwrap();
    let worst = compare(0, &part.component_list(true));
    eprintln!(
        "part export: {} leaves, largest error {worst:e}",
        rows(0, "out").len()
    );

    // The default adds the motor lists that the C++ export leaves out.
    let full = part.component_list(false);
    let motor = &full.get("linear motors").unwrap().as_array().unwrap()[0];
    assert_eq!(motor.get("name").unwrap().as_str(), Some("slider"));
    assert_eq!(motor.get("body2 name").unwrap().as_str(), Some("body 1"));
    let motor = &full.get("rotational motors").unwrap().as_array().unwrap()[0];
    assert_eq!(motor.get("body1 name").unwrap().as_str(), Some("body 1"));

    assert!(part.has_bushings());
    assert_eq!(part.body_tag(2), 0x2_0007);
    // RemoveVisualizationAssets keeps an empty model.
    part.remove_visualization_assets();
    assert_eq!(part.components.bodies[0].shown, Some(vec![]));
    assert_eq!(PartRecord::from_value(&part.to_value()), Some(part));
}

#[test]
fn vehicle_export() {
    let mut car = vehicle(1);
    car.set_axle_output(1, true).unwrap();
    car.set_steering_output(0, true).unwrap();
    car.set_driveline_output(true);
    car.set_chassis_visualization(VisualizationType::Primitives, false);
    car.set_steering_visualization(VisualizationType::Mesh);
    car.set_suspension_visualization(VisualizationType::Primitives);
    let worst = compare(1, &car.component_list(true));
    eprintln!(
        "vehicle export: {} leaves, largest error {worst:e}",
        rows(1, "out").len()
    );

    let log: Vec<_> = rows(1, "log").iter().map(|r| leaf(r.1)).collect();
    let text = car.subsystem_types(true);
    let lines: Vec<_> = text.lines().map(|l| Value::Str(l.to_owned())).collect();
    assert_eq!(lines, log);
    assert_eq!(car.subsystem_types(false).lines().count(), log.len() + 2);

    // The C++ log lists part of the steering joints and names no joint.
    let groups = car.constraint_violations();
    let (mut lines, mut group) = (0, usize::MAX);
    for (key, value) in rows(1, "viol") {
        let value = leaf(value);
        let text = value.as_str().unwrap();
        if !key.contains('/') {
            group = key.parse().unwrap();
            let g = &groups[group];
            let head = match g.side {
                Some(side) => {
                    let side = if side == Side::Left { "LEFT" } else { "RIGHT" };
                    format!(
                        "---- AXLE {} {side} side suspension constraint violations",
                        g.index
                    )
                }
                None => format!("---- STEERING subsystem {} constraint violations", g.index),
            };
            assert_eq!(text, head);
            continue;
        }
        let want: Vec<f64> = text[24..]
            .split_whitespace()
            .map(|x| x.parse().unwrap())
            .collect();
        let hit = groups[group].joints.iter().any(|(_, v)| {
            v.len() == want.len()
                && v.iter()
                    .zip(&want)
                    .all(|(a, b)| (a - b).abs() <= LOG_DIGITS * b.abs())
        });
        assert!(hit, "{text}");
        lines += 1;
    }
    assert_eq!((groups.len(), lines), (5, 26));
    assert!(groups[..4].iter().all(|g| g.joints.len() == 6));
}

/// The record of a WheeledTrailer: its rear chassis, connector and axles behind the towing chassis.
#[test]
fn trailer_names_and_visualization() {
    let mut trailer = vehicle(4);
    let query = |name| rows(4, "query").iter().find(|r| r.0 == name).unwrap().1;
    assert_eq!(trailer.template, "WheeledTrailer");
    assert_eq!(trailer.name, "rear unit");
    assert_eq!(trailer.axles.len().to_string(), query("NumberAxles"));

    // The file names the trailer; SetName renames it.
    let file = std::fs::read_to_string(DATA.to_owned() + "ultra_tow/UT_Trailer.json").unwrap();
    let file = Value::parse_with_comments(&file).unwrap();
    assert_eq!(file.get("Name"), Some(&leaf(query("Name"))));
    assert!(trailer.set_name(file.get("Name").unwrap().as_str().unwrap()));
    assert_eq!(Value::Str(trailer.name.clone()), leaf(query("Name")));
    assert!(!trailer.set_name(&"x".repeat(2000)));

    trailer.set_chassis_visualization(VisualizationType::Primitives, true);
    trailer.set_suspension_visualization(VisualizationType::Primitives);
    let shown = Value::Object(vec![
        (
            "chassis".into(),
            trailer.rear_chassis[0].component_list(true),
        ),
        (
            "suspension".into(),
            trailer.axles[0].suspension.component_list(true),
        ),
    ]);
    let worst = compare(4, &shown);
    eprintln!(
        "trailer export: {} leaves, largest error {worst:e}",
        rows(4, "out").len()
    );

    trailer.set_wheel_visualization(VisualizationType::Primitives);
    trailer.set_tire_visualization(VisualizationType::Mesh);
    let read = |name| std::fs::read_to_string(DATA.to_owned() + name).unwrap();
    let rim = WheelVisual::from_json(&read("ultra_tow/UT_Wheel.json")).unwrap();
    let rubber = TireVisual::from_json(&read("ultra_tow/UT_TMeasyTire.json")).unwrap();
    let mut numbers = 0;
    for set in ["wheel", "both", "tire"] {
        if set == "tire" {
            trailer.set_wheel_visualization(VisualizationType::None);
        }
        for (i, wheel) in trailer.axles[0].wheels.iter().enumerate() {
            let side = [Side::Left, Side::Right][i];
            let mut spindle = SpindleVisual::new(side, 0.).unwrap();
            spindle.add_wheel(&rim, wheel.part.visualization).unwrap();
            if set != "wheel" {
                let tire = wheel.tire.as_ref().unwrap();
                spindle.add_tire(&rubber, tire.visualization).unwrap();
            }
            let mut found = Vec::new();
            for (k, (_, shape)) in spindle.shapes().enumerate() {
                let SpindleShape::Cylinder {
                    frame,
                    radius,
                    height,
                } = shape
                else {
                    panic!("{set}: a mesh")
                };
                let p = frame.position;
                found.extend(
                    [
                        ("radius", *radius),
                        ("height", *height),
                        ("pos/0", p.x),
                        ("pos/1", p.y),
                        ("pos/2", p.z),
                    ]
                    .map(|(name, v)| (format!("{set}/{i}/{k}/{name}"), v)),
                );
            }
            found.push((format!("{set}/{i}/count"), spindle.shapes().count() as f64));
            let prefix = format!("{set}/{i}/");
            let want: Vec<_> = rows(4, "spindle")
                .into_iter()
                .filter(|r| r.0.starts_with(&prefix))
                .collect();
            assert_eq!(found.len(), want.len());
            for ((name, v), (key, value)) in found.iter().zip(want) {
                assert_eq!(name, key);
                assert!(
                    (v - value.parse::<f64>().unwrap()).abs() <= TOLERANCE,
                    "{key}"
                );
                numbers += 1;
            }
        }
    }
    assert_eq!(numbers, 46);
}

#[test]
fn body_lists_and_checkpoints() {
    let mut numbers = 0;
    for case in 1..=3 {
        let car = vehicle(case);
        let ids: Vec<_> = car.body_list().iter().map(|b| b.id.to_string()).collect();
        let want: Vec<_> = rows(case, "bodies").iter().map(|r| r.1).collect();
        assert_eq!(ids, want);
        assert_eq!(car.has_bushings().to_string(), rows(case, "query")[0].1);

        let text: String = rows(case, "check")
            .iter()
            .map(|r| format!("{}\n", r.1))
            .collect();
        let parts = car.checkpoint_parts();
        let file = VehicleCheckpoint::parse(&text, &parts).unwrap();
        let written = file.to_ascii(&parts).unwrap();
        assert_eq!(
            VehicleCheckpoint::parse(&written, &parts).as_ref(),
            Some(&file)
        );
        let pairs = text.split_whitespace().zip(written.split_whitespace());
        for (a, b) in pairs.skip(1) {
            assert_eq!(a.parse::<f64>().unwrap(), b.parse::<f64>().unwrap());
            numbers += 1;
        }
        assert_eq!(
            text.split_whitespace().count(),
            written.split_whitespace().count()
        );

        // The states follow the part order of the file.
        if case == 1 {
            for (part, state) in parts.iter().zip(&file.parts) {
                for (body, state) in part.components.bodies.iter().zip(&state.bodies) {
                    assert_eq!(body.frame.position, state.position, "{}", body.name);
                }
            }
        }

        for (from, to) in [
            ("COMPONENT", "SYSTEM"),
            ("1 0\n", ""),
            ("1 0\n", "2 0\n"),
            ("1 0\n", "1 x0\n"),
            ("1 0\n", "1 0\n1 0\n"),
        ] {
            let bad = text.replacen(from, to, 1);
            assert_eq!(
                VehicleCheckpoint::parse(&bad, &parts),
                None,
                "{from:?} {to:?}"
            );
        }
        let mut short = file.clone();
        short.parts.pop();
        assert_eq!(short.to_ascii(&parts), None);
    }
    eprintln!("checkpoints: {numbers} numbers");
}

fn step_table(car: &mut VehicleRecord, case: u32) {
    let table = rows(case, "step");
    let get = |i: usize, name: &str| -> f64 {
        let key = format!("{i}/{name}");
        table
            .iter()
            .find(|r| r.0 == key)
            .unwrap()
            .1
            .parse()
            .unwrap()
    };
    assert_eq!((car.output.frame, car.output.next), (0, 0.));
    for i in 1..=table.len() / 3 {
        let before = car.output.frame;
        let due = car.output_due(get(i, "time"));
        assert_eq!(car.output.frame as f64, get(i, "frame"));
        assert_eq!(car.output.next, get(i, "next"));
        assert_eq!(due, (car.output.frame > before).then_some(before));
    }
}

#[test]
fn output_databases() {
    let mut car = vehicle(1);
    assert!(car
        .set_output(OutputFormat::Ascii, OutputMode::Frames, "a", "run", -1.)
        .is_none());
    assert_eq!(car.output.format, OutputFormat::None);
    assert_eq!(car.output_due(1.), None);
    car.set_output(OutputFormat::Ascii, OutputMode::Frames, "a", "run", 2.5e-3)
        .unwrap();
    assert!(car.output_targets().is_empty());
    car.set_axle_output(1, true).unwrap();
    car.set_steering_output(0, true).unwrap();
    car.set_driveline_output(true);
    step_table(&mut car, 1);
    assert_eq!(car.output.frame, 3);

    let mut beam = vehicle(2);
    beam.set_output(OutputFormat::Ascii, OutputMode::Series, "b", "beam", 1e-3)
        .unwrap();
    beam.set_chassis_output(true);
    assert!(any_output(&beam.rear_chassis) && !any_output(&beam.subchassis));
    beam.set_subchassis_output(0, true).unwrap();
    beam.set_axle_output(0, true).unwrap();
    step_table(&mut beam, 2);

    // File names and the names of the items in each file.
    for (case, car) in [(1, &car), (2, &beam)] {
        let table = rows(case, "file");
        let mut files: Vec<_> = car
            .output_targets()
            .iter()
            .map(|t| t.file.clone())
            .collect();
        files.sort();
        let want: Vec<_> = table
            .iter()
            .filter_map(|r| r.0.strip_suffix("/frames"))
            .collect();
        assert_eq!(files, want);
        for target in car.output_targets().iter().filter(|_| case == 1) {
            let prefix = format!("{}/", target.file);
            let want: Vec<_> = table
                .iter()
                .filter(|r| r.0.starts_with(&prefix) && !r.0.ends_with("frames"))
                .map(|r| leaf(r.1))
                .collect();
            let mut names: [Vec<String>; 5] = Default::default();
            for part in &target.parts {
                let c = &part.components;
                names[0].extend(c.bodies.iter().map(|x| x.name.clone()));
                names[1].extend(c.shafts.iter().map(|x| x.name.clone()));
                names[2].extend(c.joints.iter().map(|x| x.name.clone()));
                names[3].extend(c.couples.iter().map(|x| x.name.clone()));
                names[4].extend(c.springs.iter().map(|x| x.name.clone()));
            }
            let names: Vec<_> = names.concat().into_iter().map(Value::Str).collect();
            assert_eq!(names, want, "{}", target.file);
        }
    }

    // One component set per part; a failed state stops the write.
    let axle: &OutputTarget = &car.output_targets()[2];
    assert_eq!(axle.file, "run_axle_1.FRAMES.txt");
    assert_eq!(
        axle.components(|_| Some(Components::default()))
            .unwrap()
            .len(),
        3
    );
    assert_eq!(axle.components(|_| None), None);
}

#[test]
fn axle_queries_and_switches() {
    let mut car = vehicle(1);
    assert_eq!(car.template, "WheeledVehicle");
    assert!(car.set_name("car") && !car.set_name(&"x".repeat(2000)));
    assert_eq!(car.name, "car");
    let single = WheelLocation::Single;
    let id = |p: Option<&PartRecord>| p.map(std::ptr::from_ref);
    assert_eq!(
        id(car.wheel(1, Side::Right, single).map(|w| &w.part)),
        id(Some(&car.axles[1].wheels[1].part))
    );
    assert_eq!(
        car.tire(0, Side::Left, single).unwrap().template,
        "TMeasyTire"
    );
    assert_eq!(
        id(car.brake(0, Side::Right)),
        id(Some(&car.axles[0].brakes[1]))
    );
    assert!(car.wheel(0, Side::Left, WheelLocation::Inner).is_none());
    assert!(car.wheel(2, Side::Left, single).is_none());

    let power = car.powertrain.as_ref().unwrap();
    assert_eq!(power.engine.template, "EngineSimpleMap");
    assert_eq!(
        power.transmission.template,
        "AutomaticTransmissionSimpleMap"
    );
    assert_eq!(car.steerings.len(), 1);

    let axle: &mut AxleRecord = &mut car.axles[0];
    let twin = axle.wheels.clone();
    axle.wheels.extend(twin);
    axle.wheels[3].part.set_name("outer right");
    let outer = axle.wheel(Side::Right, WheelLocation::Outer).unwrap();
    assert_eq!(outer.part.name, "outer right");
    assert!(axle.wheel(Side::Left, single).is_none());
    axle.set_output(true);
    assert!(axle.wheels.iter().all(|w| w.part.output_enabled()));
    assert!(axle.brakes.iter().all(PartRecord::output_enabled));
    car.set_axle_output(0, false).unwrap();
    assert!(car.axles[0].wheels[0].part.output_enabled());
    assert!(!car.axles[0].suspension.output_enabled());
    assert!(car.set_axle_output(2, true).is_none());
    assert!(car.set_steering_output(1, true).is_none());
    assert!(car.set_subchassis_output(0, true).is_none());

    car.set_wheel_visualization(VisualizationType::Mesh);
    car.set_tire_visualization(VisualizationType::Collision);
    assert_eq!(
        car.axles[1].wheels[0].part.visualization,
        VisualizationType::Mesh
    );
    let tire = car.axles[1].wheels[0].tire.as_ref().unwrap();
    assert_eq!(tire.visualization, VisualizationType::Collision);
    car.set_wheel_collide(true);
    assert!(car.axles[1].wheels[1].part.collide && !car.chassis.collide);
    car.set_chassis_collide(true);
    assert!(car.chassis.collide);

    let mut beam = vehicle(2);
    beam.set_chassis_visualization(VisualizationType::Mesh, true);
    beam.set_subchassis_visualization(VisualizationType::Primitives);
    assert_eq!(beam.rear_chassis[0].visualization, VisualizationType::Mesh);
    assert_eq!(beam.chassis.visualization, VisualizationType::None);
    assert_eq!(
        beam.subchassis[0].visualization,
        VisualizationType::Primitives
    );
    assert_eq!(beam.connectors.len(), 1);
    // The default export adds the parts that the C++ export leaves out.
    let full = beam.component_list(false);
    assert_eq!(
        full.get("rear chassis").unwrap().as_array().unwrap().len(),
        1
    );
    assert_eq!(full.get("wheel").unwrap().as_array().unwrap().len(), 6);
    assert!(full.get("tire").unwrap().as_array().unwrap().is_empty());
    assert!(full.get("driveline").is_some());
    assert!(beam.component_list(true).get("rear chassis").is_none());
    // A wheel without a tire has no line; the C++ function crashes here.
    assert!(!beam.subsystem_types(false).contains("Tire:"));
}

#[test]
fn markers_and_live_bodies() {
    // The chassis markers of the compiled vehicle from the reference frame.
    let car = vehicle(1);
    let mut part = car.chassis.clone();
    let markers = std::mem::take(&mut part.components.markers);
    // GetLocalDriverCoordsys of HMMWV_Chassis.json.
    part.add_marker(
        "driver position",
        9,
        Frame::new(Vec3::new(0.87, 0.7, 1.05), Quat::IDENTITY),
    )
    .unwrap();
    assert_eq!(part.components.markers[0].name, markers[0].name);
    let d = part.components.markers[0].frame.position - markers[0].frame.position;
    assert!(d.norm() < TOLERANCE, "{d:?}");
    assert_eq!(part.components.markers[0].body, markers[0].body);
    let kept = part.clone();
    let bad = Frame {
        position: Vec3::new(f64::NAN, 0., 0.),
        rotation: Quat::IDENTITY,
    };
    assert!(part.add_marker("x", 0, bad).is_none());
    assert_eq!(part, kept);
    let mut empty = PartRecord::new("a", "b", part_tag::CHASSIS).unwrap();
    assert!(empty.add_marker("x", 0, Frame::IDENTITY).is_none());
    assert!(PartRecord::new(&"x".repeat(2000), "b", 0).is_none());

    let mut world = System::default();
    let mut body = Body::new(2., Vec3::new(1., 2., 3.)).unwrap();
    body.set_name("ball");
    let id = world.add_body(body);
    let body = world.body(id).unwrap();
    let item = BodyItem::from_body(body);
    assert_eq!((item.name.as_str(), item.mass), ("ball", 2.));
    assert_eq!(item.id, i64::from(body.identifier()));
    assert_eq!(item.frame.position, body.position);
    assert_eq!(item.moments, body.inertia);
    assert_eq!(item.reference().name, "ball");
}

#[test]
fn rejected_records() {
    let good = r#"{"name":"a","frame":[0,0,0,1,0,0,0],"components":{"bodies":[{"name":"b"}]}}"#;
    let read = |s: &str| PartRecord::from_value(&Value::parse(s).unwrap());
    let part = read(good).unwrap();
    assert_eq!(part.components.bodies.len(), 1);
    for (from, to) in [
        ("\"a\"", "3"),
        ("\"name\":\"a\"", "\"title\":\"a\""),
        ("1,0,0,0]", "2,0,0,0]"),
        ("1,0,0,0]", "1,0,0]"),
        ("{\"name\":\"b\"}", "7"),
        ("[{\"name\":\"b\"}]", "{}"),
        (
            "[{\"name\":\"b\"}]}",
            "[],\"bushings\":[{\"stiffness\":[1]}]}",
        ),
    ] {
        assert_ne!(good.replace(from, to), good);
        assert_eq!(read(&good.replace(from, to)), None, "{to}");
    }
    let many = format!(
        "{{\"components\":{{\"shafts\":[{}{{}}]}}}}",
        "{},".repeat(1024)
    );
    assert_eq!(read(&many), None);

    let mut kept = part.clone();
    for file in [
        r#"{"Type":"T","Template":"U"}"#,
        r#"{"Type":"T","Name":"n"}"#,
        r#"{"Type":"T","Template":"U","Name":"n","Output":1}"#,
    ] {
        assert!(kept.create(&Value::parse(file).unwrap()).is_none());
        assert_eq!(kept, part);
    }
    assert!(kept.remove_visualization_asset(0, 0).is_none());

    let car = r#"{"axles":[{"wheels":[{},{}],"brakes":[{},{}]}]}"#;
    let read = |s: &str| VehicleRecord::from_value(&Value::parse(s).unwrap());
    assert!(read(car).is_some());
    assert_eq!(
        read(&car.replace("\"wheels\":[{},{}]", "\"wheels\":[{}]")),
        None
    );
    assert_eq!(
        read(&car.replace("\"brakes\":[{},{}]", "\"brakes\":[{}]")),
        None
    );
    assert_eq!(read(r#"{"output":{"step":-1}}"#), None);
}

#[test]
fn clock_and_tags() {
    let first = next_vehicle_tag();
    assert_eq!(next_vehicle_tag(), first + 1);

    const MS: u64 = 1_000_000;
    let mut clock = StepClock::default();
    // The first step has no previous call.
    assert_eq!(clock.advance(10 * MS, 12 * MS, 0.01), Some(0.));
    assert_eq!((clock.step_rtf(), clock.rtf()), (0., 0.2));
    clock.restart(12 * MS);
    assert_eq!(clock.advance(15 * MS, 17 * MS, 0.01), Some(0.));
    assert_eq!((clock.step_rtf(), clock.rtf()), (0.5, 0.2));
    clock.restart(17 * MS);
    // Soft real-time waits for the rest of the step, not counted in the RTF.
    clock.enable_realtime(true, 20 * MS);
    let wait = clock.advance(21 * MS, 23 * MS, 0.01).unwrap();
    assert!((wait - 0.007).abs() < 1e-15);
    assert!((clock.step_rtf() - 0.6).abs() < 1e-15);
    clock.restart(30 * MS);
    let wait = clock.advance(30 * MS, 45 * MS, 0.01).unwrap();
    assert_eq!((wait, clock.step_rtf()), (0., 1.5));
    for (start, now, step) in [(45, 44, 0.01), (45, 46, 0.), (45, 46, f64::NAN)] {
        assert_eq!(clock.advance(start * MS, now * MS, step), None);
        assert_eq!(clock.step_rtf(), 1.5);
    }
    clock.enable_realtime(false, 0);
    clock.restart(50 * MS);
    assert_eq!(clock.advance(50 * MS, 51 * MS, 0.01), Some(0.));
}
