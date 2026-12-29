// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Track and tracked vehicle records against the compiled ChTrackedVehicle, ChTrackAssembly, ChSprocket,
//! ChIdler, ChTrackSuspension, ChTrackWheel and ChTrackShoe of the M113, the Marder and two track test rigs
//! (src/tests/rust/tracked-record.sh).
//!
//! Largest errors measured, native and Wasm: export 4.8e-16; records of installed tracks 2.8e-15.
#[path = "common/vehicle_record.rs"]
mod vehicle_record;
use chrono_rs::{
    chrono_io::output::{OutputFormat, OutputMode},
    driveline::track::{
        flag, DoublePinTopology, RigDynamics, TrackAssembly, TrackAssemblyDescription,
        TrackAssemblyParts, TrackShoe, TrackTestRig,
    },
    json::Value,
    math::{Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::System,
    vehicle_core::record::{
        IdlerRecord, PartRecord, TrackNames, TrackPart, TrackRecord, TrackShoeRecord,
        TrackSuspensionRecord, TrackedVehicleRecord, VehicleCheckpoint,
    },
    vehicle_models::{
        tracked::GuidePinType,
        tracked_model::{TrackShoeType, TrackedModel},
    },
    wheel::Side,
};
use std::collections::HashMap;
use vehicle_record::{difference, leaf, leaves, logged, Table};

/// Bound of every exported number (m, kg, kg m², N/m).
const TOLERANCE: f64 = 4e-15;
/// Bound of the violations of the moved joints; largest error measured 2.0e-16.
const MOVED: f64 = 2e-15;
/// Bound of every number of the record of an installed track, except the violations.
const INSTALLED: f64 = 2e-14;

const TABLE: Table = Table(include_str!("tracked-record.csv"));

fn vehicle(case: u32) -> TrackedVehicleRecord {
    TrackedVehicleRecord::from_value(&TABLE.input(case)).unwrap()
}

fn query(case: u32, name: &str) -> &'static str {
    let rows = TABLE.rows(case, "query");
    rows.iter().find(|r| r.0 == name).unwrap().1
}

#[test]
fn component_lists() {
    let mut m113 = vehicle(0);
    m113.set_track_assembly_output(Side::Left, true, true);
    for part in [
        TrackPart::Sprocket,
        TrackPart::Suspension,
        TrackPart::RoadWheel,
        TrackPart::Shoe,
    ] {
        m113.set_visualization(part, VisualizationType::Primitives);
    }
    m113.set_visualization(TrackPart::Idler, VisualizationType::Mesh);
    m113.set_visualization(TrackPart::IdlerWheel, VisualizationType::Mesh);
    let mut marder = vehicle(2);
    marder.set_visualization(TrackPart::Roller, VisualizationType::Primitives);
    for (case, car) in [(0, &m113), (2, &marder)] {
        let worst = TABLE.compare(case, &car.component_list(true), TOLERANCE);
        eprintln!("case {case}: export error {worst:e}");
        // The default adds the lists that the C++ export leaves out.
        let full = car.component_list(false);
        assert!(full
            .get("rear chassis")
            .unwrap()
            .as_array()
            .unwrap()
            .is_empty());
        assert!(full.get("driveline").is_some());
        assert!(car.component_list(true).get("driveline").is_none());

        let log: Vec<_> = TABLE.rows(case, "log").iter().map(|r| leaf(r.1)).collect();
        let text = car.subsystem_types();
        let lines: Vec<_> = text.lines().map(|l| Value::Str(l.to_owned())).collect();
        assert_eq!(lines, log);
    }
}

#[test]
fn queries_and_body_lists() {
    for case in [0, 2] {
        let mut car = vehicle(case);
        let ids: Vec<_> = car
            .body_list(true)
            .iter()
            .map(|b| b.id.to_string())
            .collect();
        let want: Vec<_> = TABLE.rows(case, "bodies").iter().map(|r| r.1).collect();
        assert_eq!(ids, want);
        // The default adds an idler wheel per track and the road wheels.
        let wheels = 2 + 2 * car.tracks[0].suspensions.len();
        assert_eq!(car.body_list(false).len(), ids.len() + wheels);
        assert!(car
            .body_list(false)
            .iter()
            .any(|b| b.name.contains("IdlerWheel")));

        assert_eq!(car.has_bushings().to_string(), query(case, "HasBushings"));
        for (side, key) in [
            (Side::Left, "ReportTrackLength0"),
            (Side::Right, "ReportTrackLength1"),
        ] {
            let want: f64 = query(case, key).parse().unwrap();
            assert!((car.track(side).track_length() - want).abs() <= TOLERANCE);
        }
        let track = &mut car.tracks[0];
        assert_eq!(track.idler.guide_pin(), track.idler.wheel.guide_pin);
        assert_eq!(track.suspensions[0].guide_pin(), GuidePinType::CentralPin);
        track.remove_track_shoes();
        assert_eq!((track.shoes.len(), track.track_length()), (0, 0.));
    }
}

/// The parts of the table `collide`, by path.
fn collisions(car: &TrackedVehicleRecord, phase: &str) -> HashMap<String, bool> {
    let mut out = HashMap::from([(format!("{phase}/chassis"), car.chassis.collide)]);
    for (i, t) in car.tracks.iter().enumerate() {
        let mut put = |path: String, p: &PartRecord| {
            out.insert(format!("{phase}/tracks/{i}/{path}"), p.collide);
        };
        put("sprocket".to_owned(), &t.sprocket);
        put("idler/wheel/part".to_owned(), &t.idler.wheel.part);
        for (j, s) in t.suspensions.iter().enumerate() {
            put(format!("suspensions/{j}/wheel/part"), &s.wheel.part);
        }
        for (j, r) in t.rollers.iter().enumerate() {
            put(format!("rollers/{j}/part"), &r.part);
        }
        for (j, s) in t.shoes.iter().enumerate() {
            put(format!("shoes/{j}/part"), &s.part);
        }
    }
    out
}

#[test]
fn collision_switches() {
    let all = flag::CHASSIS
        | flag::SPROCKET_LEFT
        | flag::SPROCKET_RIGHT
        | flag::IDLER_LEFT
        | flag::IDLER_RIGHT
        | flag::WHEELS_LEFT
        | flag::WHEELS_RIGHT
        | flag::SHOES_LEFT
        | flag::SHOES_RIGHT
        | flag::ROLLERS_LEFT
        | flag::ROLLERS_RIGHT;
    let mut compared = 0;
    for case in [0, 2] {
        let mut car = vehicle(case);
        car.enable_collision(
            flag::CHASSIS
                | flag::SPROCKET_LEFT
                | flag::IDLER_RIGHT
                | flag::WHEELS_RIGHT
                | flag::SHOES_LEFT
                | flag::ROLLERS_LEFT,
        );
        let mut found = collisions(&car, "A");
        car.enable_collision(all);
        found.extend(collisions(&car, "B0"));
        for (i, part) in [
            TrackPart::Sprocket,
            TrackPart::IdlerWheel,
            TrackPart::RoadWheel,
            TrackPart::Roller,
            TrackPart::Shoe,
        ]
        .into_iter()
        .enumerate()
        {
            car.set_collide(part, false).unwrap();
            found.extend(collisions(&car, &format!("B{}", i + 1)));
        }
        for (key, value) in TABLE.rows(case, "collide") {
            assert_eq!(found[key].to_string(), value, "{key}");
            compared += 1;
        }
        // Arms and carriers have no contact shapes.
        let kept = car.clone();
        assert!(car.set_collide(TrackPart::Idler, true).is_none());
        assert!(car.set_collide(TrackPart::Suspension, true).is_none());
        assert_eq!(car, kept);
        car.set_chassis_collide(false);
        assert!(!car.chassis.collide);
    }
    // The family mask of the compiled chassis after SetChassisVehicleCollide.
    let mut car = vehicle(0);
    for state in [true, false] {
        car.chassis_vehicle_collide = state;
        let name = format!("ChassisShoe{}", u8::from(state));
        assert_eq!(car.chassis_vehicle_collide.to_string(), query(0, &name));
    }
    assert_eq!(compared, 378);
}

#[test]
fn constraint_violations() {
    let mut lines = 0;
    for case in 0..=1 {
        let groups = vehicle(case).constraint_violations();
        assert_eq!(groups.len(), 14);
        let (mut group, mut joint) = (0, 0);
        for (_, value) in TABLE.rows(case, "viol") {
            let value = leaf(value);
            let text = value.as_str().unwrap();
            if text.starts_with("----") {
                let side = if group < 7 { "LEFT" } else { "RIGHT" };
                assert!(text.contains(side), "{text}");
                assert_eq!(groups[group].part, TrackPart::Sprocket);
            } else if text.ends_with("constraint violations") {
                let g = &groups[group];
                let head = match g.part {
                    TrackPart::Sprocket => "SPROCKET".to_owned(),
                    TrackPart::Idler => "IDLER".to_owned(),
                    TrackPart::Suspension => format!("SUSPENSION #{}", g.index),
                    part => panic!("{part:?}"),
                };
                assert_eq!(text, format!("{head} constraint violations"));
            } else if text.starts_with("  ")
                && text
                    .trim_start()
                    .starts_with(|c: char| c.is_ascii_alphabetic())
            {
                continue;
            } else {
                let (name, violations) = &groups[group].joints[joint];
                assert!(logged(violations, text), "{name}: {violations:?} {text}");
                lines += 1;
                joint += 1;
                if joint == groups[group].joints.len() {
                    (group, joint) = (group + 1, 0);
                }
            }
        }
        assert_eq!(group, groups.len());
    }
    assert_eq!(lines, 52);
    let marder = vehicle(2).constraint_violations();
    assert_eq!(
        marder
            .iter()
            .filter(|g| g.part == TrackPart::Roller)
            .count(),
        6
    );
}

#[test]
fn output_databases() {
    let mut car = vehicle(1);
    car.output
        .set(OutputFormat::Ascii, OutputMode::Frames, "a", "run", 1e-3)
        .unwrap();
    assert!(car.output_targets().is_empty());
    car.set_track_assembly_output(Side::Left, true, true);
    car.set_driveline_output(true);
    car.set_chassis_output(true);
    let mut marder = vehicle(2);
    marder
        .output
        .set(OutputFormat::Ascii, OutputMode::Series, "b", "tank", 5e-4)
        .unwrap();
    marder.set_track_assembly_output(Side::Right, true, true);
    for (case, car) in [(1, &mut car), (2, &mut marder)] {
        let steps: HashMap<_, _> = TABLE.rows(case, "step").into_iter().collect();
        let get = |i: usize, name: &str| {
            steps[format!("{i}/{name}").as_str()]
                .parse::<f64>()
                .unwrap()
        };
        assert_eq!((car.output.frame, car.output.next), (0, 0.));
        for i in 1..=(steps.len() - 2) / 3 {
            let before = car.output.frame;
            let due = car.output.due(get(i, "time"));
            assert_eq!(car.output.frame as f64, get(i, "frame"));
            assert_eq!(car.output.next, get(i, "next"));
            assert_eq!(due, (car.output.frame > before).then_some(before));
        }
        let table = TABLE.rows(case, "file");
        let targets = car.output_targets();
        let mut files: Vec<_> = targets.iter().map(|t| t.file.as_str()).collect();
        files.sort_unstable();
        let want: Vec<_> = table
            .iter()
            .filter_map(|r| r.0.strip_suffix("/frames"))
            .collect();
        assert_eq!(files, want);
        for target in targets.iter().filter(|_| case == 1) {
            let prefix = format!("{}/", target.file);
            let mut want: Vec<_> = table
                .iter()
                .filter(|r| r.0.starts_with(&prefix) && !r.0.ends_with("frames"))
                .map(|r| leaf(r.1).as_str().unwrap().to_owned())
                .collect();
            let mut names = Vec::new();
            for c in target.parts.iter().map(|p| &p.components) {
                names.extend(c.bodies.iter().map(|x| x.name.clone()));
                names.extend(c.shafts.iter().map(|x| x.name.clone()));
                names.extend(c.joints.iter().map(|x| x.name.clone()));
                names.extend(
                    c.springs
                        .iter()
                        .chain(&c.rotary_springs)
                        .map(|x| x.name.clone()),
                );
            }
            names.sort_unstable();
            want.sort_unstable();
            assert_eq!(names, want, "{}", target.file);
        }
    }
    // The documented call enables every shoe, the compiled one the first.
    let shoes = |car: &TrackedVehicleRecord| {
        car.output_targets()
            .iter()
            .filter(|t| t.file.contains("_shoe_"))
            .count()
    };
    assert_eq!(shoes(&car), 1);
    car.set_track_assembly_output(Side::Left, true, false);
    assert_eq!(shoes(&car), 63);
}

#[test]
fn checkpoints() {
    let car = vehicle(1);
    let text: String = TABLE
        .rows(1, "check")
        .iter()
        .map(|r| format!("{}\n", r.1))
        .collect();
    let parts = car.checkpoint_parts(true);
    let file = VehicleCheckpoint::parse(&text, &parts).unwrap();
    let written = file.to_ascii(&parts).unwrap();
    let numbers = |t: &str| -> Vec<f64> {
        t.split_whitespace()
            .skip(1)
            .map(|x| x.parse().unwrap())
            .collect()
    };
    assert_eq!(numbers(&text), numbers(&written));
    for (part, state) in parts.iter().zip(&file.parts) {
        for (body, state) in part.components.bodies.iter().zip(&state.bodies) {
            assert_eq!(body.frame.position, state.position, "{}", body.name);
        }
    }
    // Each part once by default, each shoe with its own state: the compiled file does not fit.
    let once = car.checkpoint_parts(false);
    assert_eq!(parts.len() - once.len(), 10);
    assert_eq!(once.len(), car.parts().count());
    assert!(VehicleCheckpoint::parse(&text, &once).is_none());
}

fn names(case: u32, side: usize) -> TrackNames {
    let rows: HashMap<_, _> = TABLE.rows(case, "in").into_iter().collect();
    let get = |path: &str| {
        let value = rows.get(format!("/tracks/{side}/{path}").as_str())?;
        Some(leaf(value).as_str()?.to_owned())
    };
    let list = |f: &dyn Fn(usize) -> String| (0..).map_while(|i| get(&f(i))).collect();
    TrackNames {
        assembly: get("part/name").unwrap(),
        sprocket: get("sprocket/name").unwrap(),
        brake: get("brake/name").unwrap(),
        idler: get("idler/part/name").unwrap(),
        idler_wheel: get("idler/wheel/part/name").unwrap(),
        suspensions: list(&|i| format!("suspensions/{i}/part/name")),
        road_wheels: list(&|i| format!("suspensions/{i}/wheel/part/name")),
        rollers: list(&|i| format!("rollers/{i}/part/name")),
        shoe: get("shoes/0/part/name").unwrap().replace('0', "{}"),
        chassis_body: get("sprocket/components/joints/0/body1/name").unwrap(),
    }
}

/// Rows that depend on the objects of the run or on the settings of the vehicle.
fn skipped(path: &str) -> bool {
    let end = path.rsplit('/').next().unwrap();
    ["id", "output", "collide"].contains(&end)
        || ["/assets/", "/shown", "/violations/"]
            .iter()
            .any(|s| path.contains(s))
}

/// Every C++ row of a track against the record of the installed assembly, and as many components.
fn compare_track(case: u32, side: usize, record: &TrackRecord) -> (usize, f64) {
    let mut found = Vec::new();
    leaves("", &record.to_value(), &mut found);
    let found: HashMap<_, _> = found.into_iter().collect();
    let prefix = format!("/tracks/{side}");
    let rows = TABLE.rows(case, "in");
    let (mut count, mut named, mut worst) = (0, 0, 0_f64);
    for (path, value) in rows
        .iter()
        .filter_map(|r| Some((r.0.strip_prefix(&prefix)?, r.1)))
    {
        // The force functors of the M113 and the Marder export nothing in C++.
        let value = leaf(value);
        // C++ adds the offset of the two connectors to the wrong moment, see installed_vehicles.
        let connector = case == 3 && path.contains("/bodies/1/moments/");
        if !connector && !skipped(path) && value != Value::Object(vec![]) {
            let got = found.get(path).unwrap_or_else(|| panic!("no {path}"));
            worst = worst.max(difference(path, got, &value, INSTALLED));
            count += 1;
            named += usize::from(path.ends_with("/name"));
        }
    }
    let shoes = rows
        .iter()
        .filter(|r| r.0.starts_with(&prefix) && r.0.ends_with("/pitch"))
        .count();
    let own = |p: &str| match p.strip_prefix("/shoes/") {
        Some(rest) => rest.split('/').next().unwrap().parse::<usize>().unwrap() < shoes,
        None => true,
    };
    // The one RSDA of M113_Suspension and Marder_Suspension has the spring and its damping; the port builds
    // the arm of the subsystem files, which list a damper of its own.
    let arms = record
        .suspensions
        .iter()
        .map(|s| &s.part.components.rotary_springs);
    let dampers = arms
        .flatten()
        .filter(|s| case < 5 && s.name.ends_with("_damper"))
        .count();
    let mine = found
        .keys()
        .filter(|p| p.ends_with("/name") && !p.contains("/assets/") && own(p));
    assert_eq!(mine.count() - 3 * dampers, named, "case {case}: components");
    for group in record.constraint_violations(Side::Left) {
        for (name, v) in group.joints {
            assert!(
                v.len() == if name.ends_with("_tensioner") { 1 } else { 2 }
                    && v.iter().all(|x| x.abs() < 1e-12),
                "{name}: {v:?}"
            );
        }
    }
    (count, worst)
}

fn check(
    case: u32,
    side: usize,
    world: &System,
    track: &TrackAssembly,
    parts: &TrackAssemblyParts,
) {
    let names = names(case, side);
    let record = track.record(world, parts, &names).unwrap();
    let (count, worst) = compare_track(case, side, &record);
    eprintln!("case {case}, track {side}: {count} values, largest error {worst:e}");

    let mut short = names.clone();
    short.road_wheels.pop();
    assert!(track.record(world, parts, &short).is_none());
    let mut long = names;
    long.sprocket = "x".repeat(2000);
    assert!(track.record(world, parts, &long).is_none());
}

#[test]
fn installed_vehicles() {
    for (case, name, shoe) in [
        (0, "M113", TrackShoeType::SinglePin),
        (2, "Marder", TrackShoeType::SinglePin),
        (3, "M113", TrackShoeType::DoublePin),
        (4, "M113", TrackShoeType::BandBushing),
    ] {
        let mut model = TrackedModel::new(name).unwrap();
        // The compiled Marder has shaft brakes whatever SetBrakeType asks.
        model.set_compiled_quirks(true);
        if name == "M113" {
            assert!(model.set_track_shoe_type(shoe));
            assert!(model.set_double_pin_track_shoe_type(DoublePinTopology::OneConnector));
            let mut frame = model.options().init_position;
            frame.position = Vec3::new(1.5, -2., 0.75);
            frame.rotation = Quat::from_axis_angle(Vec3::Z, 0.4);
            assert!(model.set_init_position(frame));
        }
        let car = model.initialize().unwrap();
        let i = &car.installed;
        for side in 0..if case < 3 { 2 } else { 1 } {
            check(
                case,
                side,
                &car.world,
                &i.tracks[side],
                &i.vehicle.tracks[side],
            );
        }
    }
    // The joined connector with the archived moment of ChTrackShoeDoublePin, and that of the port.
    let mut model = TrackedModel::new("M113").unwrap();
    assert!(model.set_track_shoe_type(TrackShoeType::DoublePin));
    let vehicle = model.vehicle_parts().unwrap();
    let TrackShoe::DoublePin(shoe) = &vehicle.tracks[0].shoe else {
        panic!("shoe");
    };
    let rows: HashMap<_, _> = TABLE.rows(3, "in").into_iter().collect();
    let moment = |i: usize| -> f64 {
        let path = format!("/tracks/0/shoes/0/part/components/bodies/1/moments/{i}");
        rows[path.as_str()].parse().unwrap()
    };
    let (compiled, documented) = (shoe.connector_body(true).1, shoe.connector_body(false).1);
    let gap = compiled - Vec3::new(moment(0), moment(1), moment(2));
    assert!(gap.norm() <= INSTALLED, "{gap:?}");
    assert!((documented - Vec3::new(moment(1), moment(0), moment(1))).norm() <= INSTALLED);
    // The C++ band shoe lists nothing while its output is off.
    assert_eq!(query(4, "BandComponents"), "0");
}

#[test]
fn installed_rigs() {
    let data = |path: &str| {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
        std::fs::read_to_string(format!("{root}{path}")).ok()
    };
    let distance = data("M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json");
    let rotational = include_str!("track-rig-rotational.json").to_owned();
    for (case, text) in [(5, distance.unwrap()), (6, rotational)] {
        let parts = TrackAssemblyDescription::from_json(&text)
            .unwrap()
            .load(data)
            .unwrap();
        let rig = TrackTestRig::new(&parts, true).unwrap();
        let rig = RigDynamics::new(&parts, rig, true).unwrap();
        check(case, 0, &rig.world, &rig.assembly, &parts);
    }
}

/// Bodies out of place: the norms of the violations of the installed joints against those of the C++ joints, and
/// the logs of ChDistanceIdler and ChRotationalDamperSuspension against a record with the C++ violations.
#[test]
fn moved_joints() {
    let mut worst = 0_f64;
    let data = |path: &str| {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
        std::fs::read_to_string(format!("{root}{path}")).ok()
    };
    let distance = data("M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json");
    let rotational = include_str!("track-rig-rotational.json").to_owned();
    for (case, text) in [(5, distance.unwrap()), (6, rotational)] {
        let parts = TrackAssemblyDescription::from_json(&text)
            .unwrap()
            .load(data)
            .unwrap();
        let mut rig = TrackTestRig::new(&parts, true).unwrap();
        rig.compiled_quirks = true; // the 0.1 m offset that ChDistanceIdler leaves on its actuator
        let mut rig = RigDynamics::new(&parts, rig, true).unwrap();
        let a = &rig.assembly;
        for (i, id) in [a.carrier, a.idler_wheel, a.arms[0], a.road_wheels[0]]
            .into_iter()
            .enumerate()
        {
            let e = 0.01 * (i + 1) as f64;
            let body = rig.world.body_mut(id).unwrap();
            body.position += Vec3::new(e, -0.3 * e, 0.5 * e);
            body.orientation = Quat::from_axis_angle(Vec3::X, e)
                * Quat::from_axis_angle(Vec3::Z, -0.7 * e)
                * body.orientation;
        }
        let record = rig.assembly.record(&rig.world, &parts, &names(case, 0));
        let record = record.unwrap();
        let mut car = TABLE.input(case);
        let Value::Object(fields) = &mut car else {
            panic!("record");
        };
        let track = fields[0].1.as_array().unwrap()[0].clone();
        fields[0].1 = Value::Array(vec![track.clone(), track]);
        let mut car = TrackedVehicleRecord::from_value(&car).unwrap();
        let (port, compiled) = if case == 5 {
            (
                record.idler.constraint_violations(),
                &mut car.tracks[0].idler.part,
            )
        } else {
            (
                record.suspensions[0].constraint_violations(),
                &mut car.tracks[0].suspensions[0].part,
            )
        };
        let rows = TABLE.rows(case, "moved");
        let moved: Vec<Vec<f64>> = (0..port.len())
            .map(|joint| {
                let own = |r: &&(&str, &str)| r.0.split('/').nth(1) == Some(&joint.to_string());
                rows.iter()
                    .filter(own)
                    .map(|r| r.1.parse().unwrap())
                    .collect()
            })
            .collect();
        for ((name, got), want) in port.iter().zip(&moved) {
            let norm = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
            let want = match want.len() {
                1 => want.clone(),
                _ => vec![norm(&want[..3]), norm(&want[3..])],
            };
            assert_eq!(got.len(), want.len());
            for (a, b) in got.iter().zip(want) {
                worst = worst.max((a - b).abs());
                assert!((a - b).abs() < MOVED, "{name}: {a} {b}");
            }
        }
        let last = moved.len() - 1;
        for (joint, v) in compiled.components.joints.iter_mut().zip(&moved[..last]) {
            joint.violations = v.clone();
        }
        let wheel = if case == 5 {
            &mut car.tracks[0].idler.wheel
        } else {
            &mut car.tracks[0].suspensions[0].wheel
        };
        wheel.part.components.joints[0].violations = moved[last].clone();
        let part = if case == 5 {
            TrackPart::Idler
        } else {
            TrackPart::Suspension
        };
        let groups = car.constraint_violations();
        let group = groups.iter().find(|g| g.part == part).unwrap();
        // The log leaves out the actuator of the distance idler.
        let logs = group.joints.iter().filter(|j| !j.0.ends_with("_tensioner"));
        let lines: Vec<_> = TABLE.rows(case, "viol").iter().map(|r| leaf(r.1)).collect();
        assert_eq!(lines.len(), 4);
        for ((name, v), line) in logs.zip(lines.iter().skip(1).step_by(2)) {
            assert!(logged(v, line.as_str().unwrap()), "{name}: {v:?} {line:?}");
        }
    }
    println!("moved joints: largest error {worst}");
}

#[test]
fn rejected_records() {
    let good = TABLE.input(3);
    let track = good.get("tracks").unwrap().as_array().unwrap()[0].to_text();
    let read = |s: &str| TrackedVehicleRecord::from_value(&Value::parse(s).unwrap());
    let two = |a: &str| format!("{{\"tracks\":[{track},{a}]}}");
    let mut car = read(&two(&track)).unwrap();
    assert!(read(&format!("{{\"tracks\":[{track}]}}")).is_none());
    assert!(read(&two("{}")).is_none());
    assert!(read(&two("{\"suspensions\":[{}],\"wheel\":1}")).is_none());
    assert!(read(&two("{\"suspensions\":[{}],\"shoes\":[{\"pitch\":-1}]}")).is_none());
    assert!(read(&two(
        "{\"suspensions\":[{\"wheel\":{\"guidePin\":\"middle\"}}]}"
    ))
    .is_none());
    assert!(read(&two("{\"suspensions\":[{}]}")).is_some());
    let kept = car.clone();
    assert!(!car.set_name(&"x".repeat(2000)));
    assert!(car
        .output
        .set(OutputFormat::Ascii, OutputMode::Frames, "a", "b", -1.)
        .is_none());
    assert_eq!(car, kept);
    assert!(TrackNames::from_value(&Value::parse("{\"shoe\":1}").unwrap()).is_none());
}

/// The methods of the parts by themselves, which the vehicle calls.
#[test]
fn part_records() {
    let car = vehicle(0);
    let mut idler: IdlerRecord = car.tracks[0].idler.clone();
    let mut arm: TrackSuspensionRecord = car.tracks[0].suspensions[2].clone();
    assert_eq!(idler.guide_pin(), GuidePinType::CentralPin);
    idler.wheel.guide_pin = GuidePinType::LateralPin;
    arm.wheel.guide_pin = GuidePinType::LateralPin;
    assert_eq!(idler.guide_pin(), GuidePinType::LateralPin);
    assert_eq!(arm.guide_pin(), GuidePinType::LateralPin);
    assert!(!arm.has_shock && car.tracks[0].suspensions[0].has_shock);
    idler.set_output(true);
    arm.set_output(true);
    assert!(idler.part.output_enabled() && idler.wheel.part.output_enabled());
    assert!(arm.part.output_enabled() && arm.wheel.part.output_enabled());
    let names = |parts: [&PartRecord; 2]| parts.map(|p| p.name.clone());
    assert_eq!(
        names(idler.checkpoint_parts()),
        ["M113_Idler_Left", "M113_IdlerWheelLeft"]
    );
    assert_eq!(
        names(arm.checkpoint_parts()),
        ["M113_SuspensionLeft_2", "M113_RoadWheelLeft_2"]
    );
    let joints = |list: Vec<(String, Vec<f64>)>| list.into_iter().map(|j| j.0).collect::<Vec<_>>();
    assert_eq!(
        joints(idler.constraint_violations()),
        ["M113_Idler_Left_prismatic", "M113_IdlerWheelLeft_revolute"]
    );
    assert_eq!(
        joints(arm.constraint_violations()),
        [
            "M113_SuspensionLeft_2_joint",
            "M113_RoadWheelLeft_2_revolute"
        ]
    );
    assert!(idler.component_list(true).get("idler wheel").is_some());
    let list = arm.component_list(true);
    assert_eq!(list.get("has shock"), Some(&Value::Bool(false)));

    let mut track = car.tracks[1].clone();
    let list = track.component_list(true);
    assert_eq!(list.get("number shoes"), Some(&Value::Int(64)));
    track.enable_collision(TrackPart::Sprocket, false).unwrap();
    track.enable_collision(TrackPart::Shoe, false).unwrap();
    assert!(!track.sprocket.collide && !track.shoes[63].part.collide);
    assert!(track.idler.wheel.part.collide);
    track.set_output(true, false);
    assert_eq!(track.output_targets(&car.output, "RIGHT").len(), 0);
    let shoe: &TrackShoeRecord = &track.shoes[5];
    assert_eq!(shoe.part.name, "M113_TrackShoeRight_5");
    assert_eq!(shoe.guide_pin, GuidePinType::CentralPin);
}
