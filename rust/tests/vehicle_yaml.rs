//! The vehicles of a YAML file (`VehicleParser`) against the real ChParserVehicleYAML of src/tests/rust/vehicle-yaml.sh:
//! CreateVehicle, GetVehicle, GetTerrain, HasModelData and PrintOutputFileInfo in eight cases.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::car::{CreatedVehicle, ParsedVehicle, VehicleParser};
use chrono_rs::mbs_yaml::description::{SolverSettings, SolverType};
use chrono_rs::mbs_yaml::utils::VisualizationType;
use chrono_rs::mbs_yaml::vehicle::VehicleDescription;
use chrono_rs::vehicle_core::DriverCommands;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

const SCENES: &str = include_str!("vehicle-yaml-scenes.txt");
const CSV: &str = include_str!("vehicle-yaml.csv");
const TEXT: &str = include_str!("vehicle-yaml.txt");
const STEPS: [usize; 8] = [200, 200, 40, 40, 100, 200, 60, 200];

/// The named sections of a text file.
fn sections(text: &'static str) -> BTreeMap<&'static str, String> {
    let mut out = BTreeMap::new();
    for part in text.split("=== ").skip(1) {
        let (name, body) = part.split_once('\n').unwrap();
        out.insert(name, body.to_owned());
    }
    out
}

fn read(name: &str) -> Option<String> {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/");
    std::fs::read_to_string(format!("{path}{name}")).ok()
}

/// An 8-bit gray palette image of data/vehicle in the plain PGM format. Its rows are stored bottom-up.
fn plain_image(name: &str) -> String {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    let bmp = std::fs::read(format!("{path}{name}")).unwrap();
    let u32_at = |at: usize| u32::from_le_bytes(bmp[at..at + 4].try_into().unwrap()) as usize;
    let (offset, width, height) = (u32_at(10), u32_at(18), u32_at(22));
    assert_eq!(u16::from_le_bytes([bmp[28], bmp[29]]), 8);
    let mut out = format!("P2 # {name}\n{width} {height}\n255\n");
    for row in (0..height).rev() {
        let line = offset + row * width.next_multiple_of(4);
        for &k in &bmp[line..line + width] {
            out += &format!("{} ", bmp[54 + 4 * usize::from(k)]);
        }
        out.push('\n');
    }
    out
}

/// The data files of a scene: those that the model file names, and the JSON files and terrain meshes that these name by a name
/// relative to data/vehicle.
fn data(case: usize) -> BTreeMap<String, String> {
    let scenes = sections(SCENES);
    let names = [
        "polaris", "hmmwv", "marder", "m113", "axles", "polaris", "hmmwv", "hills",
    ];
    let model = scenes[format!("{}.yaml", names[case]).as_str()].clone();
    model_files(model)
}

fn model_files(model: String) -> BTreeMap<String, String> {
    let mut files = BTreeMap::new();
    let mut open = vec![(String::new(), model)];
    while let Some((prefix, text)) = open.pop() {
        for name in text.split('"').skip(1).step_by(2) {
            if name.ends_with(".bmp") {
                files.insert(name.to_owned(), plain_image(name));
            }
            let mesh = name.starts_with("terrain/") && name.ends_with(".obj");
            if !(mesh || name.ends_with(".json")) || files.contains_key(name) {
                continue;
            }
            let Some(text) = read(&format!("{prefix}{name}")) else {
                continue;
            };
            files.insert(name.to_owned(), text.clone());
            if !mesh {
                open.push(("vehicle/".to_owned(), text));
            }
        }
    }
    files
}

fn view(files: &BTreeMap<String, String>) -> BTreeMap<&str, &str> {
    files
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect()
}

fn parser(case: usize, files: &BTreeMap<String, String>, quirks: bool) -> VehicleParser {
    let scenes = sections(SCENES);
    let read = |name: &str| scenes.get(name).or_else(|| files.get(name)).cloned();
    let exists = |name: &str| files.contains_key(name);
    // Case 6 steps the vehicle of case 1.
    let scene = if case == 6 { 1 } else { case };
    let wrapper = &scenes[format!("{scene}.yaml").as_str()];
    let d = VehicleDescription::load(wrapper, &read, "", &exists).unwrap();
    VehicleParser::new(d, quirks).unwrap()
}

fn rows(kind: f64, case: usize) -> Vec<Vec<f64>> {
    let table = if case >= 8 {
        include_str!("vehicle-yaml-mixed.csv")
    } else {
        CSV
    };
    table
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == kind && r[1] == case as f64)
        .collect()
}

fn driver(case: usize, n: usize) -> DriverCommands {
    let u = n as f64 / STEPS[case] as f64;
    let [throttle, steering, braking] = match case {
        6 => [0.8, if n < 50 { 0.3 } else { -0.6 }, 0.],
        _ => [
            (4. * u).min(1.),
            0.6 * (TAU * u).sin(),
            (3.2 * (u - 0.75)).max(0.),
        ],
    };
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(throttle) && d.set_steering(steering) && d.set_braking(braking));
    d
}

fn vec(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn turn(q: Quat, r: &[f64]) -> f64 {
    let c = Quat::new(r[0], r[1], r[2], r[3]);
    (q.conjugate() * c).vector().norm()
}

/// Bounds of the largest errors of each case: position (m), rotation (vector part of the quaternion between the two), chassis
/// speed and part velocity (m/s), angular velocity (rad/s), and the powertrain speeds (rad/s) and torque (N m) relative to
/// max(1, |value|). Beside them the larger of the native and the Wasm errors. The errors of the wheeled vehicles are those of
/// the iterative correction of the joint rows, and the tires and the engine amplify them; case 6 moves the
/// steering by 0.9 in one step, which the direct solve refuses.
const TOLERANCES: [[f64; 5]; 8] = [
    [5e-9, 1e-9, 5e-8, 5e-8, 1e-12], // 6.9e-10, 1.4e-10, 7.9e-9, 6.8e-9, 1.1e-13
    [9e-7, 4e-6, 1e-5, 5e-5, 5e-4],  // 9.9e-8, 5.0e-7, 1.5e-6, 8.1e-6, 5.4e-5
    [1e-13, 1e-13, 5e-11, 5e-10, 2e-13], // 1.7e-14, 1.1e-14, 5.4e-12, 8.4e-11, 2.7e-14
    [1e-12, 5e-13, 1e-10, 2e-10, 2e-12], // 1.2e-13, 8.8e-14, 1.7e-11, 3.3e-11, 4.2e-13
    [1e-7, 2e-7, 1e-5, 5e-5, 5e-7],  // 1.8e-8, 5.0e-8, 1.2e-6, 6.0e-6, 9.4e-8
    [5e-9, 1e-9, 5e-7, 2e-7, 2e-12], // 7.2e-10, 1.5e-10, 7.2e-8, 3.3e-8, 2.8e-13
    [5e-5, 2e-4, 1e-2, 5e-2, 2e-3],  // 9.8e-6, 2.2e-5, 1.4e-3, 5.1e-3, 3.6e-4
    [5e-9, 1e-9, 5e-8, 5e-8, 5e-13], // 6.9e-10, 1.4e-10, 7.9e-9, 6.8e-9, 7.3e-14
];
/// Height (m), normal and friction of the terrain; the largest error is 3.4e-16.
const TERRAIN: f64 = 3e-15;

fn replay(case: usize) {
    let files = data(case);
    let mut p = parser(case, &files, true);
    let head = &rows(0., case)[0];
    assert_eq!(f64::from(p.has_model_data()), head[2]);
    assert_eq!(f64::from(p.vehicle().is_none()), head[3]);
    assert_eq!(f64::from(p.parser().output_enabled()), head[6]);
    assert_eq!(p.timestep(), head[7]);
    p.parser_mut().set_output_dir("OUT", |_| true).unwrap();
    let expected = &sections(TEXT)[case.to_string().as_str()];
    assert_eq!(&p.print_output_file_info(), expected);
    p.create_vehicle(&view(&files)).unwrap();
    let tracked = matches!(p.vehicle(), Some(ParsedVehicle::Tracked(_)));
    assert_eq!(f64::from(tracked), head[4]);
    assert_eq!(f64::from(p.terrain().is_none()), head[5]);
    for r in rows(3., case) {
        // The meshes and the other shapes of a part: none for a chassis without files, and the spindle of a wheel.
        let v = p.visuals();
        let (kind, meshes, others) = match r[2] as usize {
            0 => (Some(v.chassis), 1, 0),
            1 => (Some(v.suspension), 0, 1),
            3 => {
                assert_eq!(v.wheel, v.tire);
                (v.wheel, 2, 1)
            }
            _ => (v.track, 0, 1),
        };
        let is_mesh = kind == Some(VisualizationType::Mesh);
        assert_eq!(is_mesh, meshes > 0);
        assert!(r[3] == f64::from(meshes) || case == 4 && r[3] == 0.);
        assert!(r[4] >= f64::from(others), "{r:?}");
    }
    let terrain = p.terrain().cloned();
    let points = rows(4., case);
    assert_eq!(points.is_empty(), terrain.is_none());
    let mut worst_terrain = 0f64;
    for r in points {
        let s = terrain.as_ref().unwrap().query(vec(&r[2..])).unwrap();
        let normal = (s.normal - vec(&r[6..])).norm();
        let error = normal.max((s.height - r[5]).abs());
        worst_terrain = worst_terrain.max(error.max((s.friction - r[9]).abs()));
    }
    assert!(worst_terrain <= TERRAIN, "{worst_terrain:e}");
    let c = p.created_mut().unwrap();
    let counts = [c.world.bodies().len(), c.train.shafts.len()];
    assert_eq!(counts.map(|n| n as f64), head[8..10]);
    let o = c.outputs;
    let counts = [
        usize::from(o.chassis),
        o.axles + o.tracks,
        o.steerings,
        usize::from(o.driveline),
    ];
    assert_eq!(counts.map(|n| n as f64), rows(5., case)[0][2..6]);
    let (heads, parts) = (rows(1., case), rows(2., case));
    let worst = compare(c, &heads, &parts, STEPS[case], head[7], |n| driver(case, n));
    let list = worst.map(|w| format!("{w:.1e}"));
    println!(
        "case {case}: {}, terrain {worst_terrain:.1e}",
        list.join(", ")
    );
    for (i, (w, t)) in worst.iter().zip(&TOLERANCES[case]).enumerate() {
        assert!(w <= t, "case {case} error {i}: {w:e} above {t:e}");
    }
}

fn compare(
    c: &mut CreatedVehicle,
    heads: &[Vec<f64>],
    parts: &[Vec<f64>],
    steps: usize,
    dt: f64,
    driver: impl Fn(usize) -> DriverCommands,
) -> [f64; 5] {
    let mut worst = [0f64; 5];
    let mut seen = [0; 2];
    for n in 0..=steps {
        if n > 0 {
            assert!(c.synchronize(&driver(n - 1)), "step {n}");
            c.advance(dt).unwrap();
        }
        for r in heads.iter().filter(|r| r[2] == n as f64) {
            seen[0] += 1;
            let v = c.report().unwrap();
            assert!((v.time - r[3]).abs() <= 1e-12);
            assert!((v.mass - r[17]).abs() <= 1e-12 * r[17]);
            assert_eq!(f64::from(v.gear), r[15]);
            let shafts = [
                (v.output_torque, r[12]),
                (v.motor_speed, r[13]),
                (v.motorshaft_speed, r[14]),
                (v.driveshaft_speed, r[16]),
            ];
            let shafts = shafts.map(|(a, b)| (a - b).abs() / b.abs().max(1.));
            let errors = [
                (v.frame.position - vec(&r[4..])).norm(),
                turn(v.frame.rotation, &r[7..]),
                (v.speed - r[11]).abs(),
                0.,
                shafts.into_iter().fold(0., f64::max),
            ];
            worst = std::array::from_fn(|i| worst[i].max(errors[i]));
        }
        let all = c.parts().unwrap();
        for r in parts.iter().filter(|r| r[2] == n as f64) {
            seen[1] += 1;
            let m = &all[r[3] as usize];
            let errors = [
                (m.frame.position - vec(&r[4..])).norm(),
                turn(m.frame.rotation, &r[7..]),
                (m.velocity - vec(&r[11..])).norm(),
                (m.angular_velocity - vec(&r[14..])).norm(),
                0.,
            ];
            worst = std::array::from_fn(|i| worst[i].max(errors[i]));
        }
    }
    assert_eq!(seen, [heads.len(), parts.len()]);
    worst
}

#[test]
fn polaris_on_a_plane() {
    replay(0);
}

#[test]
fn hmmwv_with_shafts_on_two_patches() {
    replay(1);
}

/// Same wrapper, inputs and tolerances as case 1. Switch exactly one powertrain component.
#[test]
fn hmmwv_mixed_powertrains() {
    for (case, component, invalid) in [
        (
            8,
            "AutomaticTransmission",
            "vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.json",
        ),
        (
            9,
            "Engine",
            "vehicle/sedan/powertrain/Sedan_ManualTransmissionShafts.json",
        ),
    ] {
        let mut scenes = sections(SCENES);
        let model = scenes["hmmwv.yaml"].replace(
            &format!("{component}Shafts"),
            &format!("{component}SimpleMap"),
        );
        let mut files = model_files(model.clone());
        scenes.insert("hmmwv.yaml", model);
        let load = |name: &str| scenes.get(name).or_else(|| files.get(name)).cloned();
        let desc = VehicleDescription::load(&scenes["1.yaml"], &load, "", &|name| {
            files.contains_key(name)
        })
        .unwrap();
        let transmission = desc.model.transmission_json.clone();
        let mut p = VehicleParser::new(desc, true).unwrap();
        p.create_vehicle(&view(&files)).unwrap();
        let c = p.created_mut().unwrap();
        let head = &rows(0., case)[0];
        // Only the shaft side should install train components. A map-only fallback
        // would leave all three empty and an all-shaft fallback would fill all three.
        assert_eq!(
            [
                c.train.engines.len(),
                c.train.transmissions.len(),
                c.train.converters.len()
            ],
            if case == 8 { [1, 0, 0] } else { [0, 1, 1] }
        );
        assert_eq!(
            [c.world.bodies().len() as f64, c.train.shafts.len() as f64],
            head[8..10]
        );
        let (heads, parts) = (rows(1., case), rows(2., case));
        assert_eq!((heads.len(), parts.len()), (11, 12));
        let worst = compare(c, &heads, &parts, STEPS[1], head[7], |n| driver(1, n));
        println!("mixed case {case}: {worst:?}");
        for (w, t) in worst.into_iter().zip(TOLERANCES[1]) {
            assert!(w <= t, "case {case}: {w:e} above {t:e}");
        }
        // Neither a mixed shaft-engine CVT nor a mixed manual shaft gearbox is supported.
        let before = format!("{c:?}");
        files.insert(transmission, read(invalid).unwrap());
        assert!(p.create_vehicle(&view(&files)).is_err());
        assert_eq!(format!("{:?}", p.created().unwrap()), before);
    }
}

#[test]
fn marder_from_the_state_after_the_load() {
    replay(2);
}

#[test]
fn m113_with_bds_driveline_and_without_terrain() {
    replay(3);
}

#[test]
fn three_axles_on_a_mesh() {
    replay(4);
}

#[test]
fn polaris_with_barzilai_borwein() {
    replay(5);
}

#[test]
fn polaris_on_a_height_map() {
    replay(7);
}

#[test]
fn a_sudden_steering_input_does_not_stop_the_vehicle() {
    replay(6);
}

/// data/yaml/vehicle as it is, with either model: both build and step. The files give the names relative to their folder.
#[test]
fn the_files_of_the_demo_build_both_vehicles() {
    let yaml = |name: &str| read(&format!("yaml/vehicle/{name}")).unwrap();
    for (model, case, other) in [("model_polaris.yaml", 0, "#"), ("model_marder.yaml", 2, "")] {
        let mut wrapper = yaml("vehicle.yaml");
        if other.is_empty() {
            wrapper = wrapper
                .replace("model:  \"model_polaris.yaml\"", "")
                .replace("#model:", "model:");
        }
        let mut files = data(case);
        for (name, text) in files.clone() {
            files.insert(format!("yaml/vehicle/../../{name}"), text);
        }
        let texts = [model, "solver.yaml"].map(|name| (name, yaml(name)));
        let read = |name: &str| {
            let own = texts.iter().find(|(n, _)| *n == name).map(|(_, t)| t);
            own.or_else(|| files.get(name)).cloned()
        };
        let exists = |name: &str| files.contains_key(name);
        let d = VehicleDescription::load(&wrapper, &read, "yaml/vehicle", &exists).unwrap();
        let mut p = VehicleParser::new(d, false).unwrap();
        let info = p.print_output_file_info();
        assert!(info.ends_with("_<subsystem>.FRAMES.h5\n"), "{info}");
        p.create_vehicle(&view(&files)).unwrap();
        let c = p.created_mut().unwrap();
        for _ in 0..3 {
            assert!(c.synchronize(&driver(6, 0)));
            c.advance(5e-4).unwrap();
        }
        assert!(c.report().unwrap().frame.position.is_finite());
    }
}

/// SetOutput of every axle and steering, and ChShaftsClutch in a system with a linear and with an iterative solver.
#[test]
fn outputs_count_all_axles_and_clutches_follow_the_solver() {
    let scenes = sections(SCENES);
    let create = |case: usize, from: &str, to: &str| {
        let files = data(case);
        let wrapper = &scenes[format!("{case}.yaml").as_str()];
        assert!(wrapper.contains(from));
        let read = |name: &str| scenes.get(name).or_else(|| files.get(name)).cloned();
        let exists = |name: &str| files.contains_key(name);
        let text = wrapper.replace(from, to);
        let d = VehicleDescription::load(&text, &read, "", &exists).unwrap();
        let mut p = VehicleParser::new(d, false).unwrap();
        p.create_vehicle(&view(&files)).unwrap();
        p.created().unwrap().clone()
    };
    let quiet = "gravity: [0, 0, -9.81]\n";
    let output = format!("{quiet}output:\n  format: ASCII\n  mode: SERIES\n  fps: 10\n");
    assert_eq!(create(4, quiet, quiet).outputs.axles, 0);
    assert_eq!(create(4, quiet, &output).outputs.axles, 3);
    // The brakes of the Polaris are clutches between shafts.
    let decided = |solver: &str| {
        let mut c = create(0, "lu_smc.yaml", solver);
        assert!(c.synchronize(&driver(0, 0)));
        c.advance(5e-4).unwrap();
        let links = 0..c.train.links.len();
        links
            .filter(|&id| c.train.linear_clutch_state(id).is_some())
            .count()
    };
    assert_eq!(decided("lu_smc.yaml"), 4);
    assert_eq!(decided("bb.yaml"), 0);
}

/// CreateVehicle sets the type of the chassis to MESH and of all other subsystems of a tracked vehicle to PRIMITIVES.
#[test]
fn each_part_of_a_tracked_vehicle_gets_its_visualization_type() {
    use chrono_rs::vehicle_models::tracked_model::TrackedVisualization;
    use VisualizationType::{Mesh, Primitives};
    let files = data(3);
    let mut p = parser(3, &files, false);
    p.create_vehicle(&view(&files)).unwrap();
    let Some(ParsedVehicle::Tracked(car)) = p.vehicle() else {
        panic!("a tracked vehicle")
    };
    let expected = TrackedVisualization {
        chassis: Mesh,
        sprocket: Primitives,
        idler: Primitives,
        suspension: Primitives,
        idler_wheel: Primitives,
        road_wheel: Primitives,
        roller: Primitives,
        track_shoe: Primitives,
    };
    assert_eq!(car.installed.visualization, expected);
}

/// The tires follow the step of the solver file; those of the compiled parser keep 1 ms (ChTire.cpp:40).
#[test]
fn tires_follow_the_step_of_the_file() {
    let files = data(1);
    for (quirks, step) in [(false, None), (true, Some(1e-3))] {
        let mut p = parser(1, &files, quirks);
        p.create_vehicle(&view(&files)).unwrap();
        let world = &p.created().unwrap().world;
        let steps: Vec<_> = (0..8).filter_map(|id| world.tire_step(id)).collect();
        assert_eq!(steps, [step; 4]);
    }
}

/// The inputs of a step act in that step, and one step late in the compiled classes.
#[test]
fn the_default_has_no_delays() {
    let files = data(3);
    let speed = |quirks: bool| {
        let mut p = parser(3, &files, quirks);
        p.create_vehicle(&view(&files)).unwrap();
        let c = p.created_mut().unwrap();
        for throttle in [0., 1.] {
            let mut inputs = DriverCommands::default();
            assert!(inputs.set_throttle(throttle) && c.synchronize(&inputs));
            c.advance(1e-3).unwrap();
        }
        c.report().unwrap().motor_speed
    };
    let (documented, compiled) = (speed(false), speed(true));
    println!("motor speed {documented} rad/s, compiled {compiled} rad/s");
    assert!(documented > 10. * compiled.abs());
}

/// The inputs are limited to their ranges.
#[test]
fn the_inputs_are_limited_to_their_ranges() {
    let files = data(3);
    let after = |[throttle, steering, braking, clutch]: [f64; 4]| {
        let mut p = parser(3, &files, false);
        p.create_vehicle(&view(&files)).unwrap();
        let c = p.created_mut().unwrap();
        for _ in 0..2 {
            let mut d = DriverCommands::default();
            assert!(d.set_throttle(throttle) && d.set_steering(steering));
            assert!(d.set_braking(braking) && d.set_clutch(clutch));
            assert!(!d.set_throttle(f64::NAN) && !d.set_clutch(f64::NAN));
            assert!(c.synchronize(&d));
            c.advance(1e-3).unwrap();
        }
        let r = c.report().unwrap();
        format!("{:?} {} {:?}", r.frame, r.motor_speed, c.parts().unwrap())
    };
    let limits = after([1., -1., 0., 1.]);
    assert_eq!(after([2., -3., -1., 9.]), limits);
    assert_ne!(after([0.5, -1., 0., 1.]), limits);
}

#[test]
fn a_refused_call_keeps_the_vehicle() {
    let mut files = data(0);
    let mut p = parser(0, &files, true);
    p.create_vehicle(&view(&files)).unwrap();
    let state = |p: &VehicleParser| format!("{:?}", p.created().unwrap());
    let before = state(&p);
    let good = p.description.clone();
    let tire = "vehicle/Polaris/Polaris_TMeasyTire.json";
    // A file that is missing, that is no JSON text or that is the file of another part; a comment without an end.
    for (name, text) in [
        (good.model.vehicle_json.as_str(), None),
        (good.model.engine_json.as_str(), None),
        (tire, None),
        ("Polaris/Polaris_Chassis.json", None),
        ("vehicle/terrain/RigidPlane.json", None),
        (tire, Some("{".to_owned())),
        (tire, Some(format!("{} /* open", files[tire]))),
        (
            good.model.transmission_json.as_str(),
            Some(files[&good.model.engine_json].clone()),
        ),
    ] {
        let kept = files.remove(name).unwrap();
        if let Some(text) = text {
            files.insert(name.to_owned(), text);
        }
        assert!(p.create_vehicle(&view(&files)).is_err(), "{name}");
        files.insert(name.to_owned(), kept);
        assert_eq!(state(&p), before, "{name}");
    }
    for change in [
        |d: &mut VehicleDescription| d.model.init_position.x = f64::NAN,
        |d: &mut VehicleDescription| d.model.init_position.z = 1e300,
        |d: &mut VehicleDescription| d.model.init_yaw = f64::INFINITY,
        |d: &mut VehicleDescription| d.model.tire_json = None,
    ] {
        change(&mut p.description);
        assert!(p.create_vehicle(&view(&files)).is_err());
        p.description = good.clone();
        assert_eq!(state(&p), before);
    }
    let c = p.created_mut().unwrap();
    for step in [0., -1e-3, f64::NAN, f64::INFINITY] {
        assert!(c.advance(step).is_err());
    }
    assert_eq!(state(&p), before);
}

/// Images that are not the plain PGM format with 8 or 16 bits, or that do not hold the levels of their size.
#[test]
fn invalid_height_maps_are_refused() {
    let mut files = data(7);
    let mut p = parser(7, &files, true);
    p.create_vehicle(&view(&files)).unwrap();
    let height = |p: &VehicleParser| p.terrain().unwrap().query(Vec3::Z * 9.).unwrap().height;
    let (name, before) = ("terrain/height_maps/bump64.bmp", height(&p));
    let good = files[name].clone();
    let wide = good.replacen("64 64", "4294967296 4294967296", 1);
    for bad in [
        String::new(),
        good.replacen("P2", "P5", 1),
        good.replacen("255", "127", 1),
        good.replacen("64 64", "64 65", 1),
        good.replacen("64 64", "64 63", 1),
        good.replacen("64 64", "0 64", 1),
        wide,
        format!("{good} 1"),
        good.replacen("\n255\n", "\n255\n25", 1) + "x",
        good.replacen("\n255\n", "\n255\n999", 1),
        "P2 2 2 255 1 2 3 -4".to_owned(),
    ] {
        files.insert(name.to_owned(), bad);
        assert!(p.create_vehicle(&view(&files)).is_err());
        assert_eq!(height(&p), before);
    }
    // 16-bit levels: 257 times the 8-bit ones.
    let mut parts = good.splitn(4, '\n');
    let head: Vec<&str> = parts.by_ref().take(2).collect();
    let levels = parts.nth(1).unwrap().split_ascii_whitespace();
    let levels: Vec<String> = levels
        .map(|l| (257 * l.parse::<u32>().unwrap()).to_string())
        .collect();
    let deep = format!("{}\n65535\n{}", head.join("\n"), levels.join("\n"));
    files.insert(name.to_owned(), deep);
    p.create_vehicle(&view(&files)).unwrap();
    assert_eq!(height(&p), before);
}

/// Both factory band models install without editing the shoe files.
#[test]
fn factory_band_models_install() {
    for kind in ["Bushing", "ANCF"] {
        let mut p = parser(3, &data(3), true);
        let model = sections(SCENES)["m113.yaml"].replace("SinglePin_BDS", &format!("Band{kind}"));
        let files = model_files(model);
        p.description.model.vehicle_json =
            format!("vehicle/M113/vehicle/M113_Vehicle_Band{kind}.json");
        p.create_vehicle(&view(&files)).unwrap();
        assert!(p.vehicle().is_some(), "{kind}");
    }
}

/// The vehicle file that gives the kind of the vehicle, with a comment that does not end, and the largest iteration count.
#[test]
fn the_loader_refuses_open_comments_and_too_many_iterations() {
    let files = data(0);
    let scenes = sections(SCENES);
    let load = |vehicle: &str, iterations: usize| {
        let read = |name: &str| {
            Some(match name {
                "vehicle/Polaris/Polaris.json" => vehicle.to_owned(),
                "bb.yaml" => scenes["bb.yaml"].replace("4000", &iterations.to_string()),
                _ => scenes.get(name)?.clone(),
            })
        };
        let exists = |name: &str| files.contains_key(name);
        VehicleDescription::load(&scenes["5.yaml"], &read, "", &exists)
    };
    let vehicle = &files["vehicle/Polaris/Polaris.json"];
    assert!(load(&format!("/* closed */ {vehicle} // line"), 1).is_ok());
    for bad in [
        format!("{vehicle} /* open"),
        format!("/* open {vehicle}"),
        format!("{vehicle} /"),
    ] {
        assert!(load(&bad, 1).is_err());
    }
    let mut p = VehicleParser::new(load(vehicle, 4096).unwrap(), true).unwrap();
    assert!(p.create_vehicle(&view(&files)).is_ok());
    assert!(p.vehicle().is_some());
    let e = VehicleParser::new(load(vehicle, 4097).unwrap(), true)
        .err()
        .unwrap();
    assert_eq!(e.name, "BARZILAI_BORWEIN");
    // The solvers that the step of the shafts does not have.
    let refused = |edit: &dyn Fn(&mut SolverSettings)| {
        let mut d = load(vehicle, 10).unwrap();
        edit(&mut d.mbs.sim.solver);
        let mut p = VehicleParser::new(d, true).unwrap();
        let e = p.create_vehicle(&view(&files)).err().unwrap();
        assert!(p.vehicle().is_none());
        e.reason
    };
    for kind in [SolverType::Psor, SolverType::Apgd] {
        let reason = refused(&|s| s.kind = kind);
        assert_eq!(
            reason,
            "a vehicle needs a linear solver or BARZILAI_BORWEIN"
        );
    }
    let reason = refused(&|s| s.enable_diagonal_preconditioner = false);
    assert_eq!(reason, "a vehicle needs the diagonal preconditioner");
}

// Same order as TOLERANCES. On the second step the nearly unloaded transmission
// delivers about -0.0041 N m. Its output torque differs by 5.7e-9 N m.
const BAND_BOUNDS: [f64; 5] = [1e-12, 1e-12, 1e-9, 5e-9, 1e-8];

#[test]
fn both_ancf_tracks_and_the_vehicle_share_one_step() {
    for (length, width) in [(1, 1), (2, 1), (1, 2), (2, 2)] {
        band_step(length, width);
    }
}

#[test]
fn longer_ancf_web_grids_transfer_forces_on_both_tracks() {
    for length in [3, 4] {
        band_step(length, 1);
    }
}

#[test]
fn three_elements_across_ancf_webs_replay_both_steps() {
    band_step(1, 3);
}

#[test]
fn four_elements_across_ancf_webs_replay_both_steps() {
    band_step(1, 4);
}

#[test]
fn stock_belt_advances_with_both_tracks_and_all_attachments() {
    band_step(3, 4);
}

fn band_step(length: usize, width: usize) {
    let mut scenes = sections(SCENES);
    let model = scenes["m113.yaml"].replace("SinglePin_BDS", "BandANCF");
    let mut files = model_files(model.clone());
    scenes.insert("m113.yaml", model);
    // The stock belt uses the SMC setup from the generator. Keep the
    // smaller grids as Release NSC controls with collisions disabled.
    let stock = (length, width) == (3, 4);
    let solver = if stock {
        scenes["lu_smc.yaml"].replace("5e-4", "1e-5")
    } else {
        scenes["lu_nsc.yaml"].replace("1e-3", "1e-5")
    };
    scenes.insert("lu_nsc.yaml", solver);
    let get = |name: &str| scenes.get(name).or_else(|| files.get(name)).cloned();
    let d = VehicleDescription::load(&scenes["3.yaml"], &get, "", &|name| {
        files.contains_key(name)
    })
    .unwrap();
    let mut p = VehicleParser::new(d, true).unwrap();
    let shoe = "M113/track_shoe/M113_TrackShoeBandANCF.json";
    let full = files[shoe].clone();
    let web = |length: usize, width: usize| {
        full.replace(
            "Number Elements Length\": 3",
            &format!("Number Elements Length\": {length}"),
        )
        .replace(
            "Number Elements Width\": 4",
            &format!("Number Elements Width\": {width}"),
        )
    };
    files.insert(shoe.into(), web(length, width));
    assert_eq!(p.timestep(), 1e-5);
    p.create_vehicle(&view(&files)).unwrap();
    let c = p.created_mut().unwrap();
    assert_eq!(c.world.smc().is_some(), stock);
    assert_eq!(c.world.nsc().is_some(), !stock);
    assert_eq!(c.world.mesh_count(), 2);
    // Both end sections of each web have position and slope links.
    let links = 4 * (width + 1);
    assert_eq!(c.world.mesh_link_count(), 211 * links);
    assert_eq!(c.world.bodies().len(), 238);
    for (id, count) in [105, 106].into_iter().enumerate() {
        let mesh = c.world.mesh(id).unwrap();
        assert_eq!(mesh.element_count(), length * width * count);
        assert_eq!(mesh.node_count(), (length + 1) * (width + 1) * count);
    }
    if stock {
        // No third mesh or cross-web node links may use the two-track budget.
        assert!(c.world.mesh_mut(0).is_none());
        assert!(c.world.add_mesh_node_link((0, 0), (1, 0)).is_none());
        let extra = chrono_rs::fea::step::Mesh::new_mixed([0.; 3]).unwrap();
        assert!(c.world.add_mesh(extra).is_none());
        assert_eq!(c.world.mesh_count(), 2);
    }
    let case = (10 * length + width) as f64;
    let rows = |kind| {
        include_str!("vehicle-yaml-band.csv")
            .lines()
            .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
            .filter(|r: &Vec<f64>| r[0] == kind && r[1] == case)
            .collect::<Vec<_>>()
    };
    let (heads, parts) = (rows(1.), rows(2.));
    assert_eq!([heads.len(), parts.len()], [3, 180]);
    let worst = compare(c, &heads, &parts, 2, 1e-5, |_| DriverCommands::default());
    println!("ANCF {length}x{width} {worst:?}");
    for (error, bound) in worst.into_iter().zip(BAND_BOUNDS) {
        assert!(error <= bound, "{length}x{width} {worst:?}");
    }
    // Each web is attached to both treads, with actual force transfer on both tracks.
    for side in [0..105 * links, 105 * links..211 * links] {
        assert!(side.step_by(2).any(|id| c
            .world
            .mesh_link_reaction(id)
            .unwrap()
            .iter()
            .any(|&force| force != 0.)));
    }
    // Reject grids that exceed the supported dimensions.
    for unsupported in [
        web(5, 1),
        web(1, 5),
        web(3, 2),
        web(2, 3),
        web(3, 5),
        web(4, 4),
    ] {
        files.insert(shoe.into(), unsupported);
        assert!(p.create_vehicle(&view(&files)).is_err());
        assert_eq!(p.created().unwrap().world.time(), 2e-5);
    }
}
