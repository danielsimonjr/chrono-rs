//! Suspension assemblies replayed against the chrono_vehicle classes that axle-assembly.sh loads with ReadSuspensionJSON.
//! Each case mounts one data file on a fixed, tilted chassis and compares the assembled bodies, joints and spring-dampers,
//! then four load phases at the wheel centers. Row layout: see src/tests/rust/axle-assembly.sh.
#[path = "common/assembly.rs"]
mod assembly;
use assembly::{joints, pose, rotation_error, rows, world_point, Worst};
use chrono_rs::{
    antiroll::AntirollBarSpec,
    chassis::{ChassisSpec, ConnectorSpec},
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    wheeled::{Axle, SuspensionSpec, TrailerSpec},
};
use std::collections::BTreeMap;

// Tolerances, declared before the comparison. Assembly values are closed form from the same hardpoints.
const ASSEMBLY: f64 = 1e-9;
// The load phases integrate 160 steps of 1 ms. Chrono uses a direct solver on the linearized implicit Euler system and Rust
// projects the velocity constraints with Barzilai-Borwein, so the bounds follow the largest differences measured over the
// data files (9.3e-9 m, 9.2e-6 m/s and 9.2e-3 N, all for the bushed semi-trailing arm) and are not closed-form limits.
const POSITION: f64 = 1e-7;
const VELOCITY: f64 = 1e-4;
const FORCE: f64 = 0.05;
// Windows of 20 steps that start from the compiled state (metres or radians, m/s or rad/s). The largest differences are 3.1e-8 m,
// 9.4e-6 rad/s and 3.5e-7 rad; the last is the twist of the multi-link rods, whose JSON axes are 1e-7 longer than a unit
// vector (ChMultiLink builds the joint frame from them as they are, the port normalizes them without `compiled_quirks`).
const RESTART_POSITION: f64 = 1e-6;
const RESTART_VELOCITY: f64 = 1e-4;
const DT: f64 = 1e-3;
const LOADS: [f64; 4] = [0., 2000., -1000., 3500.];

/// Data files with text replacements, named as in the VARIANT table of axle-assembly.sh: (name, source, pairs of old and
/// new text). Each pair replaces every occurrence of its old text, in order.
#[allow(clippy::type_complexity)]
const VARIANTS: [(&str, &str, &[(&str, &str)]); 17] = [
    (
        "arm-level",
        "gator/json/Gator_SingleWishboneFront.json",
        &[
            (
                "\"Location Upright\": [ 0, 0.48, -0.02 ]",
                "\"Location Upright\": [ 0, 0.48, 0 ]",
            ),
        ],
    ),
    (
        "univ-unit",
        "generic/suspension/MultiLink.json",
        &[
            (
                "\"Universal Joint Axis Chassis\": [-0.272, 0.962, 0.0]",
                "\"Universal Joint Axis Chassis\": [-0.28, 0.96, 0.0]",
            ),
        ],
    ),
    (
        "wishbone-products",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
        &[
            (
                "\"Products of Inertia\": [ 0, 0, 0 ]",
                "\"Products of Inertia\": [ 0.005, -0.004, 0.003 ]",
            ),
        ],
    ),
    (
        "semi-bushing",
        "generic/suspension/SemiTrailingArm.json",
        &[
            (
                "\"Location Spindle\":         [0.0, 0.9, 0.0]",
                "\"Location Spindle\": [0.0, 0.9, 0.0], \"Bushing Data\": { \"Stiffness Linear\": 7e7, \"Damping Linear\": 3.5e4, \"Stiffness Rotational\": 1e5, \"Damping Rotational\": 500, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 800, \"Damping Rotational\": 40 } }",
            ),
            (
                "\"Damping Coefficient\":      20000.000",
                "\"Damping Coefficient\":      1500.000",
            ),
        ],
    ),
    (
        "tierod-bushing",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json",
        &[("\"Inertia\": [ 0.05, 0.05, 0.5 ],", "\"Inertia\": [ 0.05, 0.05, 0.5 ], \"Bushing Data\": { \"Stiffness Linear\": 5e7, \"Damping Linear\": 2.5e4, \"Stiffness Rotational\": 8e4, \"Damping Rotational\": 400, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 500, \"Damping Rotational\": 30 } },")],
    ),
    (
        "multilink-tierod-body",
        "generic/suspension/MultiLink.json",
        &[("\"Universal Joint Axis Chassis\": [-0.272, 0.962, 0.0]", "\"Universal Joint Axis Chassis\": [-0.28, 0.96, 0.0]"), ("\"Location Chassis\":             [-0.257, 0.320, -0.116],", "\"Mass\": 2.2, \"Radius\": 0.014, \"Inertia\": [0.035, 0.035, 0.0018], \"Location Chassis\": [-0.257, 0.320, -0.116],")],
    ),
    (
        "multilink-bushings",
        "generic/suspension/MultiLink.json",
        &[("\"Universal Joint Axis Chassis\": [-0.272, 0.962, 0.0]", "\"Universal Joint Axis Chassis\": [-0.28, 0.96, 0.0]"), ("\"Location Chassis\":             [-0.257, 0.320, -0.116],", "\"Mass\": 2.2, \"Radius\": 0.014, \"Inertia\": [0.035, 0.035, 0.0018], \"Bushing Data\": { \"Stiffness Linear\": 6e7, \"Damping Linear\": 3e4, \"Stiffness Rotational\": 9e4, \"Damping Rotational\": 450, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 600, \"Damping Rotational\": 35 } }, \"Location Chassis\": [-0.257, 0.320, -0.116],")],
    ),
    (
        "single-tierod-body",
        "gator/json/Gator_SingleWishboneFront.json",
        &[("\"Location Upright\": [ 0, 0.48, -0.02 ]", "\"Location Upright\": [ 0, 0.48, 0 ]"), ("\"Location Chassis\": [ -0.05, 0.21, 0.08 ],", "\"Mass\": 1.4, \"Radius\": 0.012, \"Inertia\": [0.012, 0.012, 0.0009], \"Location Chassis\": [ -0.05, 0.21, 0.08 ],")],
    ),
    (
        "single-bushings",
        "gator/json/Gator_SingleWishboneFront.json",
        &[("\"Location Upright\": [ 0, 0.48, -0.02 ]", "\"Location Upright\": [ 0, 0.48, 0 ]"), ("\"Location Chassis\": [ -0.05, 0.21, 0.08 ],", "\"Mass\": 1.4, \"Radius\": 0.012, \"Inertia\": [0.012, 0.012, 0.0009], \"Bushing Data\": { \"Stiffness Linear\": 5e7, \"Damping Linear\": 2.5e4, \"Stiffness Rotational\": 8e4, \"Damping Rotational\": 400, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 500, \"Damping Rotational\": 30 } }, \"Location Chassis\": [ -0.05, 0.21, 0.08 ],"), ("\"Products of Inertia\": [ 0, 0, 0 ]", "\"Products of Inertia\": [ 0.0012, -0.0008, 0.0005 ]"), ("\"Location Chassis\": [ 0, 0.06, 0 ],", "\"Bushing Data\": { \"Stiffness Linear\": 7e7, \"Damping Linear\": 3.5e4, \"Stiffness Rotational\": 1e5, \"Damping Rotational\": 500, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 900, \"Damping Rotational\": 45 } }, \"Location Chassis\": [ 0, 0.06, 0 ],")],
    ),
    (
        "primaxx-tierod-body",
        "generic/suspension/HendricksonPRIMAXX.json",
        &[("\"Location Chassis\": [ -0.091, 0.400, -0.079 ],", "\"Mass\": 3.1, \"Radius\": 0.018, \"Inertia\": [0.07, 0.07, 0.003], \"Location Chassis\": [ -0.091, 0.400, -0.079 ],")],
    ),
    (
        "primaxx-bushings",
        "generic/suspension/HendricksonPRIMAXX.json",
        &[("\"Location Chassis\": [ -0.091, 0.400, -0.079 ],", "\"Mass\": 3.1, \"Radius\": 0.018, \"Inertia\": [0.07, 0.07, 0.003], \"Bushing Data\": { \"Stiffness Linear\": 5e7, \"Damping Linear\": 2.5e4, \"Stiffness Rotational\": 8e4, \"Damping Rotational\": 400, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 500, \"Damping Rotational\": 30 } }, \"Location Chassis\": [ -0.091, 0.400, -0.079 ],")],
    ),
    (
        "three-bushings",
        "generic/suspension/ThreeLinkIRS.json",
        &[("\"Location Spindle\":         [0.0, 0.9, 0.0]", "\"Bushing Data Chassis\": { \"Stiffness Linear\": 7e7, \"Damping Linear\": 3.5e4, \"Stiffness Rotational\": 1e5, \"Damping Rotational\": 500, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 900, \"Damping Rotational\": 45 } }, \"Location Spindle\":         [0.0, 0.9, 0.0]"), ("\"Location Arm\":             [-0.1, 0.9, 0.1],", "\"Bushing Data Arm\": { \"Stiffness Linear\": 5e7, \"Damping Linear\": 2.5e4, \"Stiffness Rotational\": 8e4, \"Damping Rotational\": 400, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 500, \"Damping Rotational\": 30 } }, \"Bushing Data Chassis\": { \"Stiffness Linear\": 6e7, \"Damping Linear\": 3e4, \"Stiffness Rotational\": 9e4, \"Damping Rotational\": 450, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 600, \"Damping Rotational\": 35 } }, \"Location Arm\":             [-0.1, 0.9, 0.1],"), ("\"Location Arm\":             [-0.1, 0.9, 0.0],", "\"Bushing Data Arm\": { \"Stiffness Linear\": 5.5e7, \"Damping Linear\": 2.7e4, \"Stiffness Rotational\": 8.5e4, \"Damping Rotational\": 420, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 550, \"Damping Rotational\": 32 } }, \"Bushing Data Chassis\": { \"Stiffness Linear\": 6.5e7, \"Damping Linear\": 3.2e4, \"Stiffness Rotational\": 9.5e4, \"Damping Rotational\": 470, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 650, \"Damping Rotational\": 38 } }, \"Location Arm\":             [-0.1, 0.9, 0.0],")],
    ),
    (
        "strut-tierod-body",
        "generic/suspension/MacPhersonStrut.json",
        &[("\"Location Chassis\":         [-0.300, 0.520, -0.059],", "\"Mass\": 2.5, \"Radius\": 0.015, \"Inertia\": [0.04, 0.04, 0.002], \"Location Chassis\": [-0.300, 0.520, -0.059],")],
    ),
    (
        "strut-bushings",
        "generic/suspension/MacPhersonStrut.json",
        &[("\"Location Chassis\":         [-0.300, 0.520, -0.059],", "\"Mass\": 2.5, \"Radius\": 0.015, \"Inertia\": [0.04, 0.04, 0.002], \"Bushing Data\": { \"Stiffness Linear\": 5e7, \"Damping Linear\": 2.5e4, \"Stiffness Rotational\": 8e4, \"Damping Rotational\": 400, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 500, \"Damping Rotational\": 30 } }, \"Location Chassis\": [-0.300, 0.520, -0.059],"), ("\"Location Chassis Front\":   [0.220, 0.520, -0.156],", "\"Bushing Data\": { \"Stiffness Linear\": 7e7, \"Damping Linear\": 3.5e4, \"Stiffness Rotational\": 1e5, \"Damping Rotational\": 500, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 900, \"Damping Rotational\": 45 } }, \"Location Chassis Front\": [0.220, 0.520, -0.156],")],
    ),
    (
        "sae-bushings",
        "uaz/suspension/UAZBUS_RearSAELeafspringAxle.json",
        &[("\"Stiffness Bias\":                             1,", "\"Stiffness Bias\": 1, \"Shackle Bushing Data\": { \"Stiffness Linear\": 3e7, \"Damping Linear\": 1.5e4, \"Stiffness Rotational\": 6e4, \"Damping Rotational\": 300, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 400, \"Damping Rotational\": 20 } }, \"Clamp Bushing Data\": { \"Stiffness Linear\": 7e7, \"Damping Linear\": 3.5e4, \"Stiffness Rotational\": 1e5, \"Damping Rotational\": 500, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 900, \"Damping Rotational\": 45 } }, \"Leafspring Bushing Data\": { \"Stiffness Linear\": 5e7, \"Damping Linear\": 2.5e4, \"Stiffness Rotational\": 8e4, \"Damping Rotational\": 400, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 500, \"Damping Rotational\": 30 } },"), ("\"Lateral Stiffness\":           1026438.85771329", "\"Lateral Stiffness\": 1e5"), ("[0.000532413, 0.000655461, 0.0011722]", "[1, 1, 1]")],
    ),
    (
        "sae-toebar-bushings",
        "uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json",
        &[("\"Stiffness Bias\":                             1,", "\"Stiffness Bias\": 1, \"Shackle Bushing Data\": { \"Stiffness Linear\": 3e7, \"Damping Linear\": 1.5e4, \"Stiffness Rotational\": 6e4, \"Damping Rotational\": 300, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 400, \"Damping Rotational\": 20 } }, \"Clamp Bushing Data\": { \"Stiffness Linear\": 7e7, \"Damping Linear\": 3.5e4, \"Stiffness Rotational\": 1e5, \"Damping Rotational\": 500, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 900, \"Damping Rotational\": 45 } }, \"Leafspring Bushing Data\": { \"Stiffness Linear\": 5e7, \"Damping Linear\": 2.5e4, \"Stiffness Rotational\": 8e4, \"Damping Rotational\": 400, \"DOF\": { \"Stiffness Linear\": 0, \"Damping Linear\": 0, \"Stiffness Rotational\": 500, \"Damping Rotational\": 30 } },"), ("\"Lateral Stiffness\":           947482.0", "\"Lateral Stiffness\": 1e5"), ("[0.000532413, 0.000655461, 0.0011722]", "[1, 1, 1]")],
    ),
    (
        "vehicle-frame",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
        &[
            (
                "\"Vehicle-Frame Inertia\": false",
                "\"Vehicle-Frame Inertia\": true",
            ),
        ],
    ),
];

fn data(path: &str) -> String {
    if let Some(name) = path.strip_prefix("variant:") {
        let (_, source, pairs) = VARIANTS.iter().find(|v| v.0 == name).expect("variant");
        let mut text = data(source);
        for (old, new) in pairs.iter() {
            assert!(text.contains(old), "{name}: nothing to replace");
            text = text.replace(old, new);
        }
        return text;
    }
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

struct Stand {
    world: System,
    train: Train,
    links: Couplings,
    axle: Axle,
    /// The trailer chassis body of a trailer case.
    rear: Option<usize>,
    /// Hub brakes of a trailer. Chrono adds a brake link to the spindle revolute joint of each one, at the same anchor.
    brakes: usize,
}

/// The manifest of a trailer file and the text of every input file that it or a file that it names mentions, to two levels.
/// A mesh counts where the file exists: visual meshes are not part of the data.
fn trailer_files(file: &str) -> (String, BTreeMap<String, String>) {
    let text = data(file);
    let mut parts = BTreeMap::new();
    let mut queue = vec![text.clone()];
    while let Some(source) = queue.pop() {
        for field in source.split('"').skip(1).step_by(2) {
            if parts.contains_key(field) || !(field.ends_with(".json") || field.ends_with(".obj")) {
                continue;
            }
            if field.ends_with(".obj")
                && !std::path::Path::new(&format!(
                    "{}/../data/vehicle/{field}",
                    env!("CARGO_MANIFEST_DIR")
                ))
                .exists()
            {
                continue;
            }
            let body = data(field);
            if field.ends_with(".json") {
                queue.push(body.clone());
            }
            parts.insert(field.to_string(), body);
        }
    }
    (text, parts)
}

/// "trailer:path" mounts the WheeledTrailer file on the fixed HMMWV chassis. "trailer:fifth:path" replaces its connector by a fifth wheel.
/// The trailer axles start at rest, as in Chrono.
fn trailer_stand(file: &str) -> Option<Stand> {
    let (fifth, file) = file
        .strip_prefix("fifth:")
        .map_or((false, file), |f| (true, f));
    let (text, owned) = trailer_files(file);
    let parts: BTreeMap<&str, &str> = owned
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let mut spec = TrailerSpec::from_json(&text, &parts)?;
    if fifth {
        spec.connector = ConnectorSpec::FifthWheel;
    }
    let (position, orientation) = pose();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let front = ChassisSpec::from_json(&data("hmmwv/chassis/HMMWV_Chassis.json"))?
        .install_without_contact(&mut world, Frame::new(position, orientation), 0., true)?;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let mut trailer = spec.install(&mut world, &mut train, &mut links, &front, [0., 0.])?;
    Some(Stand {
        world,
        train,
        links,
        axle: trailer.axles.remove(0),
        rear: Some(trailer.chassis.body),
        brakes: trailer
            .brakes
            .iter()
            .flat_map(|pair| pair.iter())
            .filter(|brake| brake.is_some())
            .count(),
    })
}

/// A file name of the form "suspension.json+bar.json" also installs an anti-roll bar at (1.4, 0, -0.1) in chassis coordinates.
fn stand(file: &str, spin: [f64; 2]) -> Option<Stand> {
    if let Some(trailer) = file.strip_prefix("trailer:") {
        return trailer_stand(trailer);
    }
    let (file, bar) = file
        .split_once('+')
        .map_or((file, None), |(a, b)| (a, Some(b)));
    let (file, compiled) = file
        .strip_prefix("compiled:")
        .map_or((file, false), |f| (f, true));
    let mut spec =
        SuspensionSpec::from_json(&data(file)).unwrap_or_else(|| panic!("{file}: not read"));
    if compiled || file.starts_with("variant:sae-") {
        // As SAELeafspringAxle::Create stores the bushing data, and the universal joints of ChMultiLink.
        spec = spec.with_compiled_quirks();
    }
    let (position, orientation) = pose();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut chassis = Body::new(2000., position).unwrap();
    chassis.orientation = orientation;
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let mut train = Train::default();
    let mut links = Couplings::default();
    let axle = spec.install(
        &mut world,
        &mut train,
        &mut links,
        chassis,
        Vec3::new(1.3, 0., 0.05),
        spin,
        None,
    )?;
    if let Some(bar) = bar {
        let bar = AntirollBarSpec::from_json(&data(bar))?;
        bar.install(
            &mut world,
            chassis,
            axle.antiroll_supports()?,
            Vec3::new(1.4, 0., -0.1),
        )?;
    }
    Some(Stand {
        world,
        train,
        links,
        axle,
        rear: None,
        brakes: 0,
    })
}

/// Left and right spindle values, in the layout of a sample row after the load.
fn sample(stand: &Stand) -> Vec<f64> {
    let (position, orientation) = pose();
    let mut values = Vec::new();
    let (mut lateral, mut toe, mut camber) = ([0.; 2], [0.; 2], [0.; 2]);
    for (side, id) in stand.axle.spindles().into_iter().enumerate() {
        let b = stand.world.body(id).unwrap();
        values.extend([b.position.x, b.position.y, b.position.z]);
        values.extend([
            b.orientation.w,
            b.orientation.x,
            b.orientation.y,
            b.orientation.z,
        ]);
        values.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
        let w = b.angular_velocity;
        values.extend([w.x, w.y, w.z]);
        let axis = orientation
            .conjugate()
            .rotate(b.orientation.rotate(Vec3::Y));
        toe[side] = (-axis.x).atan2(axis.y);
        camber[side] = axis.z.asin();
        lateral[side] = orientation.conjugate().rotate(b.position - position).y;
    }
    values.extend([
        lateral[0] - lateral[1],
        toe[0],
        camber[0],
        toe[1],
        camber[1],
    ]);
    values
}

/// Length, velocity and force of each spring-damper in the order of the system.
fn springs(world: &System) -> Vec<[f64; 3]> {
    (0..world.spring_count())
        .map(|i| {
            let s = world.spring_state(i).unwrap();
            [s.length, s.velocity, s.force]
        })
        .collect()
}

/// The Rust spring-damper of each TSDA of the table (rows of kind 3, in system order), matched by unordered end points
/// and rest length in the assembled state, with the distance of the match. The samples keep this match: re-matching
/// them by state would pair a left element with a right one whenever both have the same length and force.
fn match_springs(rows: &[Vec<f64>], world: &System, verbose: bool) -> Vec<(usize, f64)> {
    let mut free: Vec<usize> = (0..world.spring_count()).collect();
    rows.iter()
        .filter(|r| r[1] == 3.)
        .map(|row| {
            let ends = [
                Vec3::new(row[2], row[3], row[4]),
                Vec3::new(row[5], row[6], row[7]),
            ];
            let (slot, distance) = free
                .iter()
                .enumerate()
                .map(|(k, &i)| {
                    let s = world.spring(i).unwrap();
                    let a = world_point(&world.bodies()[s.a], s.local_a);
                    let b = world_point(&world.bodies()[s.b], s.local_b);
                    let straight = (a - ends[0]).norm().max((b - ends[1]).norm());
                    let swapped = (a - ends[1]).norm().max((b - ends[0]).norm());
                    if verbose {
                        eprintln!(
                            "spring {k}: anchors {:e} rest {:e} (rust {} chrono {})",
                            straight.min(swapped),
                            (s.rest_length - row[8]).abs(),
                            s.rest_length,
                            row[8]
                        );
                    }
                    (k, straight.min(swapped) + (s.rest_length - row[8]).abs())
                })
                .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
                .expect("a spring for each TSDA row");
            (free.swap_remove(slot), distance)
        })
        .collect()
}

fn compare_assembly(rows: &[Vec<f64>], stand: &Stand, worst: &mut Worst, file: &str) {
    let summary = rows.iter().find(|r| r[1] == 0.).unwrap();
    let world = &stand.world;
    // The fixed chassis is body 0.
    assert_eq!(
        summary[2] as usize,
        world.bodies().len() - 1,
        "{file}: bodies"
    );
    assert_eq!(summary[4] as usize, world.spring_count(), "{file}: TSDA");
    assert_eq!(summary[5] as usize, world.torsion_count(), "{file}: RSDA");
    let mass: f64 = world.bodies()[1..].iter().map(Body::mass).sum();
    worst.check("mass", (mass - summary[6]).abs() / mass, 1e-12);
    for (side, id) in stand.axle.shafts().into_iter().enumerate() {
        let inertia = stand.train.shafts[id].inertia;
        worst.check("axle inertia", (inertia - summary[8 + side]).abs(), 1e-14);
    }

    // Bodies match by mass and nearest center of mass.
    let mut free: Vec<usize> = (1..world.bodies().len()).collect();
    for row in rows.iter().filter(|r| r[1] == 1.) {
        let p = Vec3::new(row[3], row[4], row[5]);
        let q = Quat::new(row[6], row[7], row[8], row[9]).normalized();
        let (slot, distance) = free
            .iter()
            .enumerate()
            .filter(|(_, &i)| (world.bodies()[i].mass() - row[2]).abs() <= 1e-12 * row[2])
            .map(|(k, &i)| (k, (world.bodies()[i].position - p).norm()))
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
            .unwrap_or_else(|| panic!("{file}: no body of mass {}", row[2]));
        let body = &world.bodies()[free.swap_remove(slot)];
        if !worst.strict {
            eprintln!(
                "body mass {} position {:e} rotation {:e}",
                row[2],
                distance,
                rotation_error(body.orientation, q)
            );
        }
        worst.check("body position", distance, ASSEMBLY);
        if row[13..16].iter().all(|v| v.abs() < 1e-12) {
            worst.check(
                "body rotation",
                rotation_error(body.orientation, q),
                ASSEMBLY,
            );
            let local = [body.inertia.x, body.inertia.y, body.inertia.z];
            for (a, b) in local.into_iter().zip(&row[10..13]) {
                worst.check("body inertia", (a - b).abs() / b.abs(), 1e-9);
            }
        } else {
            // A full Chrono tensor is held as its principal frame: compare
            // the world tensors, relative to the largest moment.
            let (d, p) = (&row[10..13], &row[13..16]);
            let chrono = [[d[0], p[0], p[1]], [p[0], d[1], p[2]], [p[1], p[2], d[2]]];
            let scale = d.iter().fold(0_f64, |m, v| m.max(v.abs()));
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                let local = q.conjugate().rotate(axis);
                let image = |r: [f64; 3]| r[0] * local.x + r[1] * local.y + r[2] * local.z;
                let expected = q.rotate(Vec3::new(
                    image(chrono[0]),
                    image(chrono[1]),
                    image(chrono[2]),
                ));
                let principal = body
                    .orientation
                    .conjugate()
                    .rotate(axis)
                    .component_mul(body.inertia);
                let actual = body.orientation.rotate(principal);
                worst.check(
                    "body world inertia",
                    (actual - expected).norm() / scale,
                    1e-12,
                );
            }
        }
    }

    // Spring-dampers match by unordered end points and rest length. Linear coefficients are compared when Chrono has them.
    let verbose = !worst.strict;
    let matches = match_springs(rows, world, verbose);
    for (row, (index, distance)) in rows.iter().filter(|r| r[1] == 3.).zip(matches) {
        let spring = world.spring(index).unwrap();
        worst.check("spring anchors and rest length", distance, ASSEMBLY);
        if row[9] != 0. || row[10] != 0. {
            worst.check(
                "spring coefficient",
                (spring.stiffness - row[9]).abs(),
                1e-9,
            );
            worst.check(
                "damping coefficient",
                (spring.damping - row[10]).abs(),
                1e-9,
            );
        }
    }

    // Joints match by code and nearest anchor.
    let mut ours = joints(world);
    let theirs: Vec<&Vec<f64>> = rows.iter().filter(|r| r[1] == 2.).collect();
    for code in [0u8, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12] {
        let a =
            ours.iter().filter(|j| j.0 == code).count() + if code == 9 { stand.brakes } else { 0 };
        let b = theirs.iter().filter(|r| r[2] as u8 == code).count();
        assert_eq!(a, b, "{file}: joints of code {code}");
    }
    for row in theirs {
        let code = row[2] as u8;
        // The brake links have no joint record in Rust: the hub brake is a torque element.
        if code == 9 && stand.brakes > 0 {
            continue;
        }
        let p = Vec3::new(row[3], row[4], row[5]);
        let (k, distance) = ours
            .iter()
            .enumerate()
            .filter(|(_, j)| j.0 == code)
            .map(|(k, j)| {
                let mut d = (j.1 - p).norm();
                if code == 3 {
                    let end = Vec3::new(row[9], row[10], row[11]);
                    let (q, _) = j.3.unwrap();
                    // A rod is unordered.
                    d = d
                        .max((q - end).norm())
                        .min((j.1 - end).norm().max((q - p).norm()));
                }
                // Hinges at one point are told apart by their axes.
                if let (Some(axis), 0) = (j.2, code) {
                    let z = Vec3::new(row[6], row[7], row[8]);
                    d += 1. - axis.normalized().dot(z).abs();
                }
                (k, d)
            })
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
            .unwrap();
        let joint = ours.swap_remove(k);
        if verbose {
            eprintln!(
                "joint code {code}: anchor error {distance:e} chrono {p:?} rust {:?} axis chrono {:?} rust {:?}",
                joint.1,
                [row[6], row[7], row[8]],
                joint.2.map(|a| a.normalized())
            );
        }
        worst.check("joint anchor", distance, ASSEMBLY);
        if code == 3 {
            worst.check("rod length", (joint.3.unwrap().1 - row[12]).abs(), ASSEMBLY);
        } else if let (Some(axis), true) = (joint.2, code == 0) {
            let z = Vec3::new(row[6], row[7], row[8]);
            worst.check("hinge axis", 1. - axis.normalized().dot(z).abs(), 1e-12);
        }
    }
}

/// Steps of the four load phases that the table covers for a data file. The front wishbone of the HMMWV with an anti-roll bar
/// has no tire: its droplink reaches a dead centre at step 33 (see the test of the droplink), where a difference of 1e-8 m
/// between two solvers grows by four orders of magnitude within two steps. The replay stops before it.
fn steps_of(file: &str) -> usize {
    if file.starts_with("hmmwv/suspension/HMMWV_DoubleWishboneFront.json+") {
        10
    } else {
        4 * 40
    }
}

fn compare_samples(rows: &[Vec<f64>], stand: &mut Stand, worst: &mut Worst, file: &str) {
    let steps = steps_of(file);
    let mut samples = rows.iter().filter(|r| r[1] == 5.);
    let expected_springs = |row: &[f64]| -> Vec<[f64; 3]> {
        (0..row[36] as usize)
            .map(|i| [row[37 + 3 * i], row[38 + 3 * i], row[39 + 3 * i]])
            .collect()
    };
    let pairing: Vec<usize> = match_springs(rows, &stand.world, false)
        .into_iter()
        .map(|(index, _)| index)
        .collect();
    let check = |stand: &Stand, row: &Vec<f64>, worst: &mut Worst, tolerance: f64| {
        let ours = sample(stand);
        // 5 header values, then two spindles of 13 values, then five angles.
        for side in 0..2 {
            let (a, b) = (
                &ours[13 * side..13 * side + 13],
                &row[5 + 13 * side..18 + 13 * side],
            );
            let p = Vec3::new(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
            worst.check("spindle position", p.norm(), tolerance);
            let q = |v: &[f64]| Quat::new(v[3], v[4], v[5], v[6]);
            worst.check("spindle rotation", rotation_error(q(a), q(b)), tolerance);
            for k in 7..13 {
                worst.check(
                    "spindle velocity",
                    (a[k] - b[k]).abs(),
                    VELOCITY.max(tolerance),
                );
            }
        }
        for k in 0..5 {
            worst.check(
                "track, toe, camber",
                (ours[26 + k] - row[31 + k]).abs(),
                tolerance,
            );
        }
        let count = row[36] as usize;
        let expected = expected_springs(row);
        let actual = springs(&stand.world);
        assert_eq!(actual.len(), count, "{file}: spring count");
        assert_eq!(pairing.len(), count, "{file}: spring count");
        for (b, &j) in expected.iter().zip(&pairing) {
            let a = &actual[j];
            worst.check("spring length", (a[0] - b[0]).abs(), tolerance);
            worst.check(
                "spring velocity",
                (a[1] - b[1]).abs(),
                VELOCITY.max(tolerance),
            );
            worst.check("spring force", (a[2] - b[2]).abs(), FORCE);
        }
        if let Some(rear) = stand.rear {
            // The 13 values of the trailer chassis follow the springs.
            let at = 37 + 3 * count;
            let (expected, body) = (&row[at..at + 13], stand.world.body(rear).unwrap());
            let p = Vec3::new(expected[0], expected[1], expected[2]);
            worst.check("trailer position", (body.position - p).norm(), tolerance);
            let q = Quat::new(expected[3], expected[4], expected[5], expected[6]);
            worst.check(
                "trailer rotation",
                rotation_error(body.orientation, q),
                tolerance,
            );
            let (v, w) = (body.velocity, body.angular_velocity);
            for (a, b) in [v.x, v.y, v.z, w.x, w.y, w.z].iter().zip(&expected[7..]) {
                worst.check("trailer velocity", (a - b).abs(), VELOCITY.max(tolerance));
            }
        }
    };
    let first = samples.next().unwrap();
    assert_eq!(first[2], 0.);
    worst.context = format!("{file} step 0");
    check(stand, first, worst, ASSEMBLY);
    let spindles = stand.axle.spindles();
    let mut done = 0;
    'phases: for load in LOADS {
        for k in 1..=40 {
            if done == steps {
                break 'phases;
            }
            done += 1;
            for id in spindles {
                let load = if id == spindles[1] && file.contains('+') {
                    load * -0.5
                } else {
                    load
                };
                stand
                    .world
                    .body_mut(id)
                    .unwrap()
                    .apply_force(Vec3::new(0., 0., load));
            }
            stand
                .links
                .step(&mut stand.world, &mut stand.train, DT)
                .unwrap_or_else(|e| panic!("{file} load {load} step {k}: {e:?}"));
            if [1, 10, 40].contains(&k) {
                let row = samples.next().unwrap();
                assert_eq!(row[4], load);
                worst.context = format!("{file} step {} load {load}", row[2]);
                check(stand, row, worst, POSITION);
            }
        }
    }
    if steps == 4 * 40 {
        assert!(samples.next().is_none());
    }
}

fn replay(family: &str, csv: &str, files: &[&str]) {
    replay_cases(family, csv, files, &(0..files.len()).collect::<Vec<_>>());
}

/// Replays the listed cases of a table. The others are data files that Chrono reads into a frame that is not a rotation.
fn replay_cases(family: &str, csv: &str, files: &[&str], cases: &[usize]) {
    let table = rows(csv);
    let mut worst = Worst::default();
    for (case, file) in files.iter().enumerate() {
        if !cases.contains(&case) {
            continue;
        }
        let rows: Vec<Vec<f64>> = table
            .iter()
            .filter(|r| r[0] as usize == case)
            .cloned()
            .collect();
        assert!(!rows.is_empty(), "{file}: no reference rows");
        let mut stand = stand(file, [4., -6.]).unwrap_or_else(|| panic!("{file}: not installed"));
        worst.context = file.to_string();
        compare_assembly(&rows, &stand, &mut worst, file);
        compare_samples(&rows, &mut stand, &mut worst, file);
        // Report mode lists the largest errors of each file separately.
        if !worst.strict {
            worst.print(family);
        }
    }
    assert_eq!(table.last().unwrap()[0] as usize + 1, files.len());
    eprintln!("{family}: {} rows", table.len());
    worst.print(family);
}

const RIGID: [&str; 4] = [
    "generic/suspension/RigidSuspension.json",
    "generic/suspension/RigidPinnedAxle.json",
    "articulated_chassis/ACV_RigidSuspension.json",
    "gator/json/Gator_RigidSuspensionRear.json",
];

#[test]
fn rigid_suspensions_match_chrono_vehicle() {
    replay("rigid", include_str!("axle-rigid.csv"), &RIGID);
}

const LEAF: [&str; 8] = [
    "citybus/suspension/CityBus_LeafspringAxle.json",
    "uaz/suspension/UAZBUS_RearLeafspringAxle.json",
    "ultra_tow/UT_LeafspringAxle.json",
    "utv_trailer/UTV_LeafspringAxle.json",
    "citybus/suspension/CityBus_ToeLeafspringAxle.json",
    "mtv/suspension/FMTV_ToeBarLeafSpringAxle.json",
    "uaz/suspension/UAZ469_FrontLeafspringAxle.json",
    "uaz/suspension/UAZBUS_FrontLeafspringAxle.json",
];

#[test]
fn leaf_suspensions_match_chrono_vehicle() {
    replay("leaf", include_str!("axle-leaf.csv"), &LEAF);
}

const TRAILER: [&str; 2] = [
    "trailer:ultra_tow/UT_Trailer.json",
    "trailer:utv_trailer/UTV_Trailer.json",
];
const TRAILER_FIFTH: [&str; 2] = [
    "trailer:fifth:ultra_tow/UT_Trailer.json",
    "trailer:fifth:utv_trailer/UTV_Trailer.json",
];

#[test]
fn trailers_with_a_hitch_match_chrono_vehicle() {
    replay("trailer-hitch", include_str!("trailer-hitch.csv"), &TRAILER);
}

#[test]
fn trailers_with_a_fifth_wheel_match_chrono_vehicle() {
    replay(
        "trailer-fifth",
        include_str!("trailer-fifth.csv"),
        &TRAILER_FIFTH,
    );
}

#[test]
fn trailers_reject_bad_files_and_mounts_without_a_change() {
    let (text, owned) = trailer_files("ultra_tow/UT_Trailer.json");
    let parts: BTreeMap<&str, &str> = owned
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    assert!(TrailerSpec::from_json(&text, &parts).is_some());
    let edits = [
        (
            "\"Template\": \"WheeledTrailer\"",
            "\"Template\": \"WheeledVehicle\"",
        ),
        ("\"Type\": \"Trailer\"", "\"Type\": \"Vehicle\""),
        (
            "\"Suspension Location\": [ 0, 0, -0.25 ]",
            "\"Suspension Location\": [ 0, 0, \"x\" ]",
        ),
        (
            "\"Name\": \"Ultra Tow 40x48\"",
            "\"Name\": \"Ultra Tow 40x48\", \"Spare\": 1",
        ),
        ("\"Axles\": [", "\"Axles\": [ ], \"Unused\": ["),
    ];
    for (old, new) in edits {
        assert!(text.contains(old), "{old}");
        assert!(
            TrailerSpec::from_json(&text.replace(old, new), &parts).is_none(),
            "{old}"
        );
    }
    // A missing input file and a connector that is not a connector.
    let mut without = parts.clone();
    without.remove("ultra_tow/UT_Hitch.json");
    assert!(TrailerSpec::from_json(&text, &without).is_none());
    let mut wrong = parts.clone();
    let hitch =
        owned["ultra_tow/UT_Hitch.json"].replace("ChassisConnectorHitch", "ChassisConnectorBall");
    wrong.insert("ultra_tow/UT_Hitch.json", &hitch);
    assert!(TrailerSpec::from_json(&text, &wrong).is_none());
    // A bad mount or a bad spin leaves the world, the shafts and the couplings unchanged.
    let spec = TrailerSpec::from_json(&text, &parts).unwrap();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let (position, orientation) = pose();
    let front = ChassisSpec::from_json(&data("hmmwv/chassis/HMMWV_Chassis.json"))
        .unwrap()
        .install_without_contact(&mut world, Frame::new(position, orientation), 0., true)
        .unwrap();
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let before = world.checkpoint().unwrap();
    for spin in [[f64::NAN, 0.], [0., f64::INFINITY]] {
        assert!(spec
            .install(&mut world, &mut train, &mut links, &front, spin)
            .is_none());
    }
    let mut detached = front;
    detached.rear = Vec3::new(f64::NAN, 0., 0.);
    assert!(spec
        .install(&mut world, &mut train, &mut links, &detached, [0., 0.])
        .is_none());
    assert_eq!(world.checkpoint().unwrap(), before);
    assert!(train.shafts.is_empty());
    assert!(spec
        .install(&mut world, &mut train, &mut links, &front, [0., 0.])
        .is_some());
}

const SAE: [&str; 2] = [
    "uaz/suspension/UAZBUS_RearSAELeafspringAxle.json",
    "uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json",
];

#[test]
fn sae_suspensions_match_chrono_vehicle() {
    replay("sae", include_str!("axle-sae.csv"), &SAE);
}

const GUIDED: [&str; 8] = [
    "generic/suspension/DeDionAxle.json",
    "generic/suspension/ToeBarDeDionAxle.json",
    "duro/suspension/duro_dedion_axle.json",
    "duro/suspension/duro_toebar_dedion.json",
    "uaz/suspension/UAZBUS_RearPushPipeAxle.json",
    "uaz/suspension/UAZBUS_FrontPushPipeAxle.json",
    "gclass/suspension/G500_RearAxle.json",
    "gclass/suspension/G500_FrontAxle.json",
];

#[test]
fn guided_suspensions_match_chrono_vehicle() {
    replay("guided", include_str!("axle-guided.csv"), &GUIDED);
}

const TRUCK: [&str; 7] = [
    "MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json",
    "MAN/suspension/MAN_7t_RearSolidThreeLinkAxle.json",
    "truck/json/truck_RearSolidThreeLinkAxle.json",
    "MAN/suspension/MAN_10t_Front1SolidThreeLinkAxle.json",
    "MAN/suspension/MAN_10t_Front2SolidThreeLinkAxle.json",
    "MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json",
    "truck/json/truck_FrontSolidThreeLinkAxle.json",
];

#[test]
fn truck_suspensions_match_chrono_vehicle() {
    replay("truck", include_str!("axle-truck.csv"), &TRUCK);
}

const SOLID: [&str; 1] = ["generic/suspension/SolidAxle.json"];

#[test]
fn solid_suspensions_match_chrono_vehicle() {
    replay("solid", include_str!("axle-solid.csv"), &SOLID);
}

const GENERIC: [&str; 3] = [
    "generic/suspension/HendricksonPRIMAXX.json",
    "variant:primaxx-tierod-body",
    "variant:primaxx-bushings",
];

#[test]
fn generic_suspensions_match_chrono_vehicle() {
    replay("generic", include_str!("axle-generic.csv"), &GENERIC);
}

const DOUBLE: [&str; 9] = [
    "generic/suspension/DoubleWishbone.json",
    "generic/suspension/DoubleWishboneCurve.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneRear.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json",
    "variant:wishbone-products",
    "variant:vehicle-frame",
];

#[test]
fn double_suspensions_match_chrono_vehicle() {
    replay("double", include_str!("axle-double.csv"), &DOUBLE);
}

const STRUT: [&str; 3] = [
    "generic/suspension/MacPhersonStrut.json",
    "variant:strut-tierod-body",
    "variant:strut-bushings",
];

#[test]
fn strut_suspensions_match_chrono_vehicle() {
    replay("strut", include_str!("axle-strut.csv"), &STRUT);
}

#[test]
fn installation_rejects_invalid_input_and_leaves_the_system_unchanged() {
    let spec = SuspensionSpec::from_json(&data(RIGID[0])).unwrap();
    let (mut world, mut train, mut links) = (
        System::new(Vec3::ZERO),
        Train::default(),
        Couplings::default(),
    );
    let mut chassis = Body::new(100., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let mut attempt = |chassis, location, spin, steering| {
        let before = (world.bodies().len(), world.joints.len(), train.shafts.len());
        let axle = spec.install(
            &mut world, &mut train, &mut links, chassis, location, spin, steering,
        );
        assert!(axle.is_none());
        assert_eq!(
            before,
            (world.bodies().len(), world.joints.len(), train.shafts.len())
        );
    };
    attempt(1, Vec3::ZERO, [0.; 2], None);
    attempt(0, Vec3::new(f64::NAN, 0., 0.), [0.; 2], None);
    attempt(0, Vec3::ZERO, [f64::INFINITY, 0.], None);
    // A rigid suspension has no steering connection.
    attempt(0, Vec3::ZERO, [0.; 2], Some(0));
    assert!(spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None
        )
        .is_some());
    assert!(SuspensionSpec::from_json("{}").is_none());
}

const SINGLE: [&str; 4] = [
    "gator/json/Gator_SingleWishboneFront.json",
    "variant:arm-level",
    "variant:single-tierod-body",
    "variant:single-bushings",
];

#[test]
fn single_wishbone_matches_chrono_vehicle() {
    replay_cases(
        "single",
        include_str!("axle-single.csv"),
        &SINGLE,
        &[1, 2, 3],
    );
}

/// ChSingleWishbone.cpp:144-154 builds the control arm rotation from v = unit arm direction, u = v x up and w = u x v. For a
/// slanted arm u and w are shorter than one, ChMatrix33::GetQuaternion returns a quaternion of length below one, and
/// ChFrame::SetRot (documented as "must be already normalized") keeps it, so every marker that Chrono places in the arm frame
/// is skewed. Rust builds the orthonormal frame that the source comment describes. This test reproduces the Chrono quaternion
/// in closed form from the hardpoints, then shows the Chrono joint anchors at the arm pivot off the hardpoint while the Rust
/// anchors sit on it. The unskewed variant of the same data file matches in single_wishbone_matches_chrono_vehicle.
#[test]
fn single_wishbone_arm_frame_of_chrono_is_not_a_rotation() {
    let table = rows(include_str!("axle-single.csv"));
    let table: Vec<_> = table.iter().filter(|r| r[0] == 0.).collect();
    let stand = stand(SINGLE[0], [4., -6.]).unwrap();
    let (position, orientation) = pose();
    let point = |p: Vec3| position + orientation.rotate(Vec3::new(1.3, 0., 0.05) + p);
    let (pivot, outer) = (
        point(Vec3::new(0., 0.06, 0.)),
        point(Vec3::new(0., 0.48, -0.02)),
    );
    let v = (outer - pivot).normalized();
    let u = v.cross(orientation.rotate(Vec3::Z));
    let w = u.cross(v);
    let trace = u.x + v.y + w.z;
    assert!(trace >= 0.);
    let s = (trace + 1.).sqrt();
    let q = [
        0.5 * s,
        (v.z - w.y) * 0.5 / s,
        (w.x - u.z) * 0.5 / s,
        (u.y - v.x) * 0.5 / s,
    ];
    let norm2: f64 = q.iter().map(|x| x * x).sum();
    assert!((norm2 - 1.).abs() > 4e-4, "{norm2}");
    // The left arm of Chrono is the heavy body nearest to the arm centre.
    let centre = point(Vec3::new(0., 0.21, -0.01));
    let arm = table
        .iter()
        .filter(|r| r[1] == 1. && r[2] == 4.)
        .min_by(|a, b| {
            let d = |r: &Vec<f64>| (Vec3::new(r[3], r[4], r[5]) - centre).norm();
            d(a).partial_cmp(&d(b)).unwrap()
        })
        .unwrap();
    for (a, b) in q.iter().zip(&arm[6..10]) {
        assert!((a - b).abs() < 1e-12, "{a} {b}");
    }
    let ours = stand
        .world
        .bodies()
        .iter()
        .filter(|b| b.mass() == 4.)
        .min_by(|a, b| {
            (a.position - centre)
                .norm()
                .partial_cmp(&(b.position - centre).norm())
                .unwrap()
        })
        .unwrap();
    assert!((ours.orientation.norm() - 1.).abs() < 1e-15);
    let unit = Quat::new(q[0], q[1], q[2], q[3]).normalized();
    assert!(rotation_error(ours.orientation, unit) < 1e-4);
    // Chrono: pivot anchor off the hardpoint. Rust: on it.
    let nearest = |anchors: Vec<Vec3>| {
        anchors
            .into_iter()
            .map(|p| (p - pivot).norm())
            .fold(f64::MAX, f64::min)
    };
    let chrono = table
        .iter()
        .filter(|r| r[1] == 2. && r[2] == 0.)
        .map(|r| Vec3::new(r[3], r[4], r[5]))
        .collect();
    let rust = joints(&stand.world)
        .into_iter()
        .filter(|j| j.0 == 0)
        .map(|j| j.1)
        .collect();
    let (chrono, rust) = (nearest(chrono), nearest(rust));
    assert!(
        chrono > 1e-4 && rust < 1e-12,
        "chrono {chrono:e} rust {rust:e}"
    );
}

const MULTILINK: [&str; 5] = [
    "generic/suspension/MultiLink.json",
    "audi/json/audi_MultiLink.json",
    "variant:univ-unit",
    "variant:multilink-tierod-body",
    "variant:multilink-bushings",
];

#[test]
fn multilink_matches_chrono_vehicle() {
    replay_cases(
        "multilink",
        include_str!("axle-multilink.csv"),
        &MULTILINK,
        &[2, 3, 4],
    );
}

/// With the compiled universal joints every file matches, also the two whose axis is shorter than a unit vector.
#[test]
fn compiled_multilink_matches_chrono_vehicle_for_every_axis() {
    let files = MULTILINK.map(|file| format!("compiled:{file}"));
    replay(
        "compiled multilink",
        include_str!("axle-multilink.csv"),
        &files.each_ref().map(String::as_str),
    );
}

/// ChMultiLink.cpp:254-260 builds the frame of the trailing-link universal joint from the data axis (-0.272, 0.962, 0), whose
/// length is 0.99971, and w = u x v. The quaternion of that matrix is shorter than one and ChFrame keeps it, so the joint
/// frame of Chrono is skewed and Chrono removes the resulting constraint violation as a velocity in the first step. Rust uses
/// unit axes. Both data files agree with Rust at assembly and differ in the velocity of the first gravity step by more than
/// the load-phase bound; with a unit axis (variant:univ-unit) the whole replay agrees, and so do these files with
/// `compiled_quirks`. The assertion turns into a failure when Chrono is fixed.
#[test]
fn multilink_data_with_a_non_unit_universal_axis_makes_chrono_skew_the_joint_frame() {
    let table = rows(include_str!("axle-multilink.csv"));
    for case in [0, 1] {
        let file = MULTILINK[case];
        let rows: Vec<Vec<f64>> = table
            .iter()
            .filter(|r| r[0] as usize == case)
            .cloned()
            .collect();
        let mut stand = stand(file, [4., -6.]).unwrap();
        let mut worst = Worst {
            context: file.to_string(),
            ..Worst::default()
        };
        compare_assembly(&rows, &stand, &mut worst, file);
        stand
            .links
            .step(&mut stand.world, &mut stand.train, DT)
            .unwrap();
        let reference = rows.iter().find(|r| r[1] == 5. && r[2] == 1.).unwrap();
        let ours = sample(&stand);
        let gap = (0..2)
            .flat_map(|side| (7..13).map(move |k| (side, k)))
            .map(|(side, k)| (ours[13 * side + k] - reference[5 + 13 * side + k]).abs())
            .fold(0., f64::max);
        assert!((VELOCITY..0.1).contains(&gap), "{file}: velocity gap {gap}");
    }
    assert!(0.272f64.powi(2) + 0.962f64.powi(2) < 1. - 5e-4);
}

const THREE: [&str; 4] = [
    "generic/suspension/ThreeLinkIRS.json",
    "hmmwv/suspension/HMMWV_ThreeLinkIRS.json",
    "Polaris/Polaris_Rear_TrailingArm.json",
    "variant:three-bushings",
];

#[test]
fn three_link_suspensions_match_chrono_vehicle() {
    replay("three", include_str!("axle-three.csv"), &THREE);
}

#[test]
fn semi_trailing_arm_matches_chrono_vehicle() {
    replay(
        "semi",
        include_str!("axle-semi.csv"),
        &[
            "generic/suspension/SemiTrailingArm.json",
            "variant:semi-bushing",
        ],
    );
}

const ARB: [&str; 3] = [
    "generic/suspension/DoubleWishbone.json+generic/antirollbar/AntirollBarRSD.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneFront.json+generic/antirollbar/AntirollBarRSD.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json+generic/antirollbar/AntirollBarRSD.json",
];

#[test]
fn antiroll_bar_matches_chrono_vehicle() {
    replay("arb", include_str!("axle-arb.csv"), &ARB);
}

/// Cosine of the angle between a droplink and the direction in which the end of its anti-roll arm can move.
fn droplink_alignment(stand: &Stand) -> f64 {
    let bodies = stand.world.bodies();
    stand
        .world
        .joints
        .iter()
        .find_map(|joint| match *joint {
            Joint::DistanceAt {
                a,
                b,
                local_a,
                local_b,
                length,
                ..
            } if length < 0.1 => {
                let (pa, pb) = (
                    world_point(&bodies[a], local_a),
                    world_point(&bodies[b], local_b),
                );
                let (position, orientation) = pose();
                let center = position + orientation.rotate(Vec3::new(1.4, 0., -0.1));
                let tangent = orientation.rotate(Vec3::Y).cross(pa - center).normalized();
                Some((pa - pb).normalized().dot(tangent).abs())
            }
            _ => None,
        })
        .unwrap()
}

/// Without a tire the HMMWV front suspension falls until its anti-roll droplink (0.04 m) lines up with a dead centre of the
/// bar: the rod becomes perpendicular to the motion of the arm end at step 33 and the constraint row is nearly singular.
/// There a state difference of 1e-8 m between two correct integrators grows to 2e-4 m within two steps, which is why the
/// replay of that case ends at step 10. Chrono and Rust agree to 3e-8 m up to step 33 (measured with a table of every step).
#[test]
fn hmmwv_front_with_antiroll_bar_passes_a_dead_centre_of_the_droplink() {
    let mut stand = stand(ARB[1], [4., -6.]).unwrap();
    let mut alignment = vec![droplink_alignment(&stand)];
    for _ in 0..40 {
        stand
            .links
            .step(&mut stand.world, &mut stand.train, DT)
            .unwrap();
        alignment.push(droplink_alignment(&stand));
    }
    assert!(alignment[10] > 0.5, "{}", alignment[10]);
    assert!(alignment[33] < 0.01, "{}", alignment[33]);
    assert!(alignment[..33].iter().all(|&c| c > alignment[33]));
}

const UNSOLVED: [&str; 3] = [
    "hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json",
    "VW_microbus/json/van_SemiTrailingArm.json",
    "variant:tierod-bushing",
];

/// Chrono integrates the bushings of a ChJoint implicitly: ChLoadBodyBodyBushing* are stiff loads, so the linearized implicit
/// Euler step adds dt R + dt^2 K to the mass matrix, and ChSolverSparseQR solves the full unsymmetric system. Rust solves the
/// same system (joints/implicit.rs). As explicit forces, the stiff bushings of this file make the speeds grow by a factor of 40
/// per step.
#[test]
fn bushed_wishbone_follows_chrono() {
    replay_cases(
        "unsolved",
        include_str!("axle-unsolved.csv"),
        &UNSOLVED,
        &[0, 2],
    );
}

/// The VW van arm has a spring of 55 kN/m and a damper of 8.3 kN s/m on a 3 kg arm and spindle. Both explicit force elements are
/// unstable at a step of 1 ms (damping c dt / m above 2), and the initial spring force is 25 kN on a 1 kg spindle. Chrono keeps
/// finite numbers (a spindle at 40 m/s at step 10) and Rust grows as fast, then fails in the projection at step 18. The two
/// agree to 1e-9 m and 1e-9 m/s at step 1 and to 1e-7 m at step 2; after step 3 the trajectories are chaotic and not comparable.
#[test]
fn van_semi_trailing_arm_diverges_in_both_codes() {
    let table = rows(include_str!("axle-unsolved.csv"));
    let rows: Vec<Vec<f64>> = table.iter().filter(|r| r[0] == 1.).cloned().collect();
    let mut stand = stand(UNSOLVED[1], [4., -6.]).unwrap();
    let mut worst = Worst::default();
    compare_assembly(&rows, &stand, &mut worst, UNSOLVED[1]);
    let mut samples = rows.iter().filter(|r| r[1] == 5.).skip(1);
    stand
        .links
        .step(&mut stand.world, &mut stand.train, DT)
        .unwrap();
    let (first, ours) = (samples.next().unwrap(), sample(&stand));
    assert_eq!(first[2], 1.);
    for k in 0..3 {
        assert!((ours[k] - first[5 + k]).abs() < 1e-9);
        assert!((ours[7 + k] - first[12 + k]).abs() < 1e-9);
    }
    let speed = |v: &[f64]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let tenth = samples.next().unwrap();
    assert_eq!(tenth[2], 10.);
    assert!(speed(&tenth[12..15]) > 20.);
    let mut fastest = 0_f64;
    for _ in 1..10 {
        stand
            .links
            .step(&mut stand.world, &mut stand.train, DT)
            .unwrap();
        fastest = fastest.max(
            stand
                .world
                .bodies()
                .iter()
                .map(|b| b.velocity.norm())
                .fold(0., f64::max),
        );
    }
    assert!(fastest > 20., "{fastest}");
}

const RESTART: [&str; 9] = [
    "variant:tierod-bushing",
    "variant:semi-bushing",
    "variant:strut-bushings",
    "variant:multilink-bushings",
    "variant:single-bushings",
    "variant:primaxx-bushings",
    "variant:three-bushings",
    "variant:sae-bushings",
    "variant:sae-toebar-bushings",
];
/// Steps between two state rows of axle-restart.csv.
const WINDOW: usize = 20;

/// The Rust body of each row of kind 1 with the turn from the Chrono axes to the Rust axes, which differ for a body with
/// products of inertia (Rust holds its principal frame).
fn match_bodies(rows: &[Vec<f64>], world: &System) -> Vec<(usize, Quat)> {
    let mut free: Vec<usize> = (1..world.bodies().len()).collect();
    rows.iter()
        .filter(|r| r[1] == 1.)
        .map(|row| {
            let p = Vec3::new(row[3], row[4], row[5]);
            let q = Quat::new(row[6], row[7], row[8], row[9]).normalized();
            let slot = free
                .iter()
                .position(|&i| {
                    let b = &world.bodies()[i];
                    (b.mass() - row[2]).abs() <= 1e-12 * row[2] && (b.position - p).norm() < 1e-9
                })
                .expect("a body for each row");
            let i = free.remove(slot);
            (i, q.conjugate() * world.bodies()[i].orientation)
        })
        .collect()
}

/// Every template that takes bushing data, restarted from the compiled state of each row and stepped to the next row, so that
/// each window measures the step of the port and not the growth of an earlier difference. SAELeafspringAxle::Create stores
/// "Leafspring Bushing Data" in the shackle bushings, so the SAE files are read with the compiled quirks.
#[test]
fn bushed_suspensions_restarted_from_chrono_states_match() {
    let table = rows(include_str!("axle-restart.csv"));
    let mut worst = Worst::default();
    for (case, file) in RESTART.iter().enumerate() {
        let rows: Vec<Vec<f64>> = table
            .iter()
            .filter(|r| r[0] as usize == case)
            .cloned()
            .collect();
        let mut stand = stand(file, [4., -6.]).unwrap();
        worst.context = file.to_string();
        assert!(stand.world.bushing(1).is_some(), "{file}: no bushings");
        compare_assembly(&rows, &stand, &mut worst, file);
        let bodies = match_bodies(&rows, &stand.world);
        let states: Vec<&Vec<f64>> = rows.iter().filter(|r| r[1] == 6.).collect();
        assert_eq!(states.len(), 9);
        for pair in states.windows(2) {
            let (from, to) = (pair[0], pair[1]);
            worst.context = format!("{file} steps {} to {}", from[2], to[2]);
            let shafts = stand.axle.shafts();
            for (side, id) in shafts.into_iter().enumerate() {
                stand.train.shafts[id].speed = from[5 + side];
            }
            for (k, &(id, turn)) in bodies.iter().enumerate() {
                let v = &from[7 + 13 * k..20 + 13 * k];
                let body = stand.world.body_mut(id).unwrap();
                body.position = Vec3::new(v[0], v[1], v[2]);
                body.orientation = (Quat::new(v[3], v[4], v[5], v[6]) * turn).normalized();
                body.velocity = Vec3::new(v[7], v[8], v[9]);
                body.angular_velocity = Vec3::new(v[10], v[11], v[12]);
            }
            for _ in 0..WINDOW {
                for id in stand.axle.spindles() {
                    let force = Vec3::new(0., 0., from[4]);
                    stand.world.body_mut(id).unwrap().apply_force(force);
                }
                stand
                    .links
                    .step(&mut stand.world, &mut stand.train, DT)
                    .unwrap();
            }
            for (side, id) in shafts.into_iter().enumerate() {
                let speed = stand.train.shafts[id].speed;
                worst.check("axle speed", (speed - to[5 + side]).abs(), RESTART_VELOCITY);
            }
            for (k, &(id, turn)) in bodies.iter().enumerate() {
                let v = &to[7 + 13 * k..20 + 13 * k];
                let body = stand.world.body(id).unwrap();
                let p = Vec3::new(v[0], v[1], v[2]);
                worst.check(
                    "restarted position",
                    (body.position - p).norm(),
                    RESTART_POSITION,
                );
                let q = Quat::new(v[3], v[4], v[5], v[6]) * turn;
                worst.check(
                    "restarted rotation",
                    rotation_error(body.orientation, q),
                    RESTART_POSITION,
                );
                let u = Vec3::new(v[7], v[8], v[9]);
                worst.check(
                    "restarted velocity",
                    (body.velocity - u).norm(),
                    RESTART_VELOCITY,
                );
                let w = Vec3::new(v[10], v[11], v[12]);
                worst.check(
                    "restarted angular velocity",
                    (body.angular_velocity - w).norm(),
                    RESTART_VELOCITY,
                );
            }
        }
        if !worst.strict {
            worst.print("restart");
        }
    }
    assert_eq!(table.last().unwrap()[0] as usize + 1, RESTART.len());
    worst.print("restart");
}
