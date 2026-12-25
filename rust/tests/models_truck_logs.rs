//! The truck vehicle classes of vehicle_models::truck_vehicle against the
//! compiled C++ (src/tests/rust/models-truck-logs.sh): the installed vehicles
//! of the descriptions in trucks-vehicles.tsv (models-truck-placement.csv), the
//! `Get(Spring|Shock)...` methods (models-truck-queries.csv),
//! `LogHardpointLocations` (models-truck-hardpoints.csv) and `DebugLog`
//! (models-truck-violations.csv, models-truck-springs.txt).
//!
//! Tolerances, declared before the comparison: a few ulps of positions and
//! lengths near 1 m, of masses (sums in another order) and of forces of 1e4 to
//! 1e5 N; the constants below hold each bound.
use chrono_rs::{
    axle::NamedViolation,
    coupled::Couplings,
    json::Value,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    vehicle_models::{
        self,
        truck_vehicle::{
            hardpoints, install, TruckVehicle, OUT_CONSTRAINTS, OUT_SHOCKS, OUT_SPRINGS,
            TRUCK_VEHICLES,
        },
        trucks::{shock_query, spring_query},
    },
    wheeled::Steering,
};

// Measured errors beside each bound.
const LENGTH: f64 = 4e-15; // 4.4e-16
const MASS: f64 = 2e-15; // 4.1e-16
const FORCE: f64 = 1e-9; // 1.1e-10
const VIOLATION: f64 = 2e-14; // 2.7e-15

// The rack actuator: the travel along the chassis axis against the distance of two points 2 m apart, for turns of 1e-2.
const AXIS: f64 = 5e-5; // 7.2e-6
const EVERYTHING: u32 = OUT_SPRINGS | OUT_SHOCKS | OUT_CONSTRAINTS;

#[derive(Clone)]
struct Scene {
    world: System,
    train: Train,
    links: Couplings,
}

impl Scene {
    fn new() -> Self {
        Self {
            world: System::new(Vec3::ZERO),
            train: Train::default(),
            links: Couplings::default(),
        }
    }

    fn add(
        &mut self,
        name: &str,
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
    ) -> Option<TruckVehicle> {
        let systems = (&mut self.world, &mut self.train, &mut self.links);
        install(name, systems, frame, speed, spin)
    }
}

fn rows(text: &'static str) -> impl Iterator<Item = Vec<&'static str>> {
    text.lines().map(|l| l.split(',').collect())
}

fn numbers(row: &[&str]) -> Vec<f64> {
    row.iter().map(|v| v.parse().unwrap()).collect()
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

// `place` of the generator: every chassis body rolled 0.02 rad about the world X axis at 0.3 rad/s.
fn placed(name: &str) -> (Scene, TruckVehicle) {
    let mut s = Scene::new();
    let frame = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
    let truck = s.add(name, frame, 0., [0.; 4]).unwrap();
    for &id in &truck.chassis {
        let body = s.world.body_mut(id).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::X, 0.02) * body.orientation;
        body.angular_velocity = Vec3::new(0.3, 0., 0.);
    }
    (s, truck)
}

// `displace` of the generator, by the position and mass of each body.
fn displace(world: &mut System) {
    for id in 0..world.bodies().len() {
        let body = world.body_mut(id).unwrap();
        if body.fixed {
            continue;
        }
        let p = body.position;
        let a = 37. * p.x + 11. * p.y + 5. * p.z + body.mass();
        let turn = 1e-2 * Vec3::new(a.cos(), (2. * a + 1.).cos(), (3. * a + 2.).cos());
        body.position = p + 1e-3 * Vec3::new(a.sin(), (2. * a + 1.).sin(), (3. * a + 2.).sin());
        body.orientation = Quat::from_axis_angle(turn, turn.norm()) * body.orientation;
    }
}

#[test]
fn installed_vehicles_match_chrono() {
    let frame = Frame::new(Vec3::new(1., 2., 0.5), Quat::from_axis_angle(Vec3::Z, 0.3));
    let (mut largest, mut count) = (0f64, 0);
    let mut close = |label: String, rust: f64, cpp: f64, bound: f64| {
        let e = (rust - cpp).abs();
        assert!(e <= bound, "{label}: {rust} against {cpp}");
        largest = largest.max(e / bound);
    };
    for row in rows(include_str!("models-truck-placement.csv")) {
        let (name, c) = (row[0], numbers(&row[1..]));
        let mut s = Scene::new();
        let ground = s.world.bodies().len();
        let truck = s.add(name, frame, 3., [1., 2., 3., 4.]).unwrap();
        let bodies = &s.world.bodies()[ground..];
        assert_eq!(bodies.len() as f64, c[0], "{name}");
        let mass: f64 = bodies.iter().map(|b| b.mass()).sum();
        close(format!("{name} mass"), mass, c[1], MASS * c[1]);
        // UAZBUS_SAEVehicle::Initialize does not call the method of its base class that sums the mass.
        assert_eq!(c[2] == 0., name == "UAZBUS_SAEVehicle");
        let place = |id: usize| s.world.body(id).unwrap().position;
        let e = (place(truck.chassis[0]) - vec3(&c[3..6])).norm();
        close(format!("{name} chassis"), e, 0., LENGTH);
        // The compiled wheelbase, turning radius and steering angle of the description.
        let text = vehicle_models::compiled_json(name, true).unwrap();
        let json = Value::parse(&text).unwrap();
        let number = |key: &str| json.get(key).unwrap().as_f64().unwrap();
        close(
            format!("{name} wheelbase"),
            number("Wheelbase"),
            c[6],
            LENGTH,
        );
        assert_eq!(number("Minimum Turning Radius"), c[7]);
        let angle = number("Maximum Steering Angle (deg)").to_radians();
        close(format!("{name} angle"), angle, c[8], LENGTH);
        assert_eq!(truck.chassis.len(), if c[9] == 0. { 1 } else { 2 });
        if let Some(&rear) = truck.chassis.get(1) {
            let e = (place(rear) - vec3(&c[9..12])).norm();
            close(format!("{name} rear chassis"), e, 0., LENGTH);
        }
        assert_eq!(truck.axles.len() as f64, c[12], "{name}");
        assert_eq!(c.len(), 13 + 8 * truck.axles.len());
        for (i, w) in c[13..].chunks(4).enumerate() {
            let axle = &truck.axles[i / 2];
            let label = format!("{name} wheel {i}");
            let spindle = place(axle.spindles()[i % 2]);
            close(label.clone(), (spindle - vec3(w)).norm(), 0., LENGTH);
            let speed = s.train.shafts[axle.shafts()[i % 2]].speed;
            close(label, speed, w[3], LENGTH);
        }
        count += 1;
    }
    assert_eq!(count, 9);
    println!("installed: largest error {largest:.2} of its bound");
}

// The compiled Kraz_tractor and Kraz_trailer start their wheels at rest; here they take the speeds of the caller. The
// axle shafts turn against the wheels, as in models-truck-placement.csv.
#[test]
fn kraz_holds_the_tractor_before_the_trailer() {
    let mut s = Scene::new();
    let up = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
    let truck = s.add("Kraz", up, 3., [1., 2., 3., 4.]).unwrap();
    let chassis_mass = |class: &str| {
        let json = Value::parse(&vehicle_models::json(class).unwrap()).unwrap();
        let part = &json.get("Components").unwrap().as_array().unwrap()[0];
        part.get("Mass").unwrap().as_f64().unwrap()
    };
    let masses: Vec<f64> = truck
        .chassis
        .iter()
        .map(|&id| s.world.body(id).unwrap().mass())
        .collect();
    assert_eq!(
        masses,
        ["Kraz_tractor_Chassis", "Kraz_trailer_Chassis"].map(chassis_mass)
    );
    let speeds: Vec<_> = truck
        .axles
        .iter()
        .map(|a| a.shafts().map(|id| s.train.shafts[id].speed))
        .collect();
    assert_eq!(
        speeds,
        [
            [-1., -2.],
            [-3., -4.],
            [-3., -4.],
            [-3., -4.],
            [-3., -4.],
            [-3., -4.]
        ]
    );
    let x: Vec<f64> = truck
        .axles
        .iter()
        .map(|a| s.world.body(a.spindles()[0]).unwrap().position.x)
        .collect();
    assert!(x.is_sorted_by(|a, b| a > b), "{x:?}");
}

#[test]
fn spring_and_shock_getters_match_chrono() {
    let (mut length, mut force, mut count) = (0f64, 0f64, 0);
    let all: Vec<_> = rows(include_str!("models-truck-queries.csv")).collect();
    for name in TRUCK_VEHICLES {
        let mine: Vec<_> = all.iter().filter(|r| r[0] == name).collect();
        if mine.is_empty() {
            continue;
        }
        let (s, truck) = placed(name);
        let log = truck.debug_log(&s.world, OUT_SPRINGS | OUT_SHOCKS).unwrap();
        assert!(log.constraints.is_empty());
        assert_eq!(mine.len(), 2 * log.springs.len());
        assert_eq!(mine.len(), 2 * log.shocks.len());
        let axles: Vec<_> = truck.axles.iter().collect();
        assert_eq!(spring_query(&axles, &s.world, axles.len(), 0), None);
        assert_eq!(shock_query(&axles, &s.world, 0, 2), None);
        for row in mine {
            let c = numbers(&row[1..]);
            let (axle, side) = (c[0] as usize, c[1] as usize);
            let (a, b) = (log.springs[axle][side], log.shocks[axle][side]);
            // GetSpring* and GetShock* give what DebugLog prints.
            assert_eq!(spring_query(&axles, &s.world, axle, side), Some(a));
            assert_eq!(shock_query(&axles, &s.world, axle, side), Some(b));
            let lengths = [a.length, a.deformation, b.length, b.velocity];
            for (rust, cpp) in lengths.into_iter().zip([c[2], c[3], c[5], c[6]]) {
                assert!((rust - cpp).abs() <= LENGTH, "{row:?}: {rust}");
                length = length.max((rust - cpp).abs());
            }
            for (rust, cpp) in [(a.force, c[4]), (b.force, c[7])] {
                assert!((rust - cpp).abs() <= FORCE, "{row:?}: {rust}");
                force = force.max((rust - cpp).abs());
            }
            count += 1;
        }
    }
    assert_eq!(count, 40);
    println!("getters: largest errors {length:.1e} m, {force:.1e} N");
}

// The numbers of the six value lines that DebugLog prints. The C++ text of Kraz_tractor has no blank between the second
// value of axle 1 and the first of axle 2 (Kraz_tractor.cpp:182-212): compare the text that the values print.
#[test]
fn spring_log_prints_the_values_of_the_getters() {
    let text = include_str!("models-truck-springs.txt");
    let queries: Vec<_> = rows(include_str!("models-truck-queries.csv")).collect();
    for name in ["mrole_VehicleFull", "Kraz_tractor"] {
        let block = &text[text.find(name).unwrap()..];
        let lines: Vec<_> = block
            .lines()
            .filter(|l| l.contains('[') && !l.starts_with('-'))
            .take(6)
            .collect();
        // mrole_VehicleFull prints its axles 0 and 1 of four.
        let axles = if name == "Kraz_tractor" { 3 } else { 2 };
        for (k, line) in lines.iter().enumerate() {
            let printed: String = line.split(']').nth(1).unwrap().split_whitespace().collect();
            let mine: String = queries
                .iter()
                .filter(|r| r[0] == name)
                .take(2 * axles)
                .map(|r| r[3 + k])
                .collect();
            assert_eq!(printed, mine, "{name} {line}");
        }
    }
}

// ChRackPinion.cpp:82-94: the rack actuator measures between a point of the chassis at the rack and a point of the
// rack 2 m to its right, minus the 2 m. The poses of `world` in that measure; `rest` is the vehicle as installed.
fn marker_travel(rest: &System, world: &System, chassis: usize, rack: usize) -> f64 {
    let center = rest.body(rack).unwrap().position;
    let moved = |id: usize, p: Vec3| {
        let (a, b) = (rest.body(id).unwrap(), world.body(id).unwrap());
        let local = a.orientation.conjugate().rotate(p - a.position);
        b.position + b.orientation.rotate(local)
    };
    (moved(rack, center - 2. * Vec3::Y) - moved(chassis, center)).norm() - 2.
}

// Largest errors of one joint against the components that the C++ log prints.
fn compare(ours: &[NamedViolation], row: &[&str]) -> [f64; 2] {
    let (name, c) = (row[3], numbers(&row[4..]));
    let v = ours
        .iter()
        .find(|v| v.name == name)
        .unwrap_or_else(|| panic!("no joint {name}"))
        .violation;
    let kind = name.rsplit(' ').next().unwrap();
    // The position rows, then the rotation rows that the log prints.
    let (position, rotation) = match kind {
        "revolute" => (norm(&c[..3]), Some(norm(&c[3..]))),
        "spherical" => (norm(&c), Some(0.)),
        // The draglink of the toe-bar De Dion axle has a ball joint under this label.
        "universal" if c.len() == 3 => (norm(&c), Some(0.)),
        "universal" => (norm(&c[..3]), Some(c[3].abs())),
        "distance" | "Actuator" => (c[0].abs(), Some(0.)),
        "Prismatic" => (norm(&c[..2]), Some(norm(&c[2..]))),
        // Three of the four rows (y, z, e1, e2) of the guide: e1 bounds the rotation from below.
        "prismatic" => {
            assert!(v.rotation >= c[2].abs() - VIOLATION);
            (norm(&c[..2]), None)
        }
        _ => panic!("unknown joint {kind}"),
    };
    assert!(position > 1e-6, "the displacement must open {name}");
    [
        (v.position - position).abs(),
        rotation.map_or(0., |r| (v.rotation - r).abs()),
    ]
}

#[test]
fn constraint_log_matches_chrono() {
    let all: Vec<_> = rows(include_str!("models-truck-violations.csv")).collect();
    let (mut largest, mut axis, mut count) = ([0f64; 2], 0f64, 0);
    for name in TRUCK_VEHICLES {
        let mine: Vec<_> = all.iter().filter(|r| r[0] == name).collect();
        if mine.is_empty() {
            continue;
        }
        let (mut s, truck) = placed(name);
        displace(&mut s.world);
        let mut rest = Scene::new();
        let up = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
        rest.add(name, up, 0., [0.; 4]).unwrap();
        let log = truck.debug_log(&s.world, OUT_CONSTRAINTS).unwrap();
        assert!(log.springs.is_empty() && log.shocks.is_empty());
        for row in mine {
            let index: usize = row[1].parse().unwrap();
            let side = Some(row[2].parse().unwrap()).filter(|&s| s < 2);
            let block = log
                .constraints
                .iter()
                .find(|b| b.index == index && b.side == side)
                .unwrap();
            let mut e = compare(&block.joints, row);
            if row[3] == "Actuator" {
                // The port reports the travel along the chassis axis, equal to second order in the displacement.
                axis = axis.max(e[0]);
                assert!(e[0] <= AXIS, "{row:?} {e:?}");
                let Steering::Rack(rack) = &truck.steerings[index].1 else {
                    panic!("{name} has no rack");
                };
                let travel = marker_travel(&rest.world, &s.world, truck.chassis[0], rack.link);
                e[0] = (travel.abs() - row[4].parse::<f64>().unwrap()).abs();
            }
            assert!(e[0].max(e[1]) <= VIOLATION, "{row:?} {e:?}");
            largest = [largest[0].max(e[0]), largest[1].max(e[1])];
            count += 1;
        }
    }
    assert_eq!(count, 130);
    println!("constraints: largest errors {largest:?}, rack travel {axis:.1e} m");
}

#[test]
fn hardpoint_logs_match_chrono() {
    let all: Vec<_> = rows(include_str!("models-truck-hardpoints.csv")).collect();
    let (mut largest, mut count) = (0f64, 0);
    for name in TRUCK_VEHICLES {
        let mine: Vec<_> = all.iter().filter(|r| r[0] == name).collect();
        if mine.is_empty() {
            continue;
        }
        let points = |quirks| {
            hardpoints(name, quirks)
                .unwrap()
                .into_iter()
                .flat_map(|a| a.points.into_iter().map(move |(n, p)| (a.axle, n, p)))
                .collect::<Vec<_>>()
        };
        let (compiled, documented) = (points(true), points(false));
        assert_eq!(compiled.len(), mine.len(), "{name}");
        for (row, (axle, label, p)) in mine.iter().zip(&compiled) {
            assert_eq!(
                (row[1], row[2]),
                (axle.to_string().as_str(), *label),
                "{name}"
            );
            let e = (*p - vec3(&numbers(&row[3..]))).norm();
            assert!(e <= LENGTH, "{row:?}: {p:?}");
            largest = largest.max(e);
            count += 1;
        }
        // The same locations in the same order, each under the name of its own point.
        for (a, b) in compiled.iter().zip(&documented) {
            assert_eq!((a.0, a.2), (b.0, b.2));
            assert!(b.1 != "TIEROD_C" || name.starts_with("mrole"));
        }
    }
    assert_eq!(count, 181);
    println!("hardpoints: largest error {largest:.1e}");
}

/// The cylinders of Duro_Vehicle::AddVisualizationLink in body axes, also after the vehicle has moved.
#[test]
fn stabilizer_links_match_chrono() {
    let frame = Frame::new(Vec3::new(1., 2., 0.5), Quat::from_axis_angle(Vec3::Z, 0.3));
    let mut s = Scene::new();
    let duro = s.add("Duro_Vehicle", frame, 0., [0.; 4]).unwrap();
    let stabilizer = duro.stabilizer.unwrap();
    let links = stabilizer.visualization_links(&s.world).unwrap();
    let mut largest = 0f64;
    let all: Vec<_> = rows(include_str!("models-truck-links.csv")).collect();
    assert_eq!(all.len(), links.len());
    for (row, (link, color)) in all.iter().zip(&links) {
        let c = numbers(row);
        assert_eq!(link.body, stabilizer.bodies()[c[0] as usize]);
        for (end, want) in link.ends.iter().zip([&c[1..4], &c[4..7]]) {
            let e = (*end - vec3(want)).norm();
            assert!(e <= LENGTH, "{row:?}: {end:?}");
            largest = largest.max(e);
        }
        assert_eq!(link.radius, c[7]);
        let rgb = [color.r, color.g, color.b].map(f64::from);
        assert_eq!(rgb, [c[8], c[9], c[10]]);
    }
    displace(&mut s.world);
    assert_eq!(stabilizer.visualization_links(&s.world), Some(links));
    let empty = System::new(Vec3::ZERO);
    assert_eq!(stabilizer.visualization_links(&empty), None);
    println!("stabilizer links: largest error {largest:.1e} m");
}

/// The documented names against the points of the axle description.
#[test]
fn documented_hardpoint_names_are_those_of_the_description() {
    for (vehicle, class, name, path) in [
        (
            "Duro_Vehicle",
            "Duro_ToeBarDeDionAxle",
            "SPINDLE",
            "Spindle|COM",
        ),
        (
            "Duro_Vehicle",
            "Duro_ToeBarDeDionAxle",
            "KNUCKLE_CM",
            "Knuckle|COM",
        ),
        (
            "Duro_Vehicle",
            "Duro_ToeBarDeDionAxle",
            "STABI_CON",
            "Axle Tube|Location Stabilizer",
        ),
        (
            "LMTV_Vehicle",
            "FMTV_ToebarLeafspringAxle",
            "SPINDLE",
            "Spindle|COM",
        ),
    ] {
        let part = Value::parse(&vehicle_models::json(class).unwrap()).unwrap();
        let v = path
            .split('|')
            .fold(&part, |v, key| v.get(key).unwrap())
            .as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_f64().unwrap())
            .collect::<Vec<_>>();
        let find = |quirks| {
            hardpoints(vehicle, quirks).unwrap()[0]
                .points
                .iter()
                .find(|p| p.0 == name)
                .unwrap()
                .1
        };
        assert_eq!(find(false), vec3(&v), "{vehicle} {name}");
        assert_ne!(find(true), vec3(&v), "{vehicle} {name}");
    }
}

#[test]
fn refused_input_leaves_the_scene_unchanged() {
    let up = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
    for name in TRUCK_VEHICLES {
        let mut s = Scene::new();
        s.add("LMTV_Vehicle", up, 0., [0.; 4]).unwrap();
        let before = format!("{:?}", (&s.world, &s.train, &s.links));
        let bad = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
        assert!(s.add(name, bad, 0., [0.; 4]).is_none(), "{name}");
        assert!(s.add(name, up, f64::INFINITY, [0.; 4]).is_none(), "{name}");
        for i in 0..4 {
            let mut spin = [0.; 4];
            spin[i] = f64::NAN;
            assert!(s.add(name, up, 0., spin).is_none(), "{name} spin {i}");
        }
        assert_eq!(format!("{:?}", (&s.world, &s.train, &s.links)), before);
    }
    for name in ["Duro", "Kraz_trailer", "FMTV_ChassisFront", ""] {
        assert!(Scene::new().add(name, up, 0., [0.; 4]).is_none(), "{name}");
        assert!(hardpoints(name, false).is_none(), "{name}");
    }
    assert!(hardpoints("Kraz", false).is_none());
    // The IDs of a truck name nothing in another world.
    let mut s = Scene::new();
    let truck = s.add("mrole_VehicleFull", up, 0., [0.; 4]).unwrap();
    let empty = System::new(Vec3::ZERO);
    for what in [OUT_SPRINGS, OUT_SHOCKS, OUT_CONSTRAINTS, EVERYTHING] {
        assert!(truck.debug_log(&empty, what).is_none());
    }
    assert_eq!(truck.debug_log(&s.world, 8), Some(Default::default()));
}
