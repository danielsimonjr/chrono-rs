//! The wheeled vehicle classes of the Duro, U401, Kraz and MTV models, read by
//! the port readers from the descriptions of vehicle_models, whose Input File
//! keys name the part classes of the other tables, against the C++ vehicles
//! after Initialize. Generator: src/tests/rust/models-vehicles.sh.
use chrono_rs::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    vehicle_models,
    wheeled::{Axle, MultiAxleSpec, ShaftVehicleSpec, TrailerSpec, WalkingBeamSpec},
};
use std::collections::BTreeMap;

const CSV: &str = include_str!("models-vehicles.csv");
// Masses are sums over tens of bodies in another order: relative to the mass.
const MASS: f64 = 1e-12;
// Positions are sums of the mounts and hardpoints of each subsystem [m].
const POSITION: f64 = 1e-12;
// The turning radius [m] and the steering angle limit pass through %.17g text; the angle is converted from degrees
// in the description to radians in the CSV, one rounding [rad].
const LIMIT: f64 = 1e-15;

struct Reference {
    axles: usize,
    mass: f64,
    added: f64,
    com: Vec3,
    wheelbase: f64,
    radius: f64,
    angle: f64,
    driven: [f64; 2],
    spindles: Vec<Vec3>,
}

fn rows() -> Vec<Reference> {
    CSV.lines()
        .enumerate()
        .map(|(i, line)| {
            let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert_eq!(v.len(), 30);
            assert_eq!(v[0], i as f64);
            let axles = v[1] as usize;
            Reference {
                axles,
                mass: v[2],
                added: v[3],
                com: Vec3::new(v[4], v[5], v[6]),
                wheelbase: v[7],
                radius: v[8],
                angle: v[9],
                driven: [v[10], v[11]],
                spindles: (0..2 * axles)
                    .map(|k| Vec3::new(v[12 + 3 * k], v[13 + 3 * k], v[14 + 3 * k]))
                    .collect(),
            }
        })
        .collect()
}

fn catalog() -> Vec<(&'static str, String)> {
    vehicle_models::classes()
        .into_iter()
        .map(|(_, c)| (c, vehicle_models::json(c).unwrap()))
        .collect()
}

fn parts<'a>(list: &'a [(&'static str, String)]) -> BTreeMap<&'static str, &'a str> {
    list.iter().map(|(k, v)| (*k, v.as_str())).collect()
}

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
    fn mass(&self) -> f64 {
        self.world.bodies().iter().map(|b| b.mass()).sum()
    }
    fn position(&self, body: usize) -> Vec3 {
        self.world.body(body).unwrap().position
    }
}

// A number of the top level of a description, e.g. `"Wheelbase":2.3`.
fn number(text: &str, key: &str) -> f64 {
    let tail = &text[text.find(&format!("\"{key}\":")).unwrap() + key.len() + 3..];
    tail[..tail.find([',', '}']).unwrap()].parse().unwrap()
}

// The minimum turning radius and the maximum steering angle of the description of `name` against the getters.
fn compare_limits(name: &str, r: &Reference) -> f64 {
    let text = vehicle_models::json(name).unwrap();
    let radius = (number(&text, "Minimum Turning Radius") - r.radius).abs();
    let angle = (number(&text, "Maximum Steering Angle (deg)").to_radians() - r.angle).abs();
    assert!(radius <= LIMIT, "{name} turning radius {radius:e}");
    assert!(angle <= LIMIT, "{name} steering angle {angle:e}");
    radius.max(angle)
}

fn origin() -> Frame {
    Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY)
}

// Compare the installed mass (every body the port adds, against the bodies the C++ vehicle adds less `outside`, the
// mass of bodies outside its subsystems), chassis center and spindles with the reference; return the largest error.
fn compare(
    name: &str,
    r: &Reference,
    outside: f64,
    mass: f64,
    com: Vec3,
    spindles: &[Vec3],
) -> f64 {
    let expected = r.added - outside;
    let mut worst = ((mass - expected) / expected).abs();
    assert!(worst <= MASS, "{name} mass {mass} against {expected}");
    assert_eq!(spindles.len(), 2 * r.axles, "{name}");
    for (k, (a, b)) in std::iter::once((com, r.com))
        .chain(spindles.iter().copied().zip(r.spindles.iter().copied()))
        .enumerate()
    {
        let e = (a - b).norm();
        assert!(e <= POSITION, "{name} position {k}: {a:?} against {b:?}");
        worst = worst.max(e);
    }
    worst
}

fn axle_spindles(scene: &Scene, axles: &[Axle]) -> Vec<Vec3> {
    axles
        .iter()
        .flat_map(|a| a.spindles())
        .map(|b| scene.position(b))
        .collect()
}

#[test]
fn model_vehicles_match_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 5);
    let list = catalog();
    let parts = parts(&list);
    let mut worst = 0f64;
    for (variant, name) in [
        (0, "Duro_Vehicle"),
        (1, "U401_Vehicle"),
        (2, "Kraz_tractor"),
        (4, "MTV_Vehicle"),
    ] {
        worst = worst.max(compare_limits(name, &rows[variant]));
    }
    // Duro_Vehicle::Initialize adds a 90 kg roll stabilizer outside the subsystems, which the port does not
    // install. ChPushPipeAxle and ChToeBarPushPipeAxle leave their Panhard rod (15 kg) out of GetMass, though they
    // add it to the system: ChVehicle::GetMass of U401_Vehicle is short of its bodies by two rods.
    assert_eq!(rows[0].added - rows[0].mass, 90.);
    assert_eq!(rows[1].added - rows[1].mass, 30.);
    assert!(rows[2..]
        .iter()
        .all(|r| ((r.added - r.mass) / r.mass).abs() <= MASS));
    // Variants 0 and 1: two axles with a 4WD shaft driveline.
    for (variant, name, outside) in [(0, "Duro_Vehicle", 90.), (1, "U401_Vehicle", 0.)] {
        let r = &rows[variant];
        let spec =
            ShaftVehicleSpec::from_json(&vehicle_models::json(name).unwrap(), &parts).unwrap();
        assert_eq!(spec.driven, [0, 1]);
        assert_eq!(r.driven, [1., 1.]);
        assert_eq!(spec.wheelbase, r.wheelbase);
        let mut s = Scene::new();
        let car = spec
            .install(
                &mut s.world,
                &mut s.train,
                &mut s.links,
                origin(),
                0.,
                [0.; 4],
            )
            .unwrap();
        let spindles = axle_spindles(&s, &[car.front.clone(), car.rear.clone()]);
        worst = worst.max(compare(
            name,
            r,
            outside,
            s.mass(),
            s.position(car.chassis.body),
            &spindles,
        ));
    }
    // Variant 2: the tractor, with twin wheels on the driven rear axles; variant 3: the trailer on it.
    let mut s = Scene::new();
    let spec =
        MultiAxleSpec::from_json(&vehicle_models::json("Kraz_tractor").unwrap(), &parts).unwrap();
    assert_eq!(
        spec.driven.iter().map(|&i| i as f64).collect::<Vec<_>>(),
        rows[2].driven
    );
    assert_eq!(spec.wheelbase, rows[2].wheelbase);
    let tractor = spec
        .install(
            &mut s.world,
            &mut s.train,
            &mut s.links,
            origin(),
            0.,
            &[0.; 6],
        )
        .unwrap();
    assert!(tractor.outer_wheels[1..].iter().all(Option::is_some));
    let spindles = axle_spindles(&s, &tractor.axles);
    worst = worst.max(compare(
        "Kraz_tractor",
        &rows[2],
        0.,
        s.mass(),
        s.position(tractor.chassis.body),
        &spindles,
    ));
    let before = s.mass();
    let trailer =
        TrailerSpec::from_json(&vehicle_models::json("Kraz_trailer").unwrap(), &parts).unwrap();
    let hitched = trailer
        .install(
            &mut s.world,
            &mut s.train,
            &mut s.links,
            &tractor.chassis,
            [0.; 2],
        )
        .unwrap();
    let spindles = axle_spindles(&s, &hitched.axles);
    worst = worst.max(compare(
        "Kraz_trailer",
        &rows[3],
        0.,
        s.mass() - before,
        s.position(hitched.chassis.body),
        &spindles,
    ));
    // Variant 4: the walking beam tandem on the rear chassis.
    let r = &rows[4];
    let spec =
        WalkingBeamSpec::from_json(&vehicle_models::json("MTV_Vehicle").unwrap(), &parts).unwrap();
    assert_eq!(
        spec.vehicle
            .driven
            .iter()
            .map(|&i| i as f64)
            .collect::<Vec<_>>(),
        r.driven
    );
    assert_eq!(spec.vehicle.wheelbase, r.wheelbase);
    let mut s = Scene::new();
    let truck = spec
        .install(
            &mut s.world,
            &mut s.train,
            &mut s.links,
            origin(),
            0.,
            &[0.; 6],
        )
        .unwrap();
    let spindles = axle_spindles(&s, &truck.vehicle.axles);
    worst = worst.max(compare(
        "MTV_Vehicle",
        r,
        0.,
        s.mass(),
        s.position(truck.vehicle.chassis.body),
        &spindles,
    ));
    println!("5 vehicles, largest error {worst:.2e}");
}

#[test]
fn compiled_driven_axles_are_refused() {
    let list = catalog();
    let parts = parts(&list);
    for name in ["Duro_Vehicle", "U401_Vehicle"] {
        let compiled = vehicle_models::wheeled_json(name, true).unwrap();
        assert!(compiled.contains("\"Suspension Indexes\":[1.0,1.0]"));
        assert_eq!(
            compiled.replace("[1.0,1.0]", "[0.0,1.0]"),
            vehicle_models::json(name).unwrap()
        );
        assert!(ShaftVehicleSpec::from_json(&compiled, &parts).is_none());
        assert_eq!(
            vehicle_models::wheeled_json(name, false),
            vehicle_models::json(name)
        );
    }
    assert_eq!(
        vehicle_models::wheeled_json("Kraz_tractor", true),
        vehicle_models::json("Kraz_tractor")
    );
    assert_eq!(vehicle_models::wheeled_json("Unknown_Vehicle", true), None);
}

#[test]
fn every_part_name_resolves() {
    let list = catalog();
    let parts = parts(&list);
    for name in [
        "Duro_Vehicle",
        "U401_Vehicle",
        "Kraz_tractor",
        "Kraz_trailer",
        "MTV_Vehicle",
    ] {
        let text = vehicle_models::json(name).unwrap();
        // Every string value of an Input File key names a class of the tables.
        for piece in text.split("Input File\":\"").skip(1) {
            let class = &piece[..piece.find('"').unwrap()];
            assert!(parts.contains_key(class), "{name}: {class}");
        }
    }
}
