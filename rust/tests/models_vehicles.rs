//! The wheeled vehicle classes of the Duro, U401, Kraz and MTV models
//! (variants 0 to 4), then CityBus_Vehicle, HMMWV_VehicleFull,
//! HMMWV_VehicleReduced, mrole_VehicleReduced and UAZBUS_Vehicle (variants 5
//! to 11), read by the port readers from the descriptions of vehicle_models,
//! whose Input File keys name the part classes of the other tables, against
//! the C++ vehicles after Initialize. Generator:
//! src/tests/rust/models-vehicles.sh, which gives the columns of the two row
//! layouts of models-vehicles.csv and of models-vehicles-wheels.csv.
//!
//! Driven axles: the recorded Duro_Vehicle, U401_Vehicle (before #1077) and
//! UAZBUS_Vehicle (before #1076) connect both differentials of their 4WD
//! driveline to the rear axle; their descriptions drive axles 0 and 1, the
//! documented default, and [chrono_rs::vehicle_models::compiled_json] gives
//! [1, 1] with `compiled_quirks` for the shaft readers. The positions and
//! masses do not depend on it. Before #1071 UAZBUS_Vehicle also built the
//! front brake classes on its rear axle; the description
//! has the rear classes, and `compiled_json` gives the compiled brakes with
//! `compiled_quirks`. Duro_Vehicle, U401_Vehicle and mrole_VehicleReduced
//! return a wheelbase that is not their axle distance; the descriptions hold
//! the axle distance and `compiled_json` the compiled value.
use chrono_rs::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    vehicle_models,
    wheeled::{
        Axle, BrakePart, MultiAxleSpec, ShaftVehicle, ShaftVehicleSpec, TrailerSpec,
        WalkingBeamSpec,
    },
};
use std::collections::BTreeMap;

const CSV: &str = include_str!("models-vehicles.csv");
// Variants 0 to 4 hold 30 columns; the later variants have their own layout.
const FIRST_LAYOUT: usize = 5;
// Every body that each vehicle adds: variant, index, mass [kg], 1 for the roll stabilizer of Duro_Vehicle, GetMass.
const BODIES: &str = include_str!("models-vehicles-bodies.csv");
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
    // The mass of each body that the C++ vehicle adds [kg] and whether it lies outside every subsystem.
    bodies: Vec<(f64, bool)>,
}

fn bodies(variant: usize) -> Vec<(f64, bool)> {
    BODIES
        .lines()
        .map(|line| {
            line.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|v| v[0] == variant as f64)
        .map(|v| (v[2], v[3] == 1.))
        .collect()
}

fn rows() -> Vec<Reference> {
    CSV.lines()
        .take(FIRST_LAYOUT)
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
                bodies: bodies(i),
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
    fn masses(&self) -> Vec<f64> {
        self.world.bodies().iter().map(|b| b.mass()).collect()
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

// Compare the installed bodies (the mass of every body the port adds, in increasing order, against those of the bodies
// that the C++ vehicle adds in its subsystems), chassis center and spindles with the reference; return the largest
// error.
fn compare(name: &str, r: &Reference, masses: &[f64], com: Vec3, spindles: &[Vec3]) -> f64 {
    let sorted = |mut v: Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v
    };
    let inside = sorted(r.bodies.iter().filter(|b| !b.1).map(|b| b.0).collect());
    let port = sorted(masses.to_vec());
    assert_eq!(port.len(), inside.len(), "{name} body count");
    let mut worst = 0f64;
    for (a, b) in port.iter().zip(&inside) {
        let e = (a - b).abs() / b.max(1.);
        assert!(e <= MASS, "{name} body mass {a} against {b}");
        worst = worst.max(e);
    }
    // The bodies of the CSV sum to the mass column of the vehicle table.
    let total: f64 = r.bodies.iter().map(|b| b.0).sum();
    assert!(((total - r.added) / r.added).abs() <= MASS, "{name}");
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
    // install. Before #1058 ChPushPipeAxle and ChToeBarPushPipeAxle left their Panhard rod (15 kg) out of GetMass,
    // though they add it to the system: the recorded GetMass of U401_Vehicle is short of its bodies by two rods.
    assert_eq!(rows[0].added - rows[0].mass, 90.);
    assert_eq!(rows[1].added - rows[1].mass, 30.);
    assert!(rows[2..]
        .iter()
        .all(|r| ((r.added - r.mass) / r.mass).abs() <= MASS));
    // Variants 0 and 1: two axles with a 4WD shaft driveline.
    // The roll stabilizer: two 25 kg rockers and four 10 kg rods, only in Duro_Vehicle.
    let outside = |r: &Reference| {
        r.bodies
            .iter()
            .filter(|b| b.1)
            .map(|b| b.0)
            .collect::<Vec<_>>()
    };
    assert_eq!(outside(&rows[0]), [25., 25., 10., 10., 10., 10.]);
    assert!(rows[1..].iter().all(|r| outside(r).is_empty()));
    for (variant, name) in [(0, "Duro_Vehicle"), (1, "U401_Vehicle")] {
        let r = &rows[variant];
        let spec =
            ShaftVehicleSpec::from_json(&vehicle_models::json(name).unwrap(), &parts).unwrap();
        assert_eq!(spec.driven, [0, 1]);
        assert_eq!(r.driven, [1., 1.]);
        // GetWheelbase returns 2.3 m for both classes; the description holds the distance of the axles.
        assert_eq!(r.wheelbase, 2.3);
        assert_eq!(spec.wheelbase, r.spindles[0].x - r.spindles[2].x);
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
            &s.masses(),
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
        &s.masses(),
        s.position(tractor.chassis.body),
        &spindles,
    ));
    let before = s.world.bodies().len();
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
        &s.masses()[before..],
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
        &s.masses(),
        s.position(truck.vehicle.chassis.body),
        &spindles,
    ));
    println!("5 vehicles, largest error {worst:.2e}");
}

#[test]
fn compiled_vehicle_values_connect_both_boxes_to_the_rear() {
    let rows = rows();
    let list = catalog();
    let parts = parts(&list);
    for (variant, name) in [(0, "Duro_Vehicle"), (1, "U401_Vehicle")] {
        let r = &rows[variant];
        let compiled = vehicle_models::compiled_json(name, true).unwrap();
        // The driven indexes and the wheelbase of the compiled class.
        assert!(compiled.contains("\"Suspension Indexes\":[1.0,1.0]"));
        assert_eq!(number(&compiled, "Wheelbase"), r.wheelbase);
        let default = vehicle_models::json(name).unwrap();
        assert_eq!(
            number(&default, "Wheelbase"),
            r.spindles[0].x - r.spindles[2].x
        );
        assert_eq!(
            compiled.replace("[1.0,1.0]", "[0.0,1.0]").replace(
                &format!("\"Wheelbase\":{:?}", r.wheelbase),
                &format!("\"Wheelbase\":{:?}", r.spindles[0].x - r.spindles[2].x)
            ),
            default
        );
        let spec = ShaftVehicleSpec::from_json(&compiled, &parts).unwrap();
        let mut scene = Scene::new();
        let car = spec
            .install(
                &mut scene.world,
                &mut scene.train,
                &mut scene.links,
                origin(),
                0.,
                [0.; 4],
            )
            .unwrap();
        assert_eq!(car.driven, [1, 1], "{name}");
        assert_eq!(car.line.differentials.len(), 3);
        for &id in &car.line.differentials[1..] {
            let (ids, _) = scene.train.links[id].planetary_parts().unwrap();
            assert_eq!(ids[1..], car.rear.shafts(), "{name}");
        }
        for invalid in ["[1,0]", "[0,0]", "[1,1.5]", "[1,-1]", "[2,2]", "[1]"] {
            let malformed = compiled.replace("[1.0,1.0]", invalid);
            assert!(
                ShaftVehicleSpec::from_json(&malformed, &parts).is_none(),
                "{name} {invalid}"
            );
        }
        assert_eq!(vehicle_models::compiled_json(name, false), Some(default));
    }
    assert_eq!(
        vehicle_models::compiled_json("Kraz_tractor", true),
        vehicle_models::json("Kraz_tractor")
    );
    assert_eq!(vehicle_models::compiled_json("Unknown_Vehicle", true), None);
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

// Variants 5 to 11: 1e-12 relative to max(1, |value|), for positions that the
// port computes from the same hardpoints and for the mass sum.
const TOLERANCE: f64 = 1e-12;
/// Descriptions of the variants, in the order of the generator.
const VARIANTS: [&str; 7] = [
    "CityBus_Vehicle",
    "HMMWV_VehicleFull",
    "HMMWV_VehicleFull_RWD_Shafts_RackPinion",
    "HMMWV_VehicleReduced",
    "mrole_VehicleReduced",
    "UAZBUS_Vehicle",
    "UAZBUS_Vehicle_Shafts",
];

fn table(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The description or the exact compiled variant, including its driven axles.
fn spec(name: &str, compiled_quirks: bool) -> ShaftVehicleSpec {
    let text = vehicle_models::compiled_json(name, compiled_quirks).unwrap();
    let mut files = vehicle_models::input_files(name).unwrap();
    for brake in ["UAZBUS_BrakeSimpleFront", "UAZBUS_BrakeShaftsFront"] {
        if text.contains(brake) {
            files.insert(brake, vehicle_models::json(brake).unwrap());
        }
    }
    let parts: BTreeMap<&str, &str> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    ShaftVehicleSpec::from_json(&text, &parts).unwrap()
}

fn install(spec: &ShaftVehicleSpec) -> (System, ShaftVehicle) {
    let mut world = System::new(Vec3::ZERO);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            [0.; 4],
        )
        .unwrap();
    (world, car)
}

#[test]
fn model_vehicles_at_the_origin_match_cpp() {
    let vehicles = table(CSV).split_off(FIRST_LAYOUT);
    let wheels = table(include_str!("models-vehicles-wheels.csv"));
    assert_eq!(vehicles.len(), VARIANTS.len());
    let mut worst = 0_f64;
    let mut close = |actual: f64, expected: f64, label: &str| {
        let err = (actual - expected).abs() / expected.abs().max(1.);
        worst = worst.max(err);
        assert!(err < TOLERANCE, "{label}: {actual} against {expected}");
    };
    let mut count = 0;
    for (n, row) in vehicles.iter().enumerate() {
        let name = VARIANTS[n];
        let variant = (FIRST_LAYOUT + n) as f64;
        assert_eq!((row.len(), row[0], row[5]), (11, variant, 2.), "{name}");
        let (spec, compiled) = (spec(name, false), spec(name, true));
        let (world, car) = install(&spec);
        // GetWheelbase is the compiled value; the description holds the axle
        // distance, which differs by more than 1 % only for mrole_VehicleReduced.
        close(compiled.wheelbase, row[2], &format!("{name} wheelbase"));
        let distance = spec.axles[0].location.x - spec.axles[1].location.x;
        assert_eq!(car.wheelbase, spec.wheelbase);
        if name == "mrole_VehicleReduced" {
            close(spec.wheelbase, distance, name);
            close(distance, (66.59 + 66.4) * 0.0254, name);
            assert_eq!(row[2], 4.225);
        } else {
            assert_eq!(spec.wheelbase, compiled.wheelbase, "{name}");
            assert!((row[2] - distance).abs() < 0.01 * distance, "{name}");
        }
        let text = vehicle_models::json(name).unwrap();
        close(number(&text, "Minimum Turning Radius"), row[3], name);
        close(
            number(&text, "Maximum Steering Angle (deg)").to_radians(),
            row[4],
            name,
        );
        let link = world.body(car.steering.link()).unwrap().position;
        for (k, x) in [link.x, link.y, link.z].into_iter().enumerate() {
            close(x, row[6 + k], &format!("{name} steering link {k}"));
        }
        // UAZBUS_Vehicle.cpp:127 drives the rear axle twice; the description
        // drives axles 0 and 1.
        let driven: Vec<f64> = (0..2)
            .map(|i| car.driven.get(i).map_or(-1., |&a| a as f64))
            .collect();
        let expected = if name.starts_with("UAZBUS_Vehicle") {
            assert_eq!(row[9..11], [1., 1.], "{name}");
            vec![0., 1.]
        } else {
            row[9..11].to_vec()
        };
        assert_eq!(driven, expected, "{name}");
        let mass: f64 = world.bodies().iter().map(|b| b.mass()).sum();
        close(mass, row[1], &format!("{name} mass"));
        // Every body of the C++ vehicle, by mass in increasing order.
        let sorted = |mut v: Vec<f64>| {
            v.sort_by(f64::total_cmp);
            v
        };
        let reference = sorted(bodies(FIRST_LAYOUT + n).iter().map(|b| b.0).collect());
        let port = sorted(world.bodies().iter().map(|b| b.mass()).collect());
        assert_eq!(port.len(), reference.len(), "{name} body count");
        for (a, b) in port.iter().zip(&reference) {
            close(*a, *b, &format!("{name} body mass"));
        }
        let axles = [car.front.spindles(), car.rear.spindles()];
        for w in wheels.iter().filter(|w| w[0] == variant) {
            let (axle, wheel) = (w[1] as usize, w[2] as usize);
            let side = wheel % 2;
            let spindle = world.body(axles[axle][side]).unwrap().position;
            let spindle = [spindle.x, spindle.y, spindle.z];
            let id = if wheel < 2 {
                car.wheels[2 * axle + side]
            } else {
                car.outer_wheels[axle].unwrap()[side]
            };
            let position = world.wheel_state(id).unwrap().position;
            let position = [position.x, position.y, position.z];
            for k in 0..3 {
                close(
                    spindle[k],
                    w[3 + k],
                    &format!("{name} spindle {axle} {wheel} {k}"),
                );
                close(
                    position[k],
                    w[6 + k],
                    &format!("{name} wheel {axle} {wheel} {k}"),
                );
            }
            let (kind, torque) = match &compiled.axles[axle].brakes[side] {
                BrakePart::Hub(b) => (0., b.max_torque),
                BrakePart::Shaft(b) => (1., b.max_torque),
            };
            assert_eq!(kind, w[9], "{name} brake {axle} {wheel}");
            close(torque, w[10], &format!("{name} brake {axle} {wheel}"));
            count += 1;
        }
    }
    assert_eq!(count, wheels.len());
    assert_eq!(count, 30);
    eprintln!(
        "{} vehicles, {count} wheels, largest relative error {worst:e}",
        vehicles.len()
    );
}

#[test]
fn vehicle_descriptions_name_table_parts() {
    // The catalog holds exactly the classes that the description names.
    let files = vehicle_models::input_files("UAZBUS_Vehicle").unwrap();
    assert_eq!(
        files.keys().copied().collect::<Vec<_>>(),
        [
            "UAZBUS_BrakeSimpleFront",
            "UAZBUS_BrakeSimpleRear",
            "UAZBUS_Chassis",
            "UAZBUS_Driveline4WD",
            "UAZBUS_LeafspringAxle",
            "UAZBUS_RotaryArm",
            "UAZBUS_ToeBarLeafspringAxle",
            "UAZBUS_Wheel"
        ]
    );
    assert!(vehicle_models::input_files("UAZBUS_Unknown").is_none());
    // UAZBUS_Vehicle.cpp attaches two differentials to the rear axle.
    let text = vehicle_models::json("UAZBUS_Vehicle").unwrap();
    let mut parts: BTreeMap<&str, &str> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    assert!(ShaftVehicleSpec::from_json(&text, &parts).is_some());
    let twice = text.replace(
        "\"Suspension Indexes\":[0.0,1.0]",
        "\"Suspension Indexes\":[1.0,1.0]",
    );
    assert_ne!(twice, text);
    assert_eq!(
        ShaftVehicleSpec::from_json(&twice, &parts).unwrap().driven,
        [1, 1]
    );
    // The rear brakes: the rear classes by default, the front classes of
    // UAZBUS_Vehicle.cpp with compiled_quirks.
    let torques = |text: &str| {
        let spec = ShaftVehicleSpec::from_json(text, &parts).unwrap();
        spec.axles.map(|a| match &a.brakes[0] {
            BrakePart::Hub(b) => b.max_torque,
            BrakePart::Shaft(_) => f64::NAN,
        })
    };
    let quirk = vehicle_models::compiled_json("UAZBUS_Vehicle", true).unwrap();
    assert_eq!(
        ShaftVehicleSpec::from_json(&quirk, &parts).unwrap().driven,
        [1, 1]
    );
    assert_eq!(
        vehicle_models::compiled_json("UAZBUS_Vehicle", false).unwrap(),
        text
    );
    assert_eq!(text.matches("UAZBUS_BrakeSimpleRear").count(), 2);
    assert_eq!(quirk.matches("UAZBUS_BrakeSimpleFront").count(), 4);
    assert_eq!(torques(&text), [1600., 1500.]);
    assert_eq!(torques(&quirk), [1600., 1600.]);
    let shafts = vehicle_models::compiled_json("UAZBUS_Vehicle_Shafts", true).unwrap();
    assert_eq!(shafts.matches("UAZBUS_BrakeShaftsFront").count(), 4);
    // Other classes have no quirk to give.
    assert_eq!(
        vehicle_models::compiled_json("CityBus_Vehicle", true),
        vehicle_models::json("CityBus_Vehicle")
    );
    assert!(vehicle_models::compiled_json("UAZBUS_Unknown", true).is_none());
    parts.remove("UAZBUS_RotaryArm");
    assert!(ShaftVehicleSpec::from_json(&text, &parts).is_none());
}

// Check the C++ identities independently of the full Rust replay below.
#[test]
fn compiled_run_drives_only_the_rear_axle() {
    let rows: Vec<Vec<f64>> = include_str!("models-vehicles-run.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 402);
    for variant in [0., 1.] {
        let run: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == variant).collect();
        assert_eq!(run.len(), 201);
        for r in &run {
            assert_eq!(r.len(), 26);
            // Front spindle torques of the driveline are zero; the two differential boxes turn together and the
            // two differentials apply the same torque to the same shafts, which the rear spindles carry.
            assert_eq!([r[20], r[21]], [0., 0.]);
            assert_eq!(r[16], r[17]);
            assert_eq!(r[18], r[19]);
            assert_eq!([r[22], r[23]], [-r[18], -r[19]]);
        }
        assert!(run[200][22] > 600.);
    }
}

// The 200-step runs of models-vehicles-run.sh. Read the transmitted torques,
// including the locking clutches, from the first differential matching the
// requested axle (ChShaftsDriveline4WD.cpp:234–253).
fn truck_row(
    m: &chrono_rs::vehicle_models::wrapper::ModelVehicle,
    step: usize,
    omitted_mass: f64,
) -> Vec<f64> {
    let (v, t) = (&m.vehicle, &m.train);
    let line = &v.car.line;
    let frame = m.ref_frame().unwrap().frame;
    let (p, q) = (frame.position, frame.rotation);
    let mut row = vec![
        step as f64,
        0.001 * step as f64,
        p.x,
        p.y,
        p.z,
        q.w,
        q.x,
        q.y,
        q.z,
        v.speed(&m.world).unwrap(),
    ];
    row.extend(v.spindle_omegas(t).unwrap());
    row.push(v.driveshaft_speed(t).unwrap());
    row.extend(line.carriers.iter().map(|&id| t.shafts[id].speed));
    let torques = if step == 0 {
        row.extend([0.; 2]);
        vec![0.; 4]
    } else {
        for &id in &line.differentials[1..] {
            row.push(t.links[id].planetary_torques(t.reactions[id]).unwrap()[1]);
        }
        line.spindle_torques(t).unwrap()
    };
    for i in 0..2 {
        let pair = v.car.driven.iter().position(|&a| a == i);
        row.extend(pair.map_or([0.; 2], |j| [torques[2 * j], torques[2 * j + 1]]));
    }
    row.push(match v.power {
        Some(power) => t.shafts[power.engine_motor].speed,
        None => v.simple_powertrain().unwrap().queries().motor_speed,
    });
    // The recorded C++ GetMass omits the Duro stabilizer and, before #1058, the two U401 Panhard rods.
    row.push(m.mass().unwrap() - omitted_mass);
    row
}

fn replay_trucks(table: &str, sweeps: usize) {
    use chrono_rs::{
        joints::Solver,
        physics::{BbContactSettings, CompiledQuirks},
        terrain::Terrain,
        vehicle_core::DriverCommands,
        vehicle_models::wrapper::{
            BrakeType, EngineKind, TireKind, TransmissionKind, VehicleModel,
        },
    };
    let rows: Vec<Vec<f64>> = table
        .lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 402);
    let limits: Vec<_> = include_str!("support/models-vehicles-run.tsv")
        .lines()
        .skip(1)
        .map(|line| {
            let mut fields = line.split_ascii_whitespace();
            let quantity = fields.next().unwrap();
            let limit = fields
                .nth(usize::from(sweeps == 4096))
                .unwrap()
                .parse::<f64>()
                .unwrap();
            (quantity, limit)
        })
        .collect();
    assert_eq!(limits.len(), 25);
    for (variant, (name, omitted_mass)) in [("Duro", 90.), ("U401", 30.)].into_iter().enumerate() {
        let mut source = VehicleModel::new(name).unwrap();
        source.set_tire_type(TireKind::TMeasy);
        source.set_brake_type(BrakeType::Shafts);
        if variant == 0 {
            source.set_engine_type(EngineKind::Shafts);
            source.set_transmission_type(TransmissionKind::AutomaticShafts);
        }
        source.set_compiled_quirks(true);
        assert!(source.set_init_position(origin()));
        let mut m = source.initialize().unwrap();
        m.world.joint_solver = Solver::ChronoBb;
        assert!(m.world.set_bb_contact_settings(BbContactSettings {
            max_iterations: sweeps,
            ..Default::default()
        }));
        assert!(m.world.set_max_penetration_recovery_speed(Some(0.6)));
        m.world.set_compiled_quirks(CompiledQuirks {
            revolute_spherical_jacobian: true,
            ..Default::default()
        });
        *m.world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9f32)).unwrap();
        assert_eq!(m.vehicle.car.driven, [1, 1], "{name} driven axles");
        let mut worst = [0f64; 25];
        let mut at = [0usize; 25];
        for i in 0..=200 {
            let expected = &rows[201 * variant + i];
            assert_eq!(expected[..2], [variant as f64, i as f64]);
            let actual = truck_row(&m, i, omitted_mass);
            assert_eq!((expected.len(), actual.len()), (26, 25));
            assert_eq!(actual[19..21], [0., 0.], "{name} step {i} front torques");
            assert_eq!(actual[15], actual[16], "{name} step {i} carrier speeds");
            assert_eq!(actual[17], actual[18], "{name} step {i} reaction torques");
            assert_eq!(
                actual[21..23],
                [-actual[17], -actual[18]],
                "{name} step {i} rear torques"
            );
            for (c, &(quantity, limit)) in limits.iter().enumerate() {
                let delta = (expected[c + 1] - actual[c]).abs();
                assert!(
                    delta <= limit,
                    "{name} {sweeps} sweeps step {i} {quantity} error {delta} exceeds {limit}"
                );
                if delta > worst[c] {
                    (worst[c], at[c]) = (delta, i);
                }
            }
            if i < 200 {
                let mut input = DriverCommands::default();
                assert!(input.set_throttle(if i >= 50 { 1. } else { 0. }));
                assert!(input.set_steering(if i >= 120 { 0.5 } else { 0. }));
                m.synchronize(&input).unwrap();
                m.advance(1e-3).unwrap();
            }
        }
        eprintln!("{name} {sweeps} sweeps, largest errors {worst:?} at {at:?}");
    }
}

#[test]
fn truck_runs_at_150_sweeps_smoke_test() {
    replay_trucks(include_str!("models-vehicles-run.csv"), 150);
}

#[test]
fn truck_runs_match_all_rows_at_4096_sweeps() {
    replay_trucks(include_str!("models-vehicles-run-converged.csv"), 4096);
}
