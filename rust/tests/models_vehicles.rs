//! The wheeled vehicle classes of the Duro, U401, Kraz and MTV models
//! (variants 0 to 4), then CityBus_Vehicle, HMMWV_VehicleFull,
//! HMMWV_VehicleReduced, mrole_VehicleReduced and UAZBUS_Vehicle (variants 5
//! to 11), read by the port readers from the descriptions of vehicle_models,
//! whose Input File keys name the part classes of the other tables, against
//! the C++ vehicles after Initialize. Generator:
//! src/tests/rust/models-vehicles.sh, which gives the columns of the two row
//! layouts of models-vehicles.csv and of models-vehicles-wheels.csv.
//!
//! Driven axles: Duro_Vehicle, U401_Vehicle and UAZBUS_Vehicle connect both
//! differentials of their 4WD driveline to the rear axle
//! (UAZBUS_Vehicle.cpp:125-127); their descriptions drive axles 0 and 1, the
//! documented default, and [chrono_rs::vehicle_models::wheeled_json] gives
//! [1, 1] with `compiled_quirks`, which the readers refuse. The positions and
//! masses do not depend on it. UAZBUS_Vehicle also builds the front brake
//! classes on its rear axle (UAZBUS_Vehicle.cpp:89-90, 95-96); the description
//! has the rear classes, and `wheeled_json` gives the compiled brakes with
//! `compiled_quirks`.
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

/// The spec of a variant; `compiled_quirks` gives the parts that the class
/// builds, with the driven axles of the description: the readers refuse the
/// compiled [1, 1], which the test checks on its own.
fn spec(name: &str, compiled_quirks: bool) -> ShaftVehicleSpec {
    let text = vehicle_models::wheeled_json(name, compiled_quirks)
        .unwrap()
        .replace(
            "\"Suspension Indexes\":[1.0,1.0]",
            "\"Suspension Indexes\":[0.0,1.0]",
        );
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
        close(car.wheelbase, row[2], &format!("{name} wheelbase"));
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
    // A part missing from the catalog, or a repeated driven axle as compiled
    // in UAZBUS_Vehicle.cpp, is rejected.
    let text = vehicle_models::json("UAZBUS_Vehicle").unwrap();
    let mut parts: BTreeMap<&str, &str> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    assert!(ShaftVehicleSpec::from_json(&text, &parts).is_some());
    let twice = text.replace(
        "\"Suspension Indexes\":[0.0,1.0]",
        "\"Suspension Indexes\":[1.0,1.0]",
    );
    assert_ne!(twice, text);
    assert!(ShaftVehicleSpec::from_json(&twice, &parts).is_none());
    // The rear brakes: the rear classes by default, the front classes of
    // UAZBUS_Vehicle.cpp with compiled_quirks.
    let torques = |text: &str| {
        let spec = ShaftVehicleSpec::from_json(text, &parts).unwrap();
        spec.axles.map(|a| match &a.brakes[0] {
            BrakePart::Hub(b) => b.max_torque,
            BrakePart::Shaft(_) => f64::NAN,
        })
    };
    let quirk = vehicle_models::wheeled_json("UAZBUS_Vehicle", true).unwrap();
    // The compiled driven axles [1, 1] are refused; the brakes are read with
    // the driven axles of the description.
    assert_eq!(quirk.matches("\"Suspension Indexes\":[1.0,1.0]").count(), 1);
    assert!(ShaftVehicleSpec::from_json(&quirk, &parts).is_none());
    let quirk = quirk.replace(
        "\"Suspension Indexes\":[1.0,1.0]",
        "\"Suspension Indexes\":[0.0,1.0]",
    );
    assert_eq!(
        vehicle_models::wheeled_json("UAZBUS_Vehicle", false).unwrap(),
        text
    );
    assert_eq!(text.matches("UAZBUS_BrakeSimpleRear").count(), 2);
    assert_eq!(quirk.matches("UAZBUS_BrakeSimpleFront").count(), 4);
    assert_eq!(torques(&text), [1600., 1500.]);
    assert_eq!(torques(&quirk), [1600., 1600.]);
    let shafts = vehicle_models::wheeled_json("UAZBUS_Vehicle_Shafts", true).unwrap();
    assert_eq!(shafts.matches("UAZBUS_BrakeShaftsFront").count(), 4);
    // Other classes have no quirk to give.
    assert_eq!(
        vehicle_models::wheeled_json("CityBus_Vehicle", true),
        vehicle_models::json("CityBus_Vehicle")
    );
    assert!(vehicle_models::wheeled_json("UAZBUS_Unknown", true).is_none());
    parts.remove("UAZBUS_RotaryArm");
    assert!(ShaftVehicleSpec::from_json(&text, &parts).is_none());
}
