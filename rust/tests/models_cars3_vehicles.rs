//! The vehicle classes of the Sedan, BMW E90, ARTcar, G500, Gator, CityBus, Jeep Cherokee and HMMWV models: assembly,
//! spring and shock getters, LogHardpointLocations, LogConstraintViolations and SetInitWheelAngVel against the
//! compiled classes (models-cars3-vehicles.csv, written by src/tests/rust/models-cars3-vehicles.sh).
use chrono_rs::{
    axle::DoubleSpec,
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    vehicle_models::{
        self,
        car_vehicles::{hardpoint_locations, vehicle_spec},
    },
    wheel::Side,
    wheeled::{BrakePart, LoggedPart, ModelVehicleSpec, WheeledVehicle},
};

// Tolerances, declared before the comparison. Everything here is closed form from the same data. Lengths in m, angles
// and speeds: the largest error is 3.7e-16. Masses (4.4e-16) and forces (6.0e-14), relative.
const CLOSED: f64 = 3e-15;
const RELATIVE: f64 = 3e-13;
// Inertia tensors, relative to their largest moment.
const INERTIA: f64 = 1e-14;

const VARIANTS: [&str; 17] = [
    "Sedan_Vehicle",
    "Sedan_Vehicle_Shafts",
    "BMW_E90_Vehicle",
    "ARTcar_Vehicle",
    "G500_Vehicle",
    "G500_Vehicle_Shafts",
    "Gator_Vehicle",
    "Gator_Vehicle_Shafts",
    "Gator_Vehicle_RWD",
    "Gator_Vehicle_RWD_Shafts",
    "CityBus_Vehicle",
    "CityBus_Vehicle_Shafts",
    "Cherokee_Vehicle",
    "HMMWV_VehicleFull",
    "HMMWV_VehicleFull_RWD_Shafts_RackPinion",
    "HMMWV_VehicleFull_Tierods",
    "HMMWV_VehicleFull_RWD_Shafts_RackPinion_Tierods",
];

fn rows(variant: usize, kind: usize) -> Vec<Vec<&'static str>> {
    include_str!("models-cars3-vehicles.csv")
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|r| r[0] == variant.to_string() && r[1] == kind.to_string())
        .collect()
}

fn numbers(row: &[&str]) -> Vec<f64> {
    row.iter().map(|v| v.parse().unwrap()).collect()
}

fn point(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

struct Stand {
    world: System,
    train: Train,
    car: WheeledVehicle,
}

fn stand(name: &str, height: f64, speed: f64, omega: [f64; 4]) -> Stand {
    let mut world = System::new(-9.81 * Vec3::Z);
    let (mut train, mut couplings) = (Train::default(), Couplings::default());
    let car = WheeledVehicle::install_model(
        &vehicle_spec(name).unwrap(),
        None,
        (&mut world, &mut train, &mut couplings),
        Frame::new(height * Vec3::Z, Quat::IDENTITY),
        speed,
        omega,
        false,
    )
    .unwrap_or_else(|| panic!("{name} is refused"));
    Stand { world, train, car }
}

/// The largest of the errors, which must stay within `bound`.
#[derive(Default)]
struct Largest(f64);

impl Largest {
    fn check(&mut self, error: f64, bound: f64, what: &str) {
        assert!(error.abs() <= bound, "{what}: {error:e}");
        self.0 = self.0.max(error.abs());
    }
}

#[test]
fn assembly_matches_chrono() {
    let (mut length, mut mass) = (Largest::default(), Largest::default());
    let mut wheels = 0;
    for (k, name) in VARIANTS.iter().enumerate() {
        let spec = vehicle_spec(name).unwrap();
        let s = stand(name, 0., 0., [0.; 4]);
        let v = numbers(&rows(k, 0)[0][2..]);
        assert_eq!(s.car.axle_count() as f64, v[0]);
        // GetMass of some suspension classes miscounts bodies: Axle::compiled_mass names them. The vehicle adds them up.
        let mut compiled = s.car.mass(&s.world).unwrap();
        for axle in [0, 1] {
            let axle = s.car.suspension(axle).unwrap();
            compiled += axle.compiled_mass(&s.world).unwrap() - axle.mass(&s.world).unwrap();
        }
        mass.check(compiled / v[1] - 1., CLOSED, name);
        let bodies = s.car.mass(&s.world).unwrap();
        mass.check(bodies / v[13] - 1., CLOSED, name);
        length.check(s.car.wheelbase() - v[2], CLOSED, name);
        length.check(s.car.min_turning_radius() - v[3], CLOSED, name);
        length.check(s.car.max_steering_angle().unwrap() - v[4], CLOSED, name);
        // The compiled G500 names its rear axle twice; the description names both axles.
        let driven: Vec<f64> = v[5..7].iter().copied().filter(|x| *x >= 0.).collect();
        let ours: Vec<f64> = spec.driven.iter().map(|i| *i as f64).collect();
        if name.starts_with("G500") {
            assert_eq!((driven, ours), (vec![1., 1.], vec![0., 1.]));
        } else {
            assert_eq!(driven, ours, "{name}");
        }
        let link = s.world.bodies()[s.car.car.steering.link()].position;
        length.check((link - point(&v[7..10])).norm(), CLOSED, name);
        let body = s.world.bodies()[s.car.car.chassis.body].position;
        length.check((body - point(&v[10..13])).norm(), CLOSED, name);
        for row in rows(k, 1) {
            let v = numbers(&row[2..]);
            let (axle, index) = (v[0] as usize, v[1] as usize);
            let side = [Side::Left, Side::Right][index % 2];
            let spindle = s.car.spindle(&s.world, axle, side).unwrap();
            length.check(
                (spindle.frame.position - point(&v[2..5])).norm(),
                CLOSED,
                name,
            );
            let id = if index < 2 {
                s.car.car.wheels[2 * axle + index]
            } else {
                s.car.car.outer_wheels[axle].unwrap()[index - 2]
            };
            let wheel = s.world.wheel_state(id).unwrap().position;
            length.check((wheel - point(&v[5..8])).norm(), CLOSED, name);
            let (kind, torque) = match spec.axles[axle].brakes[index % 2] {
                Some(BrakePart::Hub(b)) => (0., b.max_torque),
                Some(BrakePart::Shaft(b)) => (1., b.max_torque),
                None => (-1., 0.),
            };
            assert_eq!([kind, torque], v[8..10], "{name} axle {axle}");
            wheels += 1;
        }
    }
    assert_eq!(wheels, 72);
    eprintln!("{:.1e} m, mass {:.1e}", length.0, mass.0);
}

/// Mass, position and inertia tensor in world axes (xx, yy, zz, xy, xz, yz) of a body.
fn census(world: &System) -> Vec<[f64; 10]> {
    let row = |b: &chrono_rs::physics::Body| {
        let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| b.orientation.rotate(e));
        let moments = [b.inertia.x, b.inertia.y, b.inertia.z];
        let entry = |f: fn(Vec3) -> f64, g: fn(Vec3) -> f64| {
            let terms = axes.iter().zip(moments);
            terms.map(|(a, m)| m * f(*a) * g(*a)).sum::<f64>()
        };
        let (x, y, z) = (|v: Vec3| v.x, |v: Vec3| v.y, |v: Vec3| v.z);
        let p = b.position;
        [
            b.mass(),
            p.x,
            p.y,
            p.z,
            entry(x, x),
            entry(y, y),
            entry(z, z),
            entry(x, y),
            entry(x, z),
            entry(y, z),
        ]
    };
    world.bodies().iter().map(row).collect()
}

/// Every body, among them the arms of the anti-roll bars. The principal axes of the BMW E90, ARTcar and Cherokee chassis
/// are turned away from the vehicle axes by products of inertia.
#[test]
fn bodies_match_chrono() {
    let (mut largest, mut count) = ([0_f64; 2], 0);
    for (k, name) in VARIANTS.iter().enumerate() {
        let mut ours = census(&stand(name, 0., 0., [0.; 4]).world);
        for row in rows(k, 7) {
            let v = numbers(&row[2..]);
            let error = |b: &[f64; 10]| {
                let length = (0..4).map(|i| (b[i] - v[i]).abs()).fold(0., f64::max);
                let scale = v[4].max(v[5]).max(v[6]);
                let inertia = (4..10).map(|i| (b[i] - v[i]).abs()).fold(0., f64::max);
                [length, inertia / scale]
            };
            let at = ours.iter().position(|b| {
                let e = error(b);
                e[0] <= CLOSED * v[0].max(1.) && e[1] <= INERTIA
            });
            let at = at.unwrap_or_else(|| panic!("{name}: no body {v:?}"));
            let e = error(&ours.swap_remove(at));
            largest = [largest[0].max(e[0]), largest[1].max(e[1])];
            count += 1;
        }
        assert!(ours.is_empty(), "{name}: {ours:?}");
    }
    eprintln!(
        "{count} bodies, {:.1e}, inertia {:.1e}",
        largest[0], largest[1]
    );
}

/// The tie rods of the HMMWV with tierod bodies: mass, radius and inertia of the getters.
#[test]
fn tierod_bodies_match_the_getters() {
    let mut count = 0;
    for (k, name) in VARIANTS.iter().enumerate() {
        for row in rows(k, 8) {
            let class = format!(
                "HMMWV_DoubleWishbone{}_Tierods",
                ["Front", "Rear"][count % 2]
            );
            let files = vehicle_models::input_files(name).unwrap();
            assert!(files.contains_key(&*class));
            let spec = DoubleSpec::from_json(&vehicle_models::json(&class).unwrap()).unwrap();
            let (rod, axle) = (spec.tierod_body.unwrap(), count % 2);
            let j = rod.inertia;
            let ours = [axle as f64, rod.mass, rod.radius, j.x, j.y, j.z];
            assert_eq!(ours[..], numbers(&row[2..]), "{name}");
            count += 1;
        }
    }
    assert_eq!(count, 4);
}

/// The state of the generator: the chassis rolled by 0.02 rad about the world X axis and turning about it.
fn rolled(name: &str) -> Stand {
    let mut s = stand(name, 0.5, 0., [0.; 4]);
    let chassis = s.world.body_mut(s.car.car.chassis.body).unwrap();
    chassis.orientation = Quat::from_axis_angle(Vec3::X, 0.02) * chassis.orientation;
    chassis.angular_velocity = 0.3 * Vec3::X;
    s
}

#[test]
fn springs_and_shocks_match_chrono() {
    let (mut length, mut force) = (Largest::default(), Largest::default());
    let mut read = 0;
    for (k, name) in VARIANTS.iter().enumerate() {
        let s = rolled(name);
        for row in rows(k, 2) {
            let v = numbers(&row[2..]);
            let (axle, side) = (v[0] as usize, v[1] as usize);
            let spring = s.car.spring_query(&s.world, axle, side);
            let shock = s.car.shock_query(&s.world, axle, side);
            assert_eq!(spring.is_none(), v[3] == 0., "{name} axle {axle}");
            assert_eq!(shock.is_none(), v[6] == 0., "{name} axle {axle}");
            if let Some(q) = spring {
                length.check(q.length - v[3], CLOSED, name);
                length.check(q.deformation - v[4], CLOSED, name);
                force.check(q.force / v[5] - 1., RELATIVE, name);
                read += 1;
            }
            if let Some(q) = shock {
                length.check(q.length - v[6], CLOSED, name);
                length.check(q.velocity - v[7], CLOSED, name);
                force.check(q.force / v[8] - 1., RELATIVE, name);
                read += 1;
            }
        }
        for (axle, side) in [(2, 0), (0, 2), (usize::MAX, 0), (1, usize::MAX)] {
            assert_eq!(s.car.spring_query(&s.world, axle, side), None);
            assert_eq!(s.car.shock_query(&s.world, axle, side), None);
        }
    }
    assert_eq!(read, 112);
    eprintln!("{:.1e} m or m/s, force {:.1e}", length.0, force.0);
}

/// ChSingleWishbone.cpp:145-147 does not normalize the axes of an arm that is not level, so that its shock ends 0.4 mm
/// from the hardpoint. The port keeps the hardpoint.
#[test]
fn compiled_gator_shocks_leave_their_hardpoints() {
    let mut count = 0;
    for (k, name) in VARIANTS.iter().enumerate() {
        for (raw, unit) in rows(k, 6).iter().zip(rows(k, 2)) {
            let (raw, unit) = (numbers(&raw[2..]), numbers(&unit[2..]));
            assert_eq!(raw[..3], unit[..3], "{name}");
            let error = (raw[6] - unit[6]).abs();
            assert!((1e-6..2e-4).contains(&error), "{name}: {error:e}");
            count += 1;
        }
    }
    assert_eq!(count, 8);
}

#[test]
fn hardpoints_match_chrono() {
    let (mut largest, mut count) = (Largest::default(), 0);
    for (k, name) in VARIANTS.iter().enumerate() {
        let ours = hardpoint_locations(name).unwrap();
        let mut expected = rows(k, 3).into_iter();
        for (axle, points) in ours.iter().enumerate() {
            for (point_name, p) in points.iter().flatten() {
                let row = expected.next().unwrap();
                assert_eq!(
                    (row[2], row[3]),
                    (&*axle.to_string(), *point_name),
                    "{name}"
                );
                largest.check((*p - point(&numbers(&row[4..]))).norm(), CLOSED, name);
                count += 1;
            }
        }
        assert!(expected.next().is_none(), "{name}");
        assert_eq!(ours[1].is_none(), name.starts_with("Gator"));
    }
    assert_eq!(count, 398);
    for name in [
        "",
        "Sedan",
        "Sedan_Wheel",
        "Sedan_Vehicle\0",
        "M113_Vehicle",
    ] {
        assert!(hardpoint_locations(name).is_none(), "{name}");
    }
    eprintln!("{count} points, {:.1e}", largest.0);
}

#[test]
fn constraint_logs_match_chrono() {
    let (mut largest, mut count) = (Largest::default(), 0);
    for (k, name) in VARIANTS.iter().enumerate() {
        let s = rolled(name);
        let blocks = s.car.constraint_violations(&s.world).unwrap();
        let expected = rows(k, 4);
        for block in &blocks {
            let group = match block.part {
                LoggedPart::Suspension { axle, side } => 2 * axle + side,
                LoggedPart::Steering { index } => 100 + index,
            };
            let rows: Vec<_> = expected
                .iter()
                .filter(|r| r[2] == group.to_string())
                .collect();
            for row in &rows {
                let v = block.violations.iter().find(|v| v.name == row[3]);
                let v = v.unwrap_or_else(|| panic!("{name}: no {}", row[3]));
                let c = numbers(&row[4..]);
                // The position rows of the joint, which come first.
                let position = match row[3] {
                    "Actuator" | "Revolute-spherical" | "Tierod distance" => 1,
                    "Bell Crank point-plane" | "Axle tube prismatic" => 1,
                    "Prismatic" | "Strut cylindrical" => 2,
                    _ => 3,
                };
                let norm = c[1..1 + position].iter().map(|x| x * x).sum::<f64>().sqrt();
                let error = v.violation.position - norm;
                // The port measures the rack travel along the axis of the chassis, ChLinkLockLinActuator between two
                // markers: 4.0e-7 m apart at this roll (as subsystem_reports.rs).
                if row[3] == "Actuator" {
                    assert!(error.abs() <= 1e-6, "{name}: {error:e}");
                } else {
                    largest.check(error, CLOSED, &format!("{name} {group} {}", row[3]));
                }
                count += 1;
            }
            // The C++ logs have no line for a steering motor and leave out joints of the Panhard axles.
            assert!(rows.len() <= block.violations.len(), "{name} {group}");
        }
        assert_eq!(blocks.len(), 5);
        assert!(s
            .car
            .constraint_violations(&System::new(Vec3::ZERO))
            .is_none());
    }
    assert_eq!(count, 348);
    eprintln!("{count} joints, {:.1e} m", largest.0);
}

/// The driveshaft speed of a restart belongs to an analytical driveline, and a disconnected one stays disconnected.
#[test]
fn a_restarted_driveline_keeps_its_connection() {
    let mut s = stand("Gator_Vehicle", 0.5, 0., [0.; 4]);
    assert_eq!(s.car.set_driveshaft_speed(f64::NAN), None);
    s.car.set_driveshaft_speed(3.).unwrap();
    assert_eq!(s.car.driveshaft_speed(&s.train), Some(3.));
    s.car.disconnect_driveline(&mut s.train).unwrap();
    s.car.set_driveshaft_speed(4.).unwrap();
    s.car
        .synchronize(&mut s.world, &mut s.train, &DriverCommands::default())
        .unwrap();
    // Synchronize of a disconnected driveline returns at once; a connected one would take the speed 0 of the wheels.
    assert_eq!(s.car.driveshaft_speed(&s.train), Some(4.));
    let mut shafts = stand("Sedan_Vehicle", 0.5, 0., [0.; 4]);
    assert_eq!(shafts.car.set_driveshaft_speed(3.), None);
}

#[test]
fn initial_wheel_speeds_match_chrono() {
    for (k, name) in VARIANTS.iter().enumerate() {
        let s = stand(name, 0.5, 2.5, [1., 2., 3., 4.]);
        let v = numbers(&rows(k, 5)[0][2..]);
        assert_eq!(s.car.spindle_omegas(&s.train).unwrap(), v[..4], "{name}");
        assert!((s.car.speed(&s.world).unwrap() - v[4]).abs() <= CLOSED);
    }
}

/// With `compiled_quirks` a vehicle in motion starts as after the C++ Initialize: the chassis moves, the axle shafts turn,
/// and the other shafts of the driveline rest (ChShaft.cpp starts at speed 0). By default they take the axle speeds.
#[test]
fn a_compiled_start_leaves_the_driveline_shafts_at_rest() {
    let start = |quirks| {
        let mut world = System::new(-9.81 * Vec3::Z);
        let (mut train, mut couplings) = (Train::default(), Couplings::default());
        let car = WheeledVehicle::install_model(
            &vehicle_spec("Sedan_Vehicle_Shafts").unwrap(),
            None,
            (&mut world, &mut train, &mut couplings),
            Frame::new(0.5 * Vec3::Z, Quat::IDENTITY),
            2.5,
            [8.; 4],
            quirks,
        )
        .unwrap();
        let turning = train.shafts.iter().filter(|s| s.speed != 0.).count();
        // The sign of GetSpindleOmega, as in the rows of kind 5.
        assert_eq!(car.spindle_omegas(&train).unwrap(), [-8.; 4]);
        (turning, train.shafts.len())
    };
    assert_eq!(start(true).0, 4);
    let (turning, shafts) = start(false);
    assert!(turning > 4 && turning <= shafts, "{turning} of {shafts}");
}

/// A sprocket brake (ChTrackBrakeSimple, ChTrackBrakeShafts) does not fit an axle of a wheeled vehicle.
#[test]
fn a_track_brake_is_refused_on_an_axle() {
    let class = "Sedan_Vehicle_Shafts";
    let mut files = vehicle_models::input_files(class).unwrap();
    let text = vehicle_models::json(class).unwrap();
    let load = |files: &std::collections::BTreeMap<&str, String>| {
        let parts = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
        ModelVehicleSpec::from_json(&text, &parts).is_some()
    };
    assert!(load(&files));
    let brakes: Vec<_> = files
        .keys()
        .copied()
        .filter(|k| k.contains("Brake"))
        .collect();
    assert!(!brakes.is_empty());
    for name in brakes {
        let wheel = files[name].clone();
        for template in ["BrakeSimple", "BrakeShafts"] {
            let mut part = wheel.clone();
            for old in ["BrakeSimple", "BrakeShafts"] {
                part = part.replace(&format!("\"Template\":\"{old}\""), "\"Template\":\"T\"");
                part = part.replace(&format!("\"Template\": \"{old}\""), "\"Template\": \"T\"");
            }
            let wheeled = part.replace("\"T\"", &format!("\"{template}\""));
            files.insert(name, wheeled.clone());
            assert!(load(&files), "{template}");
            let track = wheeled
                .replace(&format!("\"{template}\""), &format!("\"Track{template}\""))
                .replace("\"Brake\"", "\"TrackBrake\"");
            assert_ne!(track, wheeled);
            files.insert(name, track);
            assert!(!load(&files), "Track{template}");
        }
        files.insert(name, wheel);
    }
}
