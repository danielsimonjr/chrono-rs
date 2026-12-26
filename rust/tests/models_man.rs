//! The axle classes of the MAN trucks (chrono_models/vehicle/man/suspension)
//! against their descriptions in [chrono_rs::vehicle_models], read by the
//! existing [TruckSpec] reader: MAN_5t_BellcrankSolid3LinkAxle,
//! MAN_5t_Solid3LinkAxle, MAN_7t_Solid3LinkAxle, MAN_10t_Front1Axle and
//! MAN_10t_Front2Axle.
//! Generator: src/tests/rust/models-man.sh. models-man-suspensions.csv:
//! variant, then 93 values of the axle, its links and its steering (see the
//! generator). models-man-suspensions-forces.csv: variant, element (0 spring,
//! 1 shock), length, velocity and force of the class functor.
//!
//! MAN_5t_Vehicle, MAN_7t_Vehicle and MAN_10t_Vehicle with each brake type and driveline, installed from their
//! descriptions, against the C++ vehicles after `SetInitWheelAngVel` and `Initialize` (models-man-vehicles.csv), and
//! what `LogHardpointLocations` and `DebugLog` print (models-man-hardpoints.csv, models-man-debug-log.csv).
//!
//! Tolerance, declared before the comparison: geometry exact (the numbers are
//! copied); forces 3e-15 relative to max(1, |value|), where the
//! largest measured difference is 3.1e-16.
use chrono_rs::{
    axle::TruckSpec,
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    tsda::Response,
    vehicle_models,
    wheeled::{Axle, BrakePart, MultiAxleSpec, SuspensionSpec, WheelBrake, XwdVehicleSpec},
};

const TOLERANCE: f64 = 3e-15;
/// Classes in the order of the generator.
const CLASSES: [&str; 5] = [
    "MAN_5t_BellcrankSolid3LinkAxle",
    "MAN_5t_Solid3LinkAxle",
    "MAN_7t_Solid3LinkAxle",
    "MAN_10t_Front1Axle",
    "MAN_10t_Front2Axle",
];

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn read(class: &str) -> TruckSpec {
    TruckSpec::from_json(&vehicle_models::json(class).unwrap()).unwrap()
}

fn values(s: &TruckSpec) -> Vec<f64> {
    fn xyz(v: &mut Vec<f64>, x: Vec3) {
        v.extend([x.x, x.y, x.z]);
    }
    let mut v = vec![s.spindle.mass];
    xyz(&mut v, s.spindle.com);
    xyz(&mut v, s.spindle.inertia);
    v.extend([s.spindle.radius, s.spindle.width, s.tube.mass]);
    xyz(&mut v, s.tube.com);
    xyz(&mut v, s.tube.inertia);
    v.push(s.tube.radius);
    for e in [&s.spring, &s.shock] {
        xyz(&mut v, e.chassis);
        xyz(&mut v, e.axle);
    }
    v.extend([s.axle_inertia, s.camber, s.toe, s.spring.law.rest_length]);
    for link in [&s.triangle, &s.link] {
        v.push(link.body.mass);
        xyz(&mut v, link.body.inertia);
        xyz(&mut v, link.chassis);
        xyz(&mut v, link.axle);
    }
    if let Some(t) = &s.steering {
        for (body, points) in [
            (
                t.knuckle,
                &[t.knuckle_com, t.kingpin[0], t.kingpin[1], t.knuckle_tierod][..],
            ),
            (t.bell_crank, &[t.bell_axle, t.bell_tierod]),
            (t.draglink, &[t.draglink_steering, t.draglink_bell]),
            (t.tierod, &[]),
        ] {
            v.push(body.mass);
            xyz(&mut v, body.inertia);
            for p in points {
                xyz(&mut v, *p);
            }
        }
    }
    v.resize(93, 0.);
    v
}

#[test]
fn man_axles_match_cpp() {
    let table = rows(include_str!("models-man-suspensions.csv"));
    assert_eq!(table.len(), CLASSES.len());
    for (n, (class, row)) in CLASSES.iter().zip(&table).enumerate() {
        assert_eq!((row.len(), row[0]), (94, n as f64), "{class}");
        let s = read(class);
        assert_eq!(s.steering.is_some(), [0, 3, 4].contains(&n), "{class}");
        for (i, (a, b)) in values(&s).iter().zip(&row[1..]).enumerate() {
            assert_eq!(a, b, "{class} value {i}");
        }
    }
}

#[test]
fn man_axle_forces_match_cpp() {
    let specs = CLASSES.map(read);
    let table = rows(include_str!("models-man-suspensions-forces.csv"));
    assert_eq!(table.len(), 68 * CLASSES.len());
    let (mut worst, mut quadratic) = (0_f64, 0);
    for row in &table {
        assert_eq!(row.len(), 5);
        let s = &specs[row[0] as usize];
        let law = [&s.spring.law, &s.shock.law][row[1] as usize];
        let (length, velocity, class) = (row[2], row[3], row[4]);
        let force = law.force(length, velocity);
        let error = (force - class).abs() / class.abs().max(1.);
        worst = worst.max(error);
        assert!(
            error < TOLERANCE,
            "{} element {} at {length} m, {velocity} m/s: {force} against {class}",
            CLASSES[row[0] as usize],
            row[1]
        );
        // The quadratic term decides: without it these samples fail.
        if let Response::Quadratic { quadratic: k, .. } = law.spring {
            let d = law.rest_length - length;
            quadratic += usize::from((k * d * d.abs()).abs() > 1.);
        }
    }
    assert!(quadratic >= 48 * CLASSES.len(), "{quadratic} samples");
    eprintln!(
        "{} forces, largest relative error {worst:e}; the quadratic term exceeds 1 N at {quadratic}",
        table.len()
    );
}

/// The vehicle classes in the order of the generator: a name that ends in _6WD, _8WD or _Shafts is the class
/// constructed with that driveline or with `BrakeType::SHAFTS`.
const VEHICLES: [&str; 10] = [
    "MAN_5t_Vehicle",
    "MAN_5t_Vehicle_Shafts",
    "MAN_7t_Vehicle",
    "MAN_7t_Vehicle_Shafts",
    "MAN_7t_Vehicle_6WD",
    "MAN_7t_Vehicle_6WD_Shafts",
    "MAN_10t_Vehicle",
    "MAN_10t_Vehicle_Shafts",
    "MAN_10t_Vehicle_8WD",
    "MAN_10t_Vehicle_8WD_Shafts",
];
/// Relative to max(1, |value|), at most ten times the largest measured difference: mass 4.8e-16, position 7.7e-16,
/// spindle speed 1.8e-16, length 3.9e-16 and force 7.4e-15.
const MASS: f64 = 4e-15;
const POSITION: f64 = 7e-15;
const SPEED: f64 = 1.5e-15;
const LENGTH: f64 = 3e-15;
const FORCE: f64 = 7e-14;

/// The parts of an installed MAN vehicle that both kinds of driveline share.
struct Installed {
    world: System,
    train: Train,
    chassis: usize,
    axles: Vec<Axle>,
    suspensions: Vec<SuspensionSpec>,
    links: Vec<usize>,
    brakes: Vec<WheelBrake>,
    driven: Vec<usize>,
    limits: [f64; 3],
    /// `GetMaxBrakingTorque` of each brake in N·m.
    torques: Vec<f64>,
}

fn install(class: &str, frame: Frame, speed: f64, spin: &[f64]) -> Option<Installed> {
    let text = vehicle_models::json(class)?;
    let files = vehicle_models::input_files(class)?;
    let parts = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    let (mut world, mut train, mut links) =
        (System::default(), Train::default(), Couplings::default());
    macro_rules! installed {
        ($spec:expr) => {{
            let spec = $spec;
            let car = spec.install(&mut world, &mut train, &mut links, frame, speed, spin)?;
            let torques = spec
                .axles
                .iter()
                .flat_map(|a| a.brakes)
                .map(|b| match b {
                    BrakePart::Hub(b) => b.max_torque,
                    BrakePart::Shaft(b) => b.max_torque,
                })
                .collect();
            Some(Installed {
                chassis: car.chassis.body,
                axles: car.axles,
                suspensions: spec.axles.into_iter().map(|a| a.suspension).collect(),
                links: car.steering.iter().map(|s| s.link()).collect(),
                brakes: car.brakes,
                driven: car.driven,
                limits: [car.wheelbase, car.turning_radius, car.steering_angle?],
                torques,
                world,
                train,
            })
        }};
    }
    if class.contains("_6WD") || class.contains("_8WD") {
        assert!(MultiAxleSpec::from_json(&text, &parts).is_none());
        installed!(XwdVehicleSpec::from_json(&text, &parts)?)
    } else {
        assert!(XwdVehicleSpec::from_json(&text, &parts).is_none());
        installed!(MultiAxleSpec::from_json(&text, &parts)?)
    }
}

/// The placement of the generator, with the wheel speeds 1, 2, ..., 2 n rad/s.
fn placed(class: &str, axles: usize) -> Installed {
    let frame = Frame::new(Vec3::new(1., 2., 0.5), Quat::from_axis_angle(Vec3::Z, 0.3));
    let spin: Vec<f64> = (1..=2 * axles).map(|i| i as f64).collect();
    install(class, frame, 3., &spin).unwrap()
}

#[test]
fn man_vehicles_match_cpp() {
    let table = rows(include_str!("models-man-vehicles.csv"));
    assert_eq!(table.len(), VEHICLES.len());
    let mut worst = [0_f64; 3];
    for (n, (class, row)) in VEHICLES.iter().zip(&table).enumerate() {
        assert_eq!((row.len(), row[0]), (54, n as f64), "{class}");
        let axles = row[1] as usize;
        assert_eq!(axles, [2, 2, 3, 3, 3, 3, 4, 4, 4, 4][n], "{class}");
        let car = placed(class, axles);
        assert_eq!(car.axles.len(), axles, "{class}");
        let mass: f64 = car.world.bodies().iter().map(|b| b.mass()).sum();
        for expected in [row[2], row[3]] {
            let error = (mass - expected).abs() / expected;
            worst[0] = worst[0].max(error);
            assert!(error < MASS, "{class} mass {mass} against {expected}");
        }
        // GetWheelbase and GetMinTurningRadius are copied, the angle passes through degrees.
        assert_eq!(car.limits[..2], row[7..9], "{class}");
        assert!((car.limits[2] - row[9]).abs() < 1e-15, "{class}");
        let driven: Vec<f64> = car.driven.iter().map(|&i| i as f64).collect();
        assert_eq!(driven, row[10..10 + driven.len()], "{class}");
        assert!(row[10 + driven.len()..14].iter().all(|&i| i == -1.));
        assert_eq!(car.brakes.len(), 2 * axles);
        for (brake, torque) in car.brakes.iter().zip(&car.torques) {
            let kind = f64::from(u8::from(matches!(brake, WheelBrake::Shaft(_))));
            assert_eq!([kind, *torque], row[14..16], "{class}");
        }
        let mut largest = 0_f64;
        let mut check = |body: usize, expected: &[f64], what: &str| {
            let p = car.world.body(body).unwrap().position;
            for (a, b) in [p.x, p.y, p.z].iter().zip(expected) {
                let error = (a - b).abs() / b.abs().max(1.);
                largest = largest.max(error);
                assert!(error < POSITION, "{class} {what}: {a} against {b}");
            }
        };
        check(car.chassis, &row[4..7], "chassis");
        let links = if n < 6 { 1 } else { 2 };
        assert_eq!(car.links.len(), links, "{class}");
        for (i, &link) in car.links.iter().enumerate() {
            check(link, &row[16 + 3 * i..19 + 3 * i], "steering link");
        }
        for (i, axle) in car.axles.iter().enumerate() {
            let at = 22 + 8 * i;
            for side in 0..2 {
                check(
                    axle.spindles()[side],
                    &row[at + 3 * side..at + 3 * side + 3],
                    "spindle",
                );
                // SetInitWheelAngVel: the axle shafts turn against the wheels.
                let speed = car.train.shafts[axle.shafts()[side]].speed;
                let expected = row[at + 6 + side];
                assert_eq!(expected, -((2 * i + side + 1) as f64));
                let error = ((speed - expected) / expected).abs();
                worst[2] = worst[2].max(error);
                assert!(error < SPEED, "{class} axle {i} side {side}: {speed}");
            }
        }
        worst[1] = worst[1].max(largest);
    }
    eprintln!(
        "largest relative errors: mass {:e}, position {:e}, speed {:e}",
        worst[0], worst[1], worst[2]
    );
}

#[test]
fn man_hardpoint_logs_match_cpp() {
    let mut count = 0;
    let text = include_str!("models-man-hardpoints.csv");
    for (variant, axles) in [(0, 2), (2, 3), (6, 4)] {
        let car = placed(VEHICLES[variant], axles);
        for (i, spec) in car.suspensions.iter().enumerate() {
            let expected: Vec<Vec<&str>> = text
                .lines()
                .map(|l| l.split(',').collect::<Vec<_>>())
                .filter(|r| r[0] == variant.to_string() && r[1] == i.to_string())
                .collect();
            let points = spec.hardpoint_locations(Vec3::ZERO, false).unwrap();
            assert_eq!(
                points.len(),
                expected.len(),
                "{} axle {i}",
                VEHICLES[variant]
            );
            for ((name, p), row) in points.iter().zip(&expected) {
                let v: Vec<f64> = row[4..].iter().map(|x| x.parse().unwrap()).collect();
                assert_eq!((*name, [p.x, p.y, p.z].as_slice()), (row[3], v.as_slice()));
                count += 1;
            }
        }
    }
    assert_eq!(count, text.lines().count());
}

#[test]
fn man_debug_logs_match_cpp() {
    let text = include_str!("models-man-debug-log.csv");
    let (mut worst, mut count) = ([0_f64; 2], 0);
    for (variant, axles) in [(0, 2), (2, 3), (6, 4)] {
        let class = VEHICLES[variant];
        let mut car = placed(class, axles);
        for id in 0..car.world.bodies().len() {
            let body = car.world.body_mut(id).unwrap();
            (body.velocity, body.angular_velocity) = (Vec3::ZERO, Vec3::ZERO);
        }
        // At assembly the joints close; the drop of the chassis opens those that hold it.
        for axle in &car.axles {
            for side in 0..2 {
                for v in axle.constraint_violations(&car.world, side).unwrap() {
                    let (gap, turn) = (v.violation.position, v.violation.rotation);
                    assert!(
                        gap < 1e-14 && turn < 1e-14,
                        "{class} {}: {gap} {turn}",
                        v.name
                    );
                }
            }
        }
        let chassis = car.world.body_mut(car.chassis).unwrap();
        chassis.position += Vec3::new(0.01, 0.02, -0.06);
        chassis.velocity = Vec3::new(0.1, 0.2, -0.4);
        chassis.angular_velocity = Vec3::new(0.05, -0.1, 0.02);
        let open = car.axles[0].constraint_violations(&car.world, 0).unwrap();
        let hinge = open.iter().find(|v| v.name == "Triangle revolute").unwrap();
        assert!((hinge.violation.position - 0.0041_f64.sqrt()).abs() < 1e-14);
        // DebugLog visits the axles 0 and 1 only and titles axle 1 "Rear"; the queries reach every axle.
        let expected: Vec<Vec<&str>> = text
            .lines()
            .map(|l| l.split(',').collect::<Vec<_>>())
            .filter(|r| r[0] == variant.to_string())
            .collect();
        assert_eq!(expected.len(), 8);
        for (row, r) in expected.iter().enumerate() {
            let (axle, side) = (row / 4, row / 2 % 2);
            assert_eq!(
                [r[2], r[3]],
                [["Front", "Rear"][axle], ["Left", "Right"][side]]
            );
            let log = car.axles[axle]
                .report_suspension_force(&car.world, side)
                .unwrap();
            let entry = &log[row % 2];
            assert_eq!((entry.name.as_str(), log.len()), (r[4], 2));
            for (k, (value, bound)) in [(entry.length, LENGTH), (entry.force, FORCE)]
                .into_iter()
                .enumerate()
            {
                let c: f64 = r[5 + k].parse().unwrap();
                let error = (value - c).abs() / c.abs().max(1.);
                worst[k] = worst[k].max(error);
                assert!(error < bound, "{class} row {row}: {value} against {c}");
                count += 1;
            }
        }
        for axle in &car.axles[2..] {
            for side in 0..2 {
                let log = axle.report_suspension_force(&car.world, side).unwrap();
                assert!(log.iter().all(|e| e.force.abs() > 1000.), "{class}");
            }
        }
    }
    assert_eq!(count, 2 * text.lines().count());
    eprintln!(
        "largest relative errors: length {:e}, force {:e}",
        worst[0], worst[1]
    );
}

#[test]
fn man_vehicles_refuse_bad_placement() {
    let spin = [0.; 8];
    for class in ["MAN_10t_Vehicle", "MAN_10t_Vehicle_8WD_Shafts"] {
        assert!(install(class, Frame::IDENTITY, 0., &spin).is_some());
        assert!(install(class, Frame::IDENTITY, f64::NAN, &spin).is_none());
        assert!(install(class, Frame::IDENTITY, 0., &spin[..6]).is_none());
        let mut bad = spin;
        bad[7] = f64::INFINITY;
        assert!(install(class, Frame::IDENTITY, 0., &bad).is_none());
    }
}
