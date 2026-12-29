//! FEDA_Vehicle and Generic_Vehicle ([chrono_rs::vehicle_models::feda::FedaVehicle] and
//! [chrono_rs::vehicle_models::generic::GenericVehicle]) against the compiled classes for 12 choices of their
//! constructor arguments: the part classes, the limits, every body after Initialize, the spindles and brakes, the
//! spring, shock and constraint values that DebugLog prints for a displaced chassis, the hardpoints, and the tires and
//! powertrains by type. Generator: src/tests/rust/models-two-axle.sh.
use chrono_rs::{
    composite::aggregate,
    coupled::Couplings,
    joints::{Joint, Rotation},
    json::Value,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    vehicle_models::{
        self,
        cars::{fit_tires, Car, CarSpec, LogSection},
        feda::FedaVehicle,
        generic::{
            powertrain_classes, tire_class, tire_json, GenericVehicle, SuspensionKind, TIEROD,
        },
        wrapper::{DriveKind, EngineKind, SteeringKind, TireKind, TransmissionKind},
        BrakeType,
    },
    wheel::{FialaTire, HandlingModel, RigidTire, WheelSpec},
    wheeled::WheelBrake,
};

/// Relative to max(1, |value|): lengths, speeds, masses and inertias of closed forms. Measured 1.7e-15.
const TOLERANCE: f64 = 1e-14;
/// Spring and shock forces relative to max(1 kN, |value|), and constraint violations in m and rad. Measured
/// 5.3e-14.
const FORCE: f64 = 5e-13;

const CSV: &str = include_str!("models-two-axle.csv");
const SPEED: f64 = 3.;

fn rows(variant: usize, kind: &str) -> Vec<Vec<&'static str>> {
    CSV.lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|f| f[0] == variant.to_string() && f[1] == kind)
        .map(|f| f[2..].to_vec())
        .collect()
}

fn numbers(fields: &[&str]) -> Vec<f64> {
    fields.iter().map(|x| x.parse().unwrap()).collect()
}

fn pose() -> Frame {
    Frame::new(
        Vec3::new(1.5, -0.7, 0.9),
        Quat::from_axis_angle(Vec3::Z, 0.4)
            * Quat::from_axis_angle(Vec3::Y, -0.05)
            * Quat::from_axis_angle(Vec3::X, 0.03),
    )
}

/// The value of `SuspensionTypeWV` with the code that the compiled reference wrote.
fn suspension(code: i64) -> SuspensionKind {
    match code {
        1 => SuspensionKind::DoubleWishbone,
        2 => SuspensionKind::DoubleWishboneReduced,
        3 => SuspensionKind::HendricksonPrimaxx,
        6 => SuspensionKind::MacPhersonStrut,
        7 => SuspensionKind::MultiLink,
        9 => SuspensionKind::RigidSuspension,
        8 => SuspensionKind::RigidPinned,
        11 => SuspensionKind::SolidAxle,
        _ => panic!("suspension {code}"),
    }
}

fn brake(code: i64) -> BrakeType {
    [BrakeType::Shafts, BrakeType::Simple][code as usize]
}

/// The vehicle of a row O, with the ride height of SetRideHeight when it was called.
fn spec(variant: usize) -> CarSpec {
    let o: Vec<i64> = rows(variant, "O")[0]
        .iter()
        .map(|x| x.parse().unwrap())
        .collect();
    if o[0] == 0 {
        let mut v = FedaVehicle::new(brake(o[1]), o[2] as i32, o[3] as i32);
        v.compiled_quirks = true;
        if o[4] != -9 {
            v.set_ride_height(o[4] as i32);
        }
        return v.spec().unwrap();
    }
    let steering = match o[3] {
        0 => SteeringKind::PitmanArm,
        2 => SteeringKind::RackPinion,
        x => panic!("steering {x}"),
    };
    let drive = match o[4] {
        0 => DriveKind::Fwd,
        1 => DriveKind::Rwd,
        2 => DriveKind::Awd,
        5 => DriveKind::Simple,
        x => panic!("driveline {x}"),
    };
    let mut v = GenericVehicle::new(
        suspension(o[1]),
        suspension(o[2]),
        steering,
        drive,
        brake(o[5]),
    );
    v.tierod_bodies = o[6] == 1;
    v.antiroll_bar = o[7] == 1;
    v.compiled_quirks = true;
    v.spec().unwrap()
}

struct Stand {
    world: System,
    train: Train,
    car: Car,
}

fn install(spec: &CarSpec, spin: [f64; 4]) -> Stand {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let car = spec
        .install((&mut world, &mut train, &mut links), pose(), SPEED, spin)
        .unwrap();
    Stand { world, train, car }
}

fn spin(variant: usize) -> [f64; 4] {
    if variant < 3 {
        [5., 6., 7., 8.]
    } else {
        [0.; 4]
    }
}

/// The largest error relative to max(`unit`, |expected|).
fn check(context: &str, ours: &[f64], expected: &[f64], unit: f64, tolerance: f64) -> f64 {
    assert_eq!(ours.len(), expected.len(), "{context}");
    let mut largest = 0_f64;
    for (i, (a, b)) in ours.iter().zip(expected).enumerate() {
        let error = (a - b).abs() / b.abs().max(unit);
        assert!(error <= tolerance, "{context} column {i}: {a} against {b}");
        largest = largest.max(error);
    }
    largest
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn part_classes_and_limits_match_cpp() {
    let mut largest = 0_f64;
    for variant in 0..12 {
        let spec = spec(variant);
        let manifest = Value::parse(spec.manifest()).unwrap();
        let file = |v: &Value, key: &str| v.get(key).unwrap().as_str().unwrap().to_owned();
        let steering = &manifest
            .get("Steering Subsystems")
            .unwrap()
            .as_array()
            .unwrap()[0];
        let mut ours = vec![
            file(manifest.get("Chassis").unwrap(), "Input File"),
            file(steering, "Input File"),
            file(manifest.get("Driveline").unwrap(), "Input File"),
        ];
        for axle in manifest.get("Axles").unwrap().as_array().unwrap() {
            for key in [
                "Suspension",
                "Left Wheel",
                "Right Wheel",
                "Left Brake",
                "Right Brake",
            ] {
                ours.push(file(axle, &format!("{key} Input File")));
            }
            ours.push(match axle.get("Antirollbar Input File") {
                Some(bar) => bar.as_str().unwrap().to_owned(),
                None => "none".to_owned(),
            });
        }
        assert_eq!(ours, rows(variant, "K")[0], "variant {variant}");
        for class in ours.iter().filter(|c| *c != "none") {
            assert!(spec.files().contains_key(class), "{class}");
        }

        let stand = install(&spec, [0.; 4]);
        let (car, world) = (&stand.car, &stand.world);
        assert_eq!(car.wheelbase, spec.wheelbase());
        assert_eq!(car.turning_radius, spec.min_turning_radius());
        assert_eq!(Some(car.steering_angle), spec.max_steering_angle());
        let mount = steering.get("Location").unwrap().as_array().unwrap();
        let link = world.body(car.steering.link()).unwrap().position;
        let mut ours = vec![
            spec.axle_count() as f64,
            spec.wheelbase(),
            spec.min_turning_radius(),
            spec.max_steering_angle().unwrap(),
        ];
        ours.extend(mount.iter().map(|x| x.as_f64().unwrap()));
        ours.extend(xyz(pose()
            .rotation
            .conjugate()
            .rotate(link - pose().position)));
        ours.extend(car.driven.iter().map(|&i| i as f64));
        let expected = numbers(&rows(variant, "Q")[0]);
        largest = largest.max(check("Q", &ours, &expected, 1., TOLERANCE));
    }
    eprintln!("limits: largest error {largest:.1e}");
}

#[test]
fn installed_vehicles_match_cpp() {
    let (mut largest, mut count) = (0_f64, 0);
    for variant in 0..12 {
        let spec = spec(variant);
        let Stand { world, train, car } = install(&spec, spin(variant));
        let chassis = world.body(car.chassis.body).unwrap();
        let expected = numbers(&rows(variant, "C")[0]);
        largest = largest.max(check("C", &xyz(chassis.velocity), &expected, 1., TOLERANCE));
        let expected = rows(variant, "B");
        assert_eq!(world.bodies().len(), expected.len(), "variant {variant}");
        // The port installs the parts in another order: each C++ body is the nearest one with its mass that is left.
        let mut left: Vec<_> = world.bodies().iter().collect();
        for (i, row) in expected.iter().enumerate() {
            let row = numbers(row);
            let place = Vec3::new(row[1], row[2], row[3]);
            let distance =
                |k: &usize| (left[*k].position - place).norm() + (left[*k].mass() - row[0]).abs();
            let nearest = (0..left.len()).min_by(|a, b| distance(a).total_cmp(&distance(b)));
            let body = left.swap_remove(nearest.unwrap());
            let j = aggregate(std::slice::from_ref(body)).unwrap().inertia;
            let mut ours = vec![body.mass()];
            ours.extend(xyz(body.position));
            ours.extend([j[0][0], j[1][1], j[2][2], j[0][1], j[0][2], j[1][2]]);
            ours.extend(xyz(body.angular_velocity));
            ours.extend(xyz(body.velocity));
            let context = format!("variant {variant} body {i}");
            largest = largest.max(check(&context, &ours, &row, 1., TOLERANCE));
            count += 1;
        }
        let mut left: Vec<_> = train.shafts.iter().collect();
        let expected = rows(variant, "D");
        assert_eq!(left.len(), expected.len(), "variant {variant}");
        for (i, row) in expected.iter().enumerate() {
            let row = numbers(row);
            let distance =
                |k: &usize| (left[*k].inertia - row[0]).abs() + (left[*k].speed - row[1]).abs();
            let nearest = (0..left.len()).min_by(|a, b| distance(a).total_cmp(&distance(b)));
            let shaft = left.swap_remove(nearest.unwrap());
            let context = format!("variant {variant} shaft {i}");
            largest = largest.max(check(
                &context,
                &[shaft.inertia, shaft.speed],
                &row,
                1.,
                TOLERANCE,
            ));
        }
        for row in rows(variant, "W") {
            let expected = numbers(&row);
            let (axle, side) = (expected[0] as usize, expected[1] as usize);
            let spindle = world.body(car.axles[axle].spindles()[side]).unwrap();
            // GetSpindleOmega is the speed of the axle shaft, which turns against the wheel.
            let omega = train.shafts[car.axles[axle].shafts()[side]].speed;
            let kind = match car.brakes[2 * axle + side] {
                WheelBrake::Hub(_) => "Simple",
                WheelBrake::Shaft(_) => "Shafts",
            };
            let family = if variant < 3 { "FEDA" } else { "Generic" };
            let text = &spec.files()[&format!("{family}_Brake{kind}")];
            let torque = Value::parse(text)
                .unwrap()
                .get("Maximum Torque")
                .unwrap()
                .as_f64()
                .unwrap();
            let mut ours = xyz(spindle.position).to_vec();
            ours.extend([omega, torque]);
            let context = format!("variant {variant} wheel {axle} {side}");
            largest = largest.max(check(&context, &ours, &expected[2..], 1., TOLERANCE));
        }
    }
    assert_eq!(count, CSV.lines().filter(|l| l.contains(",B,")).count());
    eprintln!("{count} bodies: largest error {largest:.1e}");
}

/// The displacement of the generator: the chassis body rolled by 0.02 rad at 0.3 rad/s, the other bodies at rest but for
/// the wheel speeds.
fn displace(stand: &mut Stand) {
    let id = stand.car.chassis.body;
    for i in 0..stand.world.bodies().len() {
        stand.world.body_mut(i).unwrap().velocity = Vec3::ZERO;
    }
    let chassis = stand.world.body_mut(id).unwrap();
    chassis.orientation = Quat::from_axis_angle(Vec3::X, 0.02) * chassis.orientation;
    chassis.angular_velocity = Vec3::new(0.3, 0., 0.);
}

fn norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

#[test]
fn debug_log_matches_cpp() {
    let (mut forces, mut violations) = ([0_f64; 2], [0_f64; 2]);
    let mut counts = [0; 3];
    for variant in 0..12 {
        let mut stand = install(&spec(variant), spin(variant));
        displace(&mut stand);
        let (car, world) = (&stand.car, &stand.world);
        let log = car.debug_log(world).unwrap();
        for row in rows(variant, "S") {
            let e = numbers(&row);
            let (axle, side) = (e[0] as usize, e[1] as usize);
            let spring = car.spring_query(world, axle, side).unwrap();
            let shock = car.shock_query(world, axle, side).unwrap();
            let context = format!("variant {variant} springs {axle} {side}");
            let ours = [
                spring.length,
                spring.deformation,
                shock.length,
                shock.velocity,
            ];
            let expected = [e[2], e[3], e[5], e[6]];
            forces[0] = forces[0].max(check(&context, &ours, &expected, 1., TOLERANCE));
            let ours = [spring.force, shock.force];
            forces[1] = forces[1].max(check(&context, &ours, &[e[4], e[7]], 1e3, FORCE));
            counts[0] += 1;
        }
        let printed = rows(variant, "F");
        if variant >= 3 {
            assert_eq!(log.forces.len(), printed.len(), "variant {variant}");
        }
        for ((axle, side, f), row) in log.forces.iter().zip(&printed) {
            let context = format!("variant {variant} force {}", f.name);
            assert_eq!(
                [&axle.to_string(), &side.to_string(), &f.name],
                [row[0], row[1], row[2]]
            );
            let e = numbers(&row[3..]);
            forces[0] = forces[0].max(check(&context, &[f.length], &e[..1], 1., TOLERANCE));
            forces[1] = forces[1].max(check(&context, &[f.force], &e[1..], 1e3, FORCE));
            counts[1] += 1;
        }
        for row in rows(variant, "V") {
            let section = match row[0].parse::<usize>().unwrap() {
                4 => LogSection::Steering,
                s => LogSection::Suspension {
                    axle: s / 2,
                    side: s % 2,
                },
            };
            let (name, c) = (row[1], numbers(&row[2..]));
            let context = format!("variant {variant} {section:?} {name}");
            let v = log
                .constraints
                .iter()
                .find(|(s, v)| *s == section && v.name == name)
                .unwrap_or_else(|| panic!("{context} is missing"));
            // The position rows, then the rotation rows that the log prints.
            let e = match name.rsplit([' ', '-']).next().unwrap() {
                "revolute" => [norm(&c[..3]), norm(&c[3..])],
                // The two rows of the idler: along the rod, and its slope to the pin.
                "spherical" if c.len() == 2 => [c[0].abs(), c[1].abs()],
                "spherical" => [norm(&c), 0.],
                "universal" | "Universal" => [norm(&c[..3]), c[3].abs()],
                "distance" | "plane" | "Actuator" => {
                    assert_eq!(c.len(), 1);
                    [c[0].abs(), 0.]
                }
                "cylindrical" | "Prismatic" => [norm(&c[..2]), norm(&c[2..])],
                kind => panic!("unknown joint {kind}"),
            };
            let ours = [v.1.violation.position, v.1.violation.rotation];
            counts[2] += 1;
            for i in 0..2 {
                violations[i] = violations[i].max((ours[i] - e[i]).abs());
            }
            check(&context, &ours, &e, 1., FORCE);
        }
        assert!(car.debug_log(&System::new(Vec3::ZERO)).is_none());
        assert!(car.spring_query(world, 2, 0).is_none() && car.shock_query(world, 0, 2).is_none());
    }
    let lines = |kind: &str| CSV.lines().filter(|l| l.contains(kind)).count();
    assert_eq!(counts, [lines(",S,"), lines(",F,"), lines(",V,")]);
    eprintln!(
        "{counts:?}: lengths {:.1e}, forces {:.1e}",
        forces[0], forces[1]
    );
    eprintln!("violations {:.1e} m, {:.1e}", violations[0], violations[1]);
}

#[test]
fn feda_hardpoints_match_cpp() {
    for variant in 0..3 {
        let points = FedaVehicle::default().hardpoint_locations().unwrap();
        let expected = rows(variant, "H");
        assert_eq!(expected.len(), 32);
        for (i, row) in expected.iter().enumerate() {
            let (name, p) = points[i / 16][i % 16];
            assert_eq!([&(i / 16).to_string(), name], [row[0], row[1]]);
            assert_eq!(xyz(p).to_vec(), numbers(&row[2..]), "{name}");
        }
    }
}

#[test]
fn ride_height_and_damper_mode_select_the_parts() {
    let pressure = |v: &FedaVehicle| {
        let spec = v.spec().unwrap();
        let text = &spec.files()["FEDA_DoubleWishboneFront"];
        let spring = Value::parse(text).unwrap().get("Spring").unwrap().clone();
        spring.get("Air Spring Pressure").unwrap().as_f64().unwrap()
    };
    let at = |h| pressure(&FedaVehicle::new(BrakeType::Simple, h, 2));
    assert!(at(0) < at(1) && at(1) < at(2));
    assert_eq!([at(-3), at(9)], [at(0), at(2)]);
    for fixed in [false, true] {
        let mut v = FedaVehicle::default();
        v.fixed = fixed;
        let mut world = System::new(Vec3::ZERO);
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let systems = (&mut world, &mut train, &mut links);
        let car = v.spec().unwrap().install(systems, pose(), 0., [0.; 4]);
        assert_eq!(world.body(car.unwrap().chassis.body).unwrap().fixed, fixed);
    }
    let mut v = FedaVehicle::default();
    assert_eq!([pressure(&v), f64::from(v.ride_height())], [at(1), 1.]);
    v.set_ride_height(7);
    assert_eq!([pressure(&v), f64::from(v.ride_height())], [at(2), 2.]);
    // The historical setter ran after the constructor had built the springs.
    v.compiled_quirks = true;
    assert_eq!([pressure(&v), f64::from(v.ride_height())], [at(1), 1.]);
    v.damper_mode = 1;
    assert!(v.spec().is_some() && v.hardpoint_locations().is_some());
    for mode in [i32::MIN, 0, 4] {
        v.damper_mode = mode;
        assert!(v.spec().is_none() && v.hardpoint_locations().is_none());
    }
}

#[test]
fn generic_constructor_rejects_what_the_class_cannot_build() {
    use SuspensionKind::*;
    let make = |front, steering, drive| {
        GenericVehicle::new(front, DoubleWishbone, steering, drive, BrakeType::Simple).spec()
    };
    let (rack, awd) = (SteeringKind::RackPinion, DriveKind::Awd);
    assert!(make(DoubleWishbone, rack, awd).is_some());
    for front in [RigidSuspension, RigidPinned] {
        assert!(make(front, rack, awd).is_none());
    }
    for steering in [SteeringKind::PitmanArmShafts, SteeringKind::RotaryArm] {
        assert!(make(DoubleWishbone, steering, awd).is_none());
    }
    for drive in [DriveKind::Awd6, DriveKind::Awd8, DriveKind::SimpleXwd] {
        assert!(make(DoubleWishbone, rack, drive).is_none());
    }
    // Reduced double wishbones have no tierod bodies.
    for reduced in [false, true] {
        let kind = if reduced {
            DoubleWishboneReduced
        } else {
            DoubleWishbone
        };
        let mut vehicle = GenericVehicle::new(kind, kind, rack, awd, BrakeType::Simple);
        vehicle.tierod_bodies = true;
        let spec = vehicle.spec().unwrap();
        for (class, text) in spec.files() {
            let plain = vehicle_models::json(class).unwrap();
            let bodies = !reduced && class.starts_with("Generic_DoubleWishbone");
            assert_eq!(*text != plain, bodies, "{class}");
        }
    }
    // The mass, radius and inertia of the tierod bodies.
    for row in rows(12, "R") {
        let (mass, radius, inertia) = TIEROD;
        let mut ours = vec![mass, radius];
        ours.extend(inertia);
        assert_eq!(ours, numbers(&row[1..]));
        // The description of the class with tierod bodies holds the same values.
        let kind = DoubleWishbone;
        let mut vehicle = GenericVehicle::new(kind, kind, rack, awd, BrakeType::Simple);
        vehicle.tierod_bodies = true;
        let class = ["Generic_DoubleWishboneFront", "Generic_DoubleWishboneRear"]
            [row[0].parse::<usize>().unwrap()];
        let text = vehicle.spec().unwrap().files()[class].clone();
        let tierod = Value::parse(&text).unwrap().get("Tierod").unwrap().clone();
        let number = |key: &str| tierod.get(key).unwrap().as_f64().unwrap();
        assert_eq!([number("Mass"), number("Radius")], [mass, radius]);
    }
}

/// Without the quirks every body starts with the velocity of the chassis and each wheel with its own spin; with them the
/// shafts of a driveline on one axle start at rest.
#[test]
fn the_default_start_moves_every_part() {
    let feda = FedaVehicle::default().spec().unwrap();
    let Stand { world, car, .. } = install(&feda, spin(0));
    let velocity = SPEED * pose().rotation.rotate(Vec3::X);
    assert_eq!(world.bodies().len(), rows(0, "B").len());
    for body in world.bodies() {
        assert!((body.velocity - velocity).norm() < 1e-14);
    }
    for (i, spin) in spin(0).into_iter().enumerate() {
        let spindle = world.body(car.axles[i / 2].spindles()[i % 2]).unwrap();
        assert!((spindle.angular_velocity.norm() - spin).abs() < 1e-14);
    }
    let kind = SuspensionKind::DoubleWishbone;
    let (rack, rear) = (SteeringKind::RackPinion, DriveKind::Rwd);
    let mut vehicle = GenericVehicle::new(kind, kind, rack, rear, BrakeType::Simple);
    for quirks in [false, true] {
        vehicle.compiled_quirks = quirks;
        let Stand { train, car, .. } = install(&vehicle.spec().unwrap(), [5.; 4]);
        let axles: Vec<usize> = car.axles.iter().flat_map(|a| a.shafts()).collect();
        for (id, shaft) in train.shafts.iter().enumerate() {
            let moves = axles.contains(&id) || !quirks;
            assert_eq!(shaft.speed != 0., moves, "shaft {id}");
        }
    }
}

/// The universal joints of Generic_MultiLink have unit axes at a right angle and start closed; with the quirks they keep
/// the rounded axes of the class (ChMultiLink.cpp:254-262 and 273-281) and start open, also in a powered vehicle.
#[test]
fn multi_link_joints_are_exact_or_compiled() {
    let (kind, rack) = (SuspensionKind::MultiLink, SteeringKind::RackPinion);
    let mut vehicle = GenericVehicle::new(kind, kind, rack, DriveKind::Awd, BrakeType::Simple);
    let powertrain = [
        "Generic_EngineShafts",
        "Generic_AutomaticTransmissionShafts",
    ];
    let texts = powertrain.map(|class| vehicle_models::json(class).unwrap());
    for quirks in [false, true] {
        vehicle.compiled_quirks = quirks;
        let spec = vehicle.spec().unwrap();
        let mut world = System::new(Vec3::ZERO);
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let systems = (&mut world, &mut train, &mut links);
        spec.install_powered([&texts[0], &texts[1]], systems, pose(), 0., [0.; 4])
            .unwrap();
        // A checkpoint keeps the kind of the joints and takes the same step.
        let mut copy = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        assert_eq!(copy.joints, world.joints);
        let mut stepped = world.clone();
        stepped.step(1e-3).unwrap();
        copy.step(1e-3).unwrap();
        assert_eq!(copy.checkpoint().unwrap(), stepped.checkpoint().unwrap());
        for world in [install(&spec, [0.; 4]).world, world] {
            let mut open: Vec<f64> = world
                .joints
                .iter()
                .filter(|j| match j {
                    Joint::Anchored { rotation, .. } => match rotation {
                        Rotation::Universal { .. } => !quirks,
                        Rotation::UniversalMarkers { .. } => quirks,
                        _ => false,
                    },
                    _ => false,
                })
                .map(|j| j.violation(world.bodies()).unwrap().rotation)
                .collect();
            open.sort_by(f64::total_cmp);
            assert_eq!(open.len(), 8);
            if quirks {
                assert!(
                    open[0] > 1e-8 && (1e-5..1e-3).contains(&open[7]),
                    "{open:?}"
                );
            } else {
                assert!(open[7] < 1e-15, "{open:?}");
            }
        }
    }
}

#[test]
fn rejected_installations_change_nothing() {
    let mut spec = GenericVehicle::new(
        SuspensionKind::MultiLink,
        SuspensionKind::SolidAxle,
        SteeringKind::RackPinion,
        DriveKind::Awd,
        BrakeType::Simple,
    );
    let good = spec.spec().unwrap();
    assert!(!good.is_fixed());
    spec.fixed = true;
    let fixed = spec.spec().unwrap();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let nan = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    let cases = [
        (&good, nan, 0., [0.; 4]),
        (&good, pose(), f64::NAN, [0.; 4]),
        (&good, pose(), 1e300, [0.; 4]),
        (&good, pose(), 0., [0., f64::INFINITY, 0., 0.]),
        (&fixed, pose(), 1., [0.; 4]),
    ];
    for (spec, frame, speed, spin) in cases {
        let systems = (&mut world, &mut train, &mut links);
        let car = spec.install(systems, frame, speed, spin);
        assert!(car.is_none(), "{frame:?} {speed} {spin:?}");
        assert_eq!(world.bodies().len() + train.shafts.len(), 0);
    }
    let systems = (&mut world, &mut train, &mut links);
    let car = fixed.install(systems, pose(), 0., [0.; 4]).unwrap();
    assert!(world.body(car.chassis.body).unwrap().fixed);
}

fn mesh(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

#[test]
fn tires_by_type_match_cpp() {
    let spec = spec(3);
    let mut largest = 0_f64;
    let types = [
        TireKind::Rigid,
        TireKind::RigidMesh,
        TireKind::Fiala,
        TireKind::Ancf,
        TireKind::Ancf4Lumped,
        TireKind::Reissner,
        TireKind::Pac02, // FEA, which TireKind leaves out
        TireKind::Pac89,
        TireKind::TMeasy,
        TireKind::Pac02,
        TireKind::TMsimple,
    ];
    let expected = rows(12, "T");
    assert_eq!(expected.len(), types.len());
    for (row, kind) in expected.iter().zip(types) {
        assert_eq!(tire_class(kind), row[1], "{kind:?}");
        let text = tire_json(kind).unwrap();
        let Stand { mut world, car, .. } = install(&spec, [0.; 4]);
        if kind == TireKind::RigidMesh {
            assert!(fit_tires(&mut world, &car.wheels, &text, |_| None).is_none());
            assert_eq!(world.tire_template(car.wheels[0]), Some(None));
        }
        fit_tires(&mut world, &car.wheels, &text, mesh).unwrap_or_else(|| panic!("{kind:?}"));
        if kind == TireKind::RigidMesh {
            // Generic_RigidTire.cpp:45.
            let contact = Value::parse(&text)
                .unwrap()
                .get("Contact Mesh")
                .unwrap()
                .clone();
            let sweep = contact.get("Sweep Sphere Radius").unwrap();
            assert_eq!(sweep.as_f64(), Some(0.005));
        }
        for i in 0..4 {
            let id = car.wheels[i];
            let body = world.body(car.axles[i / 2].spindles()[i % 2]).unwrap();
            // Every ChForceElementTire, ChFialaTire too, applies the force of its last Advance.
            let rigid = matches!(kind, TireKind::Rigid | TireKind::RigidMesh);
            assert_eq!(world.tire_force_lag(id), (!rigid).then_some(true));
            // Generic_Pac02Tire.tir was measured on the left, so that the right wheels mirror it.
            if let Some(HandlingModel::Pac02(tire)) = world.handling_model(id) {
                assert_eq!(tire.mirrored, i % 2 == 1);
            }
            if i > 0 {
                continue;
            }
            let mut ours = vec![body.mass()];
            ours.extend(xyz(body.inertia));
            let context = format!("{kind:?}");
            largest = largest.max(check(&context, &ours, &numbers(&row[2..]), 1., TOLERANCE));
        }
        // A wheel takes one tire, and a failure leaves the world as it was.
        let mass = world.body(car.axles[0].spindles()[0]).unwrap().mass();
        assert!(fit_tires(&mut world, &car.wheels, &text, mesh).is_none());
        assert_eq!(world.body(car.axles[0].spindles()[0]).unwrap().mass(), mass);
        assert!(fit_tires(&mut world, &[99; 4], &text, mesh).is_none());
        // ReadFileJSON (ChUtilsJSON.cpp:43) skips comments.
        let commented = format!("// a tire\n{}", text.replacen('{', "{ /* its data */", 1));
        let mut other = install(&spec, [0.; 4]).world;
        fit_tires(&mut other, &car.wheels, &commented, mesh).unwrap_or_else(|| panic!("{kind:?}"));
        for &id in &car.wheels {
            assert_eq!(other.handling_model(id), world.handling_model(id));
            assert_eq!(other.tire_template(id), world.tire_template(id));
        }
        for cut in ["/* open", "{ // no end"] {
            assert!(fit_tires(&mut other, &car.wheels, cut, mesh).is_none());
        }
    }
    eprintln!("tires: largest error {largest:.1e}");
}

#[test]
fn a_fitted_rim_is_the_wheel_with_that_tire() {
    let json = |class| vehicle_models::json(class).unwrap();
    let rim = WheelSpec::from_json(&json("Generic_Wheel")).unwrap();
    let (rigid, _) = RigidTire::from_json(&json("Generic_RigidTire"), |_| None).unwrap();
    let fiala = FialaTire::from_json(&json("Generic_FialaTire")).unwrap();
    let offset = 0.07;
    let bare = |wheels: bool| {
        let mut world = System::new(Vec3::ZERO);
        for i in 0..2 {
            let id = world.add_body(Body::new(10., f64::from(i) * 3. * Vec3::X).unwrap());
            if wheels {
                world.add_wheel(id, rim, offset, None).unwrap();
            }
        }
        world
    };
    let (mut fitted, mut mounted) = (bare(true), bare(false));
    fitted.fit_rigid(0, rigid.clone(), None).unwrap();
    fitted.fit_fiala(1, fiala.clone()).unwrap();
    mounted
        .add_rigid_wheel(0, rim, offset, rigid.clone(), None)
        .unwrap();
    mounted
        .add_wheel(1, rim, offset, Some(fiala.clone()))
        .unwrap();
    assert_eq!(fitted.checkpoint().unwrap(), mounted.checkpoint().unwrap());

    let mut world = bare(true);
    let before = world.checkpoint().unwrap();
    for damping in [-1., f64::NAN, f64::INFINITY] {
        let mut tire = fiala.clone();
        tire.damping = damping;
        assert!(world.fit_fiala(0, tire).is_none(), "{damping}");
    }
    let mut tire = rigid;
    tire.width = 0.;
    assert!(world.fit_rigid(0, tire, None).is_none());
    assert!(world.fit_fiala(2, fiala).is_none());
    assert_eq!(world.checkpoint().unwrap(), before);
}

#[test]
fn a_vehicle_with_a_powertrain_starts_as_the_bare_vehicle() {
    let texts = [
        "Generic_EngineShafts",
        "Generic_AutomaticTransmissionShafts",
    ]
    .map(|class| vehicle_models::json(class).unwrap());
    let mut vehicle = FedaVehicle::default();
    for quirks in [false, true] {
        vehicle.compiled_quirks = quirks;
        let spec = vehicle.spec().unwrap();
        let bare = install(&spec, spin(0));
        let mut world = System::new(Vec3::ZERO);
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let systems = (&mut world, &mut train, &mut links);
        let car = spec
            .install_powered([&texts[0], &texts[1]], systems, pose(), SPEED, spin(0))
            .unwrap();
        assert_eq!(world.bodies().len(), bare.world.bodies().len());
        for (id, (a, b)) in world.bodies().iter().zip(bare.world.bodies()).enumerate() {
            assert_eq!(a.velocity, b.velocity, "body {id}, {quirks}");
            assert_eq!(a.angular_velocity, b.angular_velocity, "body {id}");
        }
        let axles = [&car.car.front, &car.car.rear];
        let ids: Vec<usize> = axles.iter().flat_map(|a| a.shafts()).collect();
        assert_eq!(ids.len(), 4);
        for &id in &ids {
            assert_eq!(train.shafts[id].speed, bare.train.shafts[id].speed);
        }
        // The driveline too: installed_vehicles_match_cpp compares the bare one with C++.
        for (id, shaft) in train.shafts[..bare.train.shafts.len()].iter().enumerate() {
            assert!(shaft.speed != 0., "shaft {id}");
            assert_eq!(
                shaft.speed, bare.train.shafts[id].speed,
                "shaft {id}, {quirks}"
            );
        }
    }
}

#[test]
fn a_fixed_vehicle_with_a_powertrain_has_a_fixed_chassis() {
    let texts = [
        "Generic_EngineShafts",
        "Generic_AutomaticTransmissionShafts",
    ]
    .map(|class| vehicle_models::json(class).unwrap());
    for fixed in [false, true] {
        let mut vehicle = GenericVehicle::new(
            SuspensionKind::DoubleWishbone,
            SuspensionKind::DoubleWishbone,
            SteeringKind::RackPinion,
            DriveKind::Awd,
            BrakeType::Simple,
        );
        vehicle.fixed = fixed;
        let mut world = System::new(Vec3::ZERO);
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let systems = (&mut world, &mut train, &mut links);
        let car = vehicle
            .spec()
            .unwrap()
            .install_powered([&texts[0], &texts[1]], systems, pose(), 0., [0.; 4])
            .unwrap();
        assert_eq!(world.body(car.car.chassis.body).unwrap().fixed, fixed);
        let count = world.bodies().iter().filter(|b| b.fixed).count();
        assert_eq!(count, usize::from(fixed));
    }
}

#[test]
fn powertrains_by_type_match_cpp() {
    let engines = [
        EngineKind::Shafts,
        EngineKind::SimpleMap,
        EngineKind::Simple,
    ];
    let transmissions = [
        TransmissionKind::AutomaticShafts,
        TransmissionKind::AutomaticSimpleMap,
        TransmissionKind::AutomaticSimpleCvt,
        TransmissionKind::ManualShafts,
    ];
    let expected = rows(12, "P");
    assert_eq!(expected.len(), 12);
    let mut installed = 0;
    for row in &expected {
        let engine = engines[row[0].parse::<usize>().unwrap()];
        let transmission = transmissions[row[1].parse::<usize>().unwrap()];
        let classes = powertrain_classes(engine, transmission);
        assert_eq!(classes, [row[2], row[3]]);
        let texts = classes.map(|c| vehicle_models::json(c).unwrap());
        let texts = [texts[0].as_str(), texts[1].as_str()];
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let bare = install(&spec(3), [0.; 4]).train.shafts.len();
        let systems = (&mut world, &mut train, &mut links);
        let car = spec(3).install_powered(texts, systems, pose(), 0., [0.; 4]);
        let mut car = car.unwrap();
        let maps = classes[1].ends_with("SimpleMap");
        assert_eq!(
            car.simple_powertrain().is_some(),
            maps && engine != EngineKind::Shafts
        );
        assert_eq!(car.gear(&train), Some(1));
        assert_eq!(car.powertrain_output_torque(&train), Some(0.));
        let ours: Vec<f64> = train.shafts[bare..].iter().map(|s| s.inertia).collect();
        check(row[2], &ours, &numbers(&row[4..]), 1., TOLERANCE);
        let mut driver = chrono_rs::vehicle_core::DriverCommands::default();
        assert!(driver.set_throttle(0.5));
        train.shafts[car.car.line.drive].speed = 12.;
        car.synchronize(&mut world, &mut train, &driver).unwrap();
        if engine == EngineKind::Shafts && maps {
            // The engine receives the map's previous motorshaft speed.
            assert_eq!(train.shafts[bare].speed, 0.);
            car.synchronize(&mut world, &mut train, &driver).unwrap();
            assert_eq!(train.shafts[bare].speed, 12. / 0.1708);
            assert_eq!(car.powertrain_output_torque(&train), Some(0.));
        } else if engine != EngineKind::Shafts && !maps {
            assert_eq!(train.shafts[bare + 1].speed, 12.);
            // Synchronize reads engine torque before applying the current throttle.
            assert_eq!(train.shafts[bare].torque, 0.);
            car.synchronize(&mut world, &mut train, &driver).unwrap();
            // C++ Generic engines at rest, 50% throttle, no intervening physics update.
            let expected = if engine == EngineKind::Simple {
                165.
            } else {
                208.41666666666666
            };
            check(
                row[2],
                &[train.shafts[bare].torque],
                &[expected],
                1.,
                TOLERANCE,
            );
        }
        if (engine == EngineKind::Shafts) == maps {
            // Restart with a fixed chassis and prescribe a rolling driveshaft.
            let mut world = System::new(Vec3::ZERO);
            let (mut train, mut links) = (Train::default(), Couplings::default());
            let mut car = spec(3)
                .install_powered(
                    texts,
                    (&mut world, &mut train, &mut links),
                    pose(),
                    0.,
                    [0.; 4],
                )
                .unwrap();
            world.body_mut(car.car.chassis.body).unwrap().fixed = true;
            car.set_powertrain_lag(true);
            let rolling = rows(12, "L");
            let mut count = 0;
            for sample in rolling.iter().filter(|sample| sample[..2] == row[..2]) {
                count += 1;
                assert_eq!(sample[2], count.to_string());
                train.shafts[car.car.line.drive].speed = 12.;
                car.synchronize(&mut world, &mut train, &driver).unwrap();
                car.advance(&mut world, &mut train, &mut links, 0.001)
                    .unwrap();
                let motor = &train.shafts[bare];
                check(
                    row[2],
                    &[
                        motor.torque,
                        motor.speed,
                        car.powertrain_output_torque(&train).unwrap(),
                    ],
                    &numbers(&sample[3..]),
                    1.,
                    TOLERANCE,
                );
            }
            assert_eq!(count, 6);
        }
        installed += 1;
        // The two other kinds of vehicles have no step.
        for variant in [7, 8] {
            let systems = (&mut world, &mut train, &mut links);
            let other = spec(variant);
            assert!(other
                .install_powered(texts, systems, pose(), 0., [0.; 4])
                .is_none());
        }
    }
    assert_eq!(installed, 12);
    for classes in [
        [
            "Generic_EngineShafts",
            "Generic_AutomaticTransmissionSimpleMap",
        ],
        ["Generic_EngineSimple", "Generic_ManualTransmissionShafts"],
    ] {
        let texts = classes.map(|name| vehicle_models::json(name).unwrap());
        for pair in [[texts[0].as_str(), "{}"], ["{}", texts[1].as_str()]] {
            let mut world = System::new(Vec3::ZERO);
            let (mut train, mut links) = (Train::default(), Couplings::default());
            assert!(spec(3)
                .install_powered(
                    pair,
                    (&mut world, &mut train, &mut links),
                    pose(),
                    0.,
                    [0.; 4]
                )
                .is_none());
            assert!(world.bodies().is_empty() && train.shafts.is_empty() && links.links.is_empty());
        }
    }
}

#[test]
fn a_joint_of_the_steering_is_a_drive() {
    let Stand { world, car, .. } = install(&spec(3), [0.; 4]);
    assert!(matches!(
        world.joints[car.steering.actuator()],
        Joint::Drive(_)
    ));
}

#[test]
fn feda_reports_each_frequency_selective_shock() {
    for compiled in [false, true] {
        let mut vehicle = FedaVehicle::new(BrakeType::Simple, 1, 1);
        vehicle.compiled_quirks = compiled;
        let mut stand = install(&vehicle.spec().unwrap(), spin(0));
        for axle in 0..2 {
            for side in 0..2 {
                let id = stand.car.axles[axle].shock(side).unwrap();
                assert_eq!(stand.world.spring_states(id).unwrap(), &[0., 0.]);
                stand
                    .world
                    .set_spring_states(id, &[0.1, 100. + (2 * axle + side) as f64])
                    .unwrap();
            }
        }
        for axle in 0..2 {
            for side in 0..2 {
                let query = stand.car.shock_query(&stand.world, axle, side).unwrap();
                assert_eq!(query.force, -100. - (2 * axle + side) as f64);
            }
        }
    }
}

#[test]
fn setter_matches_direct_construction_on_both_feda_suspensions() {
    for damper in 1..=3 {
        let at = |height| FedaVehicle::new(BrakeType::Simple, height, damper);
        for height in [-4, 0, 1, 2, 9] {
            let mut vehicle = at(1);
            vehicle.set_ride_height(height);
            for archived in [false, true] {
                vehicle.compiled_quirks = archived;
                let expected = if archived { 1 } else { height.clamp(0, 2) };
                let direct = at(expected).spec().unwrap();
                let actual = vehicle.spec().unwrap();
                for axle in ["FEDA_DoubleWishboneFront", "FEDA_DoubleWishboneRear"] {
                    assert_eq!(actual.files()[axle], direct.files()[axle]);
                }
            }
        }
    }
}
