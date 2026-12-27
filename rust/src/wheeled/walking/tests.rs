use super::{WalkingBeamSpec, WalkingBeamVehicle};
use crate::{
    chassis::ConnectorSpec,
    coupled::{Coupling, Couplings},
    joints::{Joint, Mode, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::{checkpoint::Train, Link},
    wheeled::{Axle, Steering, SuspensionSpec, WheelBrake},
};
use std::collections::BTreeMap;

macro_rules! file {
    ($name:literal) => {
        include_str!(concat!("../../../../data/vehicle/mtv/", $name, ".json"))
    };
}

const MTV: &str = file!("vehicle/MTV_Vehicle_WalkingBeam");
const REAR: [&str; 2] = [
    "mtv/suspension/MTV_SolidThreeLinkAxleF.json",
    "mtv/suspension/MTV_SolidThreeLinkAxleR.json",
];
// MTV_Solid3LinkAxle1.cpp and MTV_Solid3LinkAxle2.cpp scale the front
// spindle moments by 6.56. Both rear JSON files contain [0, 1.035, 0].
const INERTIA: Vec3 = Vec3::new(0.2700752, 0.4822912, 0.2700752);

fn files<'a>() -> BTreeMap<&'a str, &'a str> {
    macro_rules! parts {
        ($($name:literal),+ $(,)?) => {
            BTreeMap::from([$( (concat!("mtv/", $name, ".json"), file!($name)) ),+])
        };
    }
    parts!(
        "chassis/FMTV_Chassis",
        "chassis/MTV_RearChassis",
        "chassis/MTV_ChassisConnector",
        "chassis/MTV_Balancer",
        "suspension/FMTV_ToeBarLeafSpringAxle",
        "suspension/MTV_SolidThreeLinkAxleF",
        "suspension/MTV_SolidThreeLinkAxleR",
        "wheel/FMTV_Wheel",
        "brake/FMTV_BrakeShafts",
        "driveline/FMTV_Driveline4WD",
        "steering/FMTV_RotaryArm",
    )
}

fn spec() -> WalkingBeamSpec {
    WalkingBeamSpec::from_json_with_spindle_inertia(MTV, &files(), INERTIA).unwrap()
}

fn install(frame: Frame) -> (System, Train, Couplings, WalkingBeamVehicle) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let car = spec()
        .install(&mut world, &mut train, &mut links, frame, 3., &[4.; 6])
        .unwrap();
    (world, train, links, car)
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

#[test]
fn only_singular_rear_placeholders_accept_explicit_spindle_inertia() {
    let mut parts = files();
    assert!(WalkingBeamSpec::from_json(MTV, &parts).is_none());
    for bad in [Vec3::ZERO, Vec3::new(1., f64::INFINITY, 1.)] {
        assert!(WalkingBeamSpec::from_json_with_spindle_inertia(MTV, &parts, bad).is_none());
    }
    let corrected = spec();
    let SuspensionSpec::Leaf(front) = &corrected.vehicle.axles[0].suspension else {
        panic!()
    };
    near(front.spindle.inertia * 6.56, INERTIA);
    for axle in &corrected.vehicle.axles[1..] {
        let SuspensionSpec::Truck(truck) = &axle.suspension else {
            panic!()
        };
        assert_eq!(truck.spindle.inertia, INERTIA);
    }
    let fixed = REAR
        .map(|name| parts[name].replace("[ 0.0, 1.035, 0.0 ]", "[0.2700752,0.4822912,0.2700752]"));
    for (name, text) in REAR.into_iter().zip(&fixed) {
        parts.insert(name, text);
        assert!(WalkingBeamSpec::from_json_with_spindle_inertia(MTV, &parts, INERTIA).is_none());
    }
    assert!(WalkingBeamSpec::from_json(MTV, &parts).is_some());
}

#[test]
fn reference_frames_place_the_torsion_joint_balancer_and_all_three_axles() {
    let frame = Frame::new(
        Vec3::new(3., -1., 2.),
        Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.38),
    );
    let (world, _, _, car) = install(frame);
    let vehicle = &car.vehicle;
    let front = vehicle.chassis;
    let rear = car.rear.chassis;
    let body = |id| world.body(id).unwrap();
    let rot = |v| frame.rotation.rotate(v);
    let point = |x, y, z| frame.transform_point(Vec3::new(x, y, z));
    assert_eq!(vehicle.wheelbase, 4.1);
    assert_eq!(vehicle.steering_indices, [Some(0), None, None]);
    assert_eq!(vehicle.driven, [1, 2]);
    assert_eq!(vehicle.axles.len(), 3);
    for (chassis, center) in [
        (front, point(-0.6972, 0., 0.6672)),
        (rear, point(-3.4919, 0., 0.8404)),
    ] {
        // Off-diagonal inertia rotates each body's principal frame.
        let reference = chassis.reference_frame(&world).unwrap();
        near(reference.position, frame.position);
        near(reference.rotation.rotate(Vec3::X), rot(Vec3::X));
        near(body(chassis.body).position, center);
        near(body(chassis.body).velocity, rot(3. * Vec3::X));
    }
    let anchored = |id: usize, pair, p| {
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        } = world.joints[id]
        else {
            panic!("expected two anchors at joint {id}");
        };
        assert_eq!((a, b), pair);
        near(body(a).point_to_world(local_a), p);
        near(body(b).point_to_world(local_b), p);
        rotation
    };
    let hinge = |id, a, b, p, axis| {
        let (axis_a, axis_b) = match anchored(id, (a, b), p) {
            Rotation::Hinge { axis_a, axis_b } => (axis_a, axis_b),
            Rotation::LockRevolute { marker_a, marker_b } => {
                (marker_a.rotate(Vec3::Z), marker_b.rotate(Vec3::Z))
            }
            other => panic!("expected a hinge at joint {id}, found {other:?}"),
        };
        near(body(a).direction_to_world(axis_a), rot(axis));
        near(body(b).direction_to_world(axis_b), rot(axis));
    };
    hinge(
        car.rear.joint,
        front.body,
        rear.body,
        point(-1.85, 0., 0.45),
        Vec3::X,
    );
    let Steering::Rotary(arm) = vehicle.steering[0] else {
        panic!()
    };
    hinge(
        arm.hinge,
        front.body,
        arm.link,
        point(1., 0.708341392, 0.3),
        Vec3::Y,
    );
    let Axle::Leaf(leaf) = &vehicle.axles[0] else {
        panic!()
    };
    let toe = leaf.steering.unwrap();
    assert!(matches!(
        anchored(
            toe.draglink_ball,
            (toe.draglink, arm.link),
            point(1., 0.708, 0.1)
        ),
        Rotation::LockSpherical { .. }
    ));
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let beam = car.balancer.beams[i];
        let pivot = point(-4.1, side * 0.529, 0.26);
        near(body(beam).position, pivot);
        near(
            body(leaf.spindles[i]).position,
            point(0., side * 1.0025, 0.),
        );
        hinge(
            car.balancer.hinges.unwrap()[i],
            beam,
            rear.body,
            pivot,
            side * Vec3::Y,
        );
        let Joint::DistanceAt {
            a, b, length, mode, ..
        } = world.joints[car.balancer.limits.unwrap()[i]]
        else {
            panic!()
        };
        assert_eq!((a, b, mode), (beam, rear.body, Mode::MaxDistance));
        assert!((length - 1.4 * 0.07_f64.sin()).abs() < 1e-12);
    }
    for (index, x, pivot_x) in [(1, -3.4, -3.9), (2, -4.8, -4.3)] {
        let Axle::Truck(axle) = &vehicle.axles[index] else {
            panic!()
        };
        near(body(axle.tube).position, point(x, 0., 0.));
        hinge(
            axle.triangle_hinge,
            axle.triangle,
            rear.body,
            point(pivot_x, 0., 0.26),
            -Vec3::Y,
        );
        for (i, side) in [1., -1.].into_iter().enumerate() {
            let spindle = body(axle.spindles[i]);
            near(spindle.position, point(x, side * 1.035, 0.));
            near(spindle.inertia, INERTIA + Vec3::new(0.6, 0.63, 0.6));
            let pivot = point(pivot_x, side * 0.42, -0.09);
            let Rotation::Universal { axis_a, axis_b } =
                anchored(axle.universals[i], (axle.links[i], rear.body), pivot)
            else {
                panic!()
            };
            near(body(axle.links[i]).direction_to_world(axis_a), rot(Vec3::Y));
            near(
                body(rear.body).direction_to_world(axis_b),
                rot(Vec3::Z * (pivot_x - x).signum()),
            );
        }
    }
}

#[test]
fn longitudinal_links_allow_quarter_turns_in_either_direction() {
    for sign in [-1., 1.] {
        let yaw = Quat::from_axis_angle(Vec3::Z, sign * std::f64::consts::FRAC_PI_2);
        let (world, _, _, car) = install(Frame::new(Vec3::ZERO, yaw));
        for axle in &car.vehicle.axles[1..] {
            let Axle::Truck(rear) = axle else { panic!() };
            let spindle = world.body(rear.spindles[0]).unwrap();
            near(spindle.direction_to_world(Vec3::X), Vec3::Y * sign);
        }
    }
}

#[test]
fn beam_pitch_changes_only_the_same_side_springs_while_shocks_follow_rear_chassis() {
    let (mut world, _, _, car) = install(Frame::IDENTITY);
    let rear = car.rear.chassis.body;
    world
        .body_mut(car.balancer.beams[0])
        .unwrap()
        .angular_velocity
        .y = 0.2;
    world.body_mut(rear).unwrap().velocity.z = 0.3;
    for (index, rate) in [(1, -0.14), (2, 0.14)] {
        let Axle::Truck(axle) = &car.vehicle.axles[index] else {
            panic!()
        };
        // The two spring mounts lie 0.7 m ahead of and behind the pivot.
        for (side, expected) in [rate, 0.].into_iter().enumerate() {
            let spring = world.spring_state(axle.springs[side]).unwrap();
            assert!((spring.length - 0.3).abs() < 1e-10);
            assert!((spring.force - 0.6 * 24105.4).abs() < 1e-7);
            assert!((spring.velocity - expected).abs() < 1e-10);
            let shock = world.spring_state(axle.shocks[side]).unwrap();
            let length = crate::math::hypot(0.67_f64, 0.1);
            assert!((shock.length - length).abs() < 1e-10);
            assert!((shock.velocity - 0.3 * 0.67 / length).abs() < 1e-10);
        }
    }
    world.body_mut(rear).unwrap().angular_velocity = 2. * Vec3::X;
    let torsion = world.torsion(car.torsion).unwrap();
    let [(a, _, ta), (b, _, tb)] = torsion.loads(world.bodies()).unwrap();
    assert_eq!((a, b), (car.vehicle.chassis.body, rear));
    near(tb, -2. * 70.85 * Vec3::X);
    near(ta, -tb);
}

#[test]
fn brake_reactions_stay_on_their_chassis_and_gears_react_on_the_front() {
    let (mut world, mut train, mut links, car) = install(Frame::IDENTITY);
    let vehicle = &car.vehicle;
    let line = &vehicle.line;
    let front = vehicle.chassis.body;
    assert_eq!(line.gears.len(), 2);
    assert_eq!(line.differentials.len(), 3);
    for (index, &id) in line.differentials[1..].iter().enumerate() {
        let Some(([a, b, c], _)) = train.links[id].planetary_parts() else {
            panic!()
        };
        assert_eq!(a, line.carriers[index]);
        assert_eq!([b, c], vehicle.axles[index + 1].shafts());
    }
    assert!((train.shafts[line.drive].speed - 4. / 0.128).abs() < 1e-10);
    assert_eq!(vehicle.brakes.len(), 6);
    for (i, &brake) in vehicle.brakes.iter().enumerate() {
        let WheelBrake::Shaft(b) = brake else {
            panic!()
        };
        let Coupling::Rotation { shaft, body, axis } = links.links[b.coupling] else {
            panic!()
        };
        assert_eq!(shaft, b.shaft);
        assert_eq!(body, if i < 2 { front } else { car.rear.chassis.body });
        near(world.body(body).unwrap().direction_to_world(axis), -Vec3::Y);
        let Link::Clutch { a, b: axle, .. } = train.links[b.clutch] else {
            panic!()
        };
        assert_eq!(a, shaft);
        assert_eq!(axle, vehicle.axles[i / 2].shafts()[i % 2]);
        assert!(b.set(&mut train, 0.02));
    }
    train.shafts[line.drive].torque = 600.;
    links.step(&mut world, &mut train, 1e-4).unwrap();
    for &brake in &vehicle.brakes {
        let WheelBrake::Shaft(b) = brake else {
            panic!()
        };
        // Initial axle speeds are negative, so each slipping brake applies
        // +2% of its 7500 N m capacity to the axle.
        assert!((b.axle_torque(&train).unwrap() - 150.).abs() < 1e-6);
    }
    for &gear in &line.gears {
        let Coupling::Gearbox { body, .. } = links.links[gear] else {
            panic!()
        };
        assert_eq!(body, front);
        let (input, output, housing) = links.gearbox_reactions(gear).unwrap();
        assert!(output.abs() > 1.);
        assert!((input - output * 0.128).abs() < 1e-8);
        // The reaction is stored in the principal body frame. The chassis
        // has already rotated slightly during this step.
        let axes = vehicle.chassis.reference.rotation;
        near(housing, axes.rotate(Vec3::new(input, output, 0.)));
    }
}

#[test]
fn invalid_chassis_subchassis_and_steering_references_are_rejected() {
    let mut parts = files();
    for (from, to) in [
        (r#""Chassis Index": -1"#, r#""Chassis Index": 0"#),
        (r#""Chassis Index": 0"#, r#""Chassis Index": -1"#),
        (r#""Chassis Index":  0"#, r#""Chassis Index":  1"#),
        (r#""Subchassis Index": 0"#, r#""Subchassis Index": 1"#),
        (r#""Steering Index": 0"#, r#""Steering Index": 1"#),
        (
            r#""Steering Index": 0"#,
            r#""Steering Index": 0, "Subchassis Index": 0"#,
        ),
        ("[ 1, 2 ]", "[ 1, 1 ]"),
    ] {
        let bad = MTV.replacen(from, to, 1);
        assert_ne!(bad, MTV);
        assert!(
            WalkingBeamSpec::from_json_with_spindle_inertia(&bad, &parts, INERTIA).is_none(),
            "{from} -> {to}"
        );
    }
    parts.remove("mtv/chassis/MTV_Balancer.json");
    assert!(WalkingBeamSpec::from_json_with_spindle_inertia(MTV, &parts, INERTIA).is_none());
}

#[test]
fn malformed_layout_and_late_wheel_failure_preserve_an_existing_vehicle() {
    let (mut world, mut train, mut links, _) = install(Frame::IDENTITY);
    let before = links.checkpoint(&world, &train).unwrap();
    let valid = spec();
    let mut reject = |s: &WalkingBeamSpec, spin: &[f64]| {
        assert!(s
            .install(
                &mut world,
                &mut train,
                &mut links,
                Frame::IDENTITY,
                0.,
                spin
            )
            .is_none());
        assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
    };
    reject(&valid, &[0.; 4]);
    let mut bad = valid.clone();
    bad.vehicle.axles.pop();
    reject(&bad, &[0.; 4]);
    let mut bad = valid.clone();
    bad.vehicle.steering_indices[2] = Some(0);
    reject(&bad, &[0.; 6]);
    let mut bad = valid.clone();
    bad.connector = ConnectorSpec::Hitch;
    reject(&bad, &[0.; 6]);
    let mut bad = valid;
    bad.vehicle.axles[2].wheels[1].mass = 0.;
    reject(&bad, &[0.; 6]);
}
