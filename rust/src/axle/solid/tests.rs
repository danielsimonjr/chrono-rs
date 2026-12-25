use super::*;
use crate::{
    joints::{Rotation, Solver},
    math::Frame,
    physics::Body,
    steering::{set_steering, RackSpec},
};

const SOLID: &str = include_str!("../../../../data/vehicle/generic/suspension/SolidAxle.json");
const RACK: &str = include_str!("../../../../data/vehicle/generic/steering/RackPinion.json");

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut base = Body::new(1000., Vec3::ZERO).unwrap();
    base.fixed = true;
    world.add_body(base);
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

#[test]
fn malformed_parts_and_incomplete_solid_axles_are_rejected() {
    // SolidAxle::Create requires the Trackbar. Neither old CityBus file
    // defines it. The CityBus vehicle uses different, leaf-spring files.
    for incomplete in [
        include_str!("../../../../data/vehicle/citybus/suspension/CityBus_SolidAxleFront.json"),
        include_str!("../../../../data/vehicle/citybus/suspension/CityBus_SolidAxleRear.json"),
    ] {
        assert!(SolidSpec::from_json(incomplete).is_none());
    }
    for invalid in [
        SOLID.replace("SolidAxle", "RigidSuspension"),
        SOLID.replace("44.958", "0"),
        SOLID.replace("0.000142", "-1"),
        SOLID.replace("[-0.1, 0.610, -0.02]", "[-0.1,-0.610,0.02]"),
        SOLID.replace("[0.355, 0.5, 0.15]", "[-0.055, 0.475, 0.15]"),
        SOLID.replace("[0.005, 0.7, -0.05]", "[-0.015, 0.675, 0.075]"),
        SOLID.replace("[0, 0.425, -0.05]", "[0, 0.325, -0.05]"),
        SOLID.replace("[-0.075, 0.68, -0.065]", "[0,0,0]"),
        SOLID.replace(
            r#""Location Bell Crank":"#,
            r#""Bushing Data":{},"Location Bell Crank":"#,
        ),
    ] {
        assert_ne!(invalid, SOLID);
        assert!(SolidSpec::from_json(&invalid).is_none());
    }
}

#[test]
fn mirrored_link_frames_and_shared_steering_hardpoints() {
    let mut spec = SolidSpec::from_json(SOLID).unwrap();
    spec.camber = 0.02;
    spec.toe = -0.01;
    let (mut world, mut train, mut links) = setup();
    let base = world.body_mut(0).unwrap();
    base.fixed = false;
    base.position = Vec3::new(3., 5., 2.);
    base.velocity = Vec3::new(1., 2., 0.);
    base.angular_velocity = Vec3::new(0.4, -0.2, 0.5);
    base.orientation = Quat::from_axis_angle(Vec3::X, 0.3);
    let pos = Vec3::new(-1.25, 0., -0.21);
    let spin = [2., -4.];
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, pos, spin, None)
        .unwrap();
    assert_eq!(world.bodies().len(), 14);
    assert_eq!(world.joints.len(), 20);
    assert_eq!(axle.track, 1.82);
    let body = |id| world.body(id).unwrap();
    let point = |p| body(0).point_to_world(pos + p);
    let direction = |d| body(0).direction_to_world(d);
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let m = |p| mirror(p, side);
        for (j, (id, link, sign)) in [
            (axle.upper[i], spec.upper, 1.),
            (axle.lower[i], spec.lower, -1.),
        ]
        .into_iter()
        .enumerate()
        {
            let part = body(id);
            near(part.position, point(m(link.body.com)));
            near(part.velocity, body(0).velocity_at(part.position));
            let z = direction(m(link.chassis - link.axle)).normalized() * sign;
            near(part.direction_to_world(Vec3::Z), z);
            let Joint::Anchored {
                a,
                b,
                local_a,
                rotation: Rotation::Universal { axis_a, axis_b },
                ..
            } = world.joints[axle.universals[i][j]]
            else {
                panic!()
            };
            assert_eq!((a, b), (0, id));
            near(body(a).point_to_world(local_a), point(m(link.chassis)));
            near(direction(axis_a), part.direction_to_world(Vec3::X));
            near(axis_b, Vec3::Y);
            let Joint::Anchored {
                a,
                b,
                local_a,
                rotation: Rotation::LockSpherical { .. },
                ..
            } = world.joints[axle.balls[i][j]]
            else {
                panic!()
            };
            assert_eq!((a, b), (axle.tube, id));
            near(body(a).point_to_world(local_a), point(m(link.axle)));
        }
        let wheel = body(axle.spindles[i]);
        near(wheel.position, point(m(spec.spindle.com)));
        near(wheel.direction_to_world(Vec3::Y), direction(Vec3::Y));
        near(
            wheel.angular_velocity,
            body(0).angular_velocity + spin[i] * direction(Vec3::Y),
        );
        assert!(
            (train.shafts[axle.shafts[i]].speed + wheel.angular_velocity.dot(direction(Vec3::Y)))
                .abs()
                < 1e-9
        );
        let Joint::Anchored {
            rotation: Rotation::LockRevolute { marker_b, .. },
            ..
        } = world.joints[axle.hubs[i]]
        else {
            panic!()
        };
        near(marker_b.rotate(Vec3::Z), -Vec3::Y);
        let spring = world.spring_state(axle.springs[i]).unwrap();
        assert!(
            (spring.force - 267062. * (0.3948 - (spec.spring.chassis - spec.spring.axle).norm()))
                .abs()
                < 1e-7
        );
        assert!(world.spring_state(axle.shocks[i]).unwrap().velocity.abs() < 1e-10);
    }

    let Joint::Anchored {
        a,
        b,
        local_a,
        rotation: Rotation::LockRevolute { marker_a, .. },
        ..
    } = world.joints[axle.bell_hinge]
    else {
        panic!()
    };
    assert_eq!((a, b), (axle.bell_crank, axle.tube));
    near(body(a).point_to_world(local_a), point(spec.bell_axle));
    near(
        body(a).direction_to_world(marker_a.rotate(Vec3::Z)),
        Vec3::Z,
    );
    let Joint::Slide {
        a,
        b,
        local_b,
        axis_a,
        plane: true,
        axis_b: None,
        ..
    } = world.joints[axle.bell_plane]
    else {
        panic!()
    };
    assert_eq!((a, b), (axle.tierod, axle.bell_crank));
    near(body(b).point_to_world(local_b), point(spec.bell_tierod));
    near(axis_a, -Vec3::Y);
    let Joint::Anchored { a, b, .. } = world.joints[axle.draglink_ball] else {
        panic!()
    };
    assert_eq!((a, b), (axle.draglink, 0));
}

#[test]
fn rack_motion_reaches_both_knuckles_and_replays() {
    let (mut world, mut train, mut links) = setup();
    let rack = RackSpec::from_json(RACK)
        .unwrap()
        .install(
            &mut world,
            0,
            Frame::new(Vec3::new(1.1, 0., -0.4), Quat::IDENTITY),
        )
        .unwrap();
    // Remove spring preload to isolate the rack motion from bump steer.
    let mut spec = SolidSpec::from_json(SOLID).unwrap();
    spec.spring.law.rest_length = (spec.spring.chassis - spec.spring.axle).norm();
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::new(1.25, 0., -0.21),
            [0.; 2],
            Some(rack.link),
        )
        .unwrap();
    let Joint::Anchored { a, b, .. } = world.joints[axle.draglink_ball] else {
        panic!()
    };
    assert_eq!((a, b), (axle.draglink, rack.link));
    let saved = links.checkpoint(&world, &train).unwrap();
    let (mut copy, mut bodies, mut shafts) = Couplings::restore(&saved).unwrap();
    for i in 1..=12 {
        let input = f64::from(i) * 0.0005;
        assert!(set_steering(&mut world, rack.actuator, input));
        assert!(set_steering(&mut bodies, rack.actuator, input));
        links.step(&mut world, &mut train, 0.0001).unwrap();
        copy.step(&mut bodies, &mut shafts, 0.0001).unwrap();
    }
    assert_eq!(
        links.checkpoint(&world, &train).unwrap(),
        copy.checkpoint(&bodies, &shafts).unwrap()
    );
    let [left, right] = axle
        .knuckles
        .map(|id| world.body(id).unwrap().direction_to_world(Vec3::Y).x);
    assert!(
        left.abs() > 1e-5 && right.abs() > 1e-5 && left * right > 0.,
        "{left}, {right}"
    );
    let Joint::Slide {
        a,
        b,
        axis_a,
        local_a,
        local_b,
        ..
    } = world.joints[axle.bell_plane]
    else {
        panic!()
    };
    let rod = world.body(a).unwrap();
    let crank = world.body(b).unwrap();
    let delta = crank.point_to_world(local_b) - rod.point_to_world(local_a);
    assert!(delta.dot(rod.direction_to_world(axis_a)).abs() < 1e-7);
}

#[test]
fn failed_solid_install_preserves_existing_assembly() {
    let (mut world, mut train, mut links) = setup();
    let mut spec = SolidSpec::from_json(SOLID).unwrap();
    spec.install(
        &mut world,
        &mut train,
        &mut links,
        0,
        Vec3::ZERO,
        [0.; 2],
        None,
    )
    .unwrap();
    let saved = links.checkpoint(&world, &train).unwrap();
    for (spin, steering) in [([0.; 2], Some(9999)), ([f64::NAN, 0.], None)] {
        assert!(spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                0,
                Vec3::X,
                spin,
                steering
            )
            .is_none());
    }
    spec.bell_axle = spec.bell_tierod;
    assert!(spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::X,
            [0.; 2],
            None
        )
        .is_none());
    assert_eq!(links.checkpoint(&world, &train).unwrap(), saved);
}
