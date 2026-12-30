//! Full HMMWV double wishbones, including arm frames and tabulated springs.
use chrono_rs::{
    axle::{DoubleAxle, DoubleSpec},
    coupled::Couplings,
    joints::{Joint, Mode, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state, RackSpec},
};

const FRONT: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront.json");
const RACK: &str = include_str!("../../data/vehicle/hmmwv/steering/HMMWV_RackPinion.json");

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
}

fn scene() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1200., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    (world, Train::default(), Couplings::default())
}

#[test]
fn mirrored_arm_axes_and_pivots_follow_a_moving_chassis() {
    let (mut world, mut train, mut links) = scene();
    let spec = DoubleSpec::from_json(FRONT).unwrap();
    let origin = Vec3::new(5., -1., 2.);
    let rotation = Quat::from_axis_angle(Vec3::Z, 2.8) * Quat::from_axis_angle(Vec3::Y, 0.3);
    let velocity = Vec3::new(3., 1., 0.);
    let omega = Vec3::new(-1., 0.2, 2.);
    let base = world.body_mut(0).unwrap();
    base.fixed = false;
    base.position = origin;
    base.orientation = rotation;
    base.velocity = velocity;
    base.angular_velocity = omega;
    let offset = Vec3::new(1.4, -0.25, 0.2);
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            offset,
            [3., -2.],
            None,
        )
        .unwrap();
    close(axle.track, 1.82);
    let chassis = world.body(0).unwrap();
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let point = |p: Vec3| origin + rotation.rotate(offset + Vec3::new(p.x, side * p.y, p.z));
        let upright = world.body(axle.uprights[i]).unwrap();
        near(upright.position, point(spec.upright.com));
        for (j, (part, id)) in [(&spec.upper, axle.upper[i]), (&spec.lower, axle.lower[i])]
            .into_iter()
            .enumerate()
        {
            let arm = world.body(id).unwrap();
            let front = point(part.points.front);
            let back = point(part.points.back);
            let tip = point(part.points.upright);
            let pivot = (front + back) * 0.5;
            // ChDoubleWishbone uses the inboard pivot axis as X. The arm's
            // local Y points toward the projection of the outer joint.
            let x = (front - back).normalized();
            let reach = tip - pivot;
            let y = (reach - reach.dot(x) * x).normalized();
            near(arm.orientation.rotate(Vec3::X), x);
            near(arm.orientation.rotate(Vec3::Y), y);
            near(arm.orientation.rotate(Vec3::Z), x.cross(y));
            near(arm.position, point(part.com));
            near(arm.inertia, part.inertia);
            near(arm.angular_velocity, omega);
            near(arm.velocity, velocity + omega.cross(arm.position - origin));
            near(
                arm.velocity + arm.angular_velocity.cross(tip - arm.position),
                upright.velocity + upright.angular_velocity.cross(tip - upright.position),
            );
            // ChDoubleWishbone.cpp:219 and 241: ChJoint REVOLUTE, a ChLinkLockRevolute(chassis, arm) whose
            // marker Z is the pivot axis.
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::LockRevolute { marker_a, marker_b },
            } = world.joints[axle.hinges[i][j].unwrap()]
            else {
                panic!("missing arm pivot")
            };
            assert_eq!((a, b), (0, id));
            near(chassis.point_to_world(local_a), pivot);
            near(arm.point_to_world(local_b), pivot);
            near((rotation * marker_a).rotate(Vec3::Z), x);
            near((arm.orientation * marker_b).rotate(Vec3::Z), x);
            // ChDoubleWishbone.cpp:226 and 248: ChJoint SPHERICAL, a ChLinkLockSpherical(arm, upright) on
            // the chassis rotation.
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::LockSpherical { marker_b, .. },
            } = world.joints[axle.balls[i][j]]
            else {
                panic!("missing upright ball joint")
            };
            assert_eq!((a, b), (id, axle.uprights[i]));
            near(arm.point_to_world(local_a), tip);
            near(upright.point_to_world(local_b), tip);
            let marker = upright.orientation * marker_b;
            near(marker.rotate(Vec3::X), rotation.rotate(Vec3::X));
            near(marker.rotate(Vec3::Z), rotation.rotate(Vec3::Z));
        }
        close(world.spring_state(axle.springs[i]).unwrap().velocity, 0.);
        close(world.spring_state(axle.shocks[i]).unwrap().velocity, 0.);
    }
}

#[test]
fn separate_spring_and_damper_act_at_lower_arm_hardpoints() {
    let (mut world, mut train, mut links) = scene();
    let spec = DoubleSpec::from_json(FRONT).unwrap();
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None,
        )
        .unwrap();
    // Interpolate the supplied force table between 80 and 100 mm compression.
    let length = Vec3::new(-0.007, 0.033, -0.244).norm();
    let compression = 0.339 - length;
    let expected = 31840.681 + (52791.592 - 31840.681) * (compression - 0.08) / 0.02;
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let spring = world.spring_state(axle.springs[i]).unwrap();
        close(spring.length, length);
        close(spring.force, expected);
        let shock = world.spring_state(axle.shocks[i]).unwrap();
        let delta = Vec3::new(-0.007, side * 0.045, -0.370);
        close(shock.length, delta.norm());
        close(shock.force, 0.);
        // Only the lower arm moves. Its shock eye is offset from its COM.
        let arm = world.body_mut(axle.lower[i]).unwrap();
        arm.angular_velocity = Vec3::X;
        let lever = Vec3::new(0.097, side * 0.543, -0.047) - arm.position;
        let rate = Vec3::X.cross(lever).dot(delta.normalized());
        let moving = world.spring_state(axle.shocks[i]).unwrap();
        close(moving.velocity, rate);
        close(moving.force, -19015.5692 * rate);
    }
}

#[test]
fn invalid_mount_does_not_append_parts_or_force_laws() {
    let (mut world, mut train, mut links) = scene();
    let spec = DoubleSpec::from_json(FRONT).unwrap();
    spec.install(
        &mut world,
        &mut train,
        &mut links,
        0,
        Vec3::X,
        [0.; 2],
        None,
    )
    .unwrap();
    let saved = links.checkpoint(&world, &train).unwrap();
    let missing = world.bodies().len();
    for (mount, spin, steering) in [
        (Vec3::ZERO, [0.; 2], Some(missing)),
        (-Vec3::X, [1., f64::NAN], None),
        // A finite offset can collapse the arm hardpoints after translation.
        (Vec3::new(1e18, 1e18, 1e18), [0.; 2], None),
    ] {
        assert!(spec
            .install(&mut world, &mut train, &mut links, 0, mount, spin, steering)
            .is_none());
        assert_eq!(links.checkpoint(&world, &train).unwrap(), saved);
    }
}

#[test]
fn rack_turns_both_spindles_through_the_uprights() {
    let (mut world, mut train, mut links) = scene();
    world.joint_solver = Solver::BarzilaiBorwein;
    let mount = Frame::new(Vec3::new(-0.250, 0., 0.054), Quat::IDENTITY);
    let rack = RackSpec::from_json(RACK)
        .unwrap()
        .install(&mut world, 0, mount)
        .unwrap();
    let axle = DoubleSpec::from_json(FRONT)
        .unwrap()
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            Some(rack.link),
        )
        .unwrap();
    for step in 1..=12 {
        let command = step as f64 * 0.0005;
        assert!(set_steering(&mut world, rack.actuator, command));
        links.step(&mut world, &mut train, 0.00005).unwrap();
        let state = steering_state(&world, rack.actuator).unwrap();
        close(state.displacement, -0.1 * 50_f64.to_radians() * command);
    }
    for i in 0..2 {
        let axis = world
            .body(axle.spindles[i])
            .unwrap()
            .orientation
            .rotate(Vec3::Y);
        assert!(axis.x < -0.001, "side {i} spindle axis {axis:?}");
        let Joint::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length,
            mode: Mode::Rod,
        } = world.joints[axle.tierods[i].unwrap()]
        else {
            panic!("missing tie rod")
        };
        assert_eq!((a, b), (rack.link, axle.uprights[i]));
        let base = world.body(a).unwrap().point_to_world(local_a);
        let tip = world.body(b).unwrap().point_to_world(local_b);
        assert!(((tip - base).norm() - length).abs() < 1e-5);
        let shock = world.spring_state(axle.shocks[i]).unwrap();
        assert!(shock.velocity.abs() > 1e-6);
        close(shock.force, -19015.5692 * shock.velocity);
    }
}

const BUSHINGS: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json");
const MAP: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock.json");

fn rigid_tierods(world: &System, axle: &DoubleAxle) {
    assert_eq!(axle.tierods, [None; 2]);
    let rods = axle.links.as_ref().unwrap();
    for (i, rod) in rods.iter().enumerate() {
        let side = if i == 0 { 1. } else { -1. };
        let base = Vec3::new(-0.250, side * 0.448, 0.054);
        let tip = Vec3::new(-0.176, side * 0.821, -0.016);
        let body = world.body(rod.body).unwrap();
        close(body.mass(), 6.);
        near(body.inertia, Vec3::new(0.05, 0.05, 0.5));
        near(body.position, (base + tip) * 0.5);
        near(body.direction_to_world(Vec3::Z), (tip - base).normalized());

        assert_eq!(rod.bushings, None);
        let (universal, ball) = (rod.universal.unwrap(), rod.ball.unwrap());
        for (joint, support, point) in [(universal, 0, base), (ball, axle.uprights[i], tip)] {
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation,
            } = world.joints[joint]
            else {
                panic!("missing tie rod joint")
            };
            assert_eq!((a, b), (support, rod.body));
            let anchor = world.body(a).unwrap();
            near(anchor.point_to_world(local_a), point);
            near(body.point_to_world(local_b), point);
            if joint == universal {
                let Rotation::Universal { axis_a, axis_b } = rotation else {
                    panic!("expected universal at the chassis")
                };
                near(
                    anchor.direction_to_world(axis_a),
                    body.direction_to_world(Vec3::X),
                );
                near(axis_b, Vec3::Y);
            } else {
                // ChDoubleWishbone.cpp:271: ChJoint SPHERICAL, a ChLinkLockSpherical(upright, tierod) on the
                // chassis rotation.
                let Rotation::LockSpherical { marker_b, .. } = rotation else {
                    panic!("expected a lock spherical at the upright")
                };
                let chassis = world.body(0).unwrap().orientation;
                let marker = body.orientation * marker_b;
                near(marker.rotate(Vec3::X), chassis.rotate(Vec3::X));
                near(marker.rotate(Vec3::Z), chassis.rotate(Vec3::Z));
            }
        }
    }
}

fn replay(mut world: System, mut train: Train, mut links: Couplings) {
    world.joint_solver = Solver::BarzilaiBorwein;
    for _ in 0..10 {
        links.step(&mut world, &mut train, 1e-5).unwrap();
    }
    let saved = links.checkpoint(&world, &train).unwrap();
    let (mut copy, mut scene, mut shafts) = Couplings::restore(&saved).unwrap();
    for _ in 0..10 {
        links.step(&mut world, &mut train, 1e-5).unwrap();
        copy.step(&mut scene, &mut shafts, 1e-5).unwrap();
    }
    close(world.time(), 2e-4);
    assert_eq!(
        links.checkpoint(&world, &train).unwrap(),
        copy.checkpoint(&scene, &shafts).unwrap()
    );
}

#[test]
fn compliant_pivots_release_only_rotation_about_the_arm_axis() {
    let (mut world, mut train, mut links) = scene();
    let spec = DoubleSpec::from_json(BUSHINGS).unwrap();
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None,
        )
        .unwrap();
    rigid_tierods(&world, &axle);
    assert_eq!(axle.hinges, [[None; 2]; 2]);
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let mirror = |p: Vec3| Vec3::new(p.x, side * p.y, p.z);
        for (j, (part, id)) in [(&spec.upper, axle.upper[i]), (&spec.lower, axle.lower[i])]
            .into_iter()
            .enumerate()
        {
            let mount = world.bushing(axle.bushings[i][j].unwrap()).unwrap();
            let pivot = mirror(part.points.front + part.points.back) * 0.5;
            let axis = mirror(part.points.front - part.points.back).normalized();
            assert_eq!((mount.a, mount.b), (0, id));
            let frame = |id| {
                let body = world.body(id).unwrap();
                Frame::new(body.position, body.orientation)
            };
            let a = frame(mount.a) * mount.local_a;
            let b = frame(mount.b) * mount.local_b;
            near(a.position, pivot);
            near(b.position, pivot);
            // ChJoint::REVOLUTE places the free rotational DOF on local Z.
            near(a.rotation.rotate(Vec3::Z), axis);
            near(b.rotation.rotate(Vec3::Z), axis);
            for (matrix, diagonal) in [
                (&mount.stiffness, [7e7, 7e7, 7e7, 1e5, 1e5, 0.]),
                (&mount.damping, [35000., 35000., 35000., 500., 500., 0.]),
            ] {
                for (r, row) in matrix.iter().enumerate() {
                    for (c, &value) in row.iter().enumerate() {
                        close(value, if r == c { diagonal[r] } else { 0. });
                    }
                }
            }
        }
    }
    replay(world, train, links);
}

#[test]
fn mapped_shocks_interpolate_in_length_and_velocity() {
    let (mut world, mut train, mut links) = scene();
    let axle = DoubleSpec::from_json(MAP)
        .unwrap()
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None,
        )
        .unwrap();
    rigid_tierods(&world, &axle);
    assert_eq!(axle.bushings, [[None; 2]; 2]);
    assert!(axle.hinges.iter().flatten().all(Option::is_some));

    // Move the shock eye halfway between two deformation columns.
    // At half the first positive speed the four corners are 0, 0,
    // 20022.8 and 7486.67 N. Compression uses a different pair.
    let delta = Vec3::new(-0.007, 0.045, -0.370);
    let axis = delta.normalized();
    let length = (0.293624 + 0.324104) * 0.5;
    let id = axle.lower[0];
    let original = world.body(id).unwrap().position;
    world.body_mut(id).unwrap().position = original + axis * (length - delta.norm());
    for (speed, force) in [
        (0.333333 * 0.5, -(20022.8 + 7486.67) * 0.25),
        (-0.333333 * 0.5, (1965.51 + 4173.85) * 0.25),
    ] {
        world.body_mut(id).unwrap().velocity = axis * speed;
        let shock = world.spring_state(axle.shocks[0]).unwrap();
        close(shock.length, length);
        close(shock.velocity, speed);
        close(shock.force, force);
    }
    let arm = world.body_mut(id).unwrap();
    arm.position = original;
    arm.velocity = Vec3::ZERO;
    replay(world, train, links);
}
