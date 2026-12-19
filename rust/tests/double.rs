//! Full HMMWV double wishbones, including arm frames and tabulated springs.
use chrono_rs::{
    axle::DoubleSpec,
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
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::Hinge { axis_a, axis_b },
            } = world.joints[axle.hinges[i][j]]
            else {
                panic!("missing arm pivot")
            };
            assert_eq!((a, b), (0, id));
            near(chassis.point_to_world(local_a), pivot);
            near(arm.point_to_world(local_b), pivot);
            near(rotation.rotate(axis_a), x);
            near(axis_b, Vec3::X);
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::Free,
            } = world.joints[axle.balls[i][j]]
            else {
                panic!("missing upright ball joint")
            };
            assert_eq!((a, b), (axle.uprights[i], id));
            near(upright.point_to_world(local_a), tip);
            near(arm.point_to_world(local_b), tip);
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
        } = world.joints[axle.tierods[i]]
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
