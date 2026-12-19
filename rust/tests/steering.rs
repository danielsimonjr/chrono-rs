//! Rack steering actuation and front suspension tie-rod response.
use chrono_rs::{
    axle::ReducedSpec,
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state, RackSpec},
};
use std::f64::consts::FRAC_PI_2;

const HMMWV: &str = include_str!("../../data/vehicle/hmmwv/steering/HMMWV_RackPinion.json");
const CITYBUS: &str = include_str!("../../data/vehicle/citybus/steering/CityBus_RackPinion.json");
const FRONT: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json");

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}
fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-7, "{a:?} vs {b:?}");
}
fn scene() -> System {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1200., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    world
}

#[test]
fn rotated_rack_obeys_signed_pinion_travel_and_holds_under_load() {
    let dt = 0.125;
    for (text, radius, angle, mass) in [(HMMWV, 0.1, 50_f64, 9.072), (CITYBUS, -0.03, 15.5, 3.)] {
        let mut world = scene();
        world.body_mut(0).unwrap().orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        let mount = Frame::new(
            Vec3::new(1., 2., 3.),
            Quat::from_axis_angle(Vec3::X, FRAC_PI_2),
        );
        let rack = RackSpec::from_json(text)
            .unwrap()
            .install(&mut world, 0, mount)
            .unwrap();
        let origin = Vec3::new(-2., 1., 3.);
        let axis = Vec3::Z;
        let link = world.body(rack.link).unwrap();
        close(link.mass(), mass);
        near(link.position, origin);
        near(link.orientation.rotate(Vec3::Y), axis);
        assert!(matches!(world.joints[rack.guide], Joint::Prismatic { .. }));
        let mut previous = 0.;
        for command in [1., -1., 0.25, 0.] {
            let target = -radius * angle.to_radians() * command;
            assert!(set_steering(&mut world, rack.actuator, command));
            let pending = steering_state(&world, rack.actuator).unwrap();
            close(pending.input, command);
            close(pending.target, target);
            close(pending.displacement, previous);
            world.step(dt).unwrap();
            let actual = steering_state(&world, rack.actuator).unwrap();
            close(actual.displacement, target);
            close(actual.velocity, (target - previous) / dt);
            near(
                world.body(rack.link).unwrap().position,
                origin + target * axis,
            );
            close(
                world.drive_reaction(rack.actuator).unwrap(),
                mass * (target - previous) / (dt * dt),
            );
            // After settling, a constant target must balance the applied load.
            world.step(dt).unwrap();
            world.body_mut(rack.link).unwrap().apply_force(37. * axis);
            world.step(dt).unwrap();
            close(world.drive_reaction(rack.actuator).unwrap(), -37.);
            close(steering_state(&world, rack.actuator).unwrap().velocity, 0.);
            previous = target;
        }
    }
}

#[test]
fn moving_chassis_transports_offset_rack_with_zero_relative_speed() {
    let mut world = scene();
    let body = world.body_mut(0).unwrap();
    body.fixed = false;
    let origin = Vec3::new(5., -3., 1.);
    let velocity = Vec3::new(8., 5., 3.);
    let omega = Vec3::new(-1., 2., 4.);
    body.position = origin;
    body.velocity = velocity;
    body.angular_velocity = omega;
    body.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    let with_offset = HMMWV.replacen(" 0,", " 0.12,", 1);
    let spec = RackSpec::from_json(&with_offset).unwrap();
    let mount = Frame::new(
        Vec3::new(1., -2., 0.3),
        Quat::from_axis_angle(Vec3::X, FRAC_PI_2),
    );
    let rack = spec.install(&mut world, 0, mount).unwrap();
    let offset = Vec3::new(2., 1., 0.42);
    let link = world.body(rack.link).unwrap();
    near(link.position, origin + offset);
    near(link.velocity, velocity + omega.cross(offset));
    near(link.angular_velocity, omega);
    let state = steering_state(&world, rack.actuator).unwrap();
    close(state.displacement, 0.);
    close(state.velocity, 0.);
    close(state.target, 0.);
    close(state.input, 0.);
}

#[test]
fn invalid_mount_and_commands_leave_pending_actuation_replayable() {
    let mut world = scene();
    let spec = RackSpec::from_json(CITYBUS).unwrap();
    let initial = world.checkpoint().unwrap();
    for (id, mount) in [
        (usize::MAX, Frame::IDENTITY),
        (
            0,
            Frame {
                position: Vec3::ZERO,
                rotation: Quat::new(0., 0., 0., 0.),
            },
        ),
        (
            0,
            Frame {
                position: Vec3::new(0., f64::NAN, 0.),
                rotation: Quat::IDENTITY,
            },
        ),
    ] {
        assert!(spec.install(&mut world, id, mount).is_none());
        assert_eq!(world.checkpoint().unwrap(), initial);
    }
    let rack = spec.install(&mut world, 0, Frame::IDENTITY).unwrap();
    assert!(set_steering(&mut world, rack.actuator, -0.6));
    world.step(0.02).unwrap();
    assert!(set_steering(&mut world, rack.actuator, 0.3));
    let saved = world.checkpoint().unwrap();
    for invalid in [f64::NAN, f64::INFINITY, -1.001, 1.001] {
        assert!(!set_steering(&mut world, rack.actuator, invalid));
    }
    for invalid in [rack.guide, usize::MAX] {
        assert!(!set_steering(&mut world, invalid, 0.));
        assert!(steering_state(&world, invalid).is_none());
    }
    assert_eq!(world.checkpoint().unwrap(), saved);
    let mut copy = System::from_checkpoint(&saved).unwrap();
    for s in [&mut world, &mut copy] {
        let pending = steering_state(s, rack.actuator).unwrap();
        close(pending.input, 0.3);
        close(pending.displacement, -0.6 * 0.03 * 15.5_f64.to_radians());
        s.step(0.02).unwrap();
        close(
            steering_state(s, rack.actuator).unwrap().displacement,
            0.3 * 0.03 * 15.5_f64.to_radians(),
        );
    }
    assert_eq!(world.checkpoint().unwrap(), copy.checkpoint().unwrap());
}

#[test]
fn steering_ramp_turns_both_hmmwv_spindles_through_their_tie_rods() {
    let mut world = scene();
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let mount = Frame::new(Vec3::new(-0.250, 0., 0.054), Quat::IDENTITY);
    let rack = RackSpec::from_json(HMMWV)
        .unwrap()
        .install(&mut world, 0, mount)
        .unwrap();
    let axle = ReducedSpec::from_json(FRONT)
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
    for step in 1..=40 {
        let input = step as f64 * 0.0005;
        assert!(set_steering(&mut world, rack.actuator, input));
        links.step(&mut world, &mut train, 0.0001).unwrap();
        let state = steering_state(&world, rack.actuator).unwrap();
        close(state.displacement, -0.1 * 50_f64.to_radians() * input);
    }
    // Both tie rods act behind the steering axes. Moving the rack to
    // the right steers both wheels left, so both +Y axes tip toward -X.
    for i in 0..2 {
        let axis = world
            .body(axle.spindles[i])
            .unwrap()
            .orientation
            .rotate(Vec3::Y);
        assert!(axis.x < -0.001, "side {i} axis {axis:?}");
        let Joint::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length,
            ..
        } = world.joints[axle.rods[i][4]]
        else {
            panic!()
        };
        assert_eq!((a, b), (rack.link, axle.uprights[i]));
        let base = world.body(a).unwrap().point_to_world(local_a);
        let tip = world.body(b).unwrap().point_to_world(local_b);
        assert!(((tip - base).norm() - length).abs() < 1e-5);
    }
}
