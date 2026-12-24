use super::*;
use crate::{joints::Rotation, math::Quat};

const GENERIC: &str = include_str!("../../../data/vehicle/generic/antirollbar/AntirollBarRSD.json");
const VW: &str = include_str!("../../../data/vehicle/VW_microbus/json/van_AntirollBarRSD.json");
const POLARIS: &str = include_str!("../../../data/vehicle/Polaris/Polaris_Antirollbar.json");

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-9,
        "{actual:?} vs {expected:?}"
    );
}

fn scene() -> System {
    let mut world = System::new(Vec3::ZERO);
    // The closed forms need a converged joint solve.
    world.joint_solver = crate::joints::Solver::Psor;
    world.add_body(Body::new(1200., Vec3::ZERO).unwrap());
    for side in [1., -1.] {
        world.add_body(Body::new(2., Vec3::new(0.4, side * 0.7, -0.04)).unwrap());
    }
    world
}

#[test]
fn mounts_follow_the_moving_chassis_in_all_bundled_bars() {
    for (text, mass, length, width, height, k, c) in [
        (GENERIC, 1., 0.70, 0.4, -0.04, 10000., 100.),
        (VW, 10., 0.50, 0.4, -0.04, 100000., 200.),
        (
            POLARIS,
            4.140545088,
            0.42799,
            0.0233172,
            -0.16684,
            135.,
            13.5,
        ),
    ] {
        let spec = AntirollBarSpec::from_json(text).unwrap();
        assert_eq!((spec.stiffness, spec.damping), (k, c));
        let mut world = scene();
        let base = world.body_mut(0).unwrap();
        base.position = Vec3::new(2., 3., 4.);
        base.orientation = Quat::from_axis_angle(Vec3::new(1., -2., 3.), 1.2);
        base.velocity = Vec3::new(1., -4., 5.);
        base.angular_velocity = Vec3::new(2., 1., -2.);
        let location = Vec3::new(-0.4, 0.03, 0.2);
        let bar = spec.install(&mut world, 0, [1, 2], location).unwrap();
        let base = world.body(0).unwrap();
        let point = |x, y, z| base.point_to_world(location + Vec3::new(x, y, z));
        for (i, side) in [1., -1.].into_iter().enumerate() {
            let arm = world.body(bar.arms[i]).unwrap();
            let center = point(0., side * length / 2., 0.);
            assert_eq!(arm.mass(), mass);
            near(arm.inertia, spec.inertia);
            near(arm.position, center);
            near(arm.velocity, base.velocity_at(center));
            near(arm.angular_velocity, base.angular_velocity);
            let Joint::DistanceAt {
                a,
                b,
                local_a,
                local_b,
                length: rod,
                mode: Mode::Rod,
            } = world.joints[bar.droplinks[i]]
            else {
                panic!()
            };
            assert_eq!((a, b), (bar.arms[i], i + 1));
            near(arm.point_to_world(local_a), point(width, side * length, 0.));
            near(
                world.body(b).unwrap().point_to_world(local_b),
                point(width, side * length, height),
            );
            assert_eq!(rod, -height);
        }
        for (i, b_id, offset) in [(0, 0, length / 2.), (1, bar.arms[1], 0.)] {
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::Hinge { axis_a, .. },
            } = world.joints[bar.hinges[i]]
            else {
                panic!()
            };
            assert_eq!((a, b), (bar.arms[0], b_id));
            near(
                world.body(a).unwrap().direction_to_world(axis_a),
                base.direction_to_world(-Vec3::Y),
            );
            near(
                world.body(a).unwrap().point_to_world(local_a),
                point(0., offset, 0.),
            );
            near(
                world.body(b).unwrap().point_to_world(local_b),
                point(0., offset, 0.),
            );
        }
    }
}

#[test]
fn twisted_bar_applies_opposite_torques_through_the_vertical_droplinks() {
    let mut world = scene();
    world.body_mut(0).unwrap().fixed = true;
    let spec = AntirollBarSpec::from_json(GENERIC).unwrap();
    let bar = spec.install(&mut world, 0, [1, 2], Vec3::ZERO).unwrap();
    // Tilt just the left arm, keeping its rod vertical through the support COM.
    let angle: f64 = 0.02;
    let speed = 0.5;
    let axis = -Vec3::Y;
    let left = world.body_mut(bar.arms[0]).unwrap();
    left.orientation = Quat::from_axis_angle(axis, angle);
    left.angular_velocity = axis * speed;
    let support = world.body_mut(1).unwrap();
    support.position = Vec3::new(0.4 * angle.cos(), 0.7, 0.4 * angle.sin() - 0.04);
    support.velocity = Vec3::Z * (0.4 * angle.cos() * speed);
    let dt = 0.001;
    world.step(dt).unwrap();
    // Each support reflects mass m through a vertical velocity lever W cos(q).
    let impulse = (10000. * angle + 100. * speed) * dt;
    for (i, lever, initial, signed) in [
        (0, 0.4 * angle.cos(), speed, -impulse),
        (1, 0.4, 0., impulse),
    ] {
        let rate = initial + signed / (1. + 2. * lever * lever);
        near(
            world.body(bar.arms[i]).unwrap().angular_velocity,
            axis * rate,
        );
        near(
            world.body(i + 1).unwrap().velocity,
            Vec3::Z * (lever * rate),
        );
    }
}

#[test]
fn invalid_parameters_and_anchors_do_not_install_partial_components() {
    for bad in [
        GENERIC.replace("AntirollBarRSD", "Other"),
        GENERIC.replace("Antirollbar", "Axle"),
        GENERIC.replace("-0.04", "0"),
        GENERIC.replace("10000", "-1"),
        GENERIC.replace("[1, 1, 1]", "[1, 0, 1]"),
    ] {
        assert!(AntirollBarSpec::from_json(&bad).is_none());
    }
    let spec = AntirollBarSpec::from_json(GENERIC).unwrap();
    let mut world = scene();
    let before = world.checkpoint().unwrap();
    for (supports, location) in [
        ([1, 1], Vec3::ZERO),
        ([1, 0], Vec3::ZERO),
        ([1, 3], Vec3::ZERO),
        ([1, 2], Vec3::new(0., 0., f64::NAN)),
        // Large offsets can collapse the lever, pivot or droplink anchors.
        ([1, 2], Vec3::X * 1e20),
        ([1, 2], Vec3::Y * 1e20),
        ([1, 2], Vec3::Z * 1e20),
    ] {
        assert!(spec.install(&mut world, 0, supports, location).is_none());
        assert_eq!(world.checkpoint().unwrap(), before);
    }
    let reversed = AntirollBarSpec {
        width: -0.4,
        height: 0.04,
        ..spec
    };
    assert!(reversed
        .install(&mut world, 0, [1, 2], Vec3::ZERO)
        .is_some());
}
