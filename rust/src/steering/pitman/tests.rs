//! Geometry and command checks for ChPitmanArm.
use super::PitmanSpec;
use crate::{
    joints::{Joint, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    steering::{set_steering, steering_state},
};
use std::f64::consts::PI;

const HMMWV: &str = include_str!("../../../../data/vehicle/hmmwv/steering/HMMWV_PitmanArm.json");

fn scene(fixed: bool) -> (System, Frame) {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1200., Vec3::new(2., -4., 1.)).unwrap();
    chassis.orientation = Quat::from_axis_angle(Vec3::Z, 0.7);
    chassis.fixed = fixed;
    world.add_body(chassis);
    let mount = Frame::new(
        Vec3::new(-0.5, 0.1, 0.3),
        Quat::from_axis_angle(Vec3::X, -0.45),
    );
    (world, mount)
}

fn near(a: Vec3, b: Vec3, tol: f64) {
    assert!((a - b).norm() < tol, "{a:?} vs {b:?}");
}

#[test]
fn moving_chassis_transports_both_centers_and_axes() {
    let (mut world, mount) = scene(false);
    let chassis = world.body_mut(0).unwrap();
    chassis.velocity = Vec3::new(3., 4., 1.);
    chassis.angular_velocity = Vec3::new(-1., 2., 3.);
    let frame = chassis.frame() * mount;
    let steering = PitmanSpec::from_json(HMMWV)
        .unwrap()
        .install(&mut world, 0, mount)
        .unwrap();
    let base = world.body(0).unwrap();
    for (id, com, mass, inertia) in [
        (
            steering.link,
            Vec3::new(0.129, 0., 0.),
            3.681,
            Vec3::new(0.252, 0.00233, 0.254),
        ),
        (
            steering.arm,
            Vec3::new(0.064, 0.249, 0.),
            1.605,
            Vec3::new(0.00638, 0.00756, 0.00150),
        ),
    ] {
        let body = world.body(id).unwrap();
        let point = frame.transform_point(com);
        near(body.position, point, 1e-12);
        near(
            body.velocity,
            base.velocity + base.angular_velocity.cross(point - base.position),
            1e-12,
        );
        near(body.angular_velocity, base.angular_velocity, 1e-12);
        near(
            body.direction_to_world(Vec3::X),
            frame.rotation.rotate(Vec3::X),
            1e-12,
        );
        near(
            body.direction_to_world(Vec3::Z),
            frame.rotation.rotate(Vec3::Z),
            1e-12,
        );
        near(body.inertia, inertia, 1e-12);
        assert_eq!(body.mass(), mass);
    }
    let state = steering_state(&world, steering.actuator).unwrap();
    assert_eq!(state.input, 0.);
    assert!(state.displacement.abs() < 1e-12 && state.velocity.abs() < 1e-12);
}

#[test]
fn rotated_parallelogram_closes_at_both_locks_and_during_reversal() {
    let (mut world, mount) = scene(true);
    world.joint_solver = Solver::BarzilaiBorwein;
    let frame = world.body(0).unwrap().frame() * mount;
    let steering = PitmanSpec::from_json(HMMWV)
        .unwrap()
        .install(&mut world, 0, mount)
        .unwrap();
    assert!(matches!(
        world.joints[steering.hinge],
        Joint::Anchored {
            rotation: Rotation::LockRevolute { .. },
            ..
        }
    ));
    assert!(matches!(
        world.joints[steering.universal],
        Joint::Anchored {
            rotation: Rotation::Universal { .. },
            ..
        }
    ));
    assert!(matches!(
        world.joints[steering.idler],
        Joint::RevoluteSpherical { .. }
    ));
    let pivot = frame.transform_point(0.249 * Vec3::Y);
    let idler = frame.transform_point(-0.325 * Vec3::Y);
    let axis = frame.rotation.rotate(Vec3::Z);
    let dt = 0.001;
    // The motor holds the setpoint plus its backward difference times the step (ChFunctionSetpoint).
    let mut before = None::<f64>;
    let mut held = 0.;
    for i in 1..=1200 {
        let input = (PI * i as f64 / 600.).sin();
        let target = -input * PI / 6.;
        assert!(set_steering(&mut world, steering.actuator, input));
        world.step(dt).unwrap();
        let state = steering_state(&world, steering.actuator).unwrap();
        let rate = before.map_or(0., |t| (target - t) / dt);
        // The residual of the last Update holds the previous target; the first step updates afresh.
        let half = 0.5 * (held - before.unwrap_or(target));
        let speed = (rate - 2. * (half.sin() / dt).clamp(-0.6, 0.6)) / half.cos();
        held += dt * speed;
        before = Some(target);
        let angle = held;
        assert_eq!(state.input, input);
        assert!((state.target - target).abs() < 1e-12);
        assert!((state.displacement - angle).abs() < 1e-7);
        assert!((state.velocity - speed).abs() < 1e-5);

        // The HMMWV's equal length arms form a parallelogram. In the
        // continuous solution both ends of the link trace the same arc.
        let arm = world.body(steering.arm).unwrap();
        let link = world.body(steering.link).unwrap();
        let radial = frame
            .rotation
            .rotate(Vec3::new(angle.cos(), angle.sin(), 0.));
        near(arm.direction_to_world(Vec3::X), radial, 1e-7);
        let joint = arm.point_to_world(0.065 * Vec3::X);
        let tip = link.point_to_world(-0.325 * Vec3::Y);
        // Velocity-level integration leaves a second-order position error.
        near(arm.point_to_world(-0.064 * Vec3::X), pivot, 1e-6);
        near(joint, link.point_to_world(0.249 * Vec3::Y), 1e-6);
        assert!(
            arm.direction_to_world(Vec3::Z)
                .dot(link.direction_to_world(Vec3::X))
                .abs()
                < 1e-7
        );
        near(joint - pivot, 0.129 * radial, 1e-6);
        near(tip - idler, 0.129 * radial, 2e-6);
        // Each step removes the length error of the last one and moves the tip along the tangent, so the rod is too long by
        // r (speed dt)^2 / 2. In step 2 the setpoint rate and the clamped correction add up to 3.94 rad/s: 1.0e-6 m.
        let rod = 0.129 * (1. + (speed * dt).powi(2)).sqrt();
        assert!(((tip - idler).norm() - rod).abs() < 1e-9);
        assert!((tip - idler).dot(axis).abs() < 1e-7);
    }
}

#[test]
fn invalid_mounts_and_commands_leave_existing_assembly_unchanged() {
    let (mut world, mount) = scene(true);
    let steering = PitmanSpec::from_json(HMMWV)
        .unwrap()
        .install(&mut world, 0, mount)
        .unwrap();
    assert!(set_steering(&mut world, steering.actuator, 0.1));
    let before = world.checkpoint().unwrap();
    for (id, frame) in [
        (usize::MAX, mount),
        // A finite mount may still collapse distinct idler endpoints to the
        // same world point. No partially installed bodies may remain.
        (0, Frame::new(Vec3::new(1e30, 1e30, 1e30), Quat::IDENTITY)),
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
                position: Vec3::new(f64::NAN, 0., 0.),
                ..mount
            },
        ),
    ] {
        assert!(PitmanSpec::from_json(HMMWV)
            .unwrap()
            .install(&mut world, id, frame)
            .is_none());
        assert_eq!(world.checkpoint().unwrap(), before);
    }
    for input in [f64::NAN, f64::INFINITY, -1.01, 1.01] {
        assert!(!set_steering(&mut world, steering.actuator, input));
    }
    for id in [
        steering.hinge,
        steering.universal,
        steering.idler,
        usize::MAX,
    ] {
        assert!(steering_state(&world, id).is_none());
        assert!(!set_steering(&mut world, id, 0.));
    }
    assert_eq!(world.checkpoint().unwrap(), before);
}

/// ChPitmanArm sets the moments and products of each body in the steering
/// frame (SetInertiaXX and SetInertiaXY). The link takes a principal frame that
/// reproduces the full tensor; the arm keeps the steering frame.
#[test]
fn link_products_of_inertia_give_the_full_tensor() {
    let products = r#""Products of Inertia": [0.0005, -0.0002, 0.0001]"#;
    let text = HMMWV.replacen(r#""Products of Inertia":      [0, 0, 0]"#, products, 1);
    let spec = PitmanSpec::from_json(&text).unwrap();
    assert_eq!(spec.link.products, Vec3::new(0.0005, -0.0002, 0.0001));
    assert_eq!(spec.arm.products, Vec3::ZERO);
    let (mut world, mount) = scene(true);
    let frame = world.body(0).unwrap().frame() * mount;
    let steering = spec.install(&mut world, 0, mount).unwrap();
    let link = world.body(steering.link).unwrap();
    near(
        link.position,
        frame.transform_point(Vec3::new(0.129, 0., 0.)),
        1e-12,
    );
    let (d, p) = (Vec3::new(0.252, 0.00233, 0.254), spec.link.products);
    let tensor = [[d.x, p.x, p.y], [p.x, d.y, p.z], [p.y, p.z, d.z]];
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    for (i, &u) in axes.iter().enumerate() {
        for (j, &v) in axes.iter().enumerate() {
            // u' T v in the steering frame equals the body tensor in world axes.
            let (wu, wv) = (frame.rotation.rotate(u), frame.rotation.rotate(v));
            let world_value: f64 = axes
                .iter()
                .zip([link.inertia.x, link.inertia.y, link.inertia.z])
                .map(|(&e, m)| {
                    let e = link.direction_to_world(e);
                    m * e.dot(wu) * e.dot(wv)
                })
                .sum();
            assert!((world_value - tensor[i][j]).abs() < 1e-15, "{i}{j}");
        }
    }
    // The arm keeps the steering frame, in which Chrono writes its hinge rows.
    let arm = world.body(steering.arm).unwrap();
    near(
        arm.direction_to_world(Vec3::X),
        frame.rotation.rotate(Vec3::X),
        1e-12,
    );
}

#[test]
fn rejects_indefinite_products_of_either_body() {
    let first = r#""Products of Inertia":      [0, 0, 0]"#;
    // Ixz above the geometric mean of Ixx and Izz: not positive definite.
    let bad = r#""Products of Inertia": [0, 0.3, 0]"#;
    let link = HMMWV.replacen(first, bad, 1);
    let last = HMMWV.rfind(first).unwrap();
    let arm = [&HMMWV[..last], bad, &HMMWV[last + first.len()..]].concat();
    assert_ne!(link, arm);
    for invalid in [link, arm] {
        assert!(PitmanSpec::from_json(&invalid).is_none(), "{invalid}");
    }
    // The arm may have products, as the link.
    let small = HMMWV.replace(first, r#""Products of Inertia": [0, 0.0001, 0]"#);
    let spec = PitmanSpec::from_json(&small).unwrap();
    assert_eq!(spec.arm.products, Vec3::new(0., 0.0001, 0.));
}
