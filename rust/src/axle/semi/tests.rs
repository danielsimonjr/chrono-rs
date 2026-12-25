use super::*;
use crate::{
    joints::{Joint, Rotation, Solver},
    physics::Body,
};

const GENERIC: &str =
    include_str!("../../../../data/vehicle/generic/suspension/SemiTrailingArm.json");
const BUS: &str =
    include_str!("../../../../data/vehicle/VW_microbus/json/van_SemiTrailingArm.json");

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    world.add_body(Body::new(100., Vec3::new(-2., 1., 3.)).unwrap());
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
}

#[test]
fn mirrored_pivots_define_inertia_axes_independently_of_wheel_alignment() {
    let (mut world, mut train, mut links) = setup();
    let mut spec = SemiSpec::from_json(GENERIC).unwrap();
    spec.toe = 0.03;
    spec.camber = -0.07;
    let base = world.body_mut(0).unwrap();
    base.orientation = Quat::from_axis_angle(Vec3::Y, 0.41);
    base.velocity = Vec3::new(2., 3., 4.);
    base.angular_velocity = Vec3::new(-2., 1., 3.);
    let offset = Vec3::new(-1., 0.15, 0.2);
    let spin = [-3., 5.];
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, offset, spin)
        .unwrap();
    let base = world.body(0).unwrap();
    let arm = spec.arm;
    assert_eq!(axle.track, 2.2);
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let point = |p| base.point_to_world(offset + mirror(p, side));
        let body = world.body(axle.arms[i]).unwrap();
        near(body.position, point(arm.com));
        near(
            body.velocity,
            base.point_velocity(offset + mirror(arm.com, side)),
        );
        near(body.angular_velocity, base.angular_velocity);
        near(body.inertia, arm.inertia);
        let x = (point(arm.outer) - point(arm.inner)).normalized();
        let z = (point(arm.outer) - point(arm.spindle))
            .cross(point(arm.inner) - point(arm.spindle))
            .normalized();
        near(body.direction_to_world(Vec3::X), x);
        near(body.direction_to_world(Vec3::Z), z);
        // ChJoint::REVOLUTE(chassis, arm): a ChLinkLockRevolute whose marker has Z along the pivot and Y normal to
        // the arm plane (ChSemiTrailingArm.cpp:142-151).
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation: Rotation::LockRevolute { marker_a, marker_b },
        } = world.joints[axle.hinges[i].unwrap()]
        else {
            panic!()
        };
        assert_eq!((a, b), (0, axle.arms[i]));
        assert_eq!(axle.bushings[i], None);
        let pivot = (point(arm.inner) + point(arm.outer)) * 0.5;
        near(base.point_to_world(local_a), pivot);
        near(body.point_to_world(local_b), pivot);
        near(base.direction_to_world(marker_a.rotate(Vec3::Z)), x);
        near(base.direction_to_world(marker_a.rotate(Vec3::Y)), z);
        near(marker_b.rotate(Vec3::Z), Vec3::X);
        let wheel = world.body(axle.spindles[i]).unwrap();
        let axis = (base.orientation
            * Quat::from_axis_angle(Vec3::Z, -side * spec.toe)
            * Quat::from_axis_angle(Vec3::X, -side * spec.camber))
        .rotate(Vec3::Y);
        near(wheel.position, point(spec.spindle.com));
        near(
            wheel.angular_velocity,
            base.angular_velocity + spin[i] * axis,
        );
        assert!(
            (train.shafts[axle.shafts[i]].speed + wheel.angular_velocity.dot(axis)).abs() < 1e-10
        );
        assert!(world.spring_state(axle.shocks[i]).unwrap().velocity.abs() < 1e-10);
    }
}

#[test]
fn tension_and_compression_drive_opposite_suspension_travel() {
    for (text, force) in [
        (GENERIC, -15400.),
        (
            BUS,
            55072.39256 * (0.41 - crate::math::hypot(0.3_f64, 0.08)),
        ),
    ] {
        let (mut world, mut train, mut links) = setup();
        world.body_mut(0).unwrap().fixed = true;
        let spec = SemiSpec::from_json(text).unwrap();
        let axle = spec
            .install(&mut world, &mut train, &mut links, 0, Vec3::ZERO, [0.; 2])
            .unwrap();
        for spring in axle.springs {
            assert!((world.spring_state(spring).unwrap().force - force).abs() < 1e-8);
        }
        let start = world.body(axle.spindles[0]).unwrap().position.z;
        for _ in 0..5 {
            links.step(&mut world, &mut train, 0.00001).unwrap();
        }
        let [left, right] = axle.spindles.map(|id| world.body(id).unwrap().position.z);
        assert!((left - right).abs() < 1e-8 && (left - start) * force < 0.);
        let snapshot = links.checkpoint(&world, &train).unwrap();
        let (mut restored, mut copy, mut shafts) = Couplings::restore(&snapshot).unwrap();
        links.step(&mut world, &mut train, 0.00001).unwrap();
        restored.step(&mut copy, &mut shafts, 0.00001).unwrap();
        assert_eq!(
            links.checkpoint(&world, &train).unwrap(),
            restored.checkpoint(&copy, &shafts).unwrap()
        );
    }
}

#[test]
fn collapsed_arm_and_invalid_second_spin_leave_assembly_unchanged() {
    let (mut world, mut train, mut links) = setup();
    let before = links.checkpoint(&world, &train).unwrap();
    let mut spec = SemiSpec::from_json(BUS).unwrap();
    assert!(spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [1., f64::NAN]
        )
        .is_none());
    spec.arm.spindle = spec.arm.outer;
    assert!(spec
        .install(&mut world, &mut train, &mut links, 0, Vec3::ZERO, [1., 2.])
        .is_none());
    assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
}
