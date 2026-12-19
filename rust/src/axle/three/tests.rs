use super::*;
use crate::{
    joints::{Rotation, Solver},
    physics::Body,
};

const GENERIC: &str = include_str!("../../../../data/vehicle/generic/suspension/ThreeLinkIRS.json");
const HMMWV: &str =
    include_str!("../../../../data/vehicle/hmmwv/suspension/HMMWV_ThreeLinkIRS.json");
const POLARIS: &str =
    include_str!("../../../../data/vehicle/Polaris/Polaris_Rear_TrailingArm.json");

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    world.add_body(Body::new(100., Vec3::new(1., 2., 3.)).unwrap());
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
}

#[test]
fn tilted_chassis_mirrors_points_and_axes_before_world_frame_construction() {
    let mut spec = ThreeLinkSpec::from_json(POLARIS).unwrap();
    spec.upper.axis = Vec3::new(1., 2., -0.1);
    spec.camber = 0.07;
    spec.toe = 0.03;
    let (mut world, mut train, mut links) = setup();
    let base = world.body_mut(0).unwrap();
    base.orientation = Quat::from_axis_angle(Vec3::X, 0.4);
    base.angular_velocity = Vec3::new(2., -1., 3.);
    base.velocity = Vec3::new(0., 4., 3.);
    let location = Vec3::new(-0.5, 0.1, 0.3);
    let spin = [1., -2.];
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, location, spin)
        .unwrap();
    let base = world.body(0).unwrap();
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let direction = |p| base.direction_to_world(mirror(p, side));
        let point = |p| base.point_to_world(location + mirror(p, side));
        let arm = world.body(axle.arms[i]).unwrap();
        near(arm.position, point(spec.arm.com));
        near(
            arm.velocity,
            base.point_velocity(location + mirror(spec.arm.com, side)),
        );
        near(arm.angular_velocity, base.angular_velocity);
        near(arm.inertia, spec.arm.inertia);
        let x = direction(spec.arm.chassis - spec.arm.spindle).normalized();
        near(arm.direction_to_world(Vec3::X), x);
        near(
            arm.direction_to_world(Vec3::Y),
            Vec3::Z.cross(x).normalized(),
        );
        let wheel = world.body(axle.spindles[i]).unwrap();
        near(wheel.position, point(spec.spindle.com));
        let axis = (base.orientation
            * Quat::from_axis_angle(Vec3::Z, -side * spec.toe)
            * Quat::from_axis_angle(Vec3::X, -side * spec.camber))
        .rotate(Vec3::Y);
        near(
            wheel.angular_velocity,
            base.angular_velocity + spin[i] * axis,
        );
        assert!(
            (train.shafts[axle.shafts[i]].speed + wheel.angular_velocity.dot(axis)).abs() < 1e-10
        );
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation: Rotation::Universal { axis_a, axis_b },
        } = world.joints[axle.universals[i][0]]
        else {
            panic!()
        };
        assert_eq!((a, b), (axle.upper[i], 0));
        let upper = world.body(a).unwrap();
        near(upper.point_to_world(local_a), point(spec.upper.chassis));
        near(base.point_to_world(local_b), point(spec.upper.chassis));
        let u = direction(spec.upper.axis).normalized();
        near(upper.direction_to_world(axis_a), u);
        near(
            base.direction_to_world(axis_b),
            (Vec3::Z - u * u.z).normalized(),
        );
        for id in [axle.shocks[i], axle.springs[i]] {
            let state = world.spring_state(id).unwrap();
            assert!(state.velocity.abs() < 1e-10);
            assert!((state.length - (spec.spring.chassis - spec.spring.arm).norm()).abs() < 1e-10);
        }
    }
}

#[test]
fn preload_moves_both_sides_and_replays() {
    let spec = ThreeLinkSpec::from_json(HMMWV).unwrap();
    let (mut world, mut train, mut links) = setup();
    world.body_mut(0).unwrap().fixed = true;
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, Vec3::ZERO, [0.; 2])
        .unwrap();
    let before = world.body(axle.spindles[0]).unwrap().position.z;
    assert!((world.spring_state(axle.springs[0]).unwrap().force - 3000.).abs() < 1e-8);
    links.step(&mut world, &mut train, 0.0001).unwrap();
    let snapshot = links.checkpoint(&world, &train).unwrap();
    let (mut restored, mut copy, mut shafts) = Couplings::restore(&snapshot).unwrap();
    for _ in 0..5 {
        links.step(&mut world, &mut train, 0.0001).unwrap();
        restored.step(&mut copy, &mut shafts, 0.0001).unwrap();
    }
    assert_eq!(
        links.checkpoint(&world, &train).unwrap(),
        restored.checkpoint(&copy, &shafts).unwrap()
    );
    let [left, right] = axle.spindles.map(|id| world.body(id).unwrap().position.z);
    assert!((left - right).abs() < 1e-8 && left < before);
}

#[test]
fn singular_right_universal_rolls_back_both_sides() {
    let mut spec = ThreeLinkSpec::from_json(GENERIC).unwrap();
    let (mut world, mut train, mut links) = setup();
    let rotation = Quat::from_axis_angle(Vec3::X, 0.41);
    world.body_mut(0).unwrap().orientation = rotation;
    spec.lower.axis = mirror(rotation.conjugate().rotate(Vec3::Z), -1.);
    assert!(spec.valid());
    let before = links.checkpoint(&world, &train).unwrap();
    assert!(spec
        .install(&mut world, &mut train, &mut links, 0, Vec3::ZERO, [0.; 2])
        .is_none());
    assert_eq!(before, links.checkpoint(&world, &train).unwrap());
}
