use super::*;
use crate::{chassis::ChassisSpec, steering::RotarySpec};

const CHASSIS: &str = include_str!("../../../../data/vehicle/mtv/chassis/FMTV_Chassis.json");
const LEAF: &str =
    include_str!("../../../../data/vehicle/mtv/suspension/FMTV_ToeBarLeafSpringAxle.json");
const ARM: &str = include_str!("../../../../data/vehicle/mtv/steering/FMTV_RotaryArm.json");

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
}

#[test]
fn fmtv_front_uses_moving_reference_axes_and_chassis_local_anchors() {
    let mut world = System::new(Vec3::ZERO);
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    let pose = Frame::new(
        Vec3::new(-2., 3., 1.),
        Quat::from_axis_angle(Vec3::new(1., -3., 2.), 0.61),
    );
    let chassis = ChassisSpec::from_json(CHASSIS)
        .unwrap()
        .install(&mut world, pose, 3., false)
        .unwrap();
    assert_ne!(chassis.reference.rotation, Quat::IDENTITY);
    let omega = Vec3::new(0.2, -0.1, 0.3);
    world.body_mut(chassis.body).unwrap().angular_velocity = omega;
    let location = Vec3::new(0.44, -0.17, 0.15);
    let arm = RotarySpec::from_json(ARM)
        .unwrap()
        .install(
            &mut world,
            chassis.body,
            chassis.reference * Frame::new(location, Quat::IDENTITY),
        )
        .unwrap();
    let spec = LeafSpec::from_json(LEAF).unwrap();
    let spin = [2., -5.];
    let axle = spec
        .install_mounted(
            &mut world,
            &mut train,
            &mut couplings,
            chassis,
            location,
            spin,
            Some(arm.link),
            None,
        )
        .unwrap();
    let bar = axle.steering.unwrap();
    let body = |id| world.body(id).unwrap();
    let point = |p| pose.transform_point(location + p);
    let axis = pose.rotation.rotate(Vec3::Y);
    let Joint::RevolutePrismatic {
        a,
        b,
        local_b,
        hinge_b,
        ..
    } = world.joints[axle.guide]
    else {
        panic!()
    };
    assert_eq!((a, b), (axle.tube, chassis.body));
    near(body(a).position, point(Vec3::ZERO));
    near(body(b).point_to_world(local_b), point(Vec3::ZERO));
    near(
        body(b).direction_to_world(hinge_b),
        pose.rotation.rotate(Vec3::X),
    );
    let Joint::Anchored { a, b, local_b, .. } = world.joints[bar.draglink_ball] else {
        panic!()
    };
    assert_eq!((a, b), (bar.draglink, arm.link));
    near(
        body(b).point_to_world(local_b),
        point(Vec3::new(1., 0.708, 0.1)),
    );
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let spindle = body(axle.spindles[i]);
        near(spindle.position, point(Vec3::new(0., side * 1.0025, 0.)));
        near(
            spindle.velocity,
            body(chassis.body).velocity_at(spindle.position),
        );
        near(spindle.angular_velocity, omega + spin[i] * axis);
        near(
            body(bar.knuckles[i]).position,
            point(Vec3::new(0., side * 0.908, 0.)),
        );
        assert!((train.shafts[axle.shafts[i]].speed + spin[i] + omega.dot(axis)).abs() < 1e-10);
        let spring = world.spring_state(axle.springs[i]).unwrap();
        assert!((spring.length - 0.2).abs() < 1e-10);
        assert!(spring.velocity.abs() < 1e-10);
        assert!(world.spring_state(axle.shocks[i]).unwrap().velocity.abs() < 1e-10);
    }
    world.body_mut(chassis.body).unwrap().position += pose.rotation.rotate(0.02 * Vec3::Z);
    for id in axle.springs {
        assert!((world.spring_state(id).unwrap().length - 0.22).abs() < 1e-10);
    }
    let expected = Vec3::new(0.15, 0.179, 0.47).norm();
    for id in axle.shocks {
        assert!((world.spring_state(id).unwrap().length - expected).abs() < 1e-10);
    }
}
