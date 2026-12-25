use super::*;
use crate::{
    joints::{Rotation, Solver},
    math::Quat,
    physics::Body,
};

const GENERIC: &str =
    include_str!("../../../../data/vehicle/generic/suspension/MacPhersonStrut.json");

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    world.add_body(Body::new(100., Vec3::new(1., 2., 3.)).unwrap());
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

#[test]
fn generic_strut_and_unsupported_variants() {
    let s = StrutSpec::from_json(GENERIC).unwrap();
    assert_eq!(s.strut.mass, 5.);
    assert_eq!(s.strut.inertia, Vec3::new(0.01, 0.01, 0.005));
    assert_eq!(s.lower.inertia, Vec3::new(0.0269, 0.06058, 0.03377));
    assert_eq!(s.spring.law.rest_length, 0.306);
    assert_eq!(s.shock.law.force(0.3, 1.), -22459.);
    for invalid in [
        GENERIC.replace("MacPhersonStrut", "DoubleWishbone"),
        GENERIC.replace("0.005]", "0.0]"),
        GENERIC.replacen('{', r#"{"Vehicle-Frame Inertia":true,"#, 1),
        GENERIC.replacen(
            r#""Inertia":"#,
            r#""Products of Inertia":[1,0,0],"Inertia":"#,
            1,
        ),
        GENERIC.replace("0.005]", r#"0.005],"Products of Inertia":[0,1,0]"#),
        GENERIC.replace("22459.000", "-1"),
        GENERIC.replace(
            r#""Location Chassis Front":"#,
            r#""Bushing Data":{}, "Location Chassis Front":"#,
        ),
        // A tie rod body needs a positive mass, radius and inertia, and complete bushing data.
        GENERIC.replace(
            "[-0.300, 0.520, -0.059]",
            r#"[0,0,0],"Mass":-1,"Radius":0.01,"Inertia":[1,1,1]"#,
        ),
        GENERIC.replace(
            "[-0.300, 0.520, -0.059]",
            r#"[0,0,0],"Mass":1,"Radius":0.01,"Inertia":[1,1,1],"Bushing Data":{}"#,
        ),
        // Bushing coefficients are not negative, and an unknown key is refused.
        GENERIC.replace(
            "[-0.300, 0.520, -0.059]",
            r#"[0,0,0],"Mass":1,"Radius":0.01,"Inertia":[1,1,1],"Bushing Data":{"Stiffness Linear":-1,"Damping Linear":1,"Stiffness Rotational":1,"Damping Rotational":1}"#,
        ),
        GENERIC.replace("[-0.300, 0.520, -0.059]", r#"[0,0,0],"Spare":1"#),
    ] {
        assert!(StrutSpec::from_json(&invalid).is_none(), "{invalid}");
    }
}

#[test]
fn mirrored_joint_frames_moving_chassis_and_steering_mount() {
    let mut s = StrutSpec::from_json(GENERIC).unwrap();
    s.toe = -0.025;
    s.camber = 0.04;
    s.shock.upright += Vec3::X * 0.1;
    let (mut world, mut train, mut links) = setup();
    let steering = world.add_body(Body::new(5., Vec3::ZERO).unwrap());
    let base = world.body_mut(0).unwrap();
    base.orientation = Quat::from_axis_angle(Vec3::X, 0.3);
    base.velocity = Vec3::new(3., -2., 4.);
    base.angular_velocity = Vec3::new(1., -3., 0.5);
    let offset = Vec3::new(-1.25, 0.1, -0.21);
    let spin = [2., -4.];
    let axle = s
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            offset,
            spin,
            Some(steering),
        )
        .unwrap();
    assert_eq!(axle.track, 2.1999993);
    let base = world.body(0).unwrap();
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let point = |p| base.point_to_world(offset + mirror(p, side));
        let top = point(s.spring.chassis);
        let tip = point(s.spring.upright);
        let back = point(s.lower.points.back);
        let z = (top - tip).normalized();
        let y = (tip - back).cross(top - back).normalized();
        let strut = world.body(axle.struts[i]).unwrap();
        near(strut.position, (top + tip) * 0.5);
        near(strut.velocity, base.velocity_at(strut.position));
        near(
            strut.direction_to_world(Vec3::Z),
            base.direction_to_world(Vec3::Z),
        );
        let Joint::Slide {
            a,
            b,
            axis_a,
            axis_b: Some(axis_b),
            plane: false,
            ..
        } = world.joints[axle.cylinders[i]]
        else {
            panic!()
        };
        // The second body of the ChLinkLock, the upright, carries the guide axis.
        assert_eq!((a, b), (axle.uprights[i], axle.struts[i]));
        near(world.body(a).unwrap().direction_to_world(axis_a), z);
        near(world.body(b).unwrap().direction_to_world(axis_b), z);
        let Joint::Anchored {
            a,
            b,
            local_a,
            rotation: Rotation::Universal { axis_a, axis_b },
            ..
        } = world.joints[axle.universals[i]]
        else {
            panic!()
        };
        assert_eq!((a, b), (0, axle.struts[i]));
        near(base.point_to_world(local_a), top);
        near(base.direction_to_world(axis_a), y.cross(z));
        near(strut.direction_to_world(axis_b), y);
        let Joint::DistanceAt { a, b, local_a, .. } = world.joints[axle.tierods[i].unwrap()] else {
            panic!()
        };
        assert_eq!((a, b), (steering, axle.uprights[i]));
        near(
            world.body(a).unwrap().point_to_world(local_a),
            point(s.tierod[0]),
        );
        let shock = world.spring_state(axle.shocks[i]).unwrap();
        assert!((shock.length - (s.shock.chassis - s.shock.upright).norm()).abs() < 1e-10);
        assert!(shock.velocity.abs() < 1e-10);
        let wheel = world.body(axle.spindles[i]).unwrap();
        let axis = (base.orientation
            * Quat::from_axis_angle(Vec3::Z, -side * s.toe)
            * Quat::from_axis_angle(Vec3::X, -side * s.camber))
        .rotate(Vec3::Y);
        near(
            wheel.angular_velocity,
            base.angular_velocity + spin[i] * axis,
        );
        assert!(
            (train.shafts[axle.shafts[i]].speed + wheel.angular_velocity.dot(axis)).abs() < 1e-9
        );
        // ChMacPhersonStrut.cpp:178: a ChLinkLockRevolute(spindle, upright) on spindleRot * X(-pi / 2).
        let Joint::Anchored {
            a,
            rotation: Rotation::LockRevolute { marker_a, .. },
            ..
        } = world.joints[axle.hubs[i]]
        else {
            panic!()
        };
        assert_eq!(a, axle.spindles[i]);
        near(marker_a.rotate(Vec3::Z), Vec3::Y);
    }
}

#[test]
fn initial_tension_shortens_both_struts_along_guides() {
    let s = StrutSpec::from_json(GENERIC).unwrap();
    let (mut world, mut train, mut links) = setup();
    world.body_mut(0).unwrap().fixed = true;
    let axle = s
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
    let initial = (s.spring.chassis - s.spring.upright).norm();
    assert!(
        (world.spring_state(axle.springs[0]).unwrap().force + 369149. * (initial - 0.306)).abs()
            < 1e-7
    );
    for _ in 0..10 {
        links.step(&mut world, &mut train, 0.00005).unwrap();
    }
    let [left, right] = axle
        .springs
        .map(|id| world.spring_state(id).unwrap().length);
    assert!((left - right).abs() < 1e-8 && left < initial);
    for i in 0..2 {
        let Joint::Slide {
            a,
            b,
            axis_a,
            local_a,
            local_b,
            ..
        } = world.joints[axle.cylinders[i]]
        else {
            panic!()
        };
        let guide = world.body(a).unwrap();
        let travel = world.body(b).unwrap().point_to_world(local_b) - guide.point_to_world(local_a);
        let axis = guide.direction_to_world(axis_a);
        assert!(travel.cross(axis).norm() < 1e-7);
        // The strut slides down the guide of the rising upright.
        assert!((travel.dot(axis) + (initial - left)).abs() < 1e-7);
        assert!(world.spring_state(axle.shocks[i]).unwrap().force > 0.);
    }
}

#[test]
fn singular_mount_and_bad_inputs_leave_all_systems_untouched() {
    let mut s = StrutSpec::from_json(GENERIC).unwrap();
    let (mut world, mut train, mut links) = setup();
    let before = links.checkpoint(&world, &train).unwrap();
    assert!(s
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            Some(1)
        )
        .is_none());
    assert!(s
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0., f64::NAN],
            None
        )
        .is_none());
    s.spring.upright = s.lower.points.back;
    assert!(!s.valid());
    assert!(s
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None
        )
        .is_none());
    assert_eq!(before, links.checkpoint(&world, &train).unwrap());
}
