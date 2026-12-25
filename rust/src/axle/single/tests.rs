use super::*;
use crate::{
    joints::{Joint, Rotation, Solver},
    math::Frame,
    physics::Body,
    steering::{set_steering, RackSpec},
};

const FRONT: &str =
    include_str!("../../../../data/vehicle/gator/json/Gator_SingleWishboneFront.json");
const RACK: &str = include_str!("../../../../data/vehicle/gator/json/Gator_RackPinion.json");
const OFFSET: Vec3 = Vec3::new(0.97, 0., 0.);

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
fn moving_mount_mirrors_arms_but_both_kingpins_point_up() {
    let text = FRONT
        .replace(r#""Toe Angle (deg)": 0"#, r#""Toe Angle (deg)": 2"#)
        .replace(r#""Camber Angle (deg)": 0"#, r#""Camber Angle (deg)": -3"#);
    let spec = SingleSpec::from_json(&text).unwrap();
    assert_eq!(spec.toe, 2_f64.to_radians());
    assert_eq!(spec.camber, (-3_f64).to_radians());
    let (mut world, mut train, mut links) = setup();
    let chassis = world.body_mut(0).unwrap();
    chassis.velocity = Vec3::new(1., 2., -3.);
    chassis.orientation = Quat::from_axis_angle(Vec3::X, 0.4);
    chassis.angular_velocity = Vec3::new(0., 0.5, 2.);
    let spin = [2., -4.];
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, OFFSET, spin, None)
        .unwrap();
    assert_eq!(axle.track, 1.12);
    let base = world.body(0).unwrap();
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let arm = world.body(axle.arms[i]).unwrap();
        let upright = world.body(axle.uprights[i]).unwrap();
        let spindle = world.body(axle.spindles[i]).unwrap();
        let pivot = base.point_to_world(OFFSET + Vec3::new(0., side * 0.06, 0.));
        let kingpin = base.point_to_world(OFFSET + Vec3::new(0., side * 0.48, -0.02));
        near(arm.inertia, Vec3::new(0.03, 0.03, 0.06276));
        near(
            arm.direction_to_world(Vec3::Y),
            (kingpin - pivot).normalized(),
        );
        near(arm.velocity, base.velocity_at(arm.position));
        near(arm.angular_velocity, base.angular_velocity);
        // ChJoint::REVOLUTE: ChLinkLockRevolute markers with Z along chassis X at the pivot (chassisRot *
        // QuatFromAngleY(pi/2)) and the chassis axes at the kingpin (ChSingleWishbone.cpp:166-176).
        assert_eq!(axle.bushings[i], None);
        for (joint, ids, anchor, axis) in [
            (axle.hinges[i].unwrap(), (0, axle.arms[i]), pivot, Vec3::X),
            (
                axle.kingpins[i],
                (axle.arms[i], axle.uprights[i]),
                kingpin,
                Vec3::Z,
            ),
        ] {
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::LockRevolute { marker_a, marker_b },
            } = world.joints[joint]
            else {
                panic!()
            };
            assert_eq!((a, b), ids);
            near(world.body(a).unwrap().point_to_world(local_a), anchor);
            near(world.body(b).unwrap().point_to_world(local_b), anchor);
            for (body, marker) in [(a, marker_a), (b, marker_b)] {
                near(
                    world
                        .body(body)
                        .unwrap()
                        .direction_to_world(marker.rotate(Vec3::Z)),
                    base.direction_to_world(axis),
                );
            }
        }
        let axis = (base.orientation
            * Quat::from_axis_angle(Vec3::Z, -side * spec.toe)
            * Quat::from_axis_angle(Vec3::X, -side * spec.camber))
        .rotate(Vec3::Y);
        near(upright.velocity, base.velocity_at(upright.position));
        near(
            spindle.angular_velocity,
            base.angular_velocity + spin[i] * axis,
        );
        assert!(
            (train.shafts[axle.shafts[i]].speed + spindle.angular_velocity.dot(axis)).abs() < 1e-9
        );
        assert!(matches!(
            world.joints[axle.tierods[i].unwrap()],
            Joint::DistanceAt { a: 0, .. }
        ));
        let shock = world.spring_state(axle.shocks[i]).unwrap();
        assert!(shock.velocity.abs() < 1e-10);
        let length = crate::math::hypot(0.11_f64, 0.355);
        assert!((shock.length - length).abs() < 1e-10);
        assert!((shock.force - 300000. * (0.3717 - length)).abs() < 1e-7);
    }
}

#[test]
fn gator_rack_turns_both_uprights_through_the_tie_rods() {
    let (mut world, mut train, mut links) = setup();
    world.body_mut(0).unwrap().fixed = true;
    let mount = Frame::new(Vec3::new(0.92, 0., 0.08), Quat::IDENTITY);
    let rack = RackSpec::from_json(RACK)
        .unwrap()
        .install(&mut world, 0, mount)
        .unwrap();
    let axle = SingleSpec::from_json(FRONT)
        .unwrap()
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            OFFSET,
            [0.; 2],
            Some(rack.link),
        )
        .unwrap();
    for i in 1..=20 {
        assert!(set_steering(&mut world, rack.actuator, 0.002 * i as f64));
        links.step(&mut world, &mut train, 0.0001).unwrap();
    }
    for i in 0..2 {
        let Joint::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length,
            ..
        } = world.joints[axle.tierods[i].unwrap()]
        else {
            panic!()
        };
        assert_eq!((a, b), (rack.link, axle.uprights[i]));
        let left = world.body(a).unwrap().point_to_world(local_a);
        let right = world.body(b).unwrap().point_to_world(local_b);
        assert!(((left - right).norm() - length).abs() < 1e-6);
        assert!(world.body(b).unwrap().direction_to_world(Vec3::X).y > 0.01);
    }
}

#[test]
fn unsupported_parts_and_invalid_pivots_are_rejected_atomically() {
    for text in [
        FRONT.replace("SingleWishbone", "DoubleWishbone"),
        FRONT.replace("false", "true"),
        FRONT.replace("0.06276", "-0.06276"),
        FRONT.replace(
            r#""Products of Inertia": [ 0, 0, 0 ]"#,
            r#""Products of Inertia": [ 0, 0, 1 ]"#,
        ),
        FRONT.replace(
            r#""Control Arm": {"#,
            r#""Control Arm": {"Bushing Data":{},"#,
        ),
        FRONT.replace(r#""Tierod": {"#, r#""Tierod": {"Mass":1,"#),
        FRONT.replace(
            r#""Tierod": {"#,
            r#""Tierod": {"Mass":-1,"Radius":0.01,"Inertia":[1,1,1],"#,
        ),
        FRONT.replace(
            r#""Tierod": {"#,
            r#""Tierod": {"Mass":1,"Radius":0.01,"Inertia":[1,1,1],"Bushing Data":{},"#,
        ),
        // Bushing coefficients are not negative, and an unknown key is refused.
        FRONT.replace(
            r#""Tierod": {"#,
            r#""Tierod": {"Mass":1,"Radius":0.01,"Inertia":[1,1,1],"Bushing Data":{"Stiffness Linear":-1,"Damping Linear":1,"Stiffness Rotational":1,"Damping Rotational":1},"#,
        ),
        FRONT.replace(r#""Tierod": {"#, r#""Tierod": {"Spare":1,"#),
    ] {
        assert!(SingleSpec::from_json(&text).is_none(), "{text}");
    }
    let (mut world, mut train, mut links) = setup();
    let before = links.checkpoint(&world, &train).unwrap();
    let mut spec = SingleSpec::from_json(FRONT).unwrap();
    assert!(spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            OFFSET,
            [0.; 2],
            Some(1)
        )
        .is_none());
    spec.arm.upright = spec.arm.chassis + Vec3::Z;
    assert!(!spec.valid());
    assert!(spec
        .install(&mut world, &mut train, &mut links, 0, OFFSET, [0.; 2], None)
        .is_none());
    assert_eq!(before, links.checkpoint(&world, &train).unwrap());
}

const BUSHING: &str = r#""Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } },"#;

/// SingleWishbone::Create reads the products of inertia of the upright and arm, the bushing data of the arm and a tie
/// rod body with its bushing data; ChSingleWishbone.cpp:166-203 then builds the arm pivot and both tie rod joints as
/// bushings, and keeps the kingpin a ChLinkLockRevolute.
#[test]
fn products_bushings_and_tie_rod_bodies_are_read_and_built() {
    let text = FRONT
        .replacen(
            r#""Products of Inertia": [ 0, 0, 0 ]"#,
            r#""Products of Inertia": [ 0.001, -0.0005, 0.0004 ]"#,
            2,
        )
        .replace(
            r#""Control Arm": {"#,
            &format!(r#""Control Arm": {{{BUSHING}"#),
        )
        .replace(
            r#""Tierod": {"#,
            &format!(
                r#""Tierod": {{"Mass":1.2,"Radius":0.01,"Inertia":[0.02,0.02,0.001],{BUSHING}"#
            ),
        );
    let spec = SingleSpec::from_json(&text).unwrap();
    assert_eq!(spec.upright_products, Vec3::new(0.001, -0.0005, 0.0004));
    assert_eq!(spec.arm.products, spec.upright_products);
    assert!(spec.arm.bushing.is_some() && spec.tierod_bushing.is_some());
    let (mut world, mut train, mut links) = setup();
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, OFFSET, [0.; 2], None)
        .unwrap();
    assert_eq!(axle.hinges, [None; 2]);
    assert_eq!(axle.tierods, [None; 2]);
    let rods = axle.links.unwrap();
    for i in 0..2 {
        assert!(axle.bushings[i].is_some());
        assert!(matches!(
            world.joints[axle.kingpins[i]],
            Joint::Anchored { .. }
        ));
        let rod = rods[i];
        assert!(rod.ball.is_none() && rod.universal.is_none() && rod.bushings.is_some());
        assert_eq!(world.body(rod.body).unwrap().mass(), 1.2);
        // The principal frame of the arm keeps its mass and the shock anchor in place.
        let shock = world.spring_state(axle.shocks[i]).unwrap();
        let length = crate::math::hypot(0.11_f64, 0.355);
        assert!((shock.length - length).abs() < 1e-10);
    }
}
