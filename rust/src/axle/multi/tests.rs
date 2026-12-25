use super::*;
use crate::{
    joints::{Rotation, Solver},
    physics::Body,
};

const GENERIC: &str = include_str!("../../../../data/vehicle/generic/suspension/MultiLink.json");
const SEDAN: &str = include_str!("../../../../data/vehicle/sedan/suspension/Sedan_MultiLink.json");
const AUDI: &str = include_str!("../../../../data/vehicle/audi/json/audi_MultiLink.json");

fn scene() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1000., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    world.joint_solver = Solver::BarzilaiBorwein;
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
}

#[test]
fn all_three_models_match_track_spring_and_damper_data() {
    for (text, track, k, c, dy) in [
        (GENERIC, 1.9, 120000., 12000., 0.028),
        (SEDAN, 1.6, 167062., 15000., -0.072),
        (AUDI, 1.6, 167062., 7500., -0.072),
    ] {
        let (mut world, mut train, mut links) = scene();
        let spec = MultiLinkSpec::from_json(text).unwrap();
        let axle = spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                0,
                Vec3::ZERO,
                [3., -2.],
                None,
            )
            .unwrap();
        assert_eq!(world.bodies().len(), 11);
        assert_eq!(world.joints.len(), 16);
        assert_eq!(axle.track, track);
        assert_eq!(axle.shafts.map(|id| train.shafts[id].speed), [-3., 2.]);
        for i in 0..2 {
            let spring = world.spring_state(axle.springs[i]).unwrap();
            let length = f64::hypot(dy, 0.274);
            assert!((spring.length - length).abs() < 1e-12);
            assert!((spring.force - k * (0.339 - length)).abs() < 1e-8);
            world.body_mut(axle.trailing[i]).unwrap().velocity = Vec3::Z;
            let damper = world.spring_state(axle.shocks[i]).unwrap();
            let expected = c * 0.477 / Vec3::new(0.010, 0.041, -0.477).norm();
            assert!((damper.force - expected).abs() < 1e-8);
            world.body_mut(axle.trailing[i]).unwrap().velocity = Vec3::ZERO;
        }
        for _ in 0..5 {
            links.step(&mut world, &mut train, 1e-5).unwrap();
        }
        assert!(world.body(axle.spindles[0]).unwrap().velocity.norm() > 1e-6);
        let saved = links.checkpoint(&world, &train).unwrap();
        let (mut other, mut copy, mut shafts) = Couplings::restore(&saved).unwrap();
        links.step(&mut world, &mut train, 1e-5).unwrap();
        other.step(&mut copy, &mut shafts, 1e-5).unwrap();
        assert_eq!(
            links.checkpoint(&world, &train).unwrap(),
            other.checkpoint(&copy, &shafts).unwrap()
        );
    }
}

#[test]
fn link_frames_and_universal_axes_mirror_with_chassis() {
    let (mut world, mut train, mut links) = scene();
    let spec = MultiLinkSpec::from_json(GENERIC).unwrap();
    let base = world.body_mut(0).unwrap();
    base.fixed = false;
    base.position = Vec3::new(1., 2., 3.);
    base.orientation = Quat::from_axis_angle(Vec3::Y, 0.76);
    base.velocity = Vec3::X;
    base.angular_velocity = 2. * Vec3::Z;
    let offset = Vec3::new(-0.8, 0., 0.2);
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, offset, [1.; 2], None)
        .unwrap();
    let base = world.body(0).unwrap();
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let point = |v: Vec3| base.point_to_world(offset + Vec3::new(v.x, v.y * side, v.z));
        for (j, (rod, id, reference)) in [
            (spec.lateral, axle.lateral[i], spec.trailing.upright),
            (spec.trailing, axle.trailing[i], spec.spring.arm),
        ]
        .into_iter()
        .enumerate()
        {
            let link = world.body(id).unwrap();
            near(link.position, point(rod.com));
            near(
                link.velocity,
                base.velocity + base.angular_velocity.cross(link.position - base.position),
            );
            let delta = point(rod.chassis) - point(rod.upright);
            near(link.direction_to_world(Vec3::Z), delta.normalized());
            near(
                link.direction_to_world(Vec3::Y),
                (point(rod.upright) - point(reference))
                    .cross(delta)
                    .normalized(),
            );
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::Universal { axis_a, axis_b },
            } = world.joints[axle.universals[i][j]]
            else {
                panic!("missing universal")
            };
            assert_eq!((a, b), (id, 0));
            near(link.point_to_world(local_a), point(rod.chassis));
            near(base.point_to_world(local_b), point(rod.chassis));
            let x = link.direction_to_world(axis_a);
            near(
                x,
                base.direction_to_world(mirror(rod.axis_chassis, side).normalized()),
            );
            assert!(x.dot(base.direction_to_world(axis_b)).abs() < 1e-12);
        }
    }
}

#[test]
fn steering_link_carries_the_tie_rods_and_spindle_alignment_is_mirrored() {
    let (mut world, mut train, mut links) = scene();
    let steering = world.add_body(Body::new(2., Vec3::X).unwrap());
    let text = AUDI.replacen('{', r#"{"Toe Angle (deg)":2,"Camber Angle (deg)":-3,"#, 1);
    let spec = MultiLinkSpec::from_json(&text).unwrap();
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            Some(steering),
        )
        .unwrap();
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let Joint::DistanceAt { a, b, .. } = world.joints[axle.tierods[i].unwrap()] else {
            panic!("missing tie rod")
        };
        assert_eq!((a, b), (steering, axle.uprights[i]));
        let rotation = Quat::from_axis_angle(Vec3::Z, -side * 2f64.to_radians())
            * Quat::from_axis_angle(Vec3::X, side * 3f64.to_radians());
        near(
            world
                .body(axle.spindles[i])
                .unwrap()
                .direction_to_world(Vec3::Y),
            rotation.rotate(Vec3::Y),
        );
    }
}

#[test]
fn rejects_malformed_or_unsupported_links_without_side_effects() {
    for bad in [
        GENERIC.replace("MultiLink", "ThreeLinkIRS"),
        GENERIC.replace("[-0.272, 0.962, 0.0]", "[0,0,1]"),
        GENERIC.replace("[-0.272, 0.962, 0.0]", "[0,0,0]"),
        GENERIC.replace("1.910", "-1"),
        GENERIC.replace(
            r#""Universal Joint Axis Link":"#,
            r#""Bushing Data":{}, "Universal Joint Axis Link":"#,
        ),
        GENERIC.replace("0.166", "0"),
        GENERIC.replace("\"Tierod\":", "\"TierodAux\":"),
        GENERIC.replace("\"Tierod\":\n  {", "\"Tierod\":{\"Mass\":1,"),
        GENERIC.replace(
            "\"Tierod\":\n  {",
            "\"Tierod\":{\"Mass\":-1,\"Radius\":0.01,\"Inertia\":[1,1,1],",
        ),
        GENERIC.replace(
            "\"Tierod\":\n  {",
            "\"Tierod\":{\"Mass\":1,\"Radius\":0.01,\"Inertia\":[1,1,1],\"Bushing Data\":{},",
        ),
        // Bushing coefficients are not negative, and an unknown key is refused.
        GENERIC.replace(
            "\"Tierod\":\n  {",
            r#""Tierod":{"Mass":1,"Radius":0.01,"Inertia":[1,1,1],"Bushing Data":{"Stiffness Linear":-1,"Damping Linear":1,"Stiffness Rotational":1,"Damping Rotational":1},"#,
        ),
        GENERIC.replace("\"Tierod\":\n  {", r#""Tierod":{"Spare":1,"#),
    ] {
        assert_ne!(bad, GENERIC);
        assert!(MultiLinkSpec::from_json(&bad).is_none());
    }
    let (mut world, mut train, mut links) = scene();
    let before = links.checkpoint(&world, &train).unwrap();
    let mut spec = MultiLinkSpec::from_json(GENERIC).unwrap();
    spec.spring.arm = spec.trailing.upright;
    assert!(spec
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
    assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
}

/// MultiLink::Create reads a tie rod body when the tie rod has "Mass"; ChMultiLink.cpp:284-317 then builds the body at the
/// middle of the rod with a spherical joint to the upright and a universal joint to the chassis in place of the distance
/// constraint.
#[test]
fn tie_rod_mass_builds_tie_rod_bodies_in_place_of_distance_constraints() {
    let text = GENERIC.replace(
        "\"Tierod\":\n  {",
        "\"Tierod\":{\"Mass\":2,\"Radius\":0.01,\"Inertia\":[0.03,0.03,0.002],",
    );
    let spec = MultiLinkSpec::from_json(&text).unwrap();
    assert!(spec.tierod_bushing.is_none());
    let (mut world, mut train, mut links) = scene();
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
    assert_eq!(axle.tierods, [None; 2]);
    let rods = axle.links.unwrap();
    for (i, rod) in rods.iter().enumerate() {
        let body = &world.bodies()[rod.body];
        assert_eq!(body.mass(), 2.);
        let ends =
            [spec.tierod[0], spec.tierod[1]].map(|p| Vec3::new(p.x, [1., -1.][i] * p.y, p.z));
        near(body.position, (ends[0] + ends[1]) * 0.5);
        assert!(rod.ball.is_some() && rod.universal.is_some() && rod.bushings.is_none());
    }
}
