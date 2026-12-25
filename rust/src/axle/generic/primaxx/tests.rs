use crate::{
    axle::GenericSpec,
    coupled::{Coupling, Couplings},
    joints::{Joint, Mode, Rotation, Solver},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
};

const PRIMAXX: &str =
    include_str!("../../../../../data/vehicle/generic/suspension/HendricksonPRIMAXX.json");

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut chassis = Body::new(1000., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

#[test]
fn rotated_primaxx_geometry_steering_and_spindle_drives() {
    let spec = GenericSpec::from_json(PRIMAXX).unwrap();
    assert!(spec.steerable && !spec.independent && !spec.requires_steering());
    let (mut world, mut train, mut links) = setup();
    let base = world.body_mut(0).unwrap();
    base.position = Vec3::new(1., -2., 3.);
    base.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.6);
    let steering = world.add_body(Body::new(5., Vec3::new(1., 0.2, 0.1)).unwrap());
    let offset = Vec3::new(1.25, 0., -0.21);
    let spin = [3., -7.];
    let axle = spec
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
    assert_eq!(axle.track, 1.82);
    assert_eq!(axle.antiroll, None);
    assert_eq!(axle.bodies.len(), 8);
    assert_eq!(axle.joints.len(), 10);
    assert_eq!(axle.distances.len(), 2);
    assert_eq!(axle.springs.len(), 4);
    assert!(axle.torsions.is_empty());
    // The order of LogConstraintViolations (ChHendricksonPRIMAXX.cpp:427-504): the lower beam revolute comes first.
    let named = crate::wheeled::Axle::Generic(Box::new(axle.clone()));
    for side in 0..2 {
        let j = &axle.joints[5 * side..5 * side + 5];
        let expected = [
            ("Spindle revolute", axle.hubs[side]),
            ("Kingpin revolute", j[0]),
            ("Torquerod spherical", j[1]),
            ("Lowerbeam spherical", j[2]),
            ("Lowerbeam revolute", j[4]),
            ("Torquerod revolute", j[3]),
            ("Tierod distance", axle.distances[side]),
        ];
        let got = named.named_joints(side).unwrap();
        let got: Vec<_> = got.iter().map(|(n, id)| (n.as_ref(), *id)).collect();
        assert_eq!(got, expected);
    }
    let body = |id| world.body(id).unwrap();
    let base = body(0);
    let dir = |v| base.direction_to_world(v);
    let point = |v| base.point_to_world(offset + v);
    let (housing, beam) = (axle.bodies[0], axle.bodies[1]);
    near(body(housing).position, point(Vec3::ZERO));
    near(body(beam).position, point(Vec3::new(-0.376, 0., -0.197)));
    assert_eq!(body(housing).mass(), 44.958);
    assert_eq!(body(beam).mass(), 1.);
    let check_joint = |id: usize, pair, p, axis: Option<Vec3>| {
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        } = world.joints[id]
        else {
            panic!("expected anchored joint {id}")
        };
        assert_eq!((a, b), pair);
        near(body(a).point_to_world(local_a), point(p));
        near(body(b).point_to_world(local_b), point(p));
        match (rotation, axis) {
            (Rotation::LockSpherical { .. }, None) => (),
            // ChLinkLockRevolute, the hub (spindle, knuckle) included: marker Z is the hinge.
            (Rotation::LockRevolute { marker_a, marker_b }, Some(v)) => {
                near(body(a).direction_to_world(marker_a.rotate(Vec3::Z)), dir(v));
                near(body(b).direction_to_world(marker_b.rotate(Vec3::Z)), dir(v));
            }
            _ => panic!("wrong rotation on joint {id}"),
        }
    };
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let knuckle = axle.bodies[2 + 3 * i];
        let rod = axle.bodies[3 + 3 * i];
        let lower = axle.bodies[4 + 3 * i];
        let spindle = axle.spindles[i];
        let joint = |j: usize| axle.joints[5 * i + j];
        let pivot = Vec3::new(-0.006, side * 0.834, 0.015);
        let kingpin = Vec3::new(-0.024, side * -0.03, 0.152).normalized();
        near(body(knuckle).position, point(pivot));
        check_joint(joint(0), (housing, knuckle), pivot, Some(kingpin));
        // Both links have local Z from housing to chassis and Y normal
        // to their common hardpoint plane on either side.
        let y = side * 0.65;
        for (j, link, z_axle, z_base) in [(0, rod, 0.1, 0.1), (1, lower, -0.197, 0.)] {
            let a = Vec3::new(0., y, z_axle);
            let b = Vec3::new(0.629, y, z_base);
            near(
                body(link).direction_to_world(Vec3::Z),
                dir((b - a).normalized()),
            );
            near(body(link).direction_to_world(Vec3::Y), dir(Vec3::Y));
            check_joint(joint(1 + j), (housing, link), a, None);
            check_joint(joint(3 + j), (0, link), b, Some(-Vec3::Y));
        }
        let center = Vec3::new(0., side * 0.91, 0.);
        check_joint(axle.hubs[i], (spindle, knuckle), center, Some(-Vec3::Y));
        near(body(spindle).angular_velocity, spin[i] * dir(Vec3::Y));
        let shaft = axle.shafts[i];
        assert_eq!(train.shafts[shaft].inertia, 0.4);
        assert!((train.shafts[shaft].speed + spin[i]).abs() < 1e-12);
        assert_eq!(
            links.links[axle.couplings[i]],
            Coupling::Rotation {
                shaft,
                body: spindle,
                axis: -Vec3::Y
            }
        );
        let Joint::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length,
            mode,
        } = world.joints[axle.distances[i]]
        else {
            panic!()
        };
        assert_eq!((a, b, mode), (steering, knuckle, Mode::Rod));
        near(
            body(a).point_to_world(local_a),
            point(Vec3::new(-0.091, side * 0.4, -0.079)),
        );
        near(
            body(b).point_to_world(local_b),
            point(Vec3::new(-0.091, side * 0.825, -0.079)),
        );
        assert!((length - 0.425).abs() < 1e-12);
    }
}

#[test]
fn both_shocks_follow_the_housing_and_use_installed_lengths() {
    // A nonzero AH stiffness makes its rest length observable too.
    let text = PRIMAXX.replace(
        r#""Spring Coefficient": 0.0"#,
        r#""Spring Coefficient": 1000.0"#,
    );
    let (mut world, mut train, mut links) = setup();
    let axle = GenericSpec::from_json(&text)
        .unwrap()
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
    // ChLinkTSDA initializes rest length from its endpoints. Neither
    // element is reset to the JSON free length of 0.3948 m.
    for (k, &id) in axle.springs.iter().enumerate() {
        let state = world.spring_state(id).unwrap();
        // ShockLB, then ShockAH on each side, as ReportSuspensionForce lists them.
        let length = match axle.spring_names[k].0.as_str() {
            "ShockAH" => 0.25,
            "ShockLB" => 0.347,
            name => panic!("unexpected TSDA {name}"),
        };
        assert_eq!(axle.spring_names[k].1, k / 2);
        assert!((state.length - length).abs() < 1e-12);
        assert!(state.force.abs() < 1e-8);
    }
    let housing = world.body_mut(axle.bodies[0]).unwrap();
    housing.position.z += 0.02;
    housing.velocity.z = 0.25;
    housing.angular_velocity.x = 0.2;
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let ah = world.spring_state(axle.springs[2 * i + 1]).unwrap();
        let lb = world.spring_state(axle.springs[2 * i]).unwrap();
        let compression_rate = 0.25 + 0.2 * 0.65 * side;
        assert!((ah.velocity + compression_rate).abs() < 1e-12);
        assert!((lb.velocity + compression_rate).abs() < 1e-12);
        assert!((ah.force - (1000. * 0.02 + 22459. * compression_rate)).abs() < 1e-8);
        assert!((lb.force - 267062. * 0.02).abs() < 1e-8);
    }
}

#[test]
fn unsteered_tierods_attach_to_chassis_and_transverse_beam_moves_freely() {
    let (mut world, mut train, mut links) = setup();
    let axle = GenericSpec::from_json(PRIMAXX)
        .unwrap()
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
    for &id in &axle.distances {
        assert!(matches!(world.joints[id], Joint::DistanceAt { a: 0, .. }));
    }
    // ChHendricksonPRIMAXX creates the transverse beam without connecting
    // either lower beam. A load on its 1 kg mass cannot move the housing.
    let beam = axle.bodies[1];
    let force = Vec3::new(20., 30., 40.);
    world.body_mut(beam).unwrap().apply_force(force);
    let dt = 1e-4;
    links.step(&mut world, &mut train, dt).unwrap();
    near(world.body(beam).unwrap().velocity, dt * force);
    for &id in &axle.bodies {
        if id != beam {
            near(world.body(id).unwrap().velocity, Vec3::ZERO);
        }
    }
}

#[test]
fn invalid_geometry_and_tierod_bodies_are_rejected() {
    for (from, to) in [
        ("44.958", "0"),
        ("0.000142", "-1"),
        ("267062.0", "-1"),
        ("[ -0.018, 0.819, 0.091 ]", "[ 0.006, 0.849, -0.061 ]"),
        ("[ -0.018, 0.819, 0.091 ]", "[ 0, 0.910, 0 ]"),
        ("[ 0.629, 0.65, 0.1 ]", "[ 0, 0.65, 0.2 ]"),
        ("[ 0.629, 0.65, -0.0 ]", "[ 0, 0.65, -0.197 ]"),
        ("[ -0.091, 0.825, -0.079 ]", "[ -0.091, 0.400, -0.079 ]"),
        ("[ -0.1, 0.65, -0.1 ]", "[ -0.1, 0.65, 0.15 ]"),
        (
            r#""Tierod": {"#,
            r#""Tierod": {"Mass":-1,"Radius":0.02,"Inertia":[1,1,1],"#,
        ),
        (r#""Tierod": {"#, r#""Tierod": {"Mass":1,"Radius":0.02,"#),
        (
            r#""Tierod": {"#,
            r#""Tierod": {"Mass":1,"Radius":0.02,"Inertia":[1,1,1],"Bushing Data":{},"#,
        ),
        (
            r#""Axle Housing": {"#,
            r#""Toe Angle (deg)":3,"Axle Housing": {"#,
        ),
    ] {
        let bad = PRIMAXX.replacen(from, to, 1);
        assert_ne!(bad, PRIMAXX);
        assert!(GenericSpec::from_json(&bad).is_none(), "{from} -> {to}");
    }
}

/// HendricksonPRIMAXX::Create reads a tie rod body when the tie rod has "Mass"; ChHendricksonPRIMAXX.cpp:298-324 then adds
/// it after the lower beam of each side with a spherical joint to the knuckle and a universal joint to the chassis in place
/// of the distance constraint. "Bushing Data" without "Mass" is not read.
#[test]
fn tie_rod_mass_builds_tie_rod_bodies() {
    let ignored = PRIMAXX.replacen(r#""Tierod": {"#, r#""Tierod": {"Bushing Data":{},"#, 1);
    assert_eq!(
        GenericSpec::from_json(&ignored),
        GenericSpec::from_json(PRIMAXX)
    );
    let text = PRIMAXX.replacen(
        r#""Tierod": {"#,
        r#""Tierod": {"Mass":2.5,"Radius":0.02,"Inertia":[0.05,0.05,0.002],"#,
        1,
    );
    let spec = GenericSpec::from_json(&text).unwrap();
    assert_eq!(spec.tierod_body.map(|b| b.mass), Some(2.5));
    let (mut world, mut train, mut links) = setup();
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
    assert!(axle.distances.is_empty() && axle.bushings.is_empty());
    assert_eq!((axle.bodies.len(), axle.joints.len()), (10, 14));
    for side in 0..2 {
        assert_eq!(world.body(axle.bodies[5 + 4 * side]).unwrap().mass(), 2.5);
    }
}
