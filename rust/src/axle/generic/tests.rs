use super::GenericSpec;
use crate::{
    coupled::{Coupling, Couplings},
    joints::{Joint, Mode, Rotation, Solver},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
};

const HMMWV: &str = include_str!(
    "../../../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_replica.json"
);
const UAZ: &str = include_str!(
    "../../../../data/vehicle/uaz/suspension/UAZBUS_FrontSAELeafspringAxle_replica.json"
);

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    for mass in [1000., 5.] {
        let mut body = Body::new(mass, Vec3::ZERO).unwrap();
        body.fixed = true;
        world.add_body(body);
    }
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

fn anchored(world: &System, id: usize, expected: (usize, usize)) -> Rotation {
    let Joint::Anchored {
        a,
        b,
        local_a,
        local_b,
        rotation,
    } = world.joints[id]
    else {
        panic!("expected anchored joint {id}");
    };
    assert_eq!((a, b), expected);
    near(
        world.body(a).unwrap().point_to_world(local_a),
        world.body(b).unwrap().point_to_world(local_b),
    );
    rotation
}

#[test]
fn wishbone_mirrors_frames_and_steering_anchors_before_mounting() {
    let text = HMMWV
        .replace(r#""Camber Angle (deg)": 0"#, r#""Camber Angle (deg)": 3"#)
        .replace(r#""Toe Angle (deg)": 0"#, r#""Toe Angle (deg)": -2"#);
    let spec = GenericSpec::from_json(&text).unwrap();
    assert!(spec.independent && spec.steerable && spec.requires_steering());
    assert!(spec.supports_antiroll());
    let (mut world, mut train, mut links) = setup();
    let base = world.body_mut(0).unwrap();
    base.position = Vec3::new(2., 1., -0.3);
    base.orientation = Quat::from_axis_angle(Vec3::X, 0.37);
    let offset = Vec3::new(1.2, 0.1, -0.5);
    let spin = [7., -3.];
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, offset, spin, Some(1))
        .unwrap();
    assert_eq!(axle.track, 1.82);
    assert_eq!(axle.bodies.len(), 6);
    assert_eq!(axle.joints.len(), 8);
    assert_eq!(axle.distances.len(), 2);
    assert_eq!(axle.springs.len(), 4);
    assert!(axle.torsions.is_empty());
    assert_eq!(axle.antiroll, Some([axle.bodies[4], axle.bodies[5]]));
    let body = |id| world.body(id).unwrap();
    let base = body(0);
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let reflect = |p: Vec3| Vec3::new(p.x, side * p.y, p.z);
        let point = |p| base.point_to_world(offset + reflect(p));
        let dir = |v| base.direction_to_world(reflect(v));
        let upright = axle.bodies[i];
        let arm = axle.bodies[2 + i];
        near(body(arm).position, point(Vec3::new(-0.106, 0.589, 0.218)));
        // TransformRotation reflects X and Z and rebuilds Y as Z cross X.
        let q = Quat::new(0.990546, -0.044692, -0.105231, -0.075701).normalized();
        let x = dir(q.rotate(Vec3::X));
        let z = dir(q.rotate(Vec3::Z));
        near(body(arm).direction_to_world(Vec3::X), x);
        near(body(arm).direction_to_world(Vec3::Y), z.cross(x));
        // ChJoint::CreateLink (ChJoint.cpp:100-109) builds ChLinkLockRevolute and ChLinkLockSpherical.
        let Rotation::LockRevolute { marker_a, marker_b } =
            anchored(&world, axle.joints[i], (0, arm))
        else {
            panic!()
        };
        let hinge = Quat::new(0.608089, 0.458166, 0.427157, 0.487697).normalized();
        let axis = dir(hinge.rotate(Vec3::Z));
        near(base.direction_to_world(marker_a.rotate(Vec3::Z)), axis);
        near(body(arm).direction_to_world(marker_b.rotate(Vec3::Z)), axis);
        assert!(matches!(
            anchored(&world, axle.joints[2 + i], (arm, upright)),
            Rotation::LockSpherical { .. }
        ));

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
        assert_eq!((a, b, mode), (1, upright, Mode::Rod));
        let inboard = point(Vec3::new(-0.25, 0.448, 0.054));
        let outboard = point(Vec3::new(-0.176, 0.821, -0.016));
        near(body(a).point_to_world(local_a), inboard);
        near(body(b).point_to_world(local_b), outboard);
        assert!((length - (inboard - outboard).norm()).abs() < 1e-12);

        let spindle = axle.spindles[i];
        let wheel_axis = (base.orientation
            * Quat::from_axis_angle(Vec3::Z, side * 2_f64.to_radians())
            * Quat::from_axis_angle(Vec3::X, -side * 3_f64.to_radians()))
        .rotate(Vec3::Y);
        near(
            body(spindle).position,
            point(Vec3::new(-0.04, 0.91, -0.026)),
        );
        near(body(spindle).angular_velocity, spin[i] * wheel_axis);
        // ChGenericWheeledSuspension.cpp:449: a ChLinkLockRevolute(spindle, support) whose Z is the hinge.
        let Rotation::LockRevolute { marker_a, .. } =
            anchored(&world, axle.hubs[i], (spindle, upright))
        else {
            panic!()
        };
        near(marker_a.rotate(Vec3::Z), -Vec3::Y);
        let shaft = axle.shafts[i];
        assert!((train.shafts[shaft].speed + spin[i]).abs() < 1e-12);
        assert_eq!(train.shafts[shaft].inertia, 0.4);
        assert_eq!(
            links.links[axle.couplings[i]],
            Coupling::Rotation {
                shaft,
                body: spindle,
                axis: -Vec3::Y
            }
        );

        // The installed spring sits between the -0.10 and -0.08 m knots.
        let length = Vec3::new(-0.007, 0.033, -0.244).norm();
        let force = 31840.681 + (52791.592 - 31840.681) * (0.339 - length - 0.08) / 0.02;
        let state = world.spring_state(axle.springs[i]).unwrap();
        assert!((state.length - length).abs() < 1e-12);
        assert!((state.force - force).abs() < 1e-7);
        assert_eq!(world.spring_state(axle.springs[2 + i]).unwrap().force, 0.);
    }
}

#[test]
fn uaz_shared_tube_explicit_knuckles_and_mirrored_torsions() {
    let spec = GenericSpec::from_json(UAZ).unwrap();
    assert!(spec.requires_steering() && !spec.supports_antiroll());
    let (mut world, mut train, mut links) = setup();
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            Some(1),
        )
        .unwrap();
    assert_eq!(axle.track, 1.465);
    assert_eq!(axle.antiroll, None);
    assert_eq!(axle.bodies.len(), 15);
    assert_eq!(axle.joints.len(), 20);
    assert!(axle.distances.is_empty());
    assert_eq!(axle.springs.len(), 4);
    assert_eq!(axle.torsions.len(), 8);
    let ids = &axle.bodies;
    let (left, right, tube, tierod, draglink) = (ids[0], ids[1], ids[2], ids[3], ids[4]);
    let joint = |i, pair| anchored(&world, axle.joints[i], pair);
    for (id, pair) in [(14, (tierod, left)), (15, (draglink, 1))] {
        assert!(matches!(joint(id, pair), Rotation::LockSpherical { .. }));
    }
    assert!(matches!(
        joint(16, (draglink, left)),
        Rotation::Universal { .. }
    ));
    let Rotation::Universal { axis_a, axis_b } = joint(17, (tierod, right)) else {
        panic!()
    };
    near(axis_a, Vec3::X);
    near(axis_b, Vec3::Z);
    for i in 0..2 {
        assert!(matches!(
            joint(18 + i, (tube, ids[i])),
            Rotation::LockRevolute { .. }
        ));
        anchored(&world, axle.hubs[i], (axle.spindles[i], ids[i]));
        let state = world.spring_state(axle.springs[i]).unwrap();
        assert!((state.length - 0.2).abs() < 1e-12);
        assert!(state.force.abs() < 1e-7);
        // DefineRSDA multiplies the mirrored direction by (-1, 0, -1).
        // SetFromAxisX falls back to +X for the resulting zero vector.
        let axis = if i == 0 { -Vec3::Y } else { Vec3::X };
        for (k, clamp, leaf, preload) in [(4, 11, 7, 0.0468), (6, 9, 5, -0.0468)] {
            let link = world.torsion(axle.torsions[k + i]).unwrap();
            let [(a, _, ta), (b, _, tb)] = link.loads(world.bodies()).unwrap();
            assert_eq!((a, b), (ids[clamp + i], ids[leaf + i]));
            near(tb, axis * preload);
            near(ta, -tb);
        }
    }
    // Both stops act at 0.17 m. Bump clamps at 125 kN and rebound
    // contributes -12.5 kN at 50 mm travel (SpringForce::enable_stops).
    world.body_mut(tube).unwrap().position.z += 0.03;
    for &id in &axle.springs[..2] {
        let force = world.spring_state(id).unwrap().force;
        assert!((force - (0.03 * 102643.886 + 125000. - 12500.)).abs() < 1e-6);
    }
    for (speed, degressivity) in [(-1., 3.), (1., 1.)] {
        let direction = Vec3::new(0.2398, 0.0217, -0.4505).normalized();
        world.body_mut(tube).unwrap().velocity = speed * direction;
        let state = world.spring_state(axle.springs[2]).unwrap();
        assert!((state.velocity - speed).abs() < 1e-12);
        assert!((state.force + speed * 16336.282 / (1. + degressivity)).abs() < 1e-8);
    }
    // The two clamp pairs oppose the same tube motion even though the
    // right-hand axes point down. LinearSpringDamperTorque uses radians.
    let body = world.body_mut(tube).unwrap();
    body.orientation = Quat::from_axis_angle(Vec3::Z, 0.01);
    body.angular_velocity = 0.5 * Vec3::Z;
    for &id in &axle.torsions[..4] {
        let link = world.torsion(id).unwrap();
        let [_, (b, _, torque)] = link.loads(world.bodies()).unwrap();
        assert_eq!(b, tube);
        near(torque, -(95932. * 0.01 + 959.32 * 0.5) * Vec3::Z);
    }
}

#[test]
fn named_attachment_overrides_and_optional_steering() {
    let text = HMMWV
        .replace(
            r#""Attachment Body": "Upright""#,
            r#""Attachment Body": "UCA""#,
        )
        .replace(r#""Antiroll Body": "LCA""#, r#""Antiroll Body": "Upright""#)
        .replace(r#""Steering""#, r#""Chassis""#);
    let spec = GenericSpec::from_json(&text).unwrap();
    assert!(!spec.requires_steering());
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
    assert_eq!(axle.antiroll, Some([axle.bodies[0], axle.bodies[1]]));
    for i in 0..2 {
        anchored(&world, axle.hubs[i], (axle.spindles[i], axle.bodies[2 + i]));
        assert!(matches!(
            world.joints[axle.distances[i]],
            Joint::DistanceAt { a: 0, .. }
        ));
    }
}

#[test]
fn lock_and_guides_use_the_joint_frame_and_second_marker() {
    let p = Vec3::new(-0.158, 0.462, 0.2205);
    let q = Quat::new(0.608089, 0.458166, 0.427157, 0.487697).normalized();
    for kind in [
        "Lock",
        "Prismatic",
        "Cylindrical",
        "Point Line",
        "Point Plane",
    ] {
        let text = HMMWV.replacen(r#""Revolute""#, &format!(r#""{kind}""#), 1);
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
                Some(1),
            )
            .unwrap();
        let arm = axle.bodies[2];
        let guide = match world.joints[axle.joints[0]] {
            Joint::Anchored {
                a,
                b,
                local_a,
                rotation: Rotation::LockFixed { .. },
                ..
            } => {
                assert_eq!((kind, a, b), ("Lock", 0, arm));
                near(local_a, p);
                continue;
            }
            Joint::Prismatic {
                a,
                b,
                local_b,
                axis_a,
                ..
            } => {
                assert_eq!(kind, "Prismatic");
                (a, b, local_b, axis_a)
            }
            Joint::Slide {
                a,
                b,
                local_b,
                axis_a,
                axis_b,
                plane,
                ..
            } => {
                assert!(matches!(kind, "Cylindrical" | "Point Line" | "Point Plane"));
                assert_eq!(plane, kind == "Point Plane");
                assert_eq!(axis_b.is_some(), kind == "Cylindrical");
                (a, b, local_b, axis_a)
            }
            joint => panic!("unexpected {kind} joint {joint:?}"),
        };
        // ChLinkLock constrains motion in marker 2 coordinates. Point-line
        // leaves X free, the other guides use Z as their direction or normal.
        let (a, b, point, axis) = guide;
        assert_eq!((a, b), (arm, 0));
        near(point, p);
        let direction = if kind == "Point Line" {
            Vec3::X
        } else {
            Vec3::Z
        };
        near(
            world.body(a).unwrap().direction_to_world(axis),
            q.rotate(direction),
        );
    }
}

#[test]
fn replicas_step_and_replay_with_translational_and_rotational_loads() {
    for text in [HMMWV, UAZ] {
        let (mut world, mut train, mut links) = setup();
        let axle = GenericSpec::from_json(text)
            .unwrap()
            .install(
                &mut world,
                &mut train,
                &mut links,
                0,
                Vec3::ZERO,
                [1., 2.],
                Some(1),
            )
            .unwrap();
        train.shafts[axle.shafts[1]].torque = -5.;
        let before = links.checkpoint(&world, &train).unwrap();
        let (mut other, mut scene, mut shafts) = Couplings::restore(&before).unwrap();
        links.step(&mut world, &mut train, 1e-5).unwrap();
        other.step(&mut scene, &mut shafts, 1e-5).unwrap();
        assert_eq!(
            links.checkpoint(&world, &train).unwrap(),
            other.checkpoint(&scene, &shafts).unwrap()
        );
        assert!(train.shafts[axle.shafts[1]].speed < -2.);
    }
}

#[test]
fn malformed_parts_do_not_create_partial_definitions() {
    for (file, from, to) in [
        (HMMWV, "GenericWheeledSuspension", "DoubleWishbone"),
        (
            HMMWV,
            r#""Vehicle-Frame Inertia": false"#,
            r#""Vehicle-Frame Inertia": true"#,
        ),
        (HMMWV, r#""Name": "LCA""#, r#""Name": "UCA""#),
        (
            HMMWV,
            r#""Attachment Body": "Upright""#,
            r#""Attachment Body": "Missing""#,
        ),
        (
            HMMWV,
            r#""Antiroll Body": "LCA""#,
            r#""Antiroll Body": "Missing""#,
        ),
        (HMMWV, r#""Body2": "UCA""#, r#""Body2": "Missing""#),
        (
            HMMWV,
            r#""Attachment Body": "Upright""#,
            r#""Attachment Body": "Subchassis""#,
        ),
        (HMMWV, r#""Revolute""#, r#""Unsupported""#),
        (HMMWV, r#""Revolute""#, r#""Revolute", "Bushing Data": {}"#),
        (HMMWV, "[ 1, 0, 0, 0 ]", "[ 0, 0, 0, 0 ]"),
        (HMMWV, "19015.5692", "-1"),
        (UAZ, r#"["Knuckle", "Left"]"#, r#"["Knuckle", "Middle"]"#),
        (UAZ, r#"["Knuckle", "Right"]"#, r#""Knuckle""#),
        (UAZ, r#"["Knuckle", "Left"]"#, r#"["Axle Tube", "Left"]"#),
        (UAZ, r#""Axis": [0,0,1]"#, r#""Axis": [0,0,0]"#),
        (UAZ, "959.32", "-1"),
    ] {
        let bad = file.replacen(from, to, 1);
        assert_ne!(bad, file);
        assert!(GenericSpec::from_json(&bad).is_none(), "{from} -> {to}");
    }
    let hung = HMMWV.replacen(r#""Steering""#, r#""Subchassis""#, 1);
    let spec = GenericSpec::from_json(&hung).unwrap();
    assert!(spec.requires_subchassis() && !spec.requires_steering());
}

#[test]
fn failed_install_keeps_preexisting_bodies_shafts_and_couplings() {
    let (mut world, mut train, mut links) = setup();
    GenericSpec::from_json(UAZ)
        .unwrap()
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            Some(1),
        )
        .unwrap();
    let before = links.checkpoint(&world, &train).unwrap();
    let mut spec = GenericSpec::from_json(HMMWV).unwrap();
    let mut reject = |spec: &GenericSpec, location, spin, steering| {
        assert!(spec
            .install(&mut world, &mut train, &mut links, 0, location, spin, steering)
            .is_none());
        assert_eq!(before, links.checkpoint(&world, &train).unwrap());
    };
    reject(&spec, Vec3::ZERO, [0.; 2], None);
    reject(&spec, Vec3::ZERO, [0.; 2], Some(usize::MAX));
    reject(&spec, Vec3::ZERO, [0., f64::NAN], Some(1));
    // The translated tie-rod points coincide at this precision, after
    // the bodies and ordinary joints have already been constructed.
    reject(&spec, Vec3::new(1e30, 1e30, 1e30), [0.; 2], Some(1));
    spec.axle_inertia = 0.;
    reject(&spec, Vec3::ZERO, [0.; 2], Some(1));
}

#[test]
fn spherical_joint_rsda_preserves_tilted_angles_and_torques_on_restore() {
    use std::f64::consts::{FRAC_PI_3, PI};

    // A spherical joint lets the arm tilt out of the spring's XY plane.
    // For a +Z RSDA, SetFromAxisX(axis) * Ry(pi/2) gives the identity.
    const ARM: &str = r#"{
        "Type":"Suspension", "Template":"GenericWheeledSuspension",
        "Independent":false, "Steerable":false,
        "Spindle":{"Attachment Body":"Chassis", "Mass":1, "COM":[0,1,0],
                   "Inertia":[1,1,1], "Radius":0.1, "Width":0.1},
        "Axle":{"Inertia":1},
        "Bodies":[{"Name":"Arm", "Mirrored":false, "Mass":1, "Position":[0,0,0],
                   "Rotation":[1,0,0,0], "Moments of Inertia":[1,1,1],
                   "Products of Inertia":[0,0,0]}],
        "Joints":[{"Name":"Pivot", "Type":"Spherical", "Mirrored":false,
                   "Body1":"Chassis", "Body2":"Arm", "Position":[0,0,0],
                   "Rotation":[1,0,0,0]}],
        "RSDAs":[{"Name":"Spring", "Mirrored":false, "Body1":"Chassis", "Body2":"Arm",
                  "Position":[0,0,0], "Axis":[0,0,1], "Spring Coefficient":100,
                  "Damping Coefficient":2, "Free Angle":0.01, "Preload":5}]
    }"#;
    let spec = GenericSpec::from_json(ARM).unwrap();
    // ChLinkRSDA::CalcAngle uses asin of the *unscaled* Y projection
    // of the moving X axis. Negative X requires a quadrant correction.
    let diagonal = Quat::from_axis_angle((Vec3::X + Vec3::Y).normalized(), 0.5);
    let tilt = Quat::from_axis_angle(Vec3::Y, FRAC_PI_3);
    let behind = PI - (3_f64.sqrt() / 4.).asin();
    for (rotation, angle) in [
        (diagonal, ((1. - 0.5_f64.cos()) * 0.5).asin()),
        (
            Quat::from_axis_angle(Vec3::Z, 2. * FRAC_PI_3) * tilt,
            behind,
        ),
        (
            Quat::from_axis_angle(Vec3::Z, -2. * FRAC_PI_3) * tilt,
            -behind,
        ),
    ] {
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
        let arm = axle.bodies[0];
        let body = world.body_mut(arm).unwrap();
        body.orientation = rotation;
        body.angular_velocity = Vec3::new(0.3, -0.2, 0.4);
        let check = |scene: &System| {
            let spring = scene.torsion(axle.torsions[0]).unwrap();
            let measured = spring.angle(scene.bodies()).unwrap();
            assert!((measured - angle).abs() < 1e-12, "{measured} vs {angle}");
            let [(a, _, ta), (b, _, tb)] = spring.loads(scene.bodies()).unwrap();
            assert_eq!((a, b), (0, arm));
            near(ta, -tb);
            near(tb, (5. - 100. * (angle - 0.01) - 2. * 0.4) * Vec3::Z);
        };
        check(&world);
        let bytes = links.checkpoint(&world, &train).unwrap();
        let (mut replay, mut scene, mut shafts) = Couplings::restore(&bytes).unwrap();
        check(&scene);
        links.step(&mut world, &mut train, 1e-5).unwrap();
        replay.step(&mut scene, &mut shafts, 1e-5).unwrap();
        assert_eq!(
            links.checkpoint(&world, &train).unwrap(),
            replay.checkpoint(&scene, &shafts).unwrap()
        );
    }
}
