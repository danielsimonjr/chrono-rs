use super::*;
use crate::{
    joints::{Joint, Rotation, Solver},
    math::Quat,
    physics::Body,
};

const FRONT: &str =
    include_str!("../../../../data/vehicle/uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json");
const REAR: &str =
    include_str!("../../../../data/vehicle/uaz/suspension/UAZBUS_RearSAELeafspringAxle.json");

fn assemble(spec: &SaeSpec, rotation: Quat) -> (SaeAxle, System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut chassis = Body::new(1500., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    chassis.orientation = rotation;
    world.add_body(chassis);
    let (mut train, mut links) = (Train::default(), Couplings::default());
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
    (axle, world, train, links)
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-8, "{a:?} vs {b:?}");
}

#[test]
fn sae_toe_bar_aligns_wheels_and_mirrors_both_spring_halves() {
    let mut spec = SaeSpec::from_json(FRONT).unwrap();
    spec.base.camber = 0.01;
    spec.base.toe = -0.02;
    let q = Quat::from_axis_angle(Vec3::X, 0.4);
    let (axle, world, _, _) = assemble(&spec, q);
    assert_eq!((world.bodies().len(), world.joints.len()), (18, 22));
    assert_eq!(world.torsion_count(), 8);
    assert_eq!(Some(axle.base.guide), axle.sides[0].shackle_hinge);
    let bar = axle.base.steering.unwrap();
    assert_eq!(bar.actuated, 0);
    let body = |id| world.body(id).unwrap();
    for (i, side) in axle.sides.iter().enumerate() {
        let sign = [1., -1.][i];
        let point = |p| q.rotate(mirror(p, sign));
        let aligned = q
            * Quat::from_axis_angle(Vec3::Z, -sign * spec.base.toe)
            * Quat::from_axis_angle(Vec3::X, -sign * spec.base.camber);
        near(
            body(bar.knuckles[i]).direction_to_world(Vec3::Y),
            q.rotate(Vec3::Y),
        );
        near(
            body(axle.base.spindles[i]).direction_to_world(Vec3::Y),
            aligned.rotate(Vec3::Y),
        );
        near(
            body(side.shackle).position,
            point((spec.shackle + spec.rear_hanger) * 0.5),
        );
        // The shackle is the first body of its revolute (ChSAELeafspringAxle.cpp:246-247).
        let Joint::Anchored { a, b, local_a, .. } = world.joints[side.shackle_hinge.unwrap()]
        else {
            panic!()
        };
        assert_eq!((a, b), (side.shackle, 0));
        near(body(a).point_to_world(local_a), point(spec.rear_hanger));
        let middle = (spec.clamps[0] + spec.clamps[1]) * 0.5;
        for (j, end) in [spec.front_hanger, spec.shackle].into_iter().enumerate() {
            let clamp = spec.clamps[j];
            near(body(side.leaves[j]).position, point((clamp + end) * 0.5));
            near(body(side.clamps[j]).position, point((clamp + middle) * 0.5));
            // ChLinkLockSpherical on QUNIT (ChSAELeafspringAxle.cpp:261-282).
            let Joint::Anchored {
                a,
                b,
                local_a,
                rotation: Rotation::LockSpherical { .. },
                ..
            } = world.joints[side.balls[j]]
            else {
                panic!()
            };
            assert_eq!((a, b), (side.leaves[j], [0, side.shackle][j]));
            near(body(a).point_to_world(local_a), point(end));
            for (id, target, axis) in [
                (side.clamp_hinges[j], axle.base.tube, Vec3::Z),
                (side.leaf_hinges[j], side.leaves[j], -Vec3::Y),
            ] {
                // ChJoint::REVOLUTE: a ChLinkLockRevolute whose marker Z is the hinge axis.
                let Joint::Anchored {
                    a,
                    b,
                    local_a,
                    rotation: Rotation::LockRevolute { marker_a, .. },
                    ..
                } = world.joints[id.unwrap()]
                else {
                    panic!()
                };
                assert_eq!((a, b), (side.clamps[j], target));
                near(marker_a.rotate(Vec3::Z), axis);
                near(body(a).point_to_world(local_a), point(clamp));
            }
        }
    }
}

#[test]
fn measured_bending_and_yaw_torques_include_bias_preload_and_damping() {
    for (file, stiffness, load) in [(FRONT, 94748.20, 2000.), (REAR, 102643.885771329, 4000.)] {
        let mut spec = SaeSpec::from_json(file).unwrap();
        spec.bias = 3.;
        let (axle, mut world, _, _) = assemble(&spec, Quat::IDENTITY);
        for side in axle.sides {
            for i in 0..2 {
                let r = spec.clamps[i] - [spec.front_hanger, spec.shackle][i];
                let k = [0.25, 0.75][i] * stiffness * r.norm().powi(2);
                let p = 0.5 * load * r.x / k;
                for (id, other, axis, rate, preload) in [
                    (side.vertical[i], side.leaves[i], -Vec3::Y, k, p),
                    (side.lateral[i], axle.base.tube, Vec3::Z, 10. * k, 0.),
                ] {
                    let spring = *world.torsion(id).unwrap();
                    let [(a, _, ta), (b, _, tb)] = spring.loads(world.bodies()).unwrap();
                    assert_eq!((a, b), (side.clamps[i], other));
                    near(ta, -tb);
                    near(tb, preload * axis);
                    let body = world.body_mut(other).unwrap();
                    body.orientation = Quat::from_axis_angle(axis, 0.013);
                    body.angular_velocity = -0.31 * axis;
                    assert!((spring.angle(world.bodies()).unwrap() - 0.013).abs() < 1e-12);
                    let torque = spring.loads(world.bodies()).unwrap()[1].2;
                    near(torque, (preload - rate * (0.013 - 0.0031)) * axis);
                    let body = world.body_mut(other).unwrap();
                    body.orientation = Quat::IDENTITY;
                    body.angular_velocity = Vec3::ZERO;
                }
            }
        }
    }
}

#[test]
fn auxiliary_stops_cover_both_compression_and_extension() {
    for (file, k) in [(FRONT, 102643.885771329), (REAR, 0.)] {
        let spec = SaeSpec::from_json(file).unwrap();
        assert_eq!(spec.base.spring.law.stops, Some([0.28, 0.12]));
        let (axle, mut world, _, _) = assemble(&spec, Quat::IDENTITY);
        for offset in [0., 0.04, -0.04] {
            world.body_mut(axle.base.tube).unwrap().position.z = offset;
            for id in axle.base.springs {
                let state = world.spring_state(id).unwrap();
                assert!((state.length - (0.2 - offset)).abs() < 1e-12);
                let stop = if offset == 0. {
                    0.
                } else {
                    offset.signum() * (125000. - 7500.)
                };
                assert!((state.force - stop - k * offset).abs() < 1e-7);
            }
        }
    }
}

#[test]
fn loaded_rear_axle_flexes_and_replays() {
    let spec = SaeSpec::from_json(REAR).unwrap();
    let (axle, mut world, mut train, mut links) = assemble(&spec, Quat::IDENTITY);
    assert_eq!((world.bodies().len(), world.joints.len()), (14, 16));
    assert!(axle.base.steering.is_none());
    world.body_mut(axle.base.tube).unwrap().velocity.z = 0.04;
    for _ in 0..3 {
        links.step(&mut world, &mut train, 1e-6).unwrap();
    }
    let saved = links.checkpoint(&world, &train).unwrap();
    let (mut replay, mut bodies, mut shafts) = Couplings::restore(&saved).unwrap();
    for _ in 0..3 {
        links.step(&mut world, &mut train, 1e-6).unwrap();
        replay.step(&mut bodies, &mut shafts, 1e-6).unwrap();
    }
    assert_eq!(
        links.checkpoint(&world, &train).unwrap(),
        replay.checkpoint(&bodies, &shafts).unwrap()
    );
    assert!(world.body(axle.base.tube).unwrap().position.z > 0.);
    for side in axle.sides {
        let [a, b] = side
            .vertical
            .map(|id| world.torsion(id).unwrap().angle(world.bodies()).unwrap());
        assert!(a * b < 0., "{a}, {b}");
    }
}

#[test]
fn rejects_invalid_bushings_degenerate_geometry_and_invalid_models() {
    for invalid in [
        FRONT.replace("SAEToeBarLeafspringAxle", "SAELeafspringAxle"),
        FRONT.replace("Auxiliary Spring", "Spring"),
        FRONT.replace("94748.20", "0"),
        FRONT.replace("0.77715", "-1"),
        FRONT.replace("Location Clamp B", "Location Clamp A"),
        FRONT.replace(r#""Leafspring":"#, r#""Spring": {}, "Leafspring":"#),
        FRONT.replace(
            r#""Frontleaf" :"#,
            r#""Shackle Bushing Data": {}, "Frontleaf" :"#,
        ),
        FRONT.replace(
            r#""Frontleaf" :"#,
            r#""Leafspring Bushing Data": {"Stiffness Linear": -1}, "Frontleaf" :"#,
        ),
    ] {
        assert_ne!(invalid, FRONT);
        assert!(SaeSpec::from_json(&invalid).is_none());
    }
    let mut spec = SaeSpec::from_json(REAR).unwrap();
    let (_, mut world, mut train, mut links) = assemble(&spec, Quat::IDENTITY);
    let saved = links.checkpoint(&world, &train).unwrap();
    spec.clamps[1] = spec.shackle;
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
    assert_eq!(links.checkpoint(&world, &train).unwrap(), saved);
}

const BUSHING: &str = r#"{ "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }"#;

/// SAELeafspringAxle::Create reads "Shackle Bushing Data", "Clamp Bushing Data" and "Leafspring Bushing Data", and
/// stores the last in the shackle data (SAELeafspringAxle.cpp:167-168): the documented reading builds each bushing on
/// its own joints, SaeSpec::with_compiled_quirks the C++ one, with the shackle on the leaf spring data and the
/// clamp-leaf revolutes kinematic.
#[test]
fn bushing_data_documented_and_as_the_compiled_reader_stores_it() {
    let shackle = BUSHING.replace("7e7", "3e7");
    let text = REAR.replacen(
        r#""Frontleaf" :"#,
        &format!(r#""Shackle Bushing Data": {shackle}, "Clamp Bushing Data": {BUSHING}, "Leafspring Bushing Data": {BUSHING}, "Frontleaf" :"#),
        1,
    );
    let spec = SaeSpec::from_json(&text).unwrap();
    assert_eq!(spec.shackle_bushing.unwrap().stiffness[0], 3e7);
    let compiled = spec.with_compiled_quirks();
    assert_eq!(compiled.shackle_bushing, spec.leafspring_bushing);
    assert!(compiled.leafspring_bushing.is_none() && compiled.clamp_bushing == spec.clamp_bushing);
    let (axle, world, _, _) = assemble(&spec, Quat::IDENTITY);
    for side in axle.sides {
        assert!(side.shackle_hinge.is_none() && side.shackle_bushing.is_some());
        assert_eq!(side.leaf_hinges, [None; 2]);
        assert_eq!(side.clamp_hinges, [None; 2]);
        assert!(side
            .leaf_bushings
            .iter()
            .chain(&side.clamp_bushings)
            .all(|b| world.bushing(b.unwrap()).is_some()));
    }
    assert_eq!(axle.base.guide, axle.sides[0].balls[0]);
    for (name, documented, stored) in [
        ("getShackleBushingData", 3e7, Some(7e7)),
        ("getClampBushingData", 7e7, Some(7e7)),
        ("getLeafspringBushingData", 7e7, None),
    ] {
        let value = |s: &SaeSpec| match crate::wheeled::SuspensionSpec::Sae(Box::new(s.clone()))
            .getter(name)
        {
            Some(crate::axle::Getter::Bushing(b)) => b.map(|b| b[0]),
            other => panic!("{name}: {other:?}"),
        };
        assert_eq!(value(&spec), Some(documented), "{name}");
        assert_eq!(value(&compiled), stored, "{name}");
    }
    let (axle, ..) = assemble(&compiled, Quat::IDENTITY);
    for side in axle.sides {
        assert!(side.shackle_bushing.is_some() && side.leaf_hinges.iter().all(Option::is_some));
        assert_eq!(side.leaf_bushings, [None; 2]);
    }
}
