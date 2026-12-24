//! Replay mesh-rounded-repeat.sh. Only the fan contacts the rounded probes.
//! Reset all three moving bodies before each pass, preserving dispatcher history.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

fn scene(row: &[&str]) -> System {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    for kind in row[0].chars() {
        let mut body = Body::new(2., Vec3::ZERO).unwrap();
        // mesh-rounded-repeat.sh uses no envelope unless the case sets one.
        body.collision_envelope = 0.;
        let envelope = match kind {
            'm' => {
                let corner = Vec3::X + Vec3::Y;
                let surface = TriangleMesh::new(
                    vec![Vec3::ZERO, Vec3::X, Vec3::Y, corner, 0.5 * corner],
                    vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]],
                )
                .unwrap();
                body.mesh = Some(CollisionMesh::new(surface).unwrap());
                body.mesh_sweep_radius = 1. / 32.;
                row[1]
            }
            's' => {
                body.radius = 0.1875;
                row[2]
            }
            'c' => {
                body = Body::capsule(2., Vec3::ZERO, 0.125, 0.375).unwrap();
                row[3]
            }
            _ => panic!("unknown body {kind}"),
        };
        body.collision_envelope = envelope.parse().unwrap();
        body.inertia = Vec3::new(1., 1., 1.);
        body.family = u8::from(kind != 'm');
        body.mask = if kind == 'm' { 0x7fff } else { 0x7ffd };
        world.add_body(body);
    }
    world
}

fn place(world: &mut System, ids: [usize; 3], row: &[&str]) {
    let value = |i: usize| row[i].parse::<f64>().unwrap();
    let capsule_rotation = Quat::new(value(14), value(15), value(16), value(17));
    for (id, start) in ids.into_iter().zip([5, 8, 11]) {
        let center = Vec3::new(value(start), value(start + 1), value(start + 2));
        let rotation = if id == ids[2] {
            capsule_rotation
        } else {
            Quat::IDENTITY
        };
        let body = world.body_mut(id).unwrap();
        body.set_reference_to_world(Frame::new(center, rotation))
            .unwrap();
        body.velocity = Vec3::ZERO;
        body.angular_velocity = Vec3::ZERO;
    }
}

#[test]
fn rounded_contacts_follow_dispatcher_order_across_restore() {
    let rows: Vec<_> = include_str!("mesh-rounded-repeat.csv")
        .lines()
        .skip(1)
        .map(|line| line.split(',').collect::<Vec<_>>())
        .collect();
    let mut scenes = std::collections::BTreeSet::new();
    for sequence in rows.chunk_by(|a, b| a[..4] == b[..4]) {
        let order = sequence[0][0];
        assert!(scenes.insert(&sequence[0][..4]));
        let ids = ['m', 's', 'c'].map(|name| order.find(name).unwrap());
        let mut world = scene(&sequence[0]);
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        let mut calls = 0;
        for group in sequence.chunk_by(|a, b| a[4] == b[4]) {
            let row = &group[0];
            assert_eq!(row[4].parse::<usize>().unwrap(), calls);
            let count = row[18].parse::<usize>().unwrap();
            assert_eq!(group.len(), count.max(1));
            if count == 0 {
                assert_eq!(&row[19..22], ["-1", "none", "-1"]);
            }
            for system in [&mut world, &mut replay] {
                place(system, ids, row);
                let hits = system.contacts().unwrap();
                assert_eq!(hits.len(), count, "{row:?}");
                for (i, (hit, expected)) in hits.iter().zip(group).enumerate() {
                    assert_eq!(expected[19].parse::<usize>().unwrap(), i);
                    let probe = match expected[20] {
                        "sphere" => ids[1],
                        "capsule" => ids[2],
                        other => panic!("unknown shape {other}"),
                    };
                    assert_eq!((hit.a, hit.b), (ids[0], probe), "{expected:?}");
                    let c = hit.contact;
                    let (a, b, n) = (c.point_a, c.point_b, c.normal);
                    let observed = [c.depth, a.x, a.y, a.z, b.x, b.y, b.z, n.x, n.y, n.z];
                    assert_eq!(expected.len(), 22 + observed.len());
                    for (value, target) in observed.into_iter().zip(&expected[22..]) {
                        assert!(
                            (value - target.parse::<f64>().unwrap()).abs() < 1e-14,
                            "{expected:?}: {value} vs {target}"
                        );
                    }
                }
                system.step(1. / 256.).unwrap();
            }
            let saved = world.checkpoint().unwrap();
            assert_eq!(saved, replay.checkpoint().unwrap());
            replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), saved);
            calls += 1;
        }
        assert_eq!(calls, 12);
    }
    assert_eq!(scenes.len(), 12);
}

#[test]
fn breaking_distance_cannot_create_a_separated_triangle_proxy() {
    // mesh-sphere.sh and mesh-capsule.sh: a 1/128 m axial gap is inside
    // the breaking threshold but the initial Bullet bounds do not touch.
    for capsule in [false, true] {
        for reverse in [false, true] {
            let mut world = System::new(Vec3::ZERO);
            world.mesh_contact_mode = MeshContactMode::Scalar;
            world.joint_solver = Solver::BarzilaiBorweinContact;
            assert!(world.set_nsc(Some(Nsc::default())));
            let mut floor = Body::new(1., Vec3::ZERO).unwrap();
            // mesh-sphere.sh and mesh-capsule.sh set the envelope of each case; these cases use 0.
            floor.collision_envelope = 0.;
            floor.fixed = true;
            floor.mesh_sweep_radius = 1. / 32.;
            let triangle = TriangleMesh::new(
                vec![Vec3::ZERO, 2. * Vec3::X, 2. * Vec3::Y],
                vec![[0, 1, 2]],
            )
            .unwrap();
            floor.mesh = Some(CollisionMesh::new(triangle).unwrap());
            let z = if capsule { 0.5 } else { 0.25 };
            let center = Vec3::new(0.5, 0.5, z + 5. / 128.);
            let probe = if capsule {
                let mut capsule = Body::capsule(2., center, 0.25, 0.5).unwrap();
                // mesh-sphere.sh and mesh-capsule.sh set the envelope of each case; these cases use 0.
                capsule.collision_envelope = 0.;
                capsule
            } else {
                let mut sphere = Body::new(2., center).unwrap();
                // mesh-sphere.sh and mesh-capsule.sh set the envelope of each case; these cases use 0.
                sphere.collision_envelope = 0.;
                sphere.radius = 0.25;
                sphere
            };
            let mut bodies = [floor, probe];
            if reverse {
                bodies.reverse();
            }
            for body in bodies {
                world.add_body(body);
            }
            assert!(world.contacts().unwrap().is_empty());
            let id = usize::from(!reverse);
            world.body_mut(id).unwrap().position.z -= 2. / 128.;
            assert_eq!(world.contacts().unwrap().len(), 1);
        }
    }
}
