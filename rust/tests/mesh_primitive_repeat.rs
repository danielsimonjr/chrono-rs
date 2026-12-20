//! Replay repeated Bullet collision passes on a compound triangular floor.
//! Each Rust step commits the previous contact history. Reset only the probe's
//! pose and rates to reproduce the prescribed placements in Chrono_core.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

fn scene(row: &[&str]) -> (System, usize, f64) {
    let center = if row[1] == "1" { 17. / 32. } else { 0.5 };
    let surface = TriangleMesh::new(
        vec![
            Vec3::ZERO,
            Vec3::X,
            Vec3::Y,
            Vec3::X + Vec3::Y,
            Vec3::new(center, 0.5, 0.),
        ],
        vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]],
    )
    .unwrap();
    let mut floor = Body::new(1., Vec3::ZERO).unwrap();
    floor.fixed = true;
    floor.mesh = Some(CollisionMesh::new(surface).unwrap());
    floor.mesh_sweep_radius = 1. / 32.;
    floor.collision_envelope = row[4].parse().unwrap();

    let margin: f64 = row[3].parse().unwrap();
    let (mut probe, half) = match row[0] {
        "box" => {
            let mut body = Body::cuboid(2., Vec3::ZERO, Vec3::new(0.5, 0.25, 0.375)).unwrap();
            body.mesh_box_margin = margin;
            (body, 0.1875)
        }
        "cylinder" => {
            let mut body = Body::cylinder(2., Vec3::ZERO, 0.1875, 0.5).unwrap();
            body.mesh_cylinder_margin = margin;
            (body, 0.25)
        }
        _ => panic!("unknown primitive"),
    };
    probe.inertia = Vec3::new(1., 1., 1.);
    probe.collision_envelope = row[5].parse().unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let id = if row[2] == "1" {
        let id = world.add_body(probe);
        world.add_body(floor);
        id
    } else {
        world.add_body(floor);
        world.add_body(probe)
    };
    (world, id, half + 1. / 32. - 1. / 512.)
}

#[test]
fn repeated_fan_contacts_preserve_witness_order_across_restore() {
    let rows: Vec<_> = include_str!("mesh-primitive-repeat.csv")
        .lines()
        .skip(1)
        .map(|line| line.split(',').collect::<Vec<_>>())
        .collect();
    let mut scenes = 0;
    let mut contacts = 0;
    for sequence in rows.chunk_by(|a, b| a[..6] == b[..6]) {
        let (mut world, id, z) = scene(&sequence[0]);
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        let mut calls = 0;
        for group in sequence.chunk_by(|a, b| a[6] == b[6]) {
            let row = &group[0];
            let call: usize = row[6].parse().unwrap();
            assert_eq!(call, calls);
            let x = row[7].parse().unwrap();
            let count: usize = row[8].parse().unwrap();
            assert_eq!(group.len(), count.max(1));
            contacts += count;
            let pose = Frame::new(
                Vec3::new(x, 0.5, if call == 4 { z + 1. } else { z }),
                Quat::IDENTITY,
            );
            for system in [&mut world, &mut replay] {
                let body = system.body_mut(id).unwrap();
                body.set_reference_to_world(pose).unwrap();
                body.velocity = Vec3::ZERO;
                body.angular_velocity = Vec3::ZERO;
                let hits = system.contacts().unwrap();
                assert_eq!(hits.len(), count, "{row:?}");
                for (i, (hit, expected)) in hits.iter().zip(group).enumerate() {
                    assert_eq!((hit.a, hit.b), (1 - id, id));
                    assert_eq!(expected[9].parse::<usize>().unwrap(), i);
                    let c = hit.contact;
                    let (a, b, n) = (c.point_a, c.point_b, c.normal);
                    let actual = [c.depth, a.x, a.y, a.z, b.x, b.y, b.z, n.x, n.y, n.z];
                    assert_eq!(expected.len(), 11 + actual.len());
                    for (value, target) in actual.into_iter().zip(&expected[11..]) {
                        assert!(
                            (value - target.parse::<f64>().unwrap()).abs() < 1e-14,
                            "{expected:?}: {value} vs {target}"
                        );
                    }
                }
                system.step(1. / 256.).unwrap();
            }
            let saved = replay.checkpoint().unwrap();
            assert_eq!(saved, world.checkpoint().unwrap());
            replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(saved, replay.checkpoint().unwrap());
            calls += 1;
        }
        assert_eq!(calls, 10);
        scenes += 1;
    }
    assert_eq!(scenes, 16);
    assert_eq!(contacts, 504);
}
