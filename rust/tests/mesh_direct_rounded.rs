//! Repeated direct contacts in the scalar mesh dispatcher. The distant
//! fixed mesh selects this path without adding witnesses to either probe.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

fn sphere(radius: f64) -> Body {
    let mut body = Body::new(2., Vec3::ZERO).unwrap();
    body.radius = radius;
    body
}

fn scene(row: &[&str]) -> (System, usize, usize) {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));

    let corner = Vec3::X + Vec3::Y;
    let surface = TriangleMesh::new(
        vec![Vec3::ZERO, Vec3::X, Vec3::Y, corner, 0.5 * corner],
        vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]],
    )
    .unwrap();
    let mut floor = Body::new(1., Vec3::new(0., 0., -4.)).unwrap();
    floor.mesh = Some(CollisionMesh::new(surface).unwrap());
    floor.mesh_sweep_radius = 1. / 32.;
    floor.fixed = true;
    floor.mask = 0x7fff;
    world.add_body(floor);

    let (first, second) = row[0].split_once('-').unwrap();
    let mut a = match first {
        "sphere" => sphere(0.125),
        "capsule" => Body::capsule(2., Vec3::ZERO, 0.125, 0.375).unwrap(),
        _ => panic!("unknown shape {first}"),
    };
    let mut b = match second {
        "sphere" => sphere(0.1875),
        "capsule" => Body::capsule(2., Vec3::ZERO, 0.1875, 0.5).unwrap(),
        "box" => {
            let mut body = Body::cuboid(2., Vec3::ZERO, Vec3::new(0.5, 0.375, 0.5)).unwrap();
            body.mesh_box_margin = 1. / 128.;
            body
        }
        "cylinder" => {
            let mut body = Body::cylinder(2., Vec3::ZERO, 0.25, 0.5).unwrap();
            body.mesh_cylinder_margin = 1. / 128.;
            body
        }
        _ => panic!("unknown shape {second}"),
    };
    for (body, envelope) in [(&mut a, row[2]), (&mut b, row[3])] {
        body.inertia = Vec3::new(1., 1., 1.);
        body.mask = 0x7fff;
        body.collision_envelope = envelope.parse().unwrap();
    }
    let (id_a, id_b) = if row[1] == "1" {
        let id_b = world.add_body(b);
        (world.add_body(a), id_b)
    } else {
        (world.add_body(a), world.add_body(b))
    };
    (world, id_a, id_b)
}

fn replay_fixture(csv: &str, scene_count: usize, call_count: usize) -> usize {
    let rows: Vec<_> = csv
        .lines()
        .skip(1)
        .map(|line| line.split(',').collect::<Vec<_>>())
        .collect();
    let mut witnesses = 0;
    let mut scenes = std::collections::BTreeSet::new();
    for sequence in rows.chunk_by(|a, b| a[..4] == b[..4]) {
        assert!(scenes.insert(&sequence[0][..4]));
        let (mut world, a, b) = scene(&sequence[0]);
        // The public order is cylinder, box, capsule, sphere with lower body
        // ID first for equal shapes. The fixture always reports probe A first.
        let rank = |shape| match shape {
            "cylinder" => 0,
            "box" => 1,
            "capsule" => 2,
            "sphere" => 3,
            _ => unreachable!(),
        };
        let (first, second) = sequence[0][0].split_once('-').unwrap();
        let swap = (rank(first), a) > (rank(second), b);
        let pair = if swap { (b, a) } else { (a, b) };
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        let mut calls = 0;
        for group in sequence.chunk_by(|a, b| a[4] == b[4]) {
            let row = &group[0];
            assert_eq!(row[4].parse::<usize>().unwrap(), calls);
            let value = |i: usize| row[i].parse::<f64>().unwrap();
            let pose = Frame::new(
                Vec3::new(value(5), value(6), value(7)),
                Quat::new(value(8), value(9), value(10), value(11)),
            );
            let count = row[12].parse::<usize>().unwrap();
            assert_eq!(group.len(), count.max(1));
            witnesses += count;
            if count == 0 {
                assert_eq!(row[13], "-1");
            }
            for system in [&mut world, &mut replay] {
                for (id, frame) in [(a, pose), (b, Frame::IDENTITY)] {
                    let body = system.body_mut(id).unwrap();
                    body.set_reference_to_world(frame).unwrap();
                    body.velocity = Vec3::ZERO;
                    body.angular_velocity = Vec3::ZERO;
                }
                let hits = system.contacts().unwrap();
                assert_eq!(hits.len(), count, "{row:?}");
                for (ordinal, (hit, expected)) in hits.iter().zip(group).enumerate() {
                    assert_eq!(expected[13].parse::<usize>().unwrap(), ordinal);
                    assert_eq!((hit.a, hit.b), pair, "{expected:?}");
                    let c = hit.contact;
                    let (p, q, n) = if swap {
                        (c.point_b, c.point_a, -c.normal)
                    } else {
                        (c.point_a, c.point_b, c.normal)
                    };
                    let observed = [c.depth, p.x, p.y, p.z, q.x, q.y, q.z, n.x, n.y, n.z];
                    assert_eq!(expected.len(), 14 + observed.len());
                    for (actual, target) in observed.into_iter().zip(&expected[14..]) {
                        assert!(
                            (actual - target.parse::<f64>().unwrap()).abs() < 1e-14,
                            "{expected:?}: {actual} vs {target}"
                        );
                    }
                }
                system.step(1. / 256.).unwrap();
            }
            let saved = world.checkpoint().unwrap();
            assert_eq!(replay.checkpoint().unwrap(), saved);
            replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), saved);
            calls += 1;
        }
        assert_eq!(calls, call_count);
    }
    assert_eq!(scenes.len(), scene_count);
    witnesses
}

#[test]
fn rounded_direct_contacts_match_cpp_with_and_without_restart() {
    assert_eq!(
        replay_fixture(include_str!("mesh-direct-rounded.csv"), 12, 12),
        122
    );
}

#[test]
fn specialized_direct_contacts_match_cpp_with_and_without_restart() {
    assert_eq!(
        replay_fixture(include_str!("mesh-direct-special.csv"), 16, 16),
        222
    );
}
