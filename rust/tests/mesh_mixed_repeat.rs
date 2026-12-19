//! Compare Bullet's shared dispatcher order against mesh-mixed-repeat.sh.
//! The probes overlap one another but their family masks admit only the floor.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

fn scene(order: &str) -> System {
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
    let mut floor = Body::new(1., Vec3::ZERO).unwrap();
    floor.mesh = Some(CollisionMesh::new(surface).unwrap());
    floor.mesh_sweep_radius = 1. / 32.;
    floor.fixed = true;
    floor.mask = 0x7fff;
    for kind in order.chars() {
        let mut body = match kind {
            'm' => floor.clone(),
            'b' => Body::cuboid(2., Vec3::ZERO, Vec3::new(0.5, 0.25, 0.375)).unwrap(),
            'c' => Body::cylinder(2., Vec3::ZERO, 0.1875, 0.5).unwrap(),
            _ => panic!("unknown body {kind}"),
        };
        if kind != 'm' {
            body.inertia = Vec3::new(1., 1., 1.);
            body.family = 1;
            body.mask = 0x7ffd;
        }
        world.add_body(body);
    }
    world
}

fn place(world: &mut System, id: usize, x: f64, half_height: f64) {
    let body = world.body_mut(id).unwrap();
    let center = Vec3::new(x, 0.5, half_height + 1. / 32. - 1. / 512.);
    body.set_reference_to_world(Frame::new(center, Quat::IDENTITY))
        .unwrap();
    body.velocity = Vec3::ZERO;
    body.angular_velocity = Vec3::ZERO;
}

#[test]
fn mixed_fan_preserves_interleaved_contacts_across_restore() {
    let rows: Vec<_> = include_str!("mesh-mixed-repeat.csv")
        .lines()
        .skip(1)
        .map(|line| line.split(',').collect::<Vec<_>>())
        .collect();
    let mut orders = std::collections::BTreeSet::new();
    for sequence in rows.chunk_by(|a, b| a[0] == b[0]) {
        let order = sequence[0][0];
        assert!(orders.insert(order));
        let [floor, cuboid, cylinder] = ['m', 'b', 'c'].map(|k| order.find(k).unwrap());
        let mut world = scene(order);
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        let mut calls = 0;
        for group in sequence.chunk_by(|a, b| a[1] == b[1]) {
            let row = &group[0];
            assert_eq!(row[1].parse::<usize>().unwrap(), calls);
            assert_eq!(row[4].parse::<usize>().unwrap(), group.len());
            for system in [&mut world, &mut replay] {
                // Only reset motion. The two probes share a persistent set
                // of manifold slots through alternating partial overlaps.
                place(system, cuboid, row[2].parse().unwrap(), 0.1875);
                place(system, cylinder, row[3].parse().unwrap(), 0.25);
                let hits = system.contacts().unwrap();
                assert_eq!(hits.len(), group.len(), "{row:?}");
                for (i, (hit, expected)) in hits.iter().zip(group).enumerate() {
                    assert_eq!(expected[5].parse::<usize>().unwrap(), i);
                    let id = match expected[6] {
                        "box" => cuboid,
                        "cylinder" => cylinder,
                        other => panic!("unknown probe {other}"),
                    };
                    assert_eq!((hit.a, hit.b), (floor, id), "{expected:?}");
                    let c = hit.contact;
                    let (a, b, n) = (c.point_a, c.point_b, c.normal);
                    let actual = [c.depth, a.x, a.y, a.z, b.x, b.y, b.z, n.x, n.y, n.z];
                    assert_eq!(expected.len(), actual.len() + 8);
                    for (value, target) in actual.into_iter().zip(&expected[8..]) {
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
        assert_eq!(calls, 9);
    }
    assert_eq!(orders.len(), 6);
    assert_eq!(rows.len(), 384);
}
