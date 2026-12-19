use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

fn scene(order: &str, direct: bool) -> System {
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

    for kind in order.chars() {
        let mut body = match kind {
            'm' => floor.clone(),
            'b' => Body::cuboid(2., Vec3::ZERO, Vec3::new(0.5, 0.25, 0.375)).unwrap(),
            'c' => Body::cylinder(2., Vec3::ZERO, 0.1875, 0.5).unwrap(),
            _ => panic!("unknown body {kind}"),
        };
        body.mask = 0x7fff;
        if kind != 'm' {
            body.inertia = Vec3::new(1., 1., 1.);
            if direct {
                if kind == 'b' {
                    body.mesh_box_margin = 1. / 128.;
                } else {
                    body.mesh_cylinder_margin = 1. / 128.;
                }
            } else {
                body.family = 1;
                body.mask = 0x7ffd;
            }
        }
        world.add_body(body);
    }
    world
}

fn place(world: &mut System, id: usize, x: f64, y: f64, half_height: f64) {
    let body = world.body_mut(id).unwrap();
    let center = Vec3::new(x, y, half_height + 1. / 32. - 1. / 512.);
    body.set_reference_to_world(Frame::new(center, Quat::IDENTITY))
        .unwrap();
    body.velocity = Vec3::ZERO;
    body.angular_velocity = Vec3::ZERO;
}

// Each row starts with insertion order, pass number and prescribed positions.
// The direct-contact fixture adds cylinder Y and names both sides of each pair.
pub fn replay(csv: &str, passes: usize) -> usize {
    let mut lines = csv.lines();
    let direct = lines.next().unwrap().split(',').nth(4) == Some("cylinderY");
    let prefix = if direct { 5 } else { 4 };
    let rows: Vec<_> = lines
        .map(|line| line.split(',').collect::<Vec<_>>())
        .collect();
    let mut orders = std::collections::BTreeSet::new();
    for sequence in rows.chunk_by(|a, b| a[0] == b[0]) {
        let order = sequence[0][0];
        assert!(orders.insert(order));
        let [floor, cuboid, cylinder] = ['m', 'b', 'c'].map(|k| order.find(k).unwrap());
        let mut world = scene(order, direct);
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        let mut calls = 0;
        for group in sequence.chunk_by(|a, b| a[1] == b[1]) {
            let row = &group[0];
            assert_eq!(row[1].parse::<usize>().unwrap(), calls);
            assert_eq!(row[prefix].parse::<usize>().unwrap(), group.len());
            let cylinder_y = if direct { row[4].parse().unwrap() } else { 0.5 };
            for system in [&mut world, &mut replay] {
                // Reset motion, leaving the shared dispatcher slots intact.
                place(system, cuboid, row[2].parse().unwrap(), 0.5, 0.1875);
                place(system, cylinder, row[3].parse().unwrap(), cylinder_y, 0.25);
                let hits = system.contacts().unwrap();
                assert_eq!(hits.len(), group.len(), "{row:?}");
                for (i, (hit, expected)) in hits.iter().zip(group).enumerate() {
                    let fields = &expected[prefix..];
                    assert_eq!(fields[1].parse::<usize>().unwrap(), i);
                    let pair = match fields[2] {
                        "box" | "mb" => (floor, cuboid),
                        "cylinder" | "mc" => (floor, cylinder),
                        "cb" if direct => (cylinder, cuboid),
                        other => panic!("unknown pair {other}"),
                    };
                    assert_eq!((hit.a, hit.b), pair, "{expected:?}");
                    let c = hit.contact;
                    let (a, b, n) = (c.point_a, c.point_b, c.normal);
                    let actual = [c.depth, a.x, a.y, a.z, b.x, b.y, b.z, n.x, n.y, n.z];
                    assert_eq!(fields.len(), actual.len() + 4);
                    for (value, target) in actual.into_iter().zip(&fields[4..]) {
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
        assert_eq!(calls, passes);
    }
    assert_eq!(orders.len(), 6);
    rows.len()
}
