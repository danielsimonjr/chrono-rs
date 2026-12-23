use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

#[derive(Clone, Copy, PartialEq)]
pub enum Probe {
    Box,
    Cylinder,
}

fn scene(order: &str, direct: bool, probes: [Probe; 2], labels: [char; 2]) -> System {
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
    // mesh-mixed-direct.sh uses no envelope, and a margin only on direct pairs.
    floor.collision_envelope = 0.;

    for kind in order.chars() {
        if kind == '-' {
            let mut anchor = Body::new(1., Vec3::ZERO).unwrap();
            anchor.fixed = true;
            anchor.collision_envelope = 0.;
            world.add_body(anchor);
            continue;
        }
        if kind == 'm' {
            world.add_body(floor.clone());
            continue;
        }
        let second = kind == labels[1];
        let shape = probes[usize::from(second)];
        let mut body = match (shape, second) {
            (Probe::Box, false) => Body::cuboid(2., Vec3::ZERO, Vec3::new(0.5, 0.25, 0.375)),
            (Probe::Box, true) => Body::cuboid(2., Vec3::ZERO, Vec3::new(0.375, 0.375, 0.5)),
            (Probe::Cylinder, false) => Body::cylinder(2., Vec3::ZERO, 0.25, 0.375),
            (Probe::Cylinder, true) => Body::cylinder(2., Vec3::ZERO, 0.1875, 0.5),
        }
        .unwrap();
        body.inertia = Vec3::new(1., 1., 1.);
        (
            body.collision_envelope,
            body.mesh_box_margin,
            body.mesh_cylinder_margin,
        ) = (0., 0., 0.);
        if direct {
            body.mask = 0x7fff;
            match shape {
                Probe::Box => body.mesh_box_margin = 1. / 128.,
                Probe::Cylinder => body.mesh_cylinder_margin = 1. / 128.,
            }
        } else {
            body.family = 1;
            body.mask = 0x7ffd;
        }
        world.add_body(body);
    }
    world
}

fn place(world: &mut System, id: usize, x: f64, y: f64, half_height: f64, rotation: Quat) {
    let body = world.body_mut(id).unwrap();
    let center = Vec3::new(x, y, half_height + 1. / 32. - 1. / 512.);
    body.set_reference_to_world(Frame::new(center, rotation))
        .unwrap();
    body.velocity = Vec3::ZERO;
    body.angular_velocity = Vec3::ZERO;
}

// Same-shape fixtures add a rotation flag after the insertion order. The
// filtered fixture omits the second Y coordinate and keeps it at 0.5.
pub fn replay(csv: &str, passes: usize, probes: [Probe; 2]) -> usize {
    let rows = replay_layout(csv, passes, probes, false);
    if csv.lines().next().unwrap().contains(",pair,") {
        assert_eq!(replay_layout(csv, passes, probes, true), rows);
    }
    rows
}

fn replay_layout(csv: &str, passes: usize, probes: [Probe; 2], anchors: bool) -> usize {
    let mut lines = csv.lines();
    let direct = lines.next().unwrap().contains(",pair,");
    let same = probes[0] == probes[1];
    let labels = if same { ['a', 'b'] } else { ['b', 'c'] };
    let call = if same { 2 } else { 1 };
    let prefix = call + if direct { 4 } else { 3 };
    let rows: Vec<_> = lines
        .map(|line| line.split(',').collect::<Vec<_>>())
        .collect();
    let mut orders = std::collections::BTreeSet::new();
    for sequence in rows.chunk_by(|a, b| a[..call] == b[..call]) {
        let order = sequence[0][0];
        let rotated = same && sequence[0][1] == "1";
        assert!(orders.insert((order, rotated)));
        // Match the four fixed bodies inserted by mesh-mixed-direct.sh.
        // The character offsets in this layout are the public body IDs.
        let layout = anchors.then(|| order.replace("", "-"));
        let order = layout.as_deref().unwrap_or(order);
        let floor = order.find('m').unwrap();
        let [first, second] = labels.map(|k| order.find(k).unwrap());
        let rotation = if rotated {
            let axis = match probes[1] {
                Probe::Box => Vec3::Z,
                Probe::Cylinder => Vec3::Y,
            };
            Quat::from_axis_angle(axis, 0.125)
        } else {
            Quat::IDENTITY
        };
        let mut world = scene(order, direct, probes, labels);
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        let mut calls = 0;
        for group in sequence.chunk_by(|a, b| a[call] == b[call]) {
            let row = &group[0];
            assert_eq!(row[call].parse::<usize>().unwrap(), calls);
            assert_eq!(row[prefix].parse::<usize>().unwrap(), group.len());
            let first_x = row[call + 1].parse().unwrap();
            let second_x = row[call + 2].parse().unwrap();
            let second_y = if direct {
                row[call + 3].parse().unwrap()
            } else {
                0.5
            };
            for system in [&mut world, &mut replay] {
                // Reset motion, leaving the shared dispatcher slots intact.
                place(system, first, first_x, 0.5, 0.1875, Quat::IDENTITY);
                place(system, second, second_x, second_y, 0.25, rotation);
                let hits = system.contacts().unwrap();
                assert_eq!(hits.len(), group.len(), "{row:?}");
                for (i, (hit, expected)) in hits.iter().zip(group).enumerate() {
                    let fields = &expected[prefix..];
                    assert_eq!(fields[1].parse::<usize>().unwrap(), i);
                    let pair = match fields[2] {
                        "box" | "ma" => (floor, first),
                        "mb" if !same => (floor, first),
                        "cylinder" | "mc" | "mb" => (floor, second),
                        "cb" => (second, first),
                        "ab" if first < second => (first, second),
                        "ba" if second < first => (second, first),
                        other => panic!("unexpected pair {other} for order {order}"),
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
    assert_eq!(orders.len(), if same { 12 } else { 6 });
    rows.len()
}
