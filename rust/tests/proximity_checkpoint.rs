//! A checkpoint keeps the explicit proximity report and its broadphase history: a restored system reports the same
//! pairs, refuses the same collision filter edits and advances its report as the live one does.
use chrono_rs::{
    geometry::{Capsule, CollisionMesh, Cuboid, Cylinder},
    math::Vec3,
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};

fn spheres() -> System {
    let mut world = System::new(Vec3::ZERO);
    for x in [0., 0.5, 3.] {
        let mut body = Body::new(1., Vec3::new(x, 0., 0.)).unwrap();
        body.radius = 0.4;
        world.add_body(body);
    }
    world
}

#[test]
fn restored_proximities_keep_their_report_and_pending_filter_edits() {
    let mut live = spheres();
    assert_eq!(live.update_proximities().unwrap(), &[(0, 1)]);
    // The reporting tree queues each filter edit of a bound body until its next update, up to 65,536 edits.
    let mut accepted = 0;
    while live.set_collision_filter(0, 1, 0xffff) {
        accepted += 1;
        assert!(accepted <= 1 << 16);
    }
    assert_eq!(accepted, 1 << 16);
    let restored = System::from_checkpoint(&live.checkpoint().unwrap()).unwrap();
    assert_eq!(restored.proximities(), live.proximities());
    for world in [live.clone(), restored.clone()] {
        let mut world = world;
        assert!(!world.set_collision_filter(0, 2, 0xffff));
        assert_eq!(world.bodies()[0].family, 1);
    }
    // Both apply the queued edits on the next update and report the same pairs.
    let (mut a, mut b) = (live, restored);
    a.body_mut(2).unwrap().position.x = 0.9;
    b.body_mut(2).unwrap().position.x = 0.9;
    assert_eq!(
        a.update_proximities().unwrap(),
        b.update_proximities().unwrap()
    );
    assert!(a.set_collision_filter(0, 2, 0xffff) && b.set_collision_filter(0, 2, 0xffff));
}

#[test]
fn a_single_collider_checkpoints_its_report() {
    let mut world = System::new(Vec3::ZERO);
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.radius = 0.5;
    world.add_body(body);
    assert!(world.update_proximities().unwrap().is_empty());
    let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    assert!(restored.proximities().is_empty());
}

// The scene of collision_proximities.rs, with the world replaced by its restored checkpoint after every update: the
// reported pairs, and so the expanded bounds and the staggered removal of the tree, are those of the live world.
#[test]
fn restored_trees_report_the_reference_pairs() {
    let mut world = scene();
    let mut totals = [0; 2];
    for (index, line) in include_str!("collision-proximities.csv")
        .lines()
        .enumerate()
    {
        let row: Vec<usize> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let k = row[1];
        for i in [0, 6] {
            world.body_mut(i).unwrap().position = position(i, k);
        }
        let mask = row[2] as u16;
        if world.body(4).unwrap().mask != mask {
            assert!(world.set_collision_filter(4, 1, mask));
        }
        let pairs: Vec<_> = row[4..].chunks(2).map(|c| (c[0], c[1])).collect();
        let got = if row[0] == 0 {
            world.collision_proximities().unwrap()
        } else {
            world.update_proximities().unwrap().to_vec()
        };
        assert_eq!(got, pairs, "row {index}");
        totals[row[0]] += got.len();
        world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        if row[0] == 1 {
            assert_eq!(world.proximities(), got, "restored row {index}");
        }
    }
    assert_eq!(totals, [418, 434]);
}

fn position(i: usize, k: usize) -> Vec3 {
    let x = -1. + k.min(32 - k) as f64 * 0.125;
    match i {
        0 => Vec3::new(x, 0., 0.),
        1 => Vec3::new(-0.5, 0., 0.125),
        3 => Vec3::new(0.125, -0.25, 0.25),
        4 => Vec3::new(0., 0.25, 0.125),
        5 => Vec3::new(0.625, 0.25, 0.),
        6 => Vec3::new(-0.5 * x, 0., 0.25),
        _ => Vec3::new(0.75, -0.375, 0.125),
    }
}

fn scene() -> System {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_nsc(Some(Nsc::default())));
    for i in 0..8 {
        let mut body = Body::new(1., position(i, 0)).unwrap();
        body.fixed = i % 3 != 0;
        body.collision_envelope = (i % 2) as f64 * 0.015625;
        body.family = (i % 3) as u8;
        body.mask = if i == 7 { 5 } else { 7 };
        match i {
            0 | 6 => {
                let p = |x, y| Vec3::new(x, y, 0.);
                let surface = TriangleMesh::new(
                    vec![p(-0.5, -0.25), p(0.5, -0.25), p(0.5, 0.25), p(-0.5, 0.25)],
                    vec![[0, 1, 2], [0, 2, 3]],
                )
                .unwrap();
                body.mesh = CollisionMesh::new(surface);
                body.mesh_sweep_radius = 0.0625;
            }
            1 => body.cuboid = Cuboid::new(Vec3::new(0.75, 0.5, 0.5)),
            2 => {}
            3 => body.capsule = Capsule::new(0.1875, 0.625),
            5 => body.cylinder = Cylinder::new(0.3125, 0.5),
            _ => body.radius = 0.375,
        }
        world.add_body(body);
    }
    world
}
