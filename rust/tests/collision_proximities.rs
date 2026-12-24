use chrono_rs::{
    geometry::{Capsule, CollisionMesh, Cuboid, Cylinder},
    math::Vec3,
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};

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

#[test]
fn fresh_and_retained_overlaps_follow_proxy_order() {
    let mut world = scene();
    use std::sync::{Arc, Mutex};
    let added = Arc::new(Mutex::new(Vec::new()));
    let buffer = added.clone();
    world.register_add_proximity_callback(Some(Arc::new(move |a, b| {
        buffer.lock().unwrap().push((a, b))
    })));
    let mut totals = [0; 2];
    for (index, line) in include_str!("collision-proximities.csv")
        .lines()
        .enumerate()
    {
        let row: Vec<usize> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let k = row[1];
        assert_eq!(&row[..2], &[index % 2, index / 2]);
        for i in [0, 6] {
            world.body_mut(i).unwrap().position = position(i, k);
        }
        let mask = row[2] as u16;
        if world.body(4).unwrap().mask != mask {
            assert!(world.set_collision_filter(4, 1, mask));
        }
        assert_eq!(row.len(), 4 + 2 * row[3]);
        let pairs: Vec<_> = row[4..]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|&[a, b]| (a, b))
            .collect();
        let got = if row[0] == 0 {
            world.collision_proximities().unwrap()
        } else {
            world.update_proximities().unwrap().to_vec()
        };
        assert_eq!(got, pairs, "row {index}");
        let observed = std::mem::take(&mut *added.lock().unwrap());
        if row[0] == 0 {
            assert!(observed.is_empty());
        } else {
            assert_eq!(observed, got);
        }
        totals[row[0]] += got.len();
    }
    assert_eq!(totals, [418, 434]);
    let mut clone = world.clone();
    world.register_add_proximity_callback(None);
    world.update_proximities().unwrap();
    assert!(added.lock().unwrap().is_empty());
    clone.update_proximities().unwrap();
    assert_eq!(&*added.lock().unwrap(), clone.proximities());
}

#[test]
fn explicit_reports_are_transactional_and_stop_on_false() {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.update_proximities().unwrap().is_empty());
    assert_eq!(world.report_proximities(|_, _| unreachable!()), 0);
    for (i, count) in [0, 0, 1, 3].into_iter().enumerate() {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        if i > 0 {
            body.radius = 1.;
        }
        world.add_body(body);
        assert_eq!(world.update_proximities().unwrap().len(), count);
    }
    let ordered = world.proximities().to_vec();
    let mut seen = Vec::new();
    assert_eq!(
        world.report_proximities(|a, b| {
            seen.push((a, b));
            seen.len() < 2
        }),
        2
    );
    assert_eq!(seen, ordered[..2]);
    world.body_mut(1).unwrap().position.x = f64::NAN;
    assert!(world.update_proximities().is_err());
    assert!(world.collision_proximities().is_err());
    assert_eq!(world.proximities(), ordered);
    world.body_mut(1).unwrap().position = Vec3::ZERO;
    assert_eq!(world.update_proximities().unwrap(), ordered);
    world.clear_proximities();
    assert!(world.proximities().is_empty());
    assert_eq!(
        world.update_proximities().unwrap().to_vec(),
        world.collision_proximities().unwrap()
    );
}
