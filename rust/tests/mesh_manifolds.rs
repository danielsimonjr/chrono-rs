//! Callback order as the paired edges leave and reenter the broadphase.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};
use std::sync::{Arc, Mutex};

fn scene(mode: usize, reverse: bool) -> System {
    let mut w = System::new(Vec3::ZERO);
    w.joint_solver = Solver::ChronoPsor;
    w.mesh_contact_mode = MeshContactMode::Scalar;
    assert!(w.set_nsc(Some(Nsc::default())));
    for i in 0..3 {
        let role = if reverse { 2 - i } else { i };
        let mut b = Body::new(1., Vec3::ZERO).unwrap();
        b.fixed = role == 0;
        if mode == 3 && role != 0 {
            b.radius = 0.0625;
        } else {
            let p = Vec3::new;
            let mut f = vec![[0, 1, 2]];
            let v = if role == 0 {
                if mode == 0 {
                    vec![p(-2., -2., 0.), p(2., -2., 0.), p(0., 2., 0.)]
                } else {
                    f.push([0, 2, 3]);
                    vec![
                        p(-2., -2., 0.),
                        p(2., -2., 0.),
                        p(2., 2., 0.),
                        p(-2., 2., 0.),
                    ]
                }
            } else {
                let mut v = vec![p(0., -0.125, 0.), p(0., 0.125, 0.), p(0.25, 0., 0.25)];
                if mode == 2 {
                    v.push(p(-0.25, 0., 0.25));
                    f.push([1, 0, 3]);
                }
                v
            };
            b.mesh = CollisionMesh::new(TriangleMesh::new(v, f).unwrap());
            b.mesh_sweep_radius = 0.0625;
        }
        w.add_body(b);
    }
    w
}

#[test]
fn empty_manifolds_and_child_callbacks() {
    let mut totals = [0; 3];
    let mut world = System::default();
    let log = Arc::new(Mutex::new(Vec::<[usize; 3]>::new()));
    for (i, line) in include_str!("mesh-manifolds.csv").lines().enumerate() {
        let row: Vec<usize> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let (mode, rev, k) = (row[0], row[1], row[2]);
        assert_eq!(i, mode * 66 + rev * 33 + k);
        assert_eq!(row.len(), 4 + 3 * row[3]);
        let expected = row[4..].as_chunks::<3>().0;
        if k == 0 {
            world = scene(mode, rev == 1);
            let pairs = log.clone();
            let points = log.clone();
            world.register_broadphase_callback(Some(Arc::new(move |a, b| {
                pairs.lock().unwrap().push([a, b, 0]);
                true
            })));
            world.register_narrowphase_callback(Some(Arc::new(move |a, b, _| {
                let mut entries = points.lock().unwrap();
                let last = entries.last_mut().unwrap();
                assert_eq!(last[..2], [a, b]);
                last[2] += 1;
                false
            })));
        }
        let x = k.min(32 - k) as f64 / 8. - 1.;
        let z = [
            0.1171875, 0.125, 0.12890625, 0.140625, 0.1875, 0.5, 0.125, 0.1171875,
        ];
        world.body_mut(1).unwrap().position = Vec3::new(x, -0.625, z[k % 8]);
        world.body_mut(2 - 2 * rev).unwrap().position = Vec3::new(-x, 0.625, z[(k + 3) % 8]);
        let (hits, slots) = world.contact_manifolds().unwrap();
        let preview: Vec<_> = slots.iter().map(|s| [s.a, s.b, s.indices.len()]).collect();
        assert_eq!(
            hits.len(),
            slots.iter().map(|s| s.indices.len()).sum::<usize>()
        );
        assert_eq!(preview, expected, "row {i}");
        world.step(1. / 2048.).unwrap();
        assert!(world.contact_reports().is_empty());
        let mut events = log.lock().unwrap();
        assert_eq!(events.as_slice(), expected, "callbacks row {i}");
        for &[_, _, n] in events.iter() {
            totals[0] += 1;
            totals[1] += n;
            totals[2] += usize::from(n == 0);
        }
        events.clear();
    }
    assert_eq!(totals, [626, 282, 442]);
}

#[test]
fn dispatcher_indices_survive_resistance_sort_and_direct_contacts() {
    let mut world = scene(1, false);
    for (id, x) in [(1, -0.75), (2, 0.75)] {
        world.body_mut(id).unwrap().position = Vec3::new(x, 0., 0.1171875);
    }
    for id in [0, 1] {
        world.body_mut(id).unwrap().resistance.rolling = 0.01;
    }
    for x in [8., 8.25] {
        let mut ball = Body::new(1., Vec3::new(x, 0., 0.)).unwrap();
        ball.radius = 0.25;
        world.add_body(ball);
    }
    let (hits, slots) = world.contact_manifolds().unwrap();
    assert_eq!(hits.len(), 5);
    // The rolling pair enters the solver after the sliding pairs.
    assert!(hits[3..].iter().all(|h| h.a.max(h.b) == 1));
    let mut visited = Vec::new();
    for slot in slots {
        for (point, &i) in slot.indices.iter().enumerate() {
            let hit = slot.witness(hits, point).unwrap();
            assert_eq!((hit.a, hit.b), (slot.a, slot.b));
            let c = hit.contact;
            let gap = (c.point_b - c.point_a).dot(c.normal);
            assert!((gap - c.depth).abs() < 1e-6);
            visited.push(i);
        }
        assert!(slot.witness(hits, slot.indices.len()).is_none());
    }
    visited.sort_unstable();
    assert_eq!(visited, [0, 1, 2, 3, 4]);
}
