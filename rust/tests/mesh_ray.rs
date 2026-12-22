use chrono_rs::{
    geometry::CollisionMesh,
    math::{Quat, Vec3},
    physics::{Body, RayFilter, System},
    surface::TriangleMesh,
};
use std::f64::consts::PI;

fn body(points: Vec<Vec3>, faces: Vec<[usize; 3]>, sweep: f64, envelope: f64) -> Body {
    let mut b = Body::new(1., Vec3::ZERO).unwrap();
    b.fixed = true;
    b.mesh = Some(CollisionMesh::new(TriangleMesh::new(points, faces).unwrap()).unwrap());
    b.mesh_sweep_radius = sweep;
    b.collision_envelope = envelope;
    b
}

fn scene(index: usize) -> System {
    let mut system = System::new(Vec3::ZERO);
    if index < 2 {
        let vertices = [
            [-1, -1, -1],
            [1, -1, -1],
            [1, 1, -1],
            [-1, 1, -1],
            [-1, -1, 1],
            [1, -1, 1],
            [1, 1, 1],
            [-1, 1, 1],
        ]
        .map(|[x, y, z]| Vec3::new(x as f64, y as f64, z as f64) * 0.1);
        let faces = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        let mut cube = body(
            vertices.to_vec(),
            faces,
            index as f64 * 0.005,
            index as f64 * 0.02,
        );
        cube.orientation =
            Quat::from_axis_angle(Vec3::Z, PI / 6.) * Quat::from_axis_angle(Vec3::Y, PI / 12.);
        system.add_body(cube);
    } else if index == 2 {
        let mut vertices = vec![];
        let mut faces = vec![];
        for j in 0..=16 {
            for i in 0..=16 {
                let x = i as f64 / 8. - 1.;
                let y = j as f64 / 8. - 1.;
                vertices.push(Vec3::new(
                    x,
                    y,
                    0.05 * (3. * x).sin() * (2. * y).cos() + 0.02 * x,
                ));
                if i < 16 && j < 16 {
                    let k = j * 17 + i;
                    faces.extend([[k, k + 1, k + 18], [k, k + 18, k + 17]]);
                }
            }
        }
        system.add_body(body(vertices, faces, 0., 0.));
    } else {
        for (i, (sweep, envelope)) in [(0.03125, 0.03125), (0.125, 0.)].into_iter().enumerate() {
            let mut plane = body(
                vec![Vec3::ZERO, Vec3::X, Vec3::Y],
                vec![[0, 1, 2]],
                sweep,
                envelope,
            );
            plane.position.z = i as f64;
            plane.family = i as u8;
            plane.mask = 1 + 2 * i as u16;
            system.add_body(plane);
        }
    }
    system
}

#[test]
fn original_connected_mesh_ray_tests_and_filter_queries() {
    let scenes = [0, 1, 2, 3].map(scene);
    let mut counts = [0; 4];
    let mut hits = [0; 4];
    for (k, row) in include_str!("mesh-ray.csv").lines().enumerate() {
        let row: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 18);
        let i = row[0] as usize;
        counts[i] += 1;
        let v = |j: usize| Vec3::new(row[j], row[j + 1], row[j + 2]);
        let filter = RayFilter {
            body: (row[1] >= 0.).then_some(row[1] as usize),
            group: row[2] as u16,
            mask: row[3] as u16,
        };
        let hit = scenes[i].ray_hit(v(4), v(7), filter).unwrap();
        assert_eq!(hit.map_or(-1., |h| h.body as f64), row[10], "row {k}");
        if let Some(h) = hit {
            hits[i] += 1;
            let errors = [
                (h.fraction - row[11]).abs(),
                (h.point - v(12)).norm(),
                (h.normal - v(15)).norm(),
            ];
            for (j, e) in errors.into_iter().enumerate() {
                assert!(e <= 1e-7, "row {k} field {j} error {e}");
            }
        }
    }
    assert_eq!(counts, [322, 322, 201, 240]);
    assert_eq!(hits, [226, 272, 201, 84]);
}

#[test]
fn filters_apply_to_fixed_bodies_and_queries_reject_invalid_input() {
    let mut world = scene(3);
    let a = Vec3::new(0.25, 0.25, 2.);
    let b = Vec3::new(0.25, 0.25, -1.);
    let all = RayFilter::default();
    for end in [a, Vec3::X * f64::NAN, Vec3::X * f64::MAX] {
        assert!(world.ray_hit(a, end, all).is_err());
    }
    assert!(world
        .ray_hit(
            a,
            b,
            RayFilter {
                body: Some(2),
                ..all
            }
        )
        .is_err());
    let hit = world.ray_hit(a, b, all).unwrap().unwrap();
    assert_eq!(hit.body, 1);
    assert_eq!(hit.normal, Vec3::Z);
    // Chrono interpolates the endpoints at the scalar hit fraction.
    let t = 7_f32 / 24.;
    assert_eq!(hit.fraction, f64::from(t));
    assert_eq!(hit.point.z, f64::from(2. * (1. - t) - t));
    assert!(world.set_collision_filter(1, 1, 0));
    let next = world.ray_hit(a, b, all).unwrap().unwrap();
    assert_eq!(next.body, 0);
    assert!((next.point.z - 0.03125).abs() < 1e-6);
    assert!(world
        .ray_hit(a, b, RayFilter { mask: 0, ..all })
        .unwrap()
        .is_none());
}

#[test]
fn closest_query_interleaves_meshes_and_moving_primitives() {
    let mut world = scene(3);
    let a = Vec3::new(0.25, 0.25, 2.);
    let b = Vec3::new(0.25, 0.25, -1.);
    let mut sphere = Body::new(1., Vec3::new(0.25, 0.25, 1.5)).unwrap();
    sphere.radius = 0.125;
    sphere.velocity = Vec3::X;
    let sphere_id = world.add_body(sphere);
    let filter = RayFilter::default();
    assert_eq!(
        world.ray_hit(a, b, filter).unwrap().unwrap().body,
        sphere_id
    );
    assert_eq!(world.ray_hit(b, a, filter).unwrap().unwrap().body, 0);
    world.step(0.25).unwrap();
    assert_eq!(world.ray_hit(a, b, filter).unwrap().unwrap().body, 1);
    assert!(world.contact_reports().is_empty());
}
