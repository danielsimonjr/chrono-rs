//! ChTriangle plane queries and ChUtilsGeometry nearest witnesses.
use chrono_rs::{
    math::Vec3,
    surface::{ClosestPoint, SurfaceIndex, Triangle, TriangleMesh},
};

fn grid(warp: bool) -> Vec<Vec3> {
    (0..7)
        .flat_map(|j| {
            (0..9).map(move |i| {
                Vec3::new(
                    i as f64,
                    j as f64,
                    if warp { (i * j % 5) as f64 / 8. } else { 0. },
                )
            })
        })
        .collect()
}

fn tree() -> SurfaceIndex {
    let faces = (0..6)
        .flat_map(|j| {
            (0..8).flat_map(move |i| {
                let k = j * 9 + i;
                [[k, k + 1, k + 9], [k + 10, k + 9, k + 1]]
            })
        })
        .collect();
    SurfaceIndex::new(TriangleMesh::new(grid(false), faces).unwrap())
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 2e-14, "{a} vs {b}");
}
fn vector(a: Vec3, b: Vec3) {
    near((a - b).norm(), 0.);
}
fn check(hit: ClosestPoint, vertices: [Vec3; 3], row: &[f64]) {
    vector(hit.point, Vec3::new(row[36], row[37], row[38]));
    near(hit.distance, row[39]);
    let [a, b, c] = vertices;
    let [x, y, z] = hit.weights;
    assert!(hit.weights.iter().all(|x| (0.0..=1.).contains(x)));
    near(x + y + z, 1.);
    vector(a * x + b * y + c * z, hit.point);
}

#[test]
fn original_cpp_triangle_and_mesh_scan() {
    let mut index = tree();
    let mut stage = -1;
    let rows = include_str!("core-triangle.csv").lines();
    assert_eq!(rows.clone().count(), 264);
    for (line, s) in rows.enumerate() {
        let row: Vec<f64> = s.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 40);
        let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let vertices = [xyz(2), xyz(5), xyz(8)];
        let p = xyz(11);
        let q = Triangle(vertices).query(p).unwrap();
        assert_eq!(q.bounds.min, xyz(14));
        assert_eq!(q.bounds.max, xyz(17));
        vector(q.barycenter, xyz(20));
        near(q.area, row[23]);
        assert_eq!(q.degenerate, row[24] != 0.);
        assert_eq!(q.normal.is_some(), row[25] != 0.);
        assert_eq!(q.plane.is_some(), q.normal.is_some());
        if let Some(plane) = q.plane {
            vector(q.normal.unwrap(), xyz(26));
            near(plane.height, row[29]);
            near(plane.uv[0], row[30]);
            near(plane.uv[1], row[31]);
            assert_eq!(plane.inside, row[32] != 0., "row {line}");
            vector(plane.point, xyz(33));
        }
        check(q.closest, vertices, &row);
        if row[0] < 0. {
            continue;
        }
        if stage != row[0] as i32 {
            stage = row[0] as i32;
            index.refit(grid(stage == 1)).unwrap();
        }
        let hit = index.closest(p).unwrap();
        let chosen = index.mesh().faces()[hit.face].map(|i| index.mesh().vertices()[i]);
        if line == 150 {
            // Both faces contain the minimizing edge. The reversed edge
            // rounds slightly closer in C++, while our canonical ordering
            // gives an exact tie. The analytical edge fraction is 85/129.
            assert_eq!(row[1], 27.);
            assert_eq!(hit.face, 26);
            let t = 85. / 129.;
            vector(
                hit.closest.point,
                Vec3::new(5., 2., 0.) + Vec3::new(1., -1., 0.125) * t,
            );
            assert_eq!(hit.closest.weights[0], 0.);
        } else {
            assert_eq!(hit.face, row[1] as usize, "row {line}");
            assert_eq!(chosen, vertices);
        }
        check(hit.closest, chosen, &row);
    }
}

#[test]
fn rejections_preserve_index_and_exact_ties() {
    let mut index = tree();
    let p = Vec3::new(0.5, 0.5, 2.);
    let hit = index.closest(p).unwrap();
    assert_eq!(hit.face, 0);
    assert_eq!(hit.closest.weights, [0., 0.5, 0.5]);
    let bad = Vec3::new(f64::NAN, 1., 0.);
    for points in [vec![], vec![bad; 63], vec![Vec3::X; 63]] {
        assert!(index.refit(points).is_err());
        assert_eq!(index.closest(p), Some(hit));
    }
    assert_eq!(index.closest(bad), None);
    assert_eq!(Triangle([bad, Vec3::X, Vec3::Y]).query(p), None);
}

#[test]
fn thin_projection_survives_cancellation() {
    let tri = Triangle([Vec3::ZERO, Vec3::X, Vec3::new(1., 1e-9, 0.)]);
    let hit = tri.query(Vec3::new(0.75, 0.25e-9, 1.)).unwrap();
    let plane = hit.plane.unwrap();
    assert!(plane.inside);
    near(plane.uv[0], 0.5);
    near(plane.uv[1], 0.25);
    vector(hit.closest.point, plane.point);
}

#[test]
fn long_edge_preserves_small_endpoint_offsets() {
    let tri = Triangle([Vec3::new(-1e16, 0., 0.), Vec3::ZERO, Vec3::Y]);
    for y in [-0.5, 0., 0.25] {
        let hit = tri.closest(Vec3::new(-1., y, 0.)).unwrap();
        vector(hit.point, Vec3::new(-1., y.max(0.), 0.));
        assert!((hit.weights[0] - 1e-16).abs() < 1e-30);
    }
}

#[test]
fn large_refits_keep_original_ids_and_match_an_exhaustive_scan() {
    let mut index = tree();
    let mut seed = 1234_u32;
    let mut next = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        f64::from(seed) / 4294967296.
    };
    for _ in 0..4 {
        let positions = grid(false)
            .into_iter()
            .map(|p| Vec3::new(-p.x + next(), p.y + next(), 8. * next() - 4.))
            .collect();
        index.refit(positions).unwrap();
        for _ in 0..100 {
            let p = Vec3::new(-8. * next(), 6. * next(), 12. * next() - 6.);
            let hit = index.closest(p).unwrap();
            let mut expected = None;
            for (id, face) in index.mesh().faces().iter().enumerate() {
                let witness = Triangle(face.map(|i| index.mesh().vertices()[i]))
                    .closest(p)
                    .unwrap();
                let key = (witness.distance, id);
                if expected.is_none_or(|best| key < best) {
                    expected = Some(key);
                }
            }
            assert_eq!(expected, Some((hit.closest.distance, hit.face)));
        }
    }
}
