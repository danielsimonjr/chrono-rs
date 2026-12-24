//! `ChConvexDecompositionHACDv2` against compiled C++
//! (src/tests/rust/convex-decomposition-hacd.sh): the number, order, vertices
//! and triangles of the hulls, later calls, `Reset` and both text formats.
use chrono_rs::{
    collision::{ConvexDecompositionHacd, HacdParameters},
    math::Vec3,
    surface::{HullPoints, Triangle, TriangleMesh},
};

type Rows = Vec<Vec<f64>>;

fn rows() -> [Rows; 5] {
    let mut out: [Rows; 5] = Default::default();
    for line in include_str!("convex-decomposition-hacd.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        out[row[0] as usize].push(row);
    }
    out
}

fn vector(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn add(d: &mut ConvexDecompositionHacd, rows: &Rows, mesh: f64) {
    for r in rows.iter().filter(|r| r[1] == mesh) {
        assert!(d.add_triangle(Triangle([
            vector(&r[2..]),
            vector(&r[5..]),
            vector(&r[8..])
        ])));
    }
}

fn parameters(r: &[f64]) -> HacdParameters {
    HacdParameters {
        max_hulls: r[4] as u32,
        max_merged_hulls: r[5] as u32,
        max_hull_vertices: r[6] as u32,
        concavity: r[7] as f32,
        small_cluster_percent: r[8] as f32,
        fuse_tolerance: r[9],
    }
}

fn prepared(triangles: &Rows, case: &[f64], quirks: bool) -> ConvexDecompositionHacd {
    let mut d = ConvexDecompositionHacd::default();
    d.set_compiled_quirks(quirks);
    add(&mut d, triangles, case[2]);
    if case[3] == 1. {
        assert!(d.set_parameters(parameters(case)));
    }
    d
}

/// Hulls as their vertices and the corners of their triangles.
type Hulls = Vec<(Vec<Vec3>, Vec<Vec3>)>;

fn hulls(d: &ConvexDecompositionHacd) -> Hulls {
    d.hulls()
        .iter()
        .map(|h| {
            let corners = h.triangles.iter().flatten();
            let corners = corners.map(|&i| h.points[i as usize]).collect();
            (h.points.clone(), corners)
        })
        .collect()
}

#[test]
fn hulls_match_cpp() {
    let [triangles, cases, sizes, points, faces] = rows();
    assert_eq!((cases.len(), sizes.len()), (16, 66));
    let mut differ = Vec::new();
    let mut corners = 0;
    for case in &cases {
        let id = case[1];
        let want: Hulls = sizes
            .iter()
            .filter(|r| r[1] == id)
            .map(|size| {
                let mine = |r: &&Vec<f64>| r[1] == id && r[2] == size[2];
                let points: Vec<Vec3> = points
                    .iter()
                    .filter(mine)
                    .map(|r| vector(&r[3..]))
                    .collect();
                let corners: Vec<Vec3> = faces
                    .iter()
                    .filter(mine)
                    .flat_map(|r| [vector(&r[3..]), vector(&r[6..]), vector(&r[9..])])
                    .collect();
                assert_eq!(points.len(), size[3] as usize);
                assert_eq!(corners.len(), 3 * size[4] as usize);
                (points, corners)
            })
            .collect();
        assert_eq!(want.len(), case[10] as usize);
        corners += want.iter().map(|h| h.1.len()).sum::<usize>();

        // With the quirks every value is that of C++, also in a second call
        // and after a reset, which returns to the default parameters.
        let mut d = prepared(&triangles, case, true);
        assert_eq!(d.compute(), Some(want.len()), "case {id}");
        assert!(hulls(&d) == want, "case {id}");
        assert_eq!(d.compute(), Some(case[11] as usize), "case {id}");
        assert!(hulls(&d) == want, "case {id}");
        d.reset();
        assert!(d.hulls().is_empty());
        add(&mut d, &triangles, case[2]);
        assert_eq!(d.compute(), Some(case[12] as usize), "case {id}");

        let mut d = prepared(&triangles, case, false);
        let count = d.compute().unwrap();
        let got = hulls(&d);
        assert!(got.iter().all(|h| h.0.len() >= 4), "case {id}");
        if got != want {
            differ.push((id, count, want.len()));
        }
    }
    assert_eq!(corners, 3 * faces.len());
    // The damaged side test of C++ changes the hulls of seven cases; in case
    // 14 it gives a hull without points.
    assert_eq!(differ, DIFFER);
    eprintln!(
        "convex-decomposition-hacd: {} cases, {} hulls, {} triangles, all equal",
        cases.len(),
        sizes.len(),
        faces.len()
    );
}

/// Case, hulls by default and hulls in C++.
const DIFFER: [(f64, usize, usize); 8] = [
    (2., 10, 9),
    (3., 17, 16),
    (4., 6, 6),
    (5., 14, 13),
    (6., 3, 3),
    (11., 2, 2),
    (12., 1, 1),
    (14., 2, 3),
];

#[test]
fn text_formats_match_cpp() {
    let [triangles, cases, ..] = rows();
    let mut d = prepared(&triangles, &cases[1], false);
    let count = d.compute().unwrap();
    let chulls = d.to_chulls();
    assert_eq!(chulls, include_str!("convex-decomposition-hacd.chulls"));
    assert_eq!(d.to_obj(), include_str!("convex-decomposition-hacd.obj"));
    assert_eq!(HullPoints::read(&chulls).unwrap().len(), count);
}

#[test]
fn volume_mesh_input_and_limits() {
    let [triangles, ..] = rows();
    let corners: Vec<Vec3> = triangles
        .iter()
        .filter(|r| r[1] == 0.)
        .flat_map(|r| [vector(&r[2..]), vector(&r[5..]), vector(&r[8..])])
        .collect();
    let faces = (0..corners.len()).step_by(3).map(|i| [i, i + 1, i + 2]);
    let mesh = TriangleMesh::new(corners, faces.collect()).unwrap();
    let mut d = ConvexDecompositionHacd::default();
    assert_eq!(d.compute(), Some(0));
    assert!(d.add_mesh(&mesh));
    assert_eq!(d.triangle_count(), 20);
    assert_eq!(d.compute(), Some(2));
    // The two hulls hold the L of volume 0.5 (4 - 1.25^2) and overlap in the
    // corner or cover the inner notch.
    let volume = |d: &ConvexDecompositionHacd| -> f64 {
        (0..d.hulls().len())
            .map(|i| d.hull_mesh(i).unwrap())
            .map(|m| m.mass_properties(false, 1.).unwrap().mass)
            .sum()
    };
    let total = volume(&d);
    assert!((1.21875..1.5).contains(&total), "{total}");
    assert!(d.hull_mesh(2).is_none());

    // Too many parts leave the hulls as they were.
    let before = d.hulls().to_vec();
    assert_eq!(d.compute_within(1), None);
    assert_eq!(d.hulls(), before);
    assert_eq!(d.compute_within(2), Some(2));

    let base = HacdParameters::default();
    assert_eq!(base.fuse_tolerance, 1e-9);
    assert_eq!(
        HacdParameters::SET_PARAMETERS.fuse_tolerance,
        f64::from(1e-9_f32)
    );
    let custom = HacdParameters {
        concavity: 0.5,
        fuse_tolerance: 1e-6,
        ..base
    };
    assert!(d.set_parameters(custom));
    let mut bad = [base; 9];
    bad[0].max_hulls = 0;
    bad[1].max_hull_vertices = 3;
    bad[2].max_hull_vertices = (1 << 30) + 1;
    bad[3].concavity = f32::NAN;
    bad[4].concavity = -1.;
    bad[5].small_cluster_percent = f32::INFINITY;
    bad[6].small_cluster_percent = -1.;
    bad[7].fuse_tolerance = -1.;
    bad[8].fuse_tolerance = f64::NAN;
    for p in bad {
        assert!(!d.set_parameters(p), "{p:?}");
    }
    assert_eq!(d.parameters(), custom);
    for x in [f64::NAN, f64::INFINITY, -1.1e10] {
        let corner = Vec3::new(x, 0., 0.);
        assert!(!d.add_triangle(Triangle([corner, Vec3::X, Vec3::Y])));
        if let Ok(mesh) = TriangleMesh::new(vec![corner, Vec3::X, Vec3::Y], vec![[0, 1, 2]]) {
            assert!(!d.add_mesh(&mesh));
        }
    }
    assert_eq!(d.triangle_count(), 20);
    d.reset();
    assert_eq!((d.triangle_count(), d.hulls().len()), (0, 0));
    // As in C++ only the fuse tolerance stays.
    let kept = HacdParameters {
        fuse_tolerance: 1e-6,
        ..base
    };
    assert_eq!(d.parameters(), kept);

    // A flat triangle and a point have no hull. One triangle given 1025
    // times needs more copies of its points than allowed.
    let flat = Triangle([Vec3::ZERO, Vec3::X, Vec3::Y]);
    assert!(d.add_triangle(Triangle([Vec3::X; 3])));
    for _ in 0..1024 {
        assert!(d.add_triangle(flat));
    }
    assert_eq!(d.compute(), Some(0));
    assert!(d.add_triangle(flat));
    assert_eq!(d.compute(), None);
}

/// Without a fuse tolerance no vertices are joined, so no faces are
/// connected and nothing has a volume.
#[test]
fn fuse_tolerance_connects_the_faces() {
    let [triangles, ..] = rows();
    let mut d = ConvexDecompositionHacd::default();
    add(&mut d, &triangles, 0.);
    for (fuse_tolerance, count) in [(0., 0), (1e-300, 2), (1e-9, 2)] {
        assert!(d.set_parameters(HacdParameters {
            fuse_tolerance,
            ..HacdParameters::default()
        }));
        assert_eq!(d.compute(), Some(count), "{fuse_tolerance}");
    }
}
