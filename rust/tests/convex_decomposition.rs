//! `ChConvexDecompositionVHACD` against compiled C++
//! (src/tests/rust/convex-decomposition.sh): the number, order, vertices and
//! triangles of the hulls and both text formats.
use chrono_rs::{
    collision::{ConvexDecomposition, DecompositionParameters},
    math::Vec3,
    surface::{HullPoints, Triangle, TriangleMesh},
};

type Rows = Vec<Vec<f64>>;

fn rows() -> [Rows; 5] {
    let mut out: [Rows; 5] = Default::default();
    for line in include_str!("convex-decomposition.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        out[row[0] as usize].push(row);
    }
    out
}

fn vector(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn input(rows: &Rows, mesh: f64) -> ConvexDecomposition {
    let mut d = ConvexDecomposition::default();
    for r in rows.iter().filter(|r| r[1] == mesh) {
        assert!(d.add_triangle(Triangle([
            vector(&r[2..]),
            vector(&r[5..]),
            vector(&r[8..])
        ])));
    }
    d
}

fn parameters(r: &[f64]) -> DecompositionParameters {
    DecompositionParameters {
        max_hulls: r[3] as u32,
        max_hull_vertices: r[4] as u32,
        resolution: r[5] as u32,
        volume_error_percent: r[6],
        max_recursion_depth: r[7] as u32,
        shrink_wrap: r[8] == 1.,
    }
}

#[test]
fn hulls_match_cpp() {
    let [triangles, cases, corners, _, _] = rows();
    assert_eq!(cases.len(), 9);
    let (mut worst, mut count) = (0f64, 0);
    for case in &cases {
        let mut d = input(&triangles, case[2]);
        assert!(d.set_parameters(parameters(case)));
        assert_eq!(d.compute(), case[9] as usize, "case {}", case[1]);
        if case[1] == 4. {
            // A merged result does not depend on an earlier call.
            let first = d.hulls().to_vec();
            d.compute();
            assert_eq!(d.hulls(), first);
        }
        for index in 0..d.hulls().len() {
            let want: Vec<Vec3> = corners
                .iter()
                .filter(|r| r[1] == case[1] && r[2] == index as f64)
                .map(|r| vector(&r[3..]))
                .collect();
            let got = d.hull_corners(index).unwrap();
            assert_eq!(got.len(), want.len(), "case {} hull {index}", case[1]);
            for (a, b) in got.iter().zip(&want) {
                let error = (*a - *b).norm();
                worst = worst.max(error);
                assert!(error <= 1e-14, "case {} hull {index}: {a:?} {b:?}", case[1]);
            }
            count += want.len() / 3;
        }
    }
    assert_eq!(count * 3, corners.len());
    eprintln!(
        "convex-decomposition: {} cases, {count} triangles, largest error {worst:e}",
        cases.len()
    );
}

/// Later calls on one object (kinds 3 and 4): a second compute, then a
/// reset, the same triangles and a third compute. By default each equals
/// the first call; with `compiled_quirks` each equals the compiled result,
/// whose merge queue keeps the pairs of the earlier calls.
#[test]
fn repeated_calls_match_cpp_with_compiled_quirks() {
    let [triangles, cases, corners, again, again_corners] = rows();
    assert_eq!(again.len(), 6);
    let (mut worst, mut differ) = (0f64, 0);
    for quirks in [false, true] {
        for case in cases.iter().filter(|c| again.iter().any(|a| a[1] == c[1])) {
            let mut d = input(&triangles, case[2]);
            d.set_compiled_quirks(quirks);
            assert!(d.set_parameters(parameters(case)));
            assert_eq!(d.compute(), case[9] as usize);
            let first = d.hulls().to_vec();
            for pass in [1., 2.] {
                if pass == 2. {
                    d.reset();
                    for r in triangles.iter().filter(|r| r[1] == case[2]) {
                        let t = Triangle([vector(&r[2..]), vector(&r[5..]), vector(&r[8..])]);
                        assert!(d.add_triangle(t));
                    }
                }
                let n = d.compute();
                let row = again
                    .iter()
                    .find(|a| a[1] == case[1] && a[2] == pass)
                    .unwrap();
                let (count, list, pick) = if quirks {
                    (row[3] as usize, &again_corners, 3)
                } else {
                    (case[9] as usize, &corners, 2)
                };
                assert_eq!(n, count, "case {} pass {pass} quirks {quirks}", case[1]);
                if quirks && d.hulls() != first {
                    differ += 1;
                }
                for index in 0..n {
                    let want: Vec<Vec3> = list
                        .iter()
                        .filter(|r| {
                            r[1] == case[1] && (!quirks || r[2] == pass) && r[pick] == index as f64
                        })
                        .map(|r| vector(&r[pick + 1..]))
                        .collect();
                    let got = d.hull_corners(index).unwrap();
                    assert_eq!(
                        got.len(),
                        want.len(),
                        "case {} pass {pass} hull {index}",
                        case[1]
                    );
                    for (a, b) in got.iter().zip(&want) {
                        let error = (*a - *b).norm();
                        worst = worst.max(error);
                        assert!(error <= 1e-14, "case {} pass {pass} hull {index}", case[1]);
                    }
                }
            }
            assert_eq!(d.stale_pair_count() > 0, quirks, "case {}", case[1]);
        }
    }
    // The quirk changes the hulls of at least one later call.
    assert!(differ > 0);
    let mut d = ConvexDecomposition::default();
    d.set_compiled_quirks(true);
    assert!(d.compiled_quirks());
    d.set_compiled_quirks(false);
    assert_eq!(d.stale_pair_count(), 0);
    eprintln!("convex-decomposition later calls: largest error {worst:e}, {differ} differ");
}

#[test]
fn text_formats_match_cpp() {
    let [triangles, cases, ..] = rows();
    let mut d = input(&triangles, 0.);
    assert!(d.set_parameters(parameters(&cases[0])));
    let count = d.compute();
    assert_eq!(d.to_chulls(), include_str!("convex-decomposition.chulls"));
    assert_eq!(d.to_obj(), include_str!("convex-decomposition.obj"));
    assert_eq!(HullPoints::read(&d.to_chulls()).unwrap().len(), count);
}

#[test]
fn mesh_input_limits_and_reset() {
    let [triangles, ..] = rows();
    let mut single = input(&triangles, 0.);
    let corners: Vec<Vec3> = triangles
        .iter()
        .filter(|r| r[1] == 0.)
        .flat_map(|r| [vector(&r[2..]), vector(&r[5..]), vector(&r[8..])])
        .collect();
    let faces = (0..corners.len()).step_by(3).map(|i| [i, i + 1, i + 2]);
    let mesh = TriangleMesh::new(corners, faces.collect()).unwrap();
    let mut whole = ConvexDecomposition::default();
    assert_eq!(whole.compute(), 0);
    assert!(whole.add_mesh(&mesh));
    assert_eq!(whole.triangle_count(), single.triangle_count());
    assert_eq!(whole.parameters().max_hulls, 512);
    assert_eq!(DecompositionParameters::SET_PARAMETERS.max_hulls, 256);
    assert_eq!(whole.compute(), single.compute());
    assert_eq!(whole.hulls(), single.hulls());
    // Each hull is closed, and together they hold about the volume of the L.
    let volume: f64 = (0..whole.hulls().len())
        .map(|i| {
            whole
                .hull_mesh(i)
                .unwrap()
                .mass_properties(false, 1.)
                .unwrap()
                .mass
        })
        .sum();
    assert!((volume - 1.21875).abs() < 0.05, "{volume}");
    assert!(whole.hull_mesh(99).is_none() && whole.hull_corners(99).is_none());

    // Too many parts leave the hulls as they were.
    let hulls = whole.hulls().to_vec();
    assert_eq!(whole.compute_within(3), None);
    assert_eq!(whole.hulls(), hulls);
    assert_eq!(whole.compute_within(1024), Some(hulls.len()));

    let before = whole.parameters();
    let base = DecompositionParameters::default();
    for bad in [
        DecompositionParameters {
            max_hulls: 0,
            ..base
        },
        DecompositionParameters {
            max_hull_vertices: 3,
            ..base
        },
        DecompositionParameters {
            resolution: u32::MAX,
            ..base
        },
        DecompositionParameters {
            volume_error_percent: f64::NAN,
            ..base
        },
        DecompositionParameters {
            volume_error_percent: -1.,
            ..base
        },
        DecompositionParameters {
            max_recursion_depth: 33,
            ..base
        },
    ] {
        assert!(!whole.set_parameters(bad), "{bad:?}");
    }
    assert_eq!(whole.parameters(), before);
    // 1022 cells would put a corner of the last cell past ten bits.
    let cells = |resolution| {
        let p = DecompositionParameters { resolution, ..base };
        p.valid().then(|| p.cells())
    };
    let finest = (300_000_000..600_000_000).step_by(100_000).map_while(cells);
    assert_eq!(finest.last(), Some(1021));
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert!(!whole.add_triangle(Triangle([nan, Vec3::X, Vec3::Y])));
    whole.reset();
    assert_eq!((whole.triangle_count(), whole.hulls().len()), (0, 0));
    // A flat sheet and a single point have no hull with a volume.
    assert!(single.set_parameters(base));
    single.reset();
    assert!(single.add_triangle(Triangle([Vec3::X; 3])));
    assert_eq!(single.compute(), 0);
}
