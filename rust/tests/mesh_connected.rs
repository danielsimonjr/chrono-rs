//! Original ChTriangleMeshConnected output in src/tests/rust/mesh-connected.sh.
use chrono_rs::{math::Vec3, surface::TriangleMesh};

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;

fn flat(points: &[Vec3]) -> Vec<f64> {
    points.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

#[test]
fn connected_mesh_reference() {
    let cases = include_str!("mesh-connected.csv");
    assert_eq!(cases.lines().count(), 10);
    let mut peak = 0_f64;
    let mut singular_peak = 0_f64;
    for (id, line) in cases.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(id, row[0] as usize);
        let (tol, offset, scale) = (row[1], row[2], row[3]);
        let (nv, nf) = (row[4] as usize, row[5] as usize);
        let (pos, rest) = row[6..].split_at(3 * nv);
        let (faces, expected) = rest.split_at(3 * nf);
        let mesh = TriangleMesh::new(
            pos.as_chunks::<3>()
                .0
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z))
                .collect(),
            faces
                .as_chunks::<3>()
                .0
                .iter()
                .map(|f| f.map(|n| n as usize))
                .collect(),
        )
        .unwrap();
        let repaired = mesh.welded(tol).unwrap();
        let m = &repaired.mesh;
        assert_eq!(repaired.remap.len(), nv);
        for (&a, &b) in mesh.faces().iter().zip(m.faces()) {
            assert_eq!(a.map(|i| repaired.remap[i]), b);
        }
        let mut actual = vec![repaired.merged as f64];
        actual.extend(flat(m.vertices()));
        actual.extend(m.faces().iter().flatten().map(|&i| i as f64));
        let topology = m.connectivity(true);
        let index = |v: Option<usize>| v.map_or(-1., |n| n as f64);
        actual.push(u8::from(topology.edge_manifold) as f64);
        assert_eq!(topology.edge_manifold, id != 3);
        for (i, f) in topology.neighbors.iter().enumerate() {
            actual.push(i as f64);
            actual.extend(f.map(index));
        }
        for graph in [topology, m.connectivity(false)] {
            // Upstream wing collection stops after two faces, so its
            // status is true even on the three-way edge in case 3.
            assert_eq!(expected[actual.len()], 1.);
            actual.extend([1., graph.wings.len() as f64]);
            for e in graph.wings {
                actual.extend(e.vertices.map(|i| i as f64));
                actual.extend([e.first as f64, index(e.second)]);
            }
        }
        assert_eq!(actual, expected[..actual.len()]);
        actual.extend(flat(&m.face_normals()));
        actual.extend(flat(&m.vertex_normals()));
        let start = actual.len();
        let moved = m.offset(offset).unwrap();
        actual.extend(flat(moved.vertices()));
        // The asymmetric octahedron has linearly dependent normals and
        // inconsistent plane equations at vertices 1 and 3. Eigen's QR
        // on the 4x4 Gram matrix can retain a roundoff pivot. Require a
        // stationary least-squares fit with no larger squared residual.
        if id == 7 {
            for i in [1, 3] {
                let k = start + 3 * i;
                let cpp = Vec3::new(expected[k], expected[k + 1], expected[k + 2]);
                let ours = moved.vertices()[i];
                let fit = |point: Vec3| {
                    let disp = (point - m.vertices()[i]) / offset;
                    let mut normal_equation = O;
                    let mut loss = 0.;
                    for (f, n) in m.faces().iter().zip(m.face_normals()) {
                        if f.contains(&i) {
                            let r = disp.dot(n) - 1.;
                            normal_equation += r * n;
                            loss += r * r;
                        }
                    }
                    (normal_equation.norm(), loss)
                };
                let (gradient, loss) = fit(ours);
                assert!(gradient < 1e-11);
                assert!(loss <= fit(cpp).1 + 1e-12);
            }
        }
        if scale > 0. {
            for centroid in [false, true] {
                let p = m.mass_properties(centroid, scale).unwrap();
                actual.push(p.mass);
                actual.extend(flat(&[p.center]));
                actual.extend(p.inertia.into_iter().flatten());
            }
        } else {
            assert!(!m.is_closed());
            assert!(m.mass_properties(true, 1.).is_none());
        }
        assert_eq!(actual.len(), expected.len());
        for (k, (&got, &want)) in actual.iter().zip(expected).enumerate() {
            if id == 7
                && ((start + 3..start + 6).contains(&k) || (start + 9..start + 12).contains(&k))
            {
                singular_peak = singular_peak.max((got - want).abs());
                assert!((got - want).abs() < 0.001);
                continue;
            }
            peak = peak.max((got - want).abs());
            assert!(
                (got - want).abs() < 1e-10,
                "case {id} field {k}: {got} vs {want}"
            );
        }
    }
    eprintln!("mesh max error {peak:e}, singular offsets {singular_peak:e}");
}

#[test]
fn welded_representatives_follow_input_order_across_cells() {
    let mut p = vec![O, X, Y];
    // Reproducible points on both sides of many cell boundaries, some
    // exact duplicates. The triangle itself must not degenerate.
    for i in 0..513 {
        let x = (i * 127 % 103) as f64 - 50.;
        let y = (i * 91 % 47) as f64 - 23.;
        p.push(Vec3::new(x / 64., y / 128., 1.));
    }
    let raw = TriangleMesh::new(p, vec![[0, 1, 2]]).unwrap();
    for t in [0., 0.015625, 0.09375, 0.2] {
        let mut kept: Vec<Vec3> = Vec::new();
        let mut ids = vec![];
        for &v in raw.vertices() {
            let i = kept
                .iter()
                .position(|&w| (v - w).norm_squared() < t * t)
                .unwrap_or_else(|| {
                    kept.push(v);
                    kept.len() - 1
                });
            ids.push(i);
        }
        let result = raw.welded(t).unwrap();
        assert_eq!(result.remap, ids);
        assert_eq!(result.mesh.vertices(), kept);
    }
}

#[test]
fn operation_failures_leave_source_geometry_unchanged() {
    let m = TriangleMesh::new(vec![O, X, Y, Z], vec![[0, 1, 2]]).unwrap();
    assert!(m.offset(f64::NAN).is_none());
    assert!(m.welded(-1.).is_none());
    assert!(m.welded(f64::INFINITY).is_none());
    assert!(m.welded(1.0001).is_none());
    assert_eq!(m.welded(1.).unwrap().merged, 0);
    let moved = m.offset(-0.25).unwrap();
    assert_eq!(m.vertices(), [O, X, Y, Z]);
    assert_eq!(moved.vertices(), [-0.25 * Z, X - 0.25 * Z, Y - 0.25 * Z, Z]);
}

#[test]
fn centroidal_tensor_is_stable_far_from_origin() {
    let t = Vec3::new(1e12, -1e12, 1e12);
    let m = TriangleMesh::new(
        vec![t, t + X, t + Y, t + Z],
        vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    )
    .unwrap();
    let p = m.mass_properties(true, 2.).unwrap();
    assert_eq!(p.center, t + Vec3::new(0.25, 0.25, 0.25));
    assert!((p.mass - 8. / 6.).abs() < 1e-14);
    assert!((p.inertia[0][0] - 32. / 80.).abs() < 1e-14);
    assert!((p.inertia[0][1] - 32. / 480.).abs() < 1e-14);
    assert!(m.mass_properties(true, 0.).is_none());
    assert!(m.mass_properties(false, f64::MAX).is_none());
}

#[test]
fn translated_mesh_mass_matches_the_simplex_integrals() {
    let faces = vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
    for d in [0., 1000., 100000., -1000000., 10000000.] {
        let t = Vec3::new(d, d, d);
        let m = TriangleMesh::new(vec![t, t + X, t + Y, t + Z], faces.clone()).unwrap();
        for centroid in [true, false] {
            let p = m.mass_properties(centroid, 1.).unwrap();
            assert_eq!(Some(p), m.mass_properties_unchecked(centroid, 1.));
            let c = d + 0.25;
            assert_eq!(p.center, Vec3::new(c, c, c));
            assert!((p.mass - 1. / 6.).abs() < 1e-14);
            for (i, row) in p.inertia.iter().enumerate() {
                for (j, actual) in row.iter().enumerate() {
                    let mut expected = if i == j { 1. / 80. } else { 1. / 480. };
                    if !centroid {
                        expected += (if i == j { 2. } else { -1. }) * (c * c / 6.);
                    }
                    assert!((actual - expected).abs() < 1e-15 * expected.abs().max(1.));
                }
            }
        }
    }

    let t = Vec3::new(-1e6, 2e7, 1e5);
    let points = vec![t, t + X, t + 2. * Y, t + 3. * Z, -t];
    let moved = TriangleMesh::new(points.clone(), faces.clone()).unwrap();
    let base = TriangleMesh::new(vec![O, X, 2. * Y, 3. * Z], faces.clone()).unwrap();
    assert_eq!(
        moved.mass_properties(true, 1.).unwrap().inertia,
        base.mass_properties(true, 1.).unwrap().inertia
    );
    let copies = TriangleMesh::new(points, faces.repeat(2)).unwrap();
    assert!(copies.mass_properties(true, 1.).is_none());
    let p = copies.mass_properties_unchecked(true, 1.).unwrap();
    assert!((p.mass - 2.).abs() < 1e-14);
    assert!((p.inertia[0][0] - 2. * 13. * 3. / 80.).abs() < 1e-13);

    let q = 2. * X;
    let open = TriangleMesh::new(vec![q, q + Y, q + Z], vec![[0, 1, 2]]).unwrap();
    assert_eq!(open.mass_properties_unchecked(false, 1.).unwrap().mass, 1.);
}

#[test]
fn average_normals_use_current_faces_and_leave_unused_vertices_zero() {
    let mut mesh = TriangleMesh::new(vec![O, X, Y, Z], vec![[0, 1, 2]]).unwrap();
    let first = mesh.vertex_normals();
    assert_eq!(first, [Z, Z, Z, O]);
    assert_eq!(mesh.vertex_normals(), first);
    assert_eq!(mesh.face_normals(), [Z]);
    assert_eq!(mesh.vertex_normals(), first);
    mesh.replace_vertices(vec![O, X, Z, Z]).unwrap();
    assert_eq!(mesh.vertex_normals(), [-Y, -Y, -Y, O]);

    // Unit face normals carry equal weights even when areas differ by 4:1.
    let crease = TriangleMesh::new(vec![O, X, Y, 4. * Z], vec![[0, 1, 2], [0, 3, 1]]).unwrap();
    let mean = (Y + Z) / 2.;
    assert_eq!(crease.vertex_normals(), [mean, mean, Z, Y]);
}
