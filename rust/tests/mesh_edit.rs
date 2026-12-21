//! Index order and exported bytes replay src/tests/rust/mesh-edit.sh.
use chrono_rs::{math::Vec3, mbd_matrix::Matrix, surface::TriangleMesh};

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;

fn points(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn patch() -> TriangleMesh {
    TriangleMesh::new(vec![O, X, Y, X + Y], vec![[0, 1, 2], [1, 3, 2]]).unwrap()
}

#[test]
fn bisection_and_export_match_chrono() {
    let cases = include_str!("mesh-edit.csv");
    assert_eq!(cases.lines().count(), 9);
    for (case, line) in cases.lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v[0] as usize, case);
        let face = case / 3;
        let edge = case % 3;
        let xyz = |i| Vec3::new(v[i], v[i + 1], v[i + 2]);
        let m = Matrix([points(xyz(6)), points(xyz(9)), points(xyz(12))]);
        let a = patch().transformed(xyz(3), m).unwrap();
        let b = TriangleMesh::from_triangles(&[[
            Vec3::new(-0.5, 1., 0.),
            Vec3::new(-0.25, 1., 1.),
            Vec3::new(-0.5, 1.5, 1.),
        ]])
        .unwrap();
        let merged = TriangleMesh::merge(&[a, b]).unwrap();
        let bounds = merged.bounds();
        assert_eq!((bounds.min, bounds.max), (xyz(15), xyz(18)));
        let ids = |i| [v[i] as usize, v[i + 1] as usize];
        assert_eq!(merged.edge_indices(face, edge, false), Some(ids(21)));
        assert_eq!(merged.edge_indices(face, edge, true), Some(ids(23)));
        let result = merged.split_edge(face, edge).unwrap();
        assert_eq!(result.vertex, 7);
        assert_eq!(result.edge, ids(23));
        assert_eq!(result.first, ids(25));
        assert_eq!(result.second, (v[27] >= 0.).then(|| ids(27)));
        let mut scalars: Vec<_> = (0..7).map(|i| 0.25 * (i * i) as f64).collect();
        let mut tags: Vec<i32> = (0..7).map(|i| 2 - i).collect();
        let mut flags: Vec<_> = (0..7).map(|i| i % 3 == 1).collect();
        let mut vectors = merged.vertices().to_vec();
        result.interpolate(&mut scalars).unwrap();
        result.interpolate(&mut tags).unwrap();
        result.interpolate(&mut flags).unwrap();
        result.interpolate(&mut vectors).unwrap();
        assert_eq!(
            (scalars[7], tags[7], flags[7], vectors[7]),
            (v[29], v[30] as i32, v[31] == 1., xyz(32))
        );
        assert!(result.interpolate(&mut tags).is_none());
        assert_eq!(tags.len(), 8);
        let mesh = result.mesh;
        assert_eq!(mesh.vertices(), vectors);
        assert_eq!(mesh.vertices().len(), v[35] as usize);
        assert_eq!(mesh.faces().len(), v[36] as usize);
        let mut actual = Vec::new();
        actual.extend(mesh.vertices().iter().copied().flat_map(points));
        actual.extend(mesh.faces().iter().flatten().map(|&id| id as f64));
        for (i, row) in mesh.connectivity(true).neighbors.into_iter().enumerate() {
            actual.push(i as f64);
            actual.extend(row.map(|n| n.map_or(-1., |index| index as f64)));
        }
        let obj = mesh.to_obj();
        let stl = mesh.to_stl().unwrap();
        for bytes in [obj.as_bytes(), &stl] {
            actual.push(bytes.len() as f64);
            actual.extend(bytes.iter().map(|&n| f64::from(n)));
        }
        for (k, (&a, &b)) in actual.iter().zip(&v[37..]).enumerate() {
            assert_eq!(a, b, "case {case} field {}", k + 37);
        }
        assert_eq!(actual.len(), v.len() - 37);
        let expected = mesh.face_vertices().collect::<Vec<_>>();
        for imported in [
            TriangleMesh::from_obj(&obj).unwrap(),
            TriangleMesh::from_stl(&stl).unwrap(),
        ] {
            assert_eq!(imported.face_vertices().collect::<Vec<_>>(), expected);
            assert_eq!(imported.triangle(face), Some(expected[face]));
        }
        assert!((merged.area() - mesh.area()).abs() < 1e-12);
    }
}

#[test]
fn invalid_edits_and_precision_loss_are_explicit() {
    let mesh = patch();
    assert!(mesh.split_edge(2, 0).is_none());
    assert!(mesh.split_edge(0, usize::MAX).is_none());
    assert!(mesh.triangle(2).is_none());
    assert!(mesh.transformed(O, Matrix([[0.; 3]; 3])).is_none());
    assert!(TriangleMesh::merge(&[]).is_none());
    assert!(TriangleMesh::from_triangles(&[]).is_none());
    let flap =
        TriangleMesh::new(vec![O, X, Y, Z, -Z], vec![[0, 1, 2], [1, 0, 3], [0, 1, 4]]).unwrap();
    assert!(flap.split_edge(0, 0).is_none());
    let p = 1e9 * X;
    let tiny = TriangleMesh::from_triangles(&[[p, p + X, p + Y]]).unwrap();
    assert!(tiny.to_stl().is_none());
    assert_eq!(
        TriangleMesh::from_obj(&tiny.to_obj()).unwrap().vertices(),
        tiny.vertices()
    );
    let loose = TriangleMesh::new(vec![O, X, Y, 2. * Z], vec![[0, 1, 2]]).unwrap();
    assert_eq!(loose.bounds().max, X + Y + 2. * Z);
    let merged = TriangleMesh::merge(&[mesh.clone(), mesh]).unwrap();
    assert_eq!(merged.vertices().len(), 8);
    assert_eq!(merged.welded(0.001).unwrap().merged, 4);
}
