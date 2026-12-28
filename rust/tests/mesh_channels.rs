//! Replay connected copy, transformation and concatenation against Chrono.
use chrono_rs::{
    math::Vec3,
    mbd_matrix::Matrix,
    surface::{ConnectedAsset, MeshProperty, PropertyKind, TriangleMesh},
};

fn patch(mode: usize) -> ConnectedAsset {
    let mut a = ConnectedAsset::new(
        TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap(),
    );
    a.normals = vec![Vec3::new(1., 0., 2.), Vec3::Y + Vec3::Z, Vec3::ZERO];
    a.normal_indices = vec![[0, 1, 0].map(Some), [1, 2, 2].map(Some)];
    if mode != 2 {
        a.uv = vec![[0., 0.], [1., 0.], [0., 1.], [1., 1.]];
        a.colors = vec![[1., 0., 0.125], [0., 1., 0.25], [1., 1., 0.], [0., 0., 1.]];
        if mode == 0 {
            a.uv.push([0.25, 0.5]);
            a.uv_indices = vec![[0, 1, 2].map(Some), [4, 3, 2].map(Some)];
            a.color_indices = vec![[0, 1, 2].map(Some), [2, 3, 1].map(Some)];
        }
    }
    a.material_indices = vec![4, 7];
    let mut heat = MeshProperty {
        name: "temperature".into(),
        kind: PropertyKind::Scalar,
        min: 10.,
        max: 110.,
        data: vec![100., 90., 60., 50.],
    };
    assert!(a.add_vertex_property(&heat));
    heat.data[0] = -1.;
    assert_eq!(a.vertex_properties[0].data[0], 100.);
    let flow = MeshProperty {
        name: "flow".into(),
        kind: PropertyKind::Vector,
        min: 0.,
        max: 1.,
        data: vec![1., 2., 3., 4., 5., 6.],
    };
    assert!(a.add_face_property(&flow));
    a
}

#[test]
fn matches_cpp_channels_and_preserves_extras_on_merge() {
    let rows = include_str!("mesh-channels.csv");
    assert_eq!(rows.lines().count(), 7);
    for line in rows.lines() {
        let expected: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let id = expected[0] as usize;
        let mode = id.saturating_sub(1) % 3;
        let mut source = patch(mode);
        let transformed = source
            .transformed(
                Vec3::new(2., -1., 0.5),
                Matrix([[-1., 0.25, 0.], [0., 2., 0.5], [1., 0., 1.]]),
            )
            .unwrap();
        let mut a = match id {
            0 => {
                let copy = source.clone();
                source.vertex_properties[0].data[0] = -1.;
                copy
            }
            1..=3 => transformed,
            _ => ConnectedAsset::merge(&[source, transformed]).unwrap(),
        };
        if id >= 4 {
            // The C++ Merge omits these channels. Check the extension
            // independently before comparing every original field.
            assert_eq!(&expected[9..12], &[0.; 3]);
            assert_eq!(a.material_indices, [4, 7, 4, 7]);
            assert_eq!(a.vertex_properties[0].data, [100., 90., 60., 50.].repeat(2));
            assert_eq!(
                a.face_properties[0].data,
                [1., 2., 3., 4., 5., 6.].repeat(2)
            );
            a.material_indices.clear();
            a.vertex_properties.clear();
            a.face_properties.clear();
        }
        let mut actual = vec![
            id,
            a.mesh.vertices().len(),
            a.mesh.faces().len(),
            a.normals.len(),
            a.normal_indices.len(),
            a.uv.len(),
            a.uv_indices.len(),
            a.colors.len(),
            a.color_indices.len(),
            a.material_indices.len(),
            a.vertex_properties.len(),
            a.face_properties.len(),
        ]
        .into_iter()
        .map(|v| v as f64)
        .collect::<Vec<_>>();
        let xyz = |v: &Vec3| [v.x, v.y, v.z];
        let index = |i: &Option<usize>| i.unwrap() as f64;
        actual.extend(a.mesh.vertices().iter().flat_map(xyz));
        actual.extend(a.mesh.faces().iter().flatten().map(|&i| i as f64));
        actual.extend(a.normals.iter().flat_map(xyz));
        actual.extend(a.normal_indices.iter().flatten().map(index));
        actual.extend(a.uv.iter().flatten().copied());
        actual.extend(a.uv_indices.iter().flatten().map(index));
        actual.extend(a.colors.iter().flatten().copied().map(f64::from));
        actual.extend(a.color_indices.iter().flatten().map(index));
        actual.extend(
            a.face_colors()
                .unwrap()
                .into_iter()
                .flatten()
                .map(f64::from),
        );
        actual.extend(a.material_indices.into_iter().map(f64::from));
        for field in a.vertex_properties.into_iter().chain(a.face_properties) {
            actual.extend([field.min, field.max]);
            actual.extend(field.data);
        }
        let mut points = a.mesh.vertices().to_vec();
        points.push(Vec3::new(9., -3., 0.));
        let bounds = TriangleMesh::point_bounds(&points).unwrap();
        actual.extend(xyz(&bounds.min));
        actual.extend(xyz(&bounds.max));
        assert_eq!(actual.len(), expected.len());
        for (i, (x, y)) in actual.into_iter().zip(expected).enumerate() {
            assert!((x - y).abs() < 1e-14, "case {id} value {i}: {x} vs {y}");
        }
    }
}

#[test]
fn missing_corners_and_compatibility() {
    let mut blank = patch(2);
    blank.normal_indices[0][0] = None;
    blank.material_indices.clear();
    let joined = ConnectedAsset::merge(&[patch(1), blank, patch(0)]).unwrap();
    assert_eq!(joined.uv_indices[0], [0, 1, 2].map(Some));
    assert_eq!(joined.uv_indices[2], [None; 3]);
    assert_eq!(joined.uv_indices[5], [8, 7, 6].map(Some));
    assert_eq!(joined.normal_indices[2], [None, Some(4), Some(3)]);
    assert_eq!(joined.material_indices, [4, 7, -1, -1, 4, 7]);
    assert_eq!(joined.face_colors().unwrap()[6], [0.4; 3]);
    let mut invalid = patch(0);
    invalid.face_properties[0].name = "speed".to_owned();
    assert!(ConnectedAsset::merge(&[patch(0), invalid.clone()]).is_none());
    invalid.color_indices[0][0] = Some(4);
    assert!(invalid.face_colors().is_none());
    assert!(ConnectedAsset::merge(&[invalid]).is_none());
    let mut asset = patch(0);
    let mut color = MeshProperty {
        name: "rgb".into(),
        kind: PropertyKind::Color,
        min: 0.,
        max: 1.,
        data: vec![0.5; 6],
    };
    assert!(asset.add_face_property(&color));
    color.data[0] = f64::NAN;
    assert!(!asset.add_face_property(&color));
    color.kind = PropertyKind::Quaternion;
    color.data = [1., 0., 0., 0.].repeat(4);
    assert!(asset.add_vertex_property(&color));
    assert!(!asset.add_face_property(&color));
    assert!(asset.is_valid());
}

#[test]
fn checked_geometry_exchange() {
    let mut m = patch(0).mesh;
    let old = m.clone();
    assert!(m.replace_vertices(vec![Vec3::ZERO; 4]).is_err());
    assert!(m.replace_faces(vec![[0, 1, 9]]).is_err());
    assert_eq!(m.faces(), old.faces());
    assert_eq!(m.vertices(), old.vertices());
    let prev = m.replace_faces(vec![[0, 1, 2]]).unwrap();
    assert_eq!(prev, old.faces());
    assert_eq!(
        m.replace_vertices(vec![Vec3::ZERO, Vec3::X, Vec3::Z])
            .unwrap(),
        old.vertices()
    );
    assert_eq!(m.face_normals(), [-Vec3::Y]);
    assert!(TriangleMesh::point_bounds(&[]).is_none());
    assert!(TriangleMesh::point_bounds(&[Vec3::new(f64::NAN, 0., 0.)]).is_none());
}

#[test]
fn transformed_normals_are_perpendicular_to_both_tangents() {
    let mut asset = patch(0);
    // Tilt the patch so projecting onto YZ leaves both triangles intact.
    let slope = Vec3::X + Vec3::Z;
    asset
        .mesh
        .replace_vertices(vec![Vec3::ZERO, slope, Vec3::Y, slope + Vec3::Y])
        .unwrap();
    asset.normals[0] = Vec3::Z - Vec3::X;
    asset.normals[1] = Vec3::new(1., 2., 3.);
    for sx in [2., -2., 1., 0.] {
        let matrix = Matrix([[sx, 0., 0.], [0., 1., 0.], [0., 0., 1.]]);
        let moved = asset.transformed(Vec3::new(1., 2., 3.), matrix).unwrap();
        let n = moved.normals[0];
        let expected = Vec3::new(-1., 0., sx).normalized() * if sx < 0. { -1. } else { 1. };
        assert!((n - expected).norm() < 1e-14);
        assert!(n.dot(matrix * (Vec3::X + Vec3::Z)).abs() < 1e-14);
        assert!(n.dot(matrix * Vec3::Y).abs() < 1e-14);
        assert_eq!(moved.normals[2], Vec3::X);
        assert_eq!(moved.normal_indices, asset.normal_indices);
    }
    let shear = Matrix([[0., -1., 0.], [2., 0., 0.5], [0., 0., 1.]]);
    let n = asset.transformed(Vec3::ZERO, shear).unwrap().normals[0];
    assert!((n.norm() - 1.).abs() < 1e-14);
    assert!(n.dot(shear * (Vec3::X + Vec3::Z)).abs() < 1e-14);
    assert!(n.dot(shear * Vec3::Y).abs() < 1e-14);
}
