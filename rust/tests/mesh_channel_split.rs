//! ChTriangleMeshConnected::SplitEdge and repeated RefineMeshEdges with
//! per-vertex channels, independent corners and an auxiliary scalar.
use chrono_rs::{
    math::Vec3,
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
    a.normals = a.mesh.vertices().iter().map(|&p| p + Vec3::Z).collect();
    a.uv = vec![[0., 0.], [1., 0.], [0., 1.], [1., 1.]];
    a.colors = vec![[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [1., 1., 1.]];
    if mode % 2 == 1 {
        a.normal_indices = a.mesh.faces().iter().map(|ids| ids.map(Some)).collect();
        a.color_indices = a.normal_indices.clone();
        a.uv_indices = a.normal_indices.clone();
    }
    if mode == 4 {
        a.uv.extend([[3., 0.], [1., 4.]]);
        a.uv_indices = vec![[0, 1, 2].map(Some), [4, 3, 5].map(Some)];
    }
    a.material_indices = vec![4, 7];
    a.vertex_properties.push(MeshProperty {
        name: "temperature".to_owned(),
        kind: PropertyKind::Scalar,
        min: 0.,
        max: 10.,
        data: vec![0., 1., 4., 9.],
    });
    a.face_properties.push(MeshProperty {
        name: "label".to_owned(),
        kind: PropertyKind::Vector,
        min: 0.,
        max: 10.,
        data: vec![4., 1., 2., 7., 1., 2.],
    });
    a
}

#[test]
fn compare_cpp_channels() {
    let rows = include_str!("mesh-channel-split.csv").lines();
    assert_eq!(rows.clone().count(), 10);
    let mut a = patch(0);
    let mut marked = vec![0, 1];
    for line in rows {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let mode = row[0] as usize;
        if row[1] == 0. {
            a = patch(mode);
            marked = vec![0, 1];
        }
        let old = a.mesh.vertices().len();
        let result = if matches!(mode, 2 | 3) {
            a.refine_edges(&marked, 0.4, 100).unwrap()
        } else {
            a.split_edge(0, if mode == 5 { 2 } else { 1 }).unwrap()
        };
        marked = result.marked;
        a = result.asset;
        assert!(a.is_valid());
        assert_eq!(old + result.splits.len(), a.mesh.vertices().len());
        assert_eq!(a.mesh.area(), 1.);
        // The C++ material list retains only its two original values.
        // Classify every child by the side of the original diagonal.
        for (i, face) in a.mesh.face_vertices().enumerate() {
            let sum: f64 = face.iter().map(|p| p.x + p.y).sum();
            let id = if sum < 3. { 4 } else { 7 };
            assert_eq!(a.material_indices[i], id);
            assert_eq!(
                a.face_properties[0].data[3 * i..3 * i + 3],
                [id as f64, 1., 2.]
            );
        }
        let mut uv = a.uv.clone();
        let mut uv_indices = a.uv_indices.clone();
        if mode == 4 {
            // The C++ second island retains the same parent UV row twice.
            // Require its own midpoint in both children of the Rust result.
            assert_eq!(uv.pop(), Some([2., 2.]));
            assert_eq!(uv.last(), Some(&[0.5, 0.5]));
            assert_eq!(
                uv_indices,
                [[0, 6, 2], [7, 3, 5], [0, 1, 6], [4, 3, 7]].map(|f| f.map(Some))
            );
            uv_indices[1] = [4, 3, 5].map(Some);
            uv_indices[3] = uv_indices[1];
        }
        let mut data = vec![
            mode,
            row[1] as usize,
            a.mesh.vertices().len(),
            a.mesh.faces().len(),
            a.normals.len(),
            a.normal_indices.len(),
            uv.len(),
            uv_indices.len(),
            a.colors.len(),
            a.color_indices.len(),
            2,
            marked.len(),
        ]
        .into_iter()
        .map(|x| x as f64)
        .collect::<Vec<_>>();
        let xyz = |v: &Vec3| [v.x, v.y, v.z];
        let id = |v: &Option<usize>| v.unwrap() as f64;
        data.extend(a.mesh.vertices().iter().flat_map(xyz));
        data.extend(a.mesh.faces().iter().flatten().map(|&i| i as f64));
        data.extend(a.normals.iter().flat_map(xyz));
        data.extend(a.normal_indices.iter().flatten().map(id));
        data.extend(uv.into_iter().flatten());
        data.extend(uv_indices.iter().flatten().map(id));
        data.extend(a.colors.iter().flatten().copied().map(f64::from));
        data.extend(a.color_indices.iter().flatten().map(id));
        data.extend([4., 7.]);
        data.extend(marked.iter().map(|&i| i as f64));
        data.extend_from_slice(&a.vertex_properties[0].data);
        assert_eq!(data.len(), row.len());
        for (i, (x, y)) in data.iter().zip(row).enumerate() {
            assert!((x - y).abs() < 1e-14, "case {mode}, column {i}, {x} vs {y}");
        }
    }
}

#[test]
fn missing_corners_metric_and_failure() {
    let mut input = patch(1);
    input.normal_indices[0][2] = None;
    let out = input.split_edge(0, 1).unwrap();
    assert_eq!(
        out.asset.normal_indices,
        [
            [Some(0), None, None],
            [4, 3, 2].map(Some),
            [Some(0), Some(1), None],
            [1, 3, 4].map(Some)
        ]
    );
    let weighted = input
        .refine_edges_by(&[0], 2., 10, |a, b, m| {
            3. * (m.vertices()[a].x - m.vertices()[b].x).abs()
        })
        .unwrap();
    assert_eq!(weighted.splits, [[0, 1]]);
    assert!(input.refine_edges(&[0, 1], 0.4, 1).is_none());
    assert!(input.split_edge(0, 3).is_none());
    assert_eq!(input.mesh.vertices().len(), 4);
    assert_eq!(input.normal_indices[0][2], None);
    input.uv_indices.pop();
    assert!(input.split_edge(0, 1).is_none());
    assert!(input.refine_edges(&[0], 0.4, 10).is_none());
}

#[test]
fn repeated_channel_indices_do_not_overwrite_unrelated_corners() {
    let mut a = patch(1);
    a.uv_indices = vec![[1, 2, 1].map(Some), [1, 1, 2].map(Some)];
    let out = a.split_edge(0, 1).unwrap();
    assert_eq!(
        out.asset.uv_indices,
        [[1, 4, 1], [5, 1, 2], [1, 2, 4], [1, 1, 5]].map(|f| f.map(Some))
    );
    assert_eq!(out.asset.uv.len(), 6);
    assert_eq!(out.asset.uv[4], out.asset.uv[5]);
}
