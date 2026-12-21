//! Original C++ weld, then independent hand-selected channel and orientation
//! corrections checked against ComputeNeighbouringTriangleMap and mass.
use chrono_rs::{
    math::Vec3,
    surface::{ConnectedAsset, MeshProperty, PropertyKind, RepairOptions, TriangleMesh},
};

fn patch(points: &[f64]) -> ConnectedAsset {
    let xyz = points.as_chunks::<3>().0;
    let nf = xyz.len() / 3;
    let mesh = TriangleMesh::new(
        xyz.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect(),
        (0..nf).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect(),
    )
    .unwrap();
    let mut a = ConnectedAsset::new(mesh);
    a.uv = (0..xyz.len()).map(|i| [i as f64, -(i as f64)]).collect();
    a.uv_indices = a.mesh.faces().iter().map(|f| f.map(Some)).collect();
    a.colors = (0..xyz.len()).map(|i| [i as f32 / 32., 0., 1.]).collect();
    a.normals = vec![Vec3::X, Vec3::Z];
    a.normal_indices = vec![[None, Some(0), Some(1)]; nf];
    a.material_indices = (10..10 + nf as i32).collect();
    let field = |n: usize| MeshProperty {
        name: "id".into(),
        kind: PropertyKind::Scalar,
        min: 0.,
        max: 32.,
        data: (0..n).map(|i| i as f64).collect(),
    };
    a.vertex_properties.push(field(xyz.len()));
    a.face_properties.push(field(nf));
    a
}

const REPAIR: RepairOptions = RepairOptions {
    drop_collapsed: true,
    drop_duplicates: true,
    orient: true,
};

#[test]
fn weld_then_repair() {
    let rows = include_str!("mesh-repair.csv").lines();
    assert_eq!(rows.clone().count(), 7);
    for line in rows {
        let values: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let [id, tolerance, n, k, flip, closed] = *values.first_chunk::<6>().unwrap();
        let (n, k) = (n as usize, k as usize);
        let mut i = 6;
        let mut take = |size: usize| {
            i += size;
            &values[i - size..i]
        };
        let a = patch(take(n * 9));
        let result = a.repair(tolerance, REPAIR).unwrap();
        let b = &result.asset;
        assert!(b.is_valid());
        assert_eq!(result.merged, take(1)[0] as usize);
        assert_eq!(b.mesh.vertices().len(), n * 3 - result.merged);
        for p in b.mesh.vertices() {
            assert_eq!([p.x, p.y, p.z], take(3));
        }
        // Original soup uses a different vertex for each corner, hence
        // raw C++ face indices also give the full vertex map.
        for &j in &result.remap {
            assert_eq!(j, take(1)[0] as usize);
        }
        for (new, &old) in b.vertex_properties[0].data.iter().enumerate() {
            assert_eq!(
                result.remap.iter().position(|&j| j == new),
                Some(old as usize)
            );
        }
        assert_eq!(result.kept.len(), k);
        assert_eq!(b.uv, a.uv);
        assert_eq!(b.colors, a.colors);
        assert_eq!(b.normals, a.normals);
        for (j, &old) in result.kept.iter().enumerate() {
            assert_eq!(old, take(1)[0] as usize);
            assert_eq!(b.mesh.faces()[j].map(|v| v as f64), take(3));
            assert_eq!(b.uv_indices[j].map(|v| v.unwrap() as f64), take(3));
            assert_eq!(b.material_indices[j] as f64, take(1)[0]);
            assert_eq!(b.face_properties[0].data[j], old as f64);
            if result.merged > 0 {
                assert_eq!(b.color_indices[j], b.uv_indices[j]);
            } else {
                assert!(b.color_indices.is_empty());
            }
            let reverse = (flip as usize) & (1 << old) != 0;
            assert_eq!(result.flipped.contains(&old), reverse);
            let mut normals = a.normal_indices[old];
            if reverse {
                normals.swap(1, 2);
            }
            assert_eq!(b.normal_indices[j], normals);
        }
        for row in b.mesh.connectivity(true).neighbors {
            assert_eq!(row.map(|v| v.map_or(-1., |i| i as f64)), take(3));
        }
        assert_eq!(b.mesh.is_closed(), closed != 0.);
        if closed != 0. {
            assert!((b.mesh.signed_volume() - take(1)[0]).abs() < 1e-15);
        }
        assert_eq!(i, values.len());
        if id == 4. {
            assert_eq!(result.collapsed, [2, 4]);
            assert_eq!(result.duplicates, [3]);
            assert!(a.repair(tolerance, RepairOptions::default()).is_none());
        } else {
            let original = a.repair(tolerance, RepairOptions::default()).unwrap();
            assert_eq!(original.asset.mesh.faces().as_flattened(), result.remap);
            assert!(original.flipped.is_empty());
        }
    }
}

#[test]
fn ambiguous_surfaces_reject_orientation_only() {
    let p = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Y];
    for faces in [
        vec![[0, 1, 2], [1, 0, 3], [0, 1, 4]],
        vec![[0, 1, 2], [0, 2, 1]],
    ] {
        let asset = ConnectedAsset::new(TriangleMesh::new(p.clone(), faces).unwrap());
        assert!(asset.repair(0., REPAIR).is_none());
        let preserved = asset
            .repair(
                0.,
                RepairOptions {
                    orient: false,
                    ..REPAIR
                },
            )
            .unwrap();
        assert_eq!(preserved.asset.mesh.faces(), asset.mesh.faces());
    }
}

#[test]
fn invalid_channel_and_all_collapsed_are_atomic() {
    let mut a = patch(&[0., 0., 0., 1., 0., 0., 0., 1., 0.]);
    assert!(a.repair(2., REPAIR).is_none());
    for t in [-1., f64::NAN, f64::INFINITY] {
        assert!(a.repair(t, REPAIR).is_none());
    }
    assert_eq!(a.repair(1., REPAIR).unwrap().merged, 0);
    a.uv_indices[0][2] = Some(4);
    assert!(a.repair(0., REPAIR).is_none());
}

#[test]
fn orientation_detects_twisted_strip_and_translated_solids() {
    // A Möbius strip has no edge with more than two faces, but following
    // the shared edges around the strip gives contradictory flip parity.
    let strip = ConnectedAsset::new(
        TriangleMesh::new(
            (0..6)
                .map(|i| Vec3::new(i as f64, (i * i) as f64, 0.))
                .collect(),
            vec![
                [0, 1, 2],
                [1, 3, 2],
                [2, 3, 4],
                [3, 5, 4],
                [4, 5, 1],
                [5, 0, 1],
            ],
        )
        .unwrap(),
    );
    assert!(strip.mesh.connectivity(true).edge_manifold);
    assert!(strip.repair(0., REPAIR).is_none());

    let t = Vec3::new(1e12, -1e12, 1e12);
    let shell = ConnectedAsset::new(
        TriangleMesh::new(
            vec![t, t + Vec3::X, t + Vec3::Y, t + Vec3::Z],
            vec![[0, 1, 2], [0, 3, 1], [0, 2, 3], [1, 3, 2]],
        )
        .unwrap(),
    );
    let repaired = shell.repair(0., REPAIR).unwrap();
    assert_eq!(repaired.flipped, [0, 1, 2, 3]);
    assert_eq!(repaired.asset.mesh.signed_volume(), 1. / 6.);
}
