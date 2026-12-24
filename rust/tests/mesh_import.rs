//! Connected assets from the original C++ OBJ and binary STL readers.
use chrono_rs::{
    math::Vec3,
    surface::{ConnectedAsset, TriangleMesh},
};

#[test]
fn attributes_and_positions_match_chrono() {
    let rows = include_str!("mesh-import.csv");
    assert_eq!(rows.lines().count(), 10);
    for (case, line) in rows.lines().enumerate() {
        let data: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(data[0], case as f64);
        let (bytes, expected) = data[9..].split_at(data[4] as usize);
        let bytes: Vec<u8> = bytes.iter().map(|&n| n as u8).collect();
        let asset = if data[1] != 0. {
            ConnectedAsset::from_stl(&bytes, data[2] != 0.).unwrap()
        } else {
            ConnectedAsset::from_obj(
                std::str::from_utf8(&bytes).unwrap(),
                data[2] != 0.,
                data[3] != 0.,
            )
            .unwrap()
        };
        let mesh = &asset.mesh;
        assert_eq!(
            [
                mesh.vertices().len(),
                mesh.faces().len(),
                asset.normals.len(),
                asset.uv.len()
            ]
            .map(|n| n as f64),
            data[5..9]
        );
        let xyz = |p: &Vec3| [p.x, p.y, p.z];
        let id = |i: &Option<usize>| i.map_or(-1., |n| n as f64);
        let mut actual: Vec<_> = mesh.vertices().iter().flat_map(xyz).collect();
        actual.extend(mesh.faces().iter().flatten().map(|&i| i as f64));
        actual.extend(asset.normals.iter().flat_map(xyz));
        actual.extend(asset.normal_indices.iter().flatten().map(id));
        actual.extend(asset.uv.iter().flatten().copied());
        actual.extend(asset.uv_indices.iter().flatten().map(id));
        assert_eq!(actual, expected, "case {case}");
        if case == 0 {
            // Authored UV seams must not become geometric boundaries.
            assert!(mesh.is_closed());
            assert_eq!(mesh.edges().len(), 18);
            assert_eq!(mesh.signed_volume(), 8.);
        }
    }
}

#[test]
fn strict_obj_import_checks_channels_and_projected_geometry() {
    let text = "v 0 0 0\nv 0 0 2\nv 2 0 2\nv 2 0 0\nvt 0.5\nvn 0 1 0\n";
    let quad = ConnectedAsset::from_obj(&format!("{text}f 1/1/1 2//1 3/1 4"), true, true).unwrap();
    assert_eq!(quad.mesh.area(), 4.);
    assert_eq!(quad.uv, [[0.5, 0.]]);
    assert_eq!(
        quad.normal_indices,
        [[Some(0), Some(0), None], [Some(0), None, None]]
    );
    for face in [
        "1/2 2 3",
        "1//-2 2 3",
        "1//0 2 3",
        "1/1/1/1 2 3",
        "1 3 2 4",
        "1 2 3 2 4",
    ] {
        assert!(
            ConnectedAsset::from_obj(&format!("{text}f {face}"), false, false).is_err(),
            "{face}"
        );
    }
    let too_long = format!("{text}f {}", "1 ".repeat(4097));
    assert!(ConnectedAsset::from_obj(&too_long, false, false).is_err());
    let narrow = "v 1 0 0\nv 1.000000001 0 0\nv 1 1 0\nf 1 2 3";
    assert!(ConnectedAsset::from_obj(narrow, false, false).is_err());
    assert!(TriangleMesh::from_obj(narrow).is_ok());
}
