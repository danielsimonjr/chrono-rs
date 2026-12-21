use chrono_rs::{
    math::Vec3,
    surface::{ConnectedAsset, ObjReport},
};

fn checksum(values: impl Iterator<Item = f64>) -> u32 {
    values
        .flat_map(|x| (if x == 0. { 0. } else { x }).to_le_bytes())
        .fold(2166136261u32, |hash, byte| {
            (hash ^ u32::from(byte)).wrapping_mul(16777619)
        })
}

#[test]
fn vehicle_assets_keep_chrono_triangle_order_before_collision_validation() {
    let paths = include_str!("mesh-vehicles.txt").lines();
    let rows = include_str!("mesh-vehicles.csv").lines();
    assert_eq!(paths.clone().count(), 23);
    assert_eq!(rows.clone().count(), 23);
    let mut total_faces = 0;
    let mut rejected = 0;
    for (path, row) in paths.zip(rows) {
        let expected: Vec<u32> = row.split(',').map(|x| x.parse().unwrap()).collect();
        let text = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("..")
                .join(path),
        )
        .unwrap();
        let report = ObjReport::from_obj(&text, true, true).unwrap();
        let xyz = |p: &Vec3| [p.x, p.y, p.z];
        let index = |i: &Option<usize>| i.map_or(-1., |x| x as f64);
        let result = [
            report.vertices.len() as u32,
            report.indices.len() as u32,
            report.normals.len() as u32,
            report.uv.len() as u32,
            report.degenerate_faces.len() as u32,
            checksum(report.vertices.iter().flat_map(xyz)),
            checksum(report.indices.iter().flatten().map(|&x| x as f64)),
            checksum(report.normals.iter().flat_map(xyz)),
            checksum(report.normal_indices.iter().flatten().map(index)),
            checksum(report.uv.iter().flatten().copied()),
            checksum(report.uv_indices.iter().flatten().map(index)),
        ];
        assert_eq!(&result[..], expected, "{path}");
        total_faces += report.indices.len();
        let strict = ConnectedAsset::from_obj(&text, true, true);
        if expected[4] > 0 {
            assert!(strict.is_err(), "{path}");
            rejected += 1;
        } else {
            assert_eq!(strict.unwrap().mesh.faces(), report.indices);
        }
    }
    assert_eq!((total_faces, rejected), (41433, 5));
}

#[test]
fn diagnostics_keep_original_line_and_triangle_numbers() {
    let points = "v 0 0 0\nv 1 1 0\nv 0 1 0\nv 1 0 0\n";
    let obj = format!("{points}f 1 2 3 4\nf 1 1 4\n");
    let report = ObjReport::from_obj(&obj, false, false).unwrap();
    assert_eq!(report.crossing_lines, [5]);
    assert_eq!(report.degenerate_faces, [2]);
    assert!(report.incomplete_lines.is_empty());
    assert!(ConnectedAsset::from_obj(&obj, false, false).is_err());
    for bad in ["f 1 2 5", "f 1/1 2 3", "f 0 1 2", "v NaN 0 0"] {
        assert!(ObjReport::from_obj(&format!("{points}{bad}"), false, false).is_err());
    }
}
