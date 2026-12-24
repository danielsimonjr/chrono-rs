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

#[test]
fn chrono_emitted_vehicle_surfaces_preserve_valid_faces_and_provenance() {
    use chrono_rs::{geometry::CollisionMesh, math::Frame, surface::ObjSurface};
    let mut total = 0;
    let mut discarded = 0;
    let mut count = 0;
    for (path, row) in include_str!("mesh-vehicles.txt")
        .lines()
        .zip(include_str!("mesh-vehicle-surfaces.csv").lines())
    {
        let r: Vec<f64> = row.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(r.len(), 7);
        let text = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("..")
                .join(path),
        )
        .unwrap();
        let surface = ObjSurface::from_obj(&text, true, true).unwrap();
        let a = surface.asset;
        let index = |i: &Option<usize>| i.map_or(-1., |x| x as f64);
        assert_eq!(a.mesh.faces().len(), r[0] as usize);
        assert_eq!(surface.source_faces.len(), a.mesh.faces().len());
        let hashes = [
            checksum(surface.source_faces.iter().map(|&i| i as f64)),
            checksum(surface.degenerate_faces.iter().map(|&i| i as f64)),
            checksum(a.mesh.faces().iter().flatten().map(|&i| i as f64)),
            checksum(a.normal_indices.iter().flatten().map(index)),
            checksum(a.uv_indices.iter().flatten().map(index)),
        ];
        assert_eq!(hashes.map(f64::from), r[1..6], "{path}");
        assert!(
            (a.mesh.area() - r[6]).abs() < 1e-10 * r[6].max(1.),
            "{path}"
        );
        if path.ends_with("hmmwv_chassis_col.obj") {
            assert_eq!(surface.incomplete_lines.len(), 17);
        }
        if path.ends_with("JeepCherokee_col.obj") {
            assert_eq!(surface.crossing_lines.len(), 2);
        }
        let collider = CollisionMesh::new(a.mesh).unwrap();
        assert!(collider.bounds(Frame::IDENTITY).is_some());
        assert_eq!(collider.faces().len(), surface.source_faces.len());
        total += collider.faces().len();
        discarded += surface.degenerate_faces.len();
        count += 1;
    }
    assert_eq!((count, total, discarded), (23, 41403, 30));
}

#[test]
fn discarded_triangle_corners_do_not_leak_into_neighbors() {
    use chrono_rs::surface::ObjSurface;
    let points = "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nvt 1 1\n";
    let partial = format!("{points}f 1/1 1/1 2/1\nf 3//1 2/1 1\nf 1 1 1\n");
    let s = ObjSurface::from_obj(&partial, true, true).unwrap();
    assert_eq!(s.degenerate_faces, [0, 2]);
    assert_eq!(s.source_faces, [1]);
    assert_eq!(s.asset.normal_indices, [[Some(0), None, None]]);
    assert_eq!(s.asset.uv_indices, [[None, Some(0), None]]);
    let bare = ObjSurface::from_obj(&partial, false, false).unwrap();
    assert!(bare.asset.normal_indices.is_empty() && bare.asset.uv_indices.is_empty());
    for face in ["f 1 1 1", "f 1 2 5", "f 1/2 2 3", "v NaN 0 0"] {
        assert!(ObjSurface::from_obj(&format!("{points}{face}"), true, true).is_err());
    }
}
