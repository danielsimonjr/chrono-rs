//! Replays `terrain-rigid.csv` from FlatTerrain.cpp and RigidTerrain.cpp
//! (src/tests/rust/terrain-rigid.sh): FindPoint hits and GetProperties of
//! box patches, a Wavefront mesh patch above a box, a height-map patch, the
//! RigidObstacle2.json description, a mesh with a sweep-sphere radius and a
//! mesh rolled and pitched out of the horizontal.
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::surface::ConnectedAsset;
use chrono_rs::terrain::Terrain;

/// Box and flat patches are closed-form doubles. Mesh and height-map hits
/// come from the single-precision Bullet ray, which both sides evaluate with
/// the same float rounding of the endpoints, the OBJ vertices (tinyobj reads
/// floats) and the hit fraction. Every value agrees to 4.4e-16.
const TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("terrain-rigid.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn mu(v: f32) -> f64 {
    f64::from(v)
}

fn z(angle: f64) -> Quat {
    Quat::from_axis_angle(Vec3::Z, angle)
}

fn scene(index: usize, rows: &[Vec<f64>]) -> Terrain {
    match index {
        0 => Terrain::flat(0.3, mu(0.7)).unwrap(),
        1 => {
            let mut t = Terrain::flat(0.0, mu(0.8)).unwrap();
            t.add_patch(Frame::new(Vec3::ZERO, Quat::IDENTITY), 20.0, 10.0, mu(0.9))
                .unwrap();
            let rot = z(0.5) * Quat::from_axis_angle(Vec3::Y, -0.08);
            t.add_patch(
                Frame::new(Vec3::new(12.0, 3.0, 0.4), rot),
                8.0,
                4.0,
                mu(0.5),
            )
            .unwrap();
            t.add_patch(
                Frame::new(Vec3::new(-6.0, -3.0, 0.0), Quat::IDENTITY),
                6.0,
                3.0,
                mu(0.3),
            )
            .unwrap();
            t
        }
        2 => {
            let mut t = Terrain::flat(0.0, mu(0.8)).unwrap();
            t.add_patch(
                Frame::new(Vec3::new(0.0, 0.0, -0.1), Quat::IDENTITY),
                30.0,
                30.0,
                mu(0.45),
            )
            .unwrap();
            let obj = include_str!("../../data/vehicle/terrain/meshes/halfround_100mm.obj");
            // ChTriangleMeshConnected::CreateFromWavefrontFile keeps tinyobj's floats.
            let mesh = ConnectedAsset::from_obj(obj, true, true).unwrap().mesh;
            t.add_mesh_patch(
                Frame::new(Vec3::new(3.0, -2.0, 0.25), z(0.4)),
                mesh,
                0.0,
                mu(0.6),
            )
            .unwrap();
            t
        }
        5 => {
            let obj = include_str!("../../data/vehicle/terrain/meshes/halfround_100mm.obj");
            let mesh = ConnectedAsset::from_obj(obj, true, true).unwrap().mesh;
            let mut t = Terrain::flat(0.0, mu(0.8)).unwrap();
            t.add_mesh_patch(
                Frame::new(Vec3::new(-1.0, 1.0, 0.1), z(-0.7)),
                mesh,
                0.02,
                mu(0.65),
            )
            .unwrap();
            t
        }
        6 => {
            let obj = include_str!("../../data/vehicle/terrain/meshes/halfround_100mm.obj");
            let mesh = ConnectedAsset::from_obj(obj, true, true).unwrap().mesh;
            let mut t = Terrain::flat(0.0, mu(0.8)).unwrap();
            let rot = Quat::from_axis_angle(Vec3::X, 5f64.to_radians())
                * Quat::from_axis_angle(Vec3::Y, -3f64.to_radians());
            t.add_mesh_patch(
                Frame::new(Vec3::new(2.0, -1.0, 0.3), rot),
                mesh,
                0.0,
                mu(0.35),
            )
            .unwrap();
            t
        }
        4 => {
            let json = include_str!("../../data/vehicle/terrain/RigidObstacle2.json");
            let obj = include_str!("../../data/vehicle/terrain/meshes/halfround_100mm.obj");
            let mesh = |file: &str| {
                assert_eq!(file, "terrain/meshes/halfround_100mm.obj");
                ConnectedAsset::from_obj(obj, true, true).ok()
            };
            Terrain::from_rigid_json(json, mesh, |_| None).unwrap()
        }
        _ => {
            let info = rows
                .iter()
                .find(|r| r[0] == 3.0 && r[1] == -1000.0)
                .unwrap();
            assert_eq!(info[2], 65535.0);
            let (width, height) = (info[3] as usize, info[4] as usize);
            let mut levels = Vec::with_capacity(width * height);
            for iy in 0..height {
                let row = rows
                    .iter()
                    .find(|r| r[0] == 3.0 && r[1] == -1.0 - iy as f64)
                    .unwrap();
                levels.extend(row[2..].iter().map(|&g| g as u16));
            }
            assert_eq!(levels.len(), width * height);
            let mut t = Terrain::flat(0.0, mu(0.8)).unwrap();
            let frame = Frame::new(Vec3::new(1.0, 2.0, 0.2), z(-0.3));
            t.add_height_map_patch(frame, width, &levels, 30.0, 20.0, -0.5, 1.5, 0.0, mu(0.75))
                .unwrap();
            t
        }
    }
}

#[test]
fn replays_flat_and_rigid_terrain() {
    let rows = rows();
    assert_eq!(rows.len(), 2908);
    let mut worst = [0.0f64; 7];
    let mut count = 0;
    for (s, largest) in worst.iter_mut().enumerate() {
        let t = scene(s, &rows);
        for r in rows.iter().filter(|r| r[0] == s as f64 && r[1] >= 0.0) {
            let loc = Vec3::new(r[2], r[3], r[4]);
            let hit = t.find_point(loc).unwrap().is_some();
            if s > 0 {
                assert_eq!(hit, r[5] == 1.0, "scene {s} row {}", r[1]);
            }
            let q = t.query(loc).unwrap();
            let actual = [
                q.height, q.point.x, q.point.y, q.point.z, q.normal.x, q.normal.y, q.normal.z,
            ];
            for (k, (a, e)) in actual.iter().zip(&r[6..13]).enumerate() {
                let err = (a - e).abs();
                assert!(err <= TOL, "scene {s} row {} field {k}: {a} vs {e}", r[1]);
                *largest = largest.max(err);
            }
            assert_eq!(q.friction, r[13], "scene {s} row {}", r[1]);
            count += 1;
        }
    }
    println!("{count} queries, largest error per scene {worst:?}");
}

#[test]
fn rejects_bad_patches_and_queries_without_mutation() {
    let mut t = Terrain::default();
    let frame = Frame::new(Vec3::ZERO, Quat::IDENTITY);
    assert!(t
        .add_height_map_patch(frame, 2, &[0; 3], 1.0, 1.0, 0.0, 1.0, 0.0, 0.8)
        .is_none());
    // hMax below hMin is a negative scale in RigidTerrain: black is the top.
    let mut inverted = Terrain::default();
    inverted
        .add_height_map_patch(frame, 2, &[0, 0, 0, 65535], 2.0, 2.0, 1.0, 0.0, 0.0, 0.8)
        .unwrap();
    let top = inverted
        .find_point(Vec3::new(-0.9, 0.9, 5.0))
        .unwrap()
        .unwrap();
    assert!((top.height - 1.0).abs() < 1e-6);
    assert!(t
        .add_height_map_patch(frame, 2, &[0; 4], 1.0, 1.0, 0.0, 1.0, -0.1, 0.8)
        .is_none());
    let bad = Frame::new(Vec3::new(f64::NAN, 0.0, 0.0), Quat::IDENTITY);
    assert!(t
        .add_height_map_patch(bad, 2, &[0; 4], 1.0, 1.0, 0.0, 1.0, 0.0, 0.8)
        .is_none());
    assert!(t.find_point(Vec3::new(0.0, f64::INFINITY, 0.0)).is_none());
    assert_eq!(t.find_point(Vec3::new(0.2, 0.1, 5.0)), Some(None));
    // A flat white map one metre up: the ray from below misses it.
    t.add_height_map_patch(frame, 2, &[65535; 4], 2.0, 2.0, 0.0, 1.0, 0.0, 0.8)
        .unwrap();
    let hit = t.find_point(Vec3::new(0.2, 0.1, 5.0)).unwrap().unwrap();
    assert!((hit.height - 1.0).abs() < 1e-6);
    assert_eq!(t.find_point(Vec3::new(0.2, 0.1, 0.5)), Some(None));
    assert!((t.sample(0.2, 0.1).unwrap().height - 1.0).abs() < 1e-6);
    let json = include_str!("../../data/vehicle/terrain/RigidObstacle2.json");
    assert!(Terrain::from_rigid_json(json, |_| None, |_| None).is_none());
    let soup = json.replacen(
        "\"Mesh Filename\"",
        "\"Connected Mesh\": false, \"Mesh Filename\"",
        1,
    );
    let empty =
        || ConnectedAsset::from_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", false, false).ok();
    // A triangle soup loads; its hits lie one envelope lower (terrain-rigid-patches).
    let soup_terrain = Terrain::from_rigid_json(&soup, |_| empty(), |_| None).unwrap();
    assert_eq!(soup_terrain.connected_mesh(1), Some(false));
    assert_eq!(soup_terrain.connected_mesh(0), Some(true));
    assert!(Terrain::from_rigid_json(json, |_| empty(), |_| None).is_some());
    let other = json.replacen("RigidTerrain", "SCMTerrain", 1);
    assert!(Terrain::from_rigid_json(&other, |_| empty(), |_| None).is_none());
    let miss = t.query(Vec3::new(5.0, 0.0, 2.0)).unwrap();
    assert_eq!(
        (miss.height, miss.friction, miss.normal),
        (0.0, 0.8, Vec3::Z)
    );
}

#[test]
fn patch_count_and_mesh_faces_are_bounded() {
    let frame = Frame::new(Vec3::ZERO, Quat::IDENTITY);
    let mut t = Terrain::flat(0.0, 0.8).unwrap();
    // 181 × 181 levels give 64800 faces, under the collision-mesh limit.
    let levels = vec![0u16; 181 * 181];
    let mut maps = 0;
    while maps < 20
        && t.add_height_map_patch(frame, 181, &levels, 10.0, 10.0, 0.0, 1.0, 0.0, 0.8)
            .is_some()
    {
        maps += 1;
    }
    assert_eq!(maps * 64800, 518_400);
    assert!(maps * 64800 <= Terrain::MAX_MESH_FACES);
    // 183 × 183 levels give 66248 faces: rejected before the mesh is built.
    let big = vec![0u16; 183 * 183];
    let mut u = Terrain::default();
    assert!(u
        .add_height_map_patch(frame, 183, &big, 10.0, 10.0, 0.0, 1.0, 0.0, 0.8)
        .is_none());
    assert!(u
        .add_height_map_patch(frame, usize::MAX, &[0; 4], 1.0, 1.0, 0.0, 1.0, 0.0, 0.8)
        .is_none());
    let mut boxes = 0;
    while boxes < 5000 && t.add_patch(frame, 1.0, 1.0, 0.8).is_some() {
        boxes += 1;
    }
    assert_eq!(maps + boxes, Terrain::MAX_PATCHES);
    assert!(t.add_plane(Vec3::ZERO, Vec3::Z, 0.8).is_none());
}

#[test]
fn json_box_dimensions_are_length_then_width() {
    // A 10 m by 2 m box rotated a quarter turn about Z: its length runs along Y.
    let json = r#"{"Type": "Terrain", "Template": "RigidTerrain", "Name": "box",
        "Patches": [{"Location": [1, 0, 0.5], "Orientation": [0.7071067811865476, 0, 0, 0.7071067811865476],
        "Geometry": {"Dimensions": [10, 2, 1]}, "Contact Material": {"Coefficient of Friction": 0.7}}]}"#;
    let t = Terrain::from_rigid_json(json, |_| None, |_| None).unwrap();
    let hit = |x: f64, y: f64| t.find_point(Vec3::new(x, y, 3.0)).unwrap();
    let top = hit(1.0, 4.9).unwrap();
    assert_eq!((top.height, top.friction), (0.5, f64::from(0.7f32)));
    assert!(hit(1.9, 0.0).is_some());
    assert!(hit(2.1, 0.0).is_none());
    assert!(hit(1.0, 5.1).is_none());
}

#[test]
fn every_rigid_terrain_file_in_data_loads() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/terrain");
    let tri =
        || ConnectedAsset::from_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", false, false).ok();
    let mut loaded = 0;
    for entry in std::fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        if !(name.starts_with("Rigid") && name.ends_with(".json")) {
            continue;
        }
        let text = std::fs::read_to_string(&path).unwrap();
        let terrain =
            Terrain::from_rigid_json(&text, |_| tri(), |_| Some((2, vec![0, 65535, 0, 65535])));
        // RigidSlope20.json lacks a comma after its file name (line 12).
        // ReadFileJSON throws "Invalid JSON file" (ChUtilsJSON.cpp:44-46), so
        // the RigidTerrain constructor fails; the port rejects the file.
        assert_eq!(terrain.is_some(), name != "RigidSlope20.json", "{name}");
        loaded += 1;
    }
    assert_eq!(loaded, 15);
}
