//! C++ ChBlender output parsed by src/tests/rust/blender-export.sh.
use chrono_rs::{
    assets::{BlenderExport, Material, VisualModel},
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};

fn scene() -> VisualModel {
    let mut m = VisualModel::default();
    let material = m
        .add_material(Material {
            diffuse: Color::new(0.125, 0.25, 0.5),
            opacity: 0.625,
        })
        .unwrap();
    let quad = TriangleMesh::new(
        vec![
            Vec3::new(2., 1., 0.),
            Vec3::new(3., 1., 0.),
            Vec3::new(3., 2., 0.),
            Vec3::new(2., 2., 0.),
        ],
        vec![[0, 1, 2], [2, 3, 0]],
    )
    .unwrap();
    let mesh = m.add_mesh(quad, material).unwrap();
    for frame in [
        Frame::new(Vec3::new(1., 1., 0.), Quat::IDENTITY),
        Frame::new(-Vec3::Y, Quat::new(0.8, 0., 0., 0.6)),
        Frame::new(Vec3::X * 0.5, Quat::IDENTITY),
    ] {
        m.add_instance(mesh, frame, false).unwrap();
    }
    m
}

fn pose(row: &[f64]) -> Frame {
    Frame::new(
        Vec3::new(row[3], row[4], row[5]),
        Quat::new(row[6], row[7], row[8], row[9]),
    )
}

// Read the actual Python tuple pair. C++ prints only six significant digits.
fn compare(line: &str, expected: &[f64]) {
    let values: Vec<_> = line
        .split(',')
        .skip(1)
        .take(7)
        .map(|x| x.trim_matches(['(', ')']).parse::<f64>().unwrap())
        .collect();
    assert_eq!(values.len(), 7);
    for (x, y) in values.iter().zip(expected) {
        assert!((x - y).abs() < 5e-7, "{x} != {y}");
    }
}

#[test]
fn two_bodies_share_a_quad() {
    let mut m = scene();
    let scene = BlenderExport::new(&m, &[0, 0, 1], true).unwrap();
    assert!(m.set_frame(0, Frame::IDENTITY));
    let assets = scene.assets();
    assert_eq!(assets.matches("bpy.data.meshes.new(").count(), 1);
    assert_eq!(assets.matches("make_bsdf_material(").count(), 1);
    assert!(assets.contains("'material_0',(0.125,0.25,0.5,1),metallic=0,transmission=0.375"));
    assert!(assets
        .contains("verts = [\n(2.0,1.0,0.0),\n(3.0,1.0,0.0),\n(3.0,2.0,0.0),\n(2.0,2.0,0.0),"));
    assert!(assets.contains("faces = [\n(0,1,2),\n(2,3,0),"));
    let rows: Vec<Vec<f64>> = include_str!("blender-export.csv")
        .lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 6);
    for (index, rows) in rows.as_chunks::<3>().0.iter().enumerate() {
        let script = scene.frame(&[pose(&rows[0]), pose(&rows[2])]).unwrap();
        let mut lines = script.lines();
        for (i, row) in rows.iter().enumerate() {
            assert_eq!(row.len(), 26);
            assert_eq!(row[0], index as f64);
            if i != 1 {
                let parent = lines.next().unwrap();
                assert!(
                    parent.starts_with(&format!("make_chrono_object_assetlist('body_{}',", row[2]))
                );
                compare(parent, &row[10..17]);
            }
            let item = lines.next().unwrap();
            assert!(item.starts_with(&format!(" ['shape_{}',", row[17])));
            assert!(item.ends_with(&format!("['material_{}']],", row[18])));
            compare(item, &row[19..]);
            if i != 0 {
                assert_eq!(lines.next(), Some("])"));
            }
        }
        assert_eq!(lines.next(), None);
    }
}

#[test]
fn invalid_owners_and_pose_rejected() {
    let m = scene();
    for ids in [&[1][..], &[1, 1, 1], &[0, 2, 0], &[0, usize::MAX, 0]] {
        assert!(BlenderExport::new(&m, ids, false).is_none());
    }
    let scene = BlenderExport::new(&m, &[], false).unwrap();
    assert_eq!(BlenderExport::frame_path(123), "output/state00123.py");
    assert!(scene.frame(&[]).is_none());
    assert!(scene
        .frame(&[Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.)
        }])
        .is_none());
    assert!(scene
        .frame(&[Frame::IDENTITY])
        .unwrap()
        .contains("'body_0',(0.0,0.0,0.0),(1.0,0.0,0.0,0.0)"));
}

#[test]
fn wireframe_modifier_does_not_duplicate_geometry() {
    let mut m = scene();
    m.add_instance(0, Frame::IDENTITY, true).unwrap();
    let scene = BlenderExport::new(&m, &[], true).unwrap();
    assert_eq!(scene.assets().matches("bpy.data.meshes.new(").count(), 1);
    assert_eq!(scene.assets().matches("bpy.data.objects.new(").count(), 2);
    assert_eq!(scene.assets().matches("type='WIREFRAME'").count(), 1);
    assert_eq!(
        scene
            .frame(&[Frame::IDENTITY])
            .unwrap()
            .matches("'shape_0_wire'")
            .count(),
        1
    );
}
