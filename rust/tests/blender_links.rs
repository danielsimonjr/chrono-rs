//! CHRONO_BLENDER_OUT can point to blender-links.sh's OUT for playback.
use chrono_rs::{
    assets::{BlenderCamera, BlenderExport, BlenderLink, BlenderScene, Material, VisualModel},
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::{fs, path::PathBuf};

fn model() -> VisualModel {
    let mut m = VisualModel::default();
    let mat = m
        .add_material(Material {
            diffuse: Color::new(1., 1., 1.),
            opacity: 1.,
        })
        .unwrap();
    let shape = TriangleMesh::new(
        vec![
            Vec3::new(-0.375, -0.25, 0.),
            Vec3::new(0.375, -0.25, 0.),
            Vec3::Y * 0.25,
        ],
        vec![[0, 1, 2]],
    )
    .unwrap();
    let id = m.add_mesh(shape, mat).unwrap();
    for _ in 0..2 {
        m.add_instance(id, Frame::IDENTITY, false).unwrap();
    }
    m
}

fn mate() -> BlenderLink {
    BlenderLink {
        bodies: [0, 1],
        anchors: [
            Frame::new(Vec3::new(0.25, 0.5, 0.), Quat::new(0.8, 0., 0.6, 0.)),
            Frame::new(Vec3::new(-0.25, -0.5, 0.125), Quat::new(0.8, 0.6, 0., 0.)),
        ],
    }
}

#[test]
fn moving_mate_frames_match_chblender() {
    let m = model();
    let mut rows = include_str!("blender-links.csv").lines();
    for (mode, folder) in ["standard", "custom"].into_iter().enumerate() {
        let scene = BlenderScene {
            frame: (mode == 1)
                .then(|| Frame::new(Vec3::new(0.5, 0.125, -0.25), Quat::new(0.8, 0., 0., 0.6))),
            resolution: Some([128, 96]),
            cameras: vec![BlenderCamera {
                body: None,
                position: Vec3::Z * 6.,
                aim: Vec3::ZERO,
                up: Vec3::Y,
                angle_deg: 40.,
                orthographic: false,
            }],
            ..Default::default()
        };
        let mut export = BlenderExport::with_scene(&m, &[0, 1], false, &[], &scene).unwrap();
        let out = std::env::var_os("CHRONO_BLENDER_OUT")
            .map(|p| PathBuf::from(p).join(folder).join("native"));
        if let Some(path) = &out {
            fs::create_dir_all(path.join("output")).unwrap();
            fs::write(path.join(BlenderExport::ASSETS_PATH), export.assets()).unwrap();
        }
        assert!(export.set_link_frames(&[mate()], 0.625));
        for step in 0..4 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 19);
            assert_eq!(row[..3], [mode as f64, step as f64, 0.625]);
            if step == 2 {
                assert!(export.set_link_frames(&[], 0.625));
            }
            if step == 3 {
                assert!(export.remove(1));
                assert!(export.set_link_frames(&[mate()], 0.625));
            }
            let i = step as f64;
            let poses = [
                Frame::new(
                    Vec3::new(-1. + i / 8., 0.125, 0.),
                    if step == 0 {
                        Quat::IDENTITY
                    } else {
                        Quat::new(0.8, 0., 0., 0.6)
                    },
                ),
                Frame::new(
                    Vec3::new(1., 0., -i / 16.),
                    if step == 0 {
                        Quat::IDENTITY
                    } else {
                        Quat::new(0.8, 0., 0.6, 0.)
                    },
                ),
            ];
            let text = export.frame(&poses).unwrap();
            assert_eq!(
                text.matches("make_chrono_object_assetlist(").count(),
                row[3] as usize
            );
            let axes: Vec<_> = text.split("make_chrono_csys(").skip(1).collect();
            assert_eq!(axes.len(), row[4] as usize);
            for (j, axis) in axes.iter().enumerate() {
                let (p, s) = axis.split_once(",None,").unwrap();
                assert!(s.starts_with("0.625)"));
                let name = ["A", "B"][j];
                assert!(s.contains(&format!("'link_0_frame_{name}'")));
                let actual: Vec<f64> = p
                    .replace(['(', ')'], "")
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(actual.len(), 7);
                for (a, b) in actual.iter().zip(&row[5 + 7 * j..]) {
                    assert!((a - b).abs() < 1e-12);
                }
            }
            if let Some(path) = &out {
                fs::write(path.join(format!("output/state{step:05}.py")), text).unwrap();
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_replacement_preserves_selected_anchors() {
    let mut export = BlenderExport::new(&model(), &[0, 1], true).unwrap();
    let poses = [Frame::IDENTITY; 2];
    export.remove_all();
    assert!(export.set_link_frames(&[mate()], 1.));
    let good = export.frame(&poses).unwrap();
    let first = good
        .split_once("make_chrono_csys((")
        .unwrap()
        .1
        .split_once(')')
        .unwrap()
        .0;
    let xyz: Vec<f64> = first.split(',').map(|s| s.parse().unwrap()).collect();
    assert_eq!(xyz.len(), 3);
    assert!(xyz
        .iter()
        .zip([0.25, 0., 0.5])
        .all(|(x, y)| (x - y).abs() < 1e-12));
    assert!(!export.set_link_frames(&[], 0.));
    assert!(!export.set_link_frames(&[], f64::INFINITY));
    let mut bad = mate();
    bad.anchors[1].rotation = Quat::new(0., 0., 0., 0.);
    assert!(!export.set_link_frames(&[mate(), bad], 1.));
    assert!(!export.set_link_frames(
        &[BlenderLink {
            bodies: [1, 2],
            ..mate()
        }],
        1.
    ));
    assert_eq!(export.frame(&poses).unwrap(), good);
}
