//! Set CHRONO_BLENDER_OUT to blender-list.sh's OUT for optional Blender playback.
use chrono_rs::{
    assets::{
        BlenderCamera, BlenderExport, BlenderItems, BlenderMesh, BlenderScene, Material,
        VisualModel,
    },
    color::Color,
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::{fs, path::PathBuf};

fn triangle(step: usize) -> TriangleMesh {
    TriangleMesh::new(
        vec![
            Vec3::new(-0.375, -0.5, 0.),
            Vec3::new(0.375, -0.5, 0.),
            Vec3::new(step as f64 / 16., 0.5, 0.),
        ],
        vec![[0, 1, 2]],
    )
    .unwrap()
}
fn model() -> VisualModel {
    let mut m = VisualModel::default();
    for diffuse in [Color::new(1., 0.5, 0.125), Color::new(0.125, 0.5, 1.)] {
        let id = m
            .add_material(Material {
                diffuse,
                opacity: 1.,
            })
            .unwrap();
        m.add_mesh(triangle(0), id).unwrap();
    }
    for mesh in [0, 0, 1] {
        m.add_instance(mesh, Frame::IDENTITY, false).unwrap();
    }
    assert!(m.set_visible(0, false));
    m
}

#[test]
fn changing_membership_matches_chblender() {
    let rows: Vec<Vec<f64>> = include_str!("blender-list.csv")
        .lines()
        .map(|s| s.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 12);
    let m = model();
    let options = BlenderScene {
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
    for (mode, folder) in ["plain", "ranked", "visible"].into_iter().enumerate() {
        // C++ computes a tag but uses GetName even when tags are enabled.
        // The third run explicitly opts into tag names and visibility.
        let visible = mode == 2;
        let items = BlenderItems {
            rank: (mode != 0).then_some(7),
            tags: if visible { &[101, 102, 103] } else { &[] },
            visible_only: visible,
        };
        let mut export =
            BlenderExport::with_items(&m, &[0, 1, 2], false, &[], &options, &[1], items).unwrap();
        let out = std::env::var_os("CHRONO_BLENDER_OUT")
            .map(|p| PathBuf::from(p).join(folder).join("native"));
        if let Some(path) = &out {
            fs::create_dir_all(path.join("output")).unwrap();
            fs::write(path.join(BlenderExport::ASSETS_PATH), export.assets()).unwrap();
        }
        let prefix = if mode == 0 { "" } else { "7_" };
        assert!(export.assets().contains(&format!("'shape_{prefix}0'")));
        for step in 0..6 {
            match step {
                0 => assert!(export.set_render_list(&[0])),
                1 => assert!(export.add(2) && export.add(2)),
                2 => assert!(export.remove(0) && export.add(1)),
                3 => export.remove_all(),
                4 => export.add_all(),
                _ => assert!(export.remove(1) && export.remove(2)),
            }
            let poses = [-1., 0., 1.].map(|x| Frame {
                position: Vec3::new(x, step as f64 / 16., 0.),
                ..Frame::IDENTITY
            });
            let geometry = triangle(step);
            let update = BlenderMesh {
                mesh: 1,
                geometry: &geometry,
                colors: &[],
                uv: None,
            };
            let state = export.frame_with_meshes(&poses, &[], &[update]).unwrap();
            let row = &rows[mode.min(1) * 6 + step];
            assert_eq!(row.len(), 16);
            assert_eq!(row[..2], [if mode == 0 { -1. } else { 7. }, step as f64]);
            assert_eq!(
                state.matches("chrono_frame_assets.objects.link(").count(),
                row[2] as usize
            );
            if row[2] != 0. {
                assert!(state.contains(&format!("({:?},0.5,0.0),", row[3])));
            }
            let mut bodies = state.split("make_chrono_object_assetlist(").skip(1);
            for (id, entry) in row[4..].as_chunks::<4>().0.iter().enumerate() {
                if entry[0] == 0. || visible && id != 2 {
                    continue;
                }
                let name = if visible {
                    items.tags[id].to_string()
                } else {
                    format!("body_{id}")
                };
                let body = bodies.next().unwrap();
                let [_, x, y, z] = *entry;
                assert!(body.starts_with(&format!("'{name}',({x:?},{y:?},{z:?})")));
                let asset = usize::from(id == 2);
                assert!(body.contains(&format!("'shape_{prefix}{asset}'")));
                assert!(body.contains(&format!("'material_{prefix}{asset}'")));
            }
            assert!(bodies.next().is_none());
            if step == 3 {
                assert!(state.is_empty());
            }
            if let Some(path) = &out {
                fs::write(path.join(format!("output/state{step:05}.py")), state).unwrap();
            }
        }
    }
}

#[test]
fn membership_edits_are_atomic() {
    let m = model();
    let options = BlenderScene::default();
    let make = |tags: &[i32]| {
        BlenderExport::with_items(
            &m,
            &[0, 1, 2],
            false,
            &[],
            &options,
            &[],
            BlenderItems {
                tags,
                ..Default::default()
            },
        )
    };
    assert!(make(&[1, 1, 2]).is_none());
    assert!(make(&[1]).is_none());
    let mut export = make(&[-1, 2, 3]).unwrap();
    let poses = [Frame::IDENTITY; 3];
    assert!(export.set_render_list(&[0, 0]));
    let before = export.frame(&poses).unwrap();
    assert_eq!(before.matches("make_chrono_object_assetlist(").count(), 1);
    assert!(before.contains("'-1'"));
    assert!(!export.add(3));
    assert!(!export.remove(3));
    assert!(!export.set_render_list(&[2, usize::MAX]));
    assert_eq!(export.frame(&poses).unwrap(), before);
    assert!(export.set_render_list(&[]));
    assert!(export.frame(&poses).unwrap().is_empty());
}
