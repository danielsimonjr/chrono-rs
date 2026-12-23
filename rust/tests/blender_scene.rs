//! Replay the actual Python script literals emitted by ChBlender.
//! Set CHRONO_BLENDER_OUT to blender-scene.sh's OUT to save scripts.
use chrono_rs::{
    assets::{
        BlenderCamera, BlenderExport, BlenderLight, BlenderMaterial, BlenderScene, BlenderUv,
        Material, VisualModel,
    },
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::{fs, path::PathBuf};

const WHITE: Material = Material {
    diffuse: Color {
        r: 1.,
        g: 1.,
        b: 1.,
    },
    opacity: 1.,
};

fn model(wire: bool) -> VisualModel {
    let mut m = VisualModel::default();
    let id = m.add_material(WHITE).unwrap();
    let quad = TriangleMesh::new(
        vec![
            -Vec3::X - Vec3::Y,
            Vec3::X - Vec3::Y,
            Vec3::X + Vec3::Y,
            -Vec3::X + Vec3::Y,
        ],
        vec![[0, 1, 2], [2, 3, 0]],
    )
    .unwrap();
    let mesh = m.add_mesh(quad, id).unwrap();
    m.add_instance(mesh, Frame::IDENTITY, wire).unwrap();
    m
}

fn options(custom: bool) -> BlenderScene {
    BlenderScene {
        frame: custom.then(|| Frame::new(Vec3::new(1., 2., 3.), Quat::new(0.8, 0., 0.6, 0.))),
        resolution: Some([96, 64]),
        wireframe_thickness: 0.0625,
        item_axes: custom.then_some(0.25),
        asset_axes: custom.then_some(0.03),
        cameras: vec![
            BlenderCamera {
                body: None,
                position: Vec3::Z * 4.,
                aim: Vec3::ZERO,
                up: Vec3::Y,
                angle_deg: 50.,
                orthographic: custom,
            },
            BlenderCamera {
                body: Some(0),
                position: Vec3::new(1., 2., 3.),
                aim: Vec3::new(0.125, 0.25, -0.5),
                up: Vec3::Y + Vec3::Z,
                angle_deg: 37.,
                orthographic: !custom,
            },
        ],
        lights: vec![BlenderLight {
            body: Some(0),
            position: Vec3::new(0.5, 0.25, 2.),
            color: Color::new(1., 0.875, 0.75),
            energy: 400.,
            cast_shadow: false,
        }],
        ..Default::default()
    }
}

fn compare(text: &str, prefix: &str, expected: &[f64]) {
    let line = text
        .lines()
        .find_map(|line| line.strip_prefix(prefix))
        .unwrap();
    let actual: Vec<f64> = line
        .split(',')
        .take(expected.len())
        .map(|s| s.trim_matches(['(', ')']).parse().unwrap())
        .collect();
    assert_eq!(actual.len(), expected.len());
    for (x, y) in actual.iter().zip(expected) {
        assert!((x - y).abs() < 5e-6, "{prefix} {x} vs {y}");
    }
}

#[test]
fn camera_light_and_texture_animation() {
    let path = std::env::var_os("CHRONO_BLENDER_OUT").map(PathBuf::from);
    let rows: Vec<Vec<f64>> = include_str!("blender-scene.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 4);
    for (mode, name) in ["standard", "custom"].into_iter().enumerate() {
        let custom = mode == 1;
        let model = model(custom);
        let map = BlenderUv {
            mesh: 0,
            coords: vec![[0., 0.], [1., 0.], [1., 1.], [0., 1.]],
            indices: vec![],
        };
        let export =
            BlenderExport::with_scene(&model, &[], true, &[map], &options(custom)).unwrap();
        let assets = export.assets();
        let dir = path.as_ref().map(|p| p.join(name));
        if let Some(folder) = &dir {
            let native = folder.join("native");
            fs::create_dir_all(native.join("output")).unwrap();
            fs::write(native.join(BlenderExport::ASSETS_PATH), assets).unwrap();
        }
        assert_eq!(assets.matches("bpy.ops.object.camera_add").count(), 2);
        assert!(assets.contains("bpy.context.scene.camera = new_object"));
        assert_eq!(assets.contains("chrono_view_asset_csys = True"), custom);
        assert_eq!(assets.contains("chrono_view_item_csys = True"), custom);
        assert_eq!(export.wireframe_thickness(), 0.0625);
        for (step, texture) in ["first.png", "second.png"].into_iter().enumerate() {
            let row = &rows[2 * mode + step];
            assert_eq!(row.len(), 38);
            assert_eq!(row[..2], [mode as f64, step as f64]);
            let frame = if step == 0 {
                Frame::IDENTITY
            } else {
                Frame::new(Vec3::new(0.25, -0.125, 0.5), Quat::new(0.8, 0., 0.6, 0.))
            };
            let image = dir.clone().unwrap_or_default().join(texture);
            let mat = BlenderMaterial {
                base: WHITE,
                metallic: 0.,
                roughness: 0.75,
                emissive: Color::new(0., 0., 0.),
                diffuse_texture: image.to_str(),
                metallic_texture: None,
                roughness_texture: None,
                bump_map: None,
            };
            let state = export.frame_with_materials(&[frame], &[mat]).unwrap();
            if let Some(folder) = &dir {
                fs::write(
                    folder
                        .join("native")
                        .join(BlenderExport::frame_path(step as u32)),
                    &state,
                )
                .unwrap();
            }
            assert!(state.contains(texture));
            compare(
                assets,
                "bpy.context.scene.render.resolution_x = ",
                &row[2..3],
            );
            compare(
                assets,
                "bpy.context.scene.render.resolution_y = ",
                &row[3..4],
            );
            if custom {
                compare(
                    assets,
                    "new_object.modifiers.new(name='wireframe', type='WIREFRAME').thickness = ",
                    &row[4..5],
                );
            }
            compare(
                &state,
                "make_chrono_object_assetlist('body_0',",
                &row[5..12],
            );
            for (index, script, prefix) in [
                (12, assets, "update_camera_coordinates('default_camera',"),
                (21, state.as_str(), "update_camera_coordinates('camera_1',"),
            ] {
                let field = if row[index] == 1. {
                    "ortho_scale"
                } else {
                    "angle"
                };
                compare(
                    assets,
                    &format!("new_object.data.{field}="),
                    &row[index + 1..index + 2],
                );
                compare(script, prefix, &row[index + 2..index + 9]);
            }
            compare(
                &state,
                "chrono_cameras.objects['light_0'].location = ",
                &row[30..33],
            );
            compare(assets, "lamp.color = ", &row[33..36]);
            compare(assets, "lamp.energy = ", &row[36..37]);
            assert_eq!(assets.contains("lamp.use_shadow = False"), row[37] == 0.);
        }
    }
}

#[test]
fn invalid_scene_never_emits_a_partial_snapshot() {
    let m = model(false);
    let valid =
        |options: &BlenderScene| BlenderExport::with_scene(&m, &[], true, &[], options).is_some();
    for bad in [0., -1., 180., f64::INFINITY, f64::NAN] {
        let mut scene = options(false);
        scene.cameras[0].angle_deg = bad;
        assert!(!valid(&scene));
    }
    let mut scene = options(false);
    scene.cameras[1].body = None;
    assert!(!valid(&scene));
    scene.cameras[1].body = Some(1);
    assert!(!valid(&scene));
    scene.cameras.pop();
    scene.cameras[0].up = Vec3::Z;
    assert!(!valid(&scene));
    scene.cameras[0].up = Vec3::X;
    scene.cameras[0].position = Vec3::ZERO;
    assert!(!valid(&scene));
    scene.cameras.clear();
    scene.lights[0].body = None;
    assert!(valid(&scene));
    scene.lights[0].color.r = 1.1;
    assert!(!valid(&scene));
    scene.lights.clear();
    scene.resolution = Some([3, 64]);
    assert!(!valid(&scene));
    scene.resolution = None;
    scene.frame = Some(Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0., 0., 0., 0.),
    });
    assert!(!valid(&scene));
}
