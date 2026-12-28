//! ChBlender fixture with per-vertex UVs and a per-corner seam. Set
//! CHRONO_BLENDER_OUT to blender-maps.sh's OUT for optional headless testing.
use chrono_rs::{
    assets::{BlenderExport, BlenderMaterial, BlenderUv, Material, VisualModel},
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

fn scene() -> VisualModel {
    let mut model = VisualModel::default();
    let material = model.add_material(WHITE).unwrap();
    let quad = TriangleMesh::new(
        vec![Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
        vec![[0, 1, 2], [2, 3, 0]],
    )
    .unwrap();
    let id = model.add_mesh(quad, material).unwrap();
    for _ in 0..2 {
        model.add_instance(id, Frame::IDENTITY, false).unwrap();
    }
    model
}

fn layer() -> BlenderUv {
    BlenderUv {
        mesh: 0,
        coords: vec![[0., 0.], [1., 0.], [1., 1.], [0., 1.]],
        indices: vec![],
    }
}

fn surface() -> BlenderMaterial<'static> {
    BlenderMaterial {
        base: WHITE,
        roughness: 0.,
        metallic: 0.,
        emissive: Color::new(0.125, 0., 0.25),
        diffuse_texture: None,
        metallic_texture: None,
        roughness_texture: None,
        bump_map: None,
    }
}

#[test]
fn materials_change_across_two_frames() {
    let model = scene();
    let root = std::env::var_os("CHRONO_BLENDER_OUT").map(PathBuf::from);
    let mut rows = include_str!("blender-maps.csv").lines();
    for mode in ["vertices", "corners"] {
        let mut map = layer();
        if mode == "corners" {
            map.coords.push([0.25, 0.75]);
            map.indices = vec![[0, 1, 2], [2, 3, 4]];
        }
        let scene = BlenderExport::with_uvs(&model, &[0, 1], true, &[map]).unwrap();
        let uv = scene
            .assets()
            .split_once("uvs = [")
            .unwrap()
            .1
            .split_once(']')
            .unwrap()
            .0;
        let uv: Vec<f64> = uv
            .trim()
            .trim_end_matches(',')
            .split(',')
            .map(|s| s.trim().parse().unwrap())
            .collect();
        let folder = root.as_ref().map(|root| root.join(mode).join("native"));
        if let Some(dir) = &folder {
            fs::create_dir_all(dir.join("output")).unwrap();
            fs::write(dir.join(BlenderExport::ASSETS_PATH), scene.assets()).unwrap();
        }
        for (i, name) in ["first.png", "second.png"].iter().enumerate() {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 26);
            assert_eq!(uv, row[2..14]);
            let path = root
                .as_ref()
                .map_or_else(|| PathBuf::from("/images"), |root| root.join(mode))
                .join(name);
            let path = path.to_str().unwrap();
            let mat = BlenderMaterial {
                diffuse_texture: Some(path),
                metallic: if i == 0 { 0.75 } else { 0.25 },
                roughness: if i == 0 { 0.25 } else { 0.5 },
                base: Material {
                    opacity: if i == 0 { 0.875 } else { 0.625 },
                    ..WHITE
                },
                ..surface()
            };
            let n = (i + 1) as f64;
            let frames = [0., 2.].map(|x| {
                Frame::new(
                    Vec3::new(x + n / 8., -9.8 * n * (n + 1.) / 128., 0.),
                    Quat::IDENTITY,
                )
            });
            let script = scene.frame_with_materials(&frames, &[mat]).unwrap();
            assert_eq!(script.matches("chrono_frame_materials.append").count(), 1);
            assert_eq!(script.matches("['frame_material_0']").count(), 2);
            // The script uses Python string literals and forward slashes for every host.
            let image = path.replace('\\', "/").replace('\'', "\\'");
            assert!(script.contains(&format!(
                "'{image}',metallic={},transmission={},roughness={}",
                row[14], row[15], row[16]
            )));
            assert!(script.contains("emissionRGB=(0.125,0.0,0.25,1)"));
            for (j, line) in script
                .lines()
                .filter(|s| s.starts_with("make_chrono_object_assetlist"))
                .enumerate()
            {
                let position = line.split_once(",(").unwrap().1.split_once(')').unwrap().0;
                for (k, x) in position.split(',').enumerate() {
                    assert!((x.parse::<f64>().unwrap() - row[20 + j * 3 + k]).abs() < 1e-12);
                }
            }
            if let Some(dir) = &folder {
                fs::write(dir.join(BlenderExport::frame_path(i as u32)), script).unwrap();
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn reject_bad_layers_and_keep_paths_as_data() {
    let model = scene();
    let mut seam = layer();
    seam.indices = vec![[0, 1, 2], [2, 3, 4]];
    assert!(BlenderExport::with_uvs(&model, &[], false, &[seam]).is_none());
    assert!(BlenderExport::with_uvs(&model, &[], false, &[layer(), layer()]).is_none());
    let scene = BlenderExport::new(&model, &[], false).unwrap();
    let render = |path| {
        scene.frame_with_materials(
            &[Frame::IDENTITY],
            &[BlenderMaterial {
                diffuse_texture: Some(path),
                ..surface()
            }],
        )
    };
    assert!(render("C:\\images\\A'B.png")
        .unwrap()
        .contains("'C:/images/A\\'B.png'"));
    assert!(render("a\nb").is_none());
    assert!(render("").is_none());
    assert!(render("a\0b").is_none());
    assert!(scene
        .frame_with_materials(&[Frame::IDENTITY], &[surface(); 2])
        .is_none());
}
