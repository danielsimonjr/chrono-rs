//! Optional CHRONO_BLENDER_OUT points to blender-deform.sh's OUT.
use chrono_rs::{
    assets::{
        BlenderCamera, BlenderExport, BlenderMesh, BlenderScene, BlenderUv, Material, VisualModel,
    },
    color::Color,
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::{fs, path::PathBuf};

fn deform(step: usize) -> (TriangleMesh, BlenderUv, Vec<Color>) {
    let mut v = vec![
        [-0.625, -0.625, 0.],
        [0.625, -0.625, 0.],
        [0.625, 0.625, 0.],
        [-0.625, 0.625, 0.],
    ];
    let mut t = vec![[0, 1, 2], [2, 3, 0]];
    let mut uv = BlenderUv {
        mesh: 0,
        coords: vec![[0., 0.], [1., 0.], [1., 1.], [0., 1.]],
        indices: vec![],
    };
    match step {
        1 => {
            v[1] = [0.375, -0.5, 0.75];
            v[3] = [-0.75, 0.75, -0.5];
        }
        2 => {
            v.push([0.125, -0.25, 0.875]);
            t = vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]];
            uv.coords.extend([[0.625, 0.25], [0.25, 0.75]]);
            uv.indices = vec![[0, 1, 4], [1, 2, 4], [2, 3, 5], [3, 0, 5]];
        }
        3 => {
            v.truncate(3);
            v[2] = [0., 0.875, 0.25];
            t.truncate(1);
            uv.coords.truncate(3);
        }
        _ => {}
    }
    let colors = (0..v.len())
        .map(|i| {
            let mut rgb = [0.125; 3];
            rgb[(i + step) % 3] = 1.;
            Color::new(rgb[0], rgb[1], rgb[2])
        })
        .collect();
    let mesh = TriangleMesh::new(
        v.into_iter().map(|[x, y, z]| Vec3::new(x, y, z)).collect(),
        t,
    )
    .unwrap();
    (mesh, uv, colors)
}

fn model() -> VisualModel {
    let mut m = VisualModel::default();
    let id = m
        .add_material(Material {
            diffuse: Color::new(0.5, 0.25, 0.125),
            opacity: 1.,
        })
        .unwrap();
    let marker = TriangleMesh::new(
        vec![
            Vec3::new(-0.25, -1.125, 0.),
            Vec3::new(0.25, -1.125, 0.),
            Vec3::new(0., -0.875, 0.),
        ],
        vec![[0, 1, 2]],
    )
    .unwrap();
    m.add_mesh(deform(0).0, id).unwrap();
    m.add_mesh(marker, id).unwrap();
    for mesh in [0, 0, 1] {
        m.add_instance(mesh, Frame::IDENTITY, false).unwrap();
    }
    m
}

fn values(script: &str, field: &str, i: usize) -> Vec<f64> {
    let prefix = format!("{field} = [\n");
    let (data, _) = script
        .split(&prefix)
        .nth(i + 1)
        .unwrap()
        .split_once(']')
        .unwrap();
    data.split([',', '(', ')', ' ', '\n'])
        .filter(|s| !s.is_empty())
        .map(|s| s.parse().unwrap())
        .collect()
}

#[test]
fn shared_deformation_matches_chblender() {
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
    let poses = [-Vec3::X, Vec3::X, Vec3::ZERO].map(|position| Frame {
        position,
        ..Frame::IDENTITY
    });
    let mut lines = include_str!("blender-deform.csv").lines();
    for (mode, dir) in ["mixed", "all"].into_iter().enumerate() {
        let export = BlenderExport::with_dynamic_meshes(
            &m,
            &[0, 1, 2],
            false,
            &[],
            &options,
            &[0, 1][..=mode],
        )
        .unwrap();
        let out = std::env::var_os("CHRONO_BLENDER_OUT")
            .map(|p| PathBuf::from(p).join(dir).join("native"));
        if let Some(path) = &out {
            fs::create_dir_all(path.join("output")).unwrap();
            fs::write(path.join(BlenderExport::ASSETS_PATH), export.assets()).unwrap();
        }
        for step in 0..4 {
            let (geometry, uv, colors) = deform(step);
            let meshes = [
                BlenderMesh {
                    mesh: 0,
                    geometry: &geometry,
                    colors: &colors,
                    uv: Some(&uv),
                },
                BlenderMesh {
                    mesh: 1,
                    geometry: m.mesh(1).unwrap(),
                    colors: &[],
                    uv: None,
                },
            ];
            let state = export
                .frame_with_meshes(&poses, &[], &meshes[..=mode])
                .unwrap();
            let assets = export.assets();
            let marker = if mode == 0 { assets } else { &state };
            let mut row = vec![
                mode as f64,
                step as f64,
                assets.matches("chrono_assets.objects.link(").count() as f64,
                state.matches("chrono_frame_assets.objects.link(").count() as f64,
            ];
            for body in state.split("make_chrono_object_assetlist(").skip(1) {
                let p = body.split_once('(').unwrap().1.split_once(')').unwrap().0;
                row.extend(p.split(',').map(|s| s.parse::<f64>().unwrap()));
            }
            assert_eq!(state.matches("['shape_0',").count(), 2);
            for field in ["verts", "faces"] {
                row.extend(values(marker, field, mode));
            }
            row.extend([
                geometry.vertices().len() as f64,
                geometry.faces().len() as f64,
            ]);
            for field in ["verts", "faces", "uvs", "colors"] {
                row.extend(values(&state, field, 0));
            }
            let expected: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row, expected);
            if let Some(path) = &out {
                fs::write(path.join(format!("output/state{step:05}.py")), state).unwrap();
            }
        }
    }
    assert!(lines.next().is_none());
}

#[test]
fn reject_malformed_frames_before_returning_scripts() {
    let mut model = model();
    model.add_instance(0, Frame::IDENTITY, true).unwrap();
    let scene = BlenderScene::default();
    let (geometry, uv, colors) = deform(2);
    let create = |maps: &[BlenderUv], ids: &[usize]| {
        BlenderExport::with_dynamic_meshes(&model, &[], false, maps, &scene, ids)
    };
    assert!(create(&[], &[0, 0]).is_none());
    assert!(create(&[], &[2]).is_none());
    assert!(create(std::slice::from_ref(&uv), &[0]).is_none());
    let export = create(&[], &[0]).unwrap();
    let poses = [Frame::IDENTITY];
    assert!(export.frame(&poses).is_none());
    let mesh = BlenderMesh {
        mesh: 0,
        geometry: &geometry,
        colors: &colors,
        uv: Some(&uv),
    };
    let bad = BlenderUv {
        mesh: 0,
        coords: vec![[0., 0.]],
        indices: vec![],
    };
    for invalid in [
        BlenderMesh { mesh: 1, ..mesh },
        BlenderMesh {
            colors: &colors[1..],
            ..mesh
        },
        BlenderMesh {
            uv: Some(&bad),
            ..mesh
        },
    ] {
        assert!(export.frame_with_meshes(&poses, &[], &[invalid]).is_none());
    }
    let frame = export.frame_with_meshes(&poses, &[], &[mesh]).unwrap();
    assert!(frame.contains("shape_0_wire"));
    assert_eq!(frame.matches("add_mesh_data_vectors(").count(), 1);
    assert_eq!(model.mesh(0).unwrap().faces().len(), 2);
}
