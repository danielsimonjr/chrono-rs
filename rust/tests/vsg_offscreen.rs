//! Real Vulkan readback via src/tests/rust/vsg-offscreen.sh. Replaying
//! these fixtures requires no graphics driver or runtime dependencies.
use chrono_rs::{
    assets::{vsg::Scene, Material, VisualChannels, VisualModel},
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};

const TAGS: [(i32, bool); 3] = [(10, false), (20, true), (30, true)];

fn model() -> VisualModel {
    let mut m = VisualModel::default();
    let material = m
        .add_material(Material {
            diffuse: Color::new(1., 1., 1.),
            opacity: 1.,
        })
        .unwrap();
    let mesh = TriangleMesh::new(
        vec![
            Vec3::new(-0.25, -0.5, -0.25),
            Vec3::new(0.25, -0.5, -0.25),
            Vec3::new(-0.25, 0.5, 0.25),
            Vec3::new(0.25, 0.5, 0.25),
        ],
        vec![[0, 1, 2], [2, 1, 3]],
    )
    .unwrap();
    let id = m
        .add_colored_mesh(
            mesh,
            material,
            vec![
                Color::new(1., 0., 0.),
                Color::new(0., 1., 0.),
                Color::new(0., 0., 1.),
                Color::new(1., 1., 0.),
            ],
        )
        .unwrap();
    assert!(m.set_channels(
        id,
        VisualChannels {
            uv: vec![[0., 0.], [1., 0.], [0., 1.], [1., 1.]],
            ..Default::default()
        }
    ));
    for (x, q) in [
        (-0.625, Quat::IDENTITY),
        (0., Quat::IDENTITY),
        (0.625, Quat::new(0.5, 0.5, 0.5, 0.5)),
    ] {
        m.add_instance(id, Frame::new(Vec3::X * x, q), false)
            .unwrap();
    }
    m
}

#[test]
fn offscreen_immutable_and_shared_dynamic() {
    let mut model = model();
    let mut scene = Scene::bind(&model, &TAGS).unwrap();
    let initial = scene.render(32, 16, 1.).unwrap();
    let mut buffers = include_str!("vsg-buffers.csv").lines();
    let frames = include_str!("vsg-offscreen.csv").lines();
    assert_eq!(frames.clone().count(), 6);
    for (i, row) in frames.enumerate() {
        if matches!(i, 1 | 4) {
            let mut colors = model.mesh_colors(0).unwrap().to_vec();
            colors[0] = Color::new(0., 0.5, 1.);
            assert!(model.update_mesh(0, Some(&[-0.25, -0.125, 0.125, 0.25]), Some(&colors)));
        }
        match i {
            2 => scene.set_visible(20, false),
            3 => scene.set_visible(-1, false),
            4 => scene.set_visible(30, true),
            5 => {
                scene.set_visible(-1, true);
                assert!(model.reset_mesh(0));
            }
            _ => (),
        }
        assert!(scene.update(&model, Frame::IDENTITY));
        let mut reference = row.split(',').map(|v| v.parse::<u32>().unwrap());
        assert_eq!(reference.next(), Some(i as u32));
        for (j, draw) in scene.draws().iter().enumerate() {
            assert_eq!(draw.buffer, [0, 1, 1][j]);
            assert_eq!(draw.tag, TAGS[j].0);
            assert_eq!(reference.next(), Some(u32::from(draw.visible)));
        }
        assert_eq!(scene.buffers().len(), 2);
        for (id, b) in scene.buffers().iter().enumerate() {
            assert_eq!(b.mesh, 0);
            assert_eq!(b.dynamic, id == 1);
            let data = &b.attributes;
            assert_eq!(data.positions.len(), [4, 6][id]);
            for (corner, &index) in b.indices.iter().enumerate() {
                let expected: Vec<f32> = buffers
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                let k = index as usize;
                let actual = [i as f32, id as f32, corner as f32, index as f32]
                    .into_iter()
                    .chain(data.positions[k])
                    .chain(data.normals[k])
                    .chain(b.uv[k])
                    .chain(data.colors[k])
                    .collect::<Vec<_>>();
                assert_eq!(actual, expected);
            }
        }
        let pixels = scene.render(32, 16, 1.).unwrap();
        if i == 5 {
            assert_eq!(pixels, initial)
        }
        for (k, rgba) in pixels.as_chunks::<4>().0.iter().enumerate() {
            let reference = reference.next().unwrap().to_le_bytes();
            assert_eq!(rgba[3], reference[3], "frame {i} pixel {k}");
            for c in 0..3 {
                assert!(
                    rgba[c].abs_diff(reference[c]) <= 1,
                    "frame {i} pixel {k} {rgba:?} {reference:?}"
                );
            }
        }
        assert_eq!(reference.next(), None);
    }
    assert_eq!(buffers.next(), None);
}

#[test]
fn view_edits_and_rejected_frames_are_atomic() {
    let mut m = model();
    assert!(Scene::bind(&m, &[]).is_none());
    let mut scene = Scene::bind(&m, &TAGS).unwrap();
    assert!(scene.render(0, 1, 1.).is_none());
    assert!(scene.render(2, usize::MAX, 1.).is_none());
    assert!(scene.render(2048, 2048, 1.).is_none());
    let initial = scene.render(32, 16, 1.).unwrap();
    assert!(m.set_visible(0, false));
    assert!(scene.update(&m, Frame::IDENTITY));
    assert_eq!(scene.render(32, 16, 1.).unwrap(), vec![0; 2048]);
    assert!(m.set_visible(0, true));
    assert!(scene.update(&m, Frame::new(Vec3::X, Quat::IDENTITY)));
    assert_ne!(scene.render(32, 16, 1.).unwrap(), initial);
    assert!(scene.update(&m, Frame::IDENTITY));
    assert!(!scene.update(&m, Frame::new(Vec3::X * 1e40, Quat::IDENTITY)));
    m.add_instance(0, Frame::IDENTITY, true).unwrap();
    assert!(!scene.update(&m, Frame::IDENTITY));
    assert!(Scene::bind(&m, &[(0, true); 4]).is_none());
    assert_eq!(scene.render(32, 16, 1.).unwrap(), initial);
}

#[test]
fn dynamic_uv_seams_and_hidden_updates() {
    let mut m = model();
    let uv = vec![[0., 0.], [1., 0.], [0., 1.], [1., 1.]];
    assert!(m.set_channels(
        0,
        VisualChannels {
            uv,
            uv_indices: vec![[1, 2, 3], [0, 2, 1]],
            ..Default::default()
        }
    ));
    assert!(Scene::bind(&m, &TAGS).is_none());
    let mut scene = Scene::bind(&m, &[(42, true); 3]).unwrap();
    assert_eq!(scene.buffers().len(), 1);
    assert_eq!(
        scene.buffers()[0].uv,
        [[1., 0.], [0., 1.], [1., 1.], [0., 0.], [0., 1.], [1., 0.]]
    );
    scene.set_visible(42, false);
    assert!(m.update_mesh(0, None, Some(&[])));
    assert!(scene.update(&m, Frame::IDENTITY));
    assert!(scene.draws().iter().all(|d| !d.visible));
    assert!(scene.buffers()[0]
        .attributes
        .colors
        .iter()
        .all(|c| *c == [0.4, 0.4, 0.4, 1.]));
    scene.set_visible(-1, true);
    assert!(scene
        .render(32, 16, 1.)
        .unwrap()
        .as_chunks::<4>()
        .0
        .contains(&[102, 102, 102, 255]));
    assert!(scene.render(32, 16, 0.).is_none());
    assert!(scene.render(32, 16, f32::INFINITY).is_none());
}
