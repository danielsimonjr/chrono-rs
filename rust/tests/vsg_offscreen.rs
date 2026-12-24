//! Real Vulkan readback via src/tests/rust/vsg-offscreen.sh. Replaying
//! these fixtures requires no graphics driver or runtime dependencies.
#[path = "common/vsg_models.rs"]
mod vsg_models;

use chrono_rs::{
    assets::{vsg::Scene, VisualChannels},
    math::{Frame, Quat, Vec3},
};

#[test]
fn offscreen_immutable_and_shared_dynamic() {
    let mut model = vsg_models::offscreen();
    let mut scene = Scene::bind(&model, &vsg_models::TAGS).unwrap();
    let initial = scene.render(32, 16, 1.).unwrap();
    let mut buffers = include_str!("vsg-buffers.csv").lines();
    let frames = include_str!("vsg-offscreen.csv").lines();
    assert_eq!(frames.clone().count(), 6);
    for (i, row) in frames.enumerate() {
        vsg_models::offscreen_step(i, &mut model, &mut scene);
        let mut reference = row.split(',').map(|v| v.parse::<u32>().unwrap());
        assert_eq!(reference.next(), Some(i as u32));
        for (j, draw) in scene.draws().iter().enumerate() {
            assert_eq!(draw.buffer, [0, 1, 1][j]);
            assert_eq!(draw.tag, vsg_models::TAGS[j].0);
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
    let mut m = vsg_models::offscreen();
    assert!(Scene::bind(&m, &[]).is_none());
    let mut scene = Scene::bind(&m, &vsg_models::TAGS).unwrap();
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
    let mut m = vsg_models::offscreen();
    let uv = vec![[0., 0.], [1., 0.], [0., 1.], [1., 1.]];
    assert!(m.set_channels(
        0,
        VisualChannels {
            uv,
            uv_indices: vec![[1, 2, 3], [0, 2, 1]],
            ..Default::default()
        }
    ));
    assert!(Scene::bind(&m, &vsg_models::TAGS).is_none());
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
