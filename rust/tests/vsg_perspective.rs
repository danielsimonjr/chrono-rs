//! Headless VSG LookAt, Perspective, RGBA8 and D32 readback from vsg-offscreen.sh.
#[path = "common/vsg_models.rs"]
mod vsg_models;
use vsg_models::{append, camera, fixture};

use chrono_rs::{
    assets::{
        vsg::{Perspective, Scene},
        VisualModel,
    },
    color::Color,
    math::{Frame, Quat, Vec3},
};

#[test]
fn perspective_matches_color_and_depth() {
    let mut frames = vec![];
    for (i, line) in include_str!("vsg-perspective.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 1029);
        assert_eq!(row[0], i as f64);
        let (mut target, view) = vsg_models::perspective(i);
        for j in 0..4 {
            let tag = target.draws()[j].tag;
            target.set_visible(tag, row[1 + j] != 0.);
        }
        let image = target.render_perspective(32, 16, view).unwrap();
        assert_eq!(image.rgba.len(), 2048);
        assert_eq!(image.depth.len(), 512);
        for (k, actual) in image.rgba.as_chunks::<4>().0.iter().enumerate() {
            let expected = (row[5 + k] as u32).to_le_bytes();
            assert_eq!(actual[3], expected[3], "frame {i} pixel {k}");
            for c in 0..3 {
                assert!(
                    actual[c].abs_diff(expected[c]) <= 1,
                    "frame {i} pixel {k}: {actual:?} {expected:?}"
                );
            }
            assert!(
                (f64::from(image.depth[k]) - row[517 + k]).abs() < 5e-7,
                "frame {i} pixel {k}"
            );
        }
        frames.push(image);
    }
    assert_eq!(frames.len(), 9);
    assert_eq!(frames[6].rgba, frames[8].rgba);
    assert_eq!(frames[6].depth, frames[8].depth);
    assert_eq!(frames[2].rgba, frames[3].rgba);
    assert_eq!(frames[2].depth, frames[3].depth);
    for i in 0..512 {
        assert_eq!(
            frames[2].depth[i],
            frames[0].depth[i].max(frames[1].depth[i])
        );
    }
}

#[test]
fn exact_planes_occlusion_and_clip_seams() {
    let mut model = VisualModel::default();
    let face = [
        [-20., -20., 0.],
        [20., -20., 0.],
        [-20., 20., 0.],
        [20., 20., 0.],
    ];
    for c in [Color::new(1., 0., 0.), Color::new(0., 0., 1.)] {
        let id = append(&mut model, &face, c, vec![]);
        model.add_instance(id, Frame::IDENTITY, false).unwrap();
    }
    let mut scene = Scene::bind(&model, &[(0, false), (1, false)]).unwrap();
    let at = |d: f64| Frame::new(Vec3::Z * (-d), Quat::IDENTITY);
    for d in [-2., 0., 0.5, 1., 3., 9., 10.] {
        assert!(scene.update(&model, at(d)));
        let image = scene.render_perspective(24, 24, camera()).unwrap();
        let inside = (1.0..9.).contains(&d);
        let expected = if inside { [255, 0, 0, 255] } else { [0; 4] };
        let z = if inside { (9. - d) / (8. * d) } else { 0. };
        for pixel in image.rgba.as_chunks::<4>().0 {
            assert_eq!(pixel, &expected, "distance {d}");
        }
        assert!(image.depth.iter().all(|x| *x == z as f32));
    }
    assert!(model.set_frame(0, at(4.)));
    assert!(model.set_frame(1, at(2.)));
    assert!(scene.update(&model, Frame::IDENTITY));
    let img = scene.render_perspective(8, 8, camera()).unwrap();
    assert!(img
        .rgba
        .as_chunks::<4>()
        .0
        .iter()
        .all(|p| *p == [0, 0, 255, 255]));
}

#[test]
fn invalid_camera_fails_before_rasterization() {
    let scene = fixture(false, 0.);
    let c = camera();
    for invalid in [
        Perspective { target: c.eye, ..c },
        Perspective {
            eye: Vec3::new(f64::NAN, 0., 0.),
            ..c
        },
        Perspective { up: c.target, ..c },
        Perspective {
            up: Vec3::ZERO,
            ..c
        },
        Perspective { near: 0., ..c },
        Perspective { near: 1e-70, ..c },
        Perspective {
            far: f64::INFINITY,
            ..c
        },
        Perspective { far: c.near, ..c },
        Perspective {
            fov_y_deg: 180.,
            ..c
        },
        Perspective { fov_y_deg: 0., ..c },
    ] {
        assert!(scene.render_perspective(32, 16, invalid).is_none());
    }
    for [w, h] in [[0, 12], [1, 0], [usize::MAX, 2], [2048, 2048]] {
        assert!(scene.render_perspective(w, h, c).is_none());
    }
}
