//! Headless VSG LookAt, Perspective, RGBA8 and D32 readback from vsg-offscreen.sh.
use chrono_rs::{
    assets::{
        vsg::{Perspective, Scene},
        Material, VisualModel,
    },
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};

fn camera() -> Perspective {
    Perspective {
        eye: Vec3::ZERO,
        target: Vec3::Z * (-3.),
        up: Vec3::Y,
        fov_y_deg: 90.,
        near: 1.,
        far: 9.,
    }
}
fn append(m: &mut VisualModel, points: &[[f64; 3]], color: Color, colors: Vec<Color>) -> usize {
    let mat = m
        .add_material(Material {
            diffuse: color,
            opacity: 1.,
        })
        .unwrap();
    let faces = if points.len() == 3 {
        vec![[0, 1, 2]]
    } else {
        vec![[0, 1, 2], [2, 1, 3]]
    };
    let mesh = TriangleMesh::new(
        points.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect(),
        faces,
    )
    .unwrap();
    m.add_colored_mesh(mesh, mat, colors).unwrap()
}

fn fixture(reverse: bool, shift: f64) -> Scene {
    let mut m = VisualModel::default();
    append(
        &mut m,
        &[[-2., -1., -2.], [4., -2., -4.], [0., 3., -4.]],
        Color::WHITE,
        vec![
            Color::new(1., 0., 0.),
            Color::new(0., 1., 0.),
            Color::new(0., 0., 1.),
        ],
    );
    append(
        &mut m,
        &[
            [-3., -1.5, 0.],
            [3., -1.5, 0.],
            [-3., 1.5, 0.],
            [3., 1.5, 0.],
        ],
        Color::new(1., 0.5, 0.),
        vec![],
    );
    append(
        &mut m,
        &[[-3., -1.25, -2.], [2., -1.25, -2.], [0.375, 1., 0.25]],
        Color::new(0., 1., 1.),
        vec![],
    );
    append(
        &mut m,
        &[[-12., 0.5, -4.], [14., 0.5, -3.], [0., 11., -12.]],
        Color::new(1., 0., 1.),
        vec![],
    );
    let ids = if reverse { [3, 2, 1, 0] } else { [0, 1, 2, 3] };
    for i in ids {
        let z = if i == 1 { -3.25 } else { 0. };
        m.add_instance(
            i,
            Frame::new(Vec3::Z * z + Vec3::X * shift, Quat::IDENTITY),
            false,
        )
        .unwrap();
    }
    Scene::bind(&m, &ids.map(|i| (i as i32, false))).unwrap()
}

#[test]
fn perspective_matches_color_and_depth() {
    let mut scene = fixture(false, 0.);
    let mut reversed = fixture(true, 0.);
    let shift = 1_000_000_001.;
    let mut distant = fixture(false, shift);
    let mut frames = vec![];
    for (i, line) in include_str!("vsg-perspective.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 1029);
        assert_eq!(row[0], i as f64);
        let target = if i == 8 {
            &mut distant
        } else if i == 3 {
            &mut reversed
        } else {
            &mut scene
        };
        for j in 0..4 {
            target.set_visible(target.draws()[j].tag, row[1 + j] != 0.);
        }
        let view = if i == 8 {
            Perspective {
                eye: Vec3::X * shift,
                target: camera().target + Vec3::X * shift,
                ..camera()
            }
        } else if i == 7 {
            Perspective {
                eye: Vec3::new(0.5, 1., 0.75),
                fov_y_deg: 72.,
                ..camera()
            }
        } else {
            camera()
        };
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
