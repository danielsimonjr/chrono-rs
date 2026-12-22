//! Models of vsg-offscreen.sh, for the CPU replay tests and for the GPU renderer.

#![allow(dead_code)]
use chrono_rs::{
    assets::{
        vsg::{Perspective, Scene},
        Material, VisualChannels, VisualModel,
    },
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::f64::consts::TAU;

pub const TAGS: [(i32, bool); 3] = [(10, false), (20, true), (30, true)];

pub fn offscreen() -> VisualModel {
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

/// Edits before frame I of vsg-offscreen.csv.
pub fn offscreen_step(i: usize, model: &mut VisualModel, scene: &mut Scene) {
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
    assert!(scene.update(model, Frame::IDENTITY));
}

pub fn camera() -> Perspective {
    Perspective {
        eye: Vec3::ZERO,
        target: Vec3::Z * (-3.),
        up: Vec3::Y,
        fov_y_deg: 90.,
        near: 1.,
        far: 9.,
    }
}
pub fn append(m: &mut VisualModel, points: &[[f64; 3]], color: Color, colors: Vec<Color>) -> usize {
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

pub fn fixture(reverse: bool, shift: f64) -> Scene {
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

/// Model and camera of frame I of vsg-perspective.csv.
pub fn perspective(i: usize) -> (Scene, Perspective) {
    let shift = if i == 8 { 1_000_000_001. } else { 0. };
    let view = match i {
        8 => Perspective {
            eye: Vec3::X * shift,
            target: camera().target + Vec3::X * shift,
            ..camera()
        },
        7 => Perspective {
            eye: Vec3::new(0.5, 1., 0.75),
            fov_y_deg: 72.,
            ..camera()
        },
        _ => camera(),
    };
    (fixture(i == 3, shift), view)
}

pub const RAMP: [Color; 2] = [Color::new(0.1, 0., 0.9), Color::new(0.8, 0.1, 0.1)];
pub const MATERIAL: Material = Material {
    diffuse: Color::WHITE,
    opacity: 0.75,
};

pub fn grid(n: usize, length: f64) -> TriangleMesh {
    let spacing = length / (n - 1) as f64;
    let mut vertices = Vec::new();
    let mut faces = Vec::new();
    for j in 0..n {
        let y = j as f64 * spacing - length / 2.;
        for i in 0..n {
            let x = i as f64 * spacing - length / 2.;
            vertices.push(Vec3::new(
                x,
                y,
                (TAU * x / length).sin() * (TAU * y / length).sin(),
            ));
            if i + 1 < n && j + 1 < n {
                let v = i + n * j;
                faces.extend([[v, v + 1, v + n + 1], [v, v + n + 1, v + n]]);
            }
        }
    }
    TriangleMesh::new(vertices, faces).unwrap()
}

/// The model of vsg-wave-pixels.csv and the ID of its mesh.
pub fn wave() -> (VisualModel, usize) {
    let mut m = VisualModel::default();
    let mat = m.add_material(MATERIAL).unwrap();
    let id = m
        .add_colored_mesh(grid(51, 10.), mat, vec![Color::WHITE; 51 * 51])
        .unwrap();
    m.add_instance(id, Frame::IDENTITY, false).unwrap();
    (m, id)
}

/// Move the surface to a time. A negative time resets it.
pub fn wave_step(time: f64, m: &mut VisualModel, id: usize) {
    if time < 0. {
        assert!(m.reset_mesh(id))
    } else {
        assert!(m.modulate_heights(id, (TAU * (time / 10.)).sin(), [-1., 1.], RAMP))
    }
}
