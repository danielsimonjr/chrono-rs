//! Compare the connected mesh and expanded corner buffers to demo_VSG_wave.cpp.
//! The regression exercises CPU data only and needs no display or VSG runtime.
use chrono_rs::{
    assets::{Material, VisualModel},
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::f64::consts::TAU;

const RAMP: [Color; 2] = [Color::new(0.1, 0., 0.9), Color::new(0.8, 0.1, 0.1)];
const MATERIAL: Material = Material {
    diffuse: Color::WHITE,
    opacity: 0.75,
};

fn grid(n: usize, length: f64) -> TriangleMesh {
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

#[test]
fn wave_matches_chrono_and_resets_exactly() {
    let mut m = VisualModel::default();
    let mat = m.add_material(MATERIAL).unwrap();
    let id = m
        .add_colored_mesh(grid(51, 10.), mat, vec![Color::WHITE; 51 * 51])
        .unwrap();
    m.add_instance(id, Frame::IDENTITY, false).unwrap();
    m.add_instance(id, Frame::new(Vec3::Z * 3., Quat::IDENTITY), true)
        .unwrap();
    let initial = m.mesh_buffers(id).unwrap();
    let bounds = m.snapshot(Frame::IDENTITY).unwrap();
    let mut current = m.mesh_buffers(id).unwrap();
    let storage = current.positions.as_ptr();
    let mut rows = include_str!("vsg-wave.csv").lines();
    for (stage, time) in [-1., 0., 1.25, 2.5, 5., 7.5, 10.25, -1.]
        .into_iter()
        .enumerate()
    {
        if stage == 7 {
            assert!(m.reset_mesh(id));
        } else if stage != 0 {
            assert!(m.modulate_heights(id, (TAU * (time / 10.)).sin(), [-1., 1.], RAMP));
        }
        assert!(m.write_mesh_buffers(id, &mut current));
        assert_eq!(storage, current.positions.as_ptr());
        let scene = m.snapshot(Frame::IDENTITY).unwrap();
        assert_eq!(current.positions.len(), 15000);
        if stage == 1 {
            assert_eq!(scene.instances[0].bounds.max.z, 0.);
            assert_eq!(scene.instances[1].bounds.min.z, 3.);
        }
        let mut sums = [0.; 4];
        for (p, c) in current.positions.iter().zip(&current.colors) {
            sums[0] += f64::from(p[2]);
            for k in 0..3 {
                sums[k + 1] += f64::from(c[k]);
            }
        }
        for _ in 0..14 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 18);
            assert_eq!(row[..2], [stage as f64, time]);
            let corner = row[2] as usize;
            let vertex = m.mesh(id).unwrap().faces()[corner / 3][corner % 3];
            assert_eq!(vertex, row[3] as usize);
            let mut values = current.positions[corner].to_vec();
            values.extend(current.normals[corner]);
            values.extend(current.colors[corner]);
            for (&x, &y) in values.iter().zip(&row[4..14]) {
                assert!(
                    (f64::from(x) - y).abs() < 1e-7,
                    "stage {stage} corner {corner}: {x} vs {y}"
                );
            }
            for (x, y) in sums.iter().zip(&row[14..]) {
                assert!((x - y).abs() < 1e-6, "stage {stage}: {x} vs {y}");
            }
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(initial, m.mesh_buffers(id).unwrap());
    assert_eq!(bounds, m.snapshot(Frame::IDENTITY).unwrap());
}

#[test]
fn edits_preserve_topology_and_reject_collapsed_faces_atomically() {
    let mut m = VisualModel::default();
    let mat = m.add_material(MATERIAL).unwrap();
    let tri = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Z], vec![[0, 1, 2]]).unwrap();
    let id = m.add_mesh(tri, mat).unwrap();
    m.add_instance(id, Frame::IDENTITY, false).unwrap();
    let original = m.mesh_buffers(id).unwrap();
    assert_eq!(original.colors[0], [1., 1., 1., 0.75]);
    assert!(m.update_mesh(id, Some(&[0., 0., -2.]), Some(&[Color::BLACK; 3])));
    let edited = m.mesh_buffers(id).unwrap();
    assert_eq!(edited.normals, vec![[0., 1., 0.]; 3]);
    assert_eq!(edited.colors, vec![[0., 0., 0., 1.]; 3]);
    assert!(!m.update_mesh(id, Some(&[0.; 3]), Some(&[])));
    assert!(!m.update_mesh(id, Some(&[1.; 2]), None));
    assert!(!m.update_mesh(id, Some(&[0., 0., 1.]), Some(&[Color::WHITE; 2])));
    assert!(!m.update_mesh(id, Some(&[f64::NAN; 3]), None));
    assert!(!m.update_mesh(id, Some(&[0., 0., 1e60]), None));
    assert!(!m.modulate_heights(id, 1., [0., 0.], RAMP));
    assert_eq!(edited, m.mesh_buffers(id).unwrap());
    assert!(m.set_visible(id, false));
    assert!(m.reset_mesh(id));
    assert!(m.mesh_colors(id).unwrap().is_empty());
    assert_eq!(m.mesh_buffers(id).unwrap(), original);
    assert!(m
        .snapshot(Frame::IDENTITY)
        .unwrap()
        .visible_bounds
        .is_none());
}

// Same grid and color ramp through actual VSG draws in vsg-offscreen.sh.
#[test]
fn wave_offscreen_readback() {
    let mut m = VisualModel::default();
    let mat = m.add_material(MATERIAL).unwrap();
    let id = m
        .add_colored_mesh(grid(51, 10.), mat, vec![Color::WHITE; 51 * 51])
        .unwrap();
    m.add_instance(id, Frame::IDENTITY, false).unwrap();
    let mut scene = chrono_rs::assets::vsg::Scene::bind(&m, &[(0, true)]).unwrap();
    let frames = include_str!("vsg-wave-pixels.csv").lines();
    assert_eq!(frames.clone().count(), 8);
    for (stage, line) in frames.enumerate() {
        let mut columns = line.split(',');
        let time = columns.next().unwrap().parse::<f64>().unwrap();
        assert_eq!(columns.next(), Some("1"));
        if time < 0. {
            assert!(m.reset_mesh(id))
        } else {
            assert!(m.modulate_heights(id, (TAU * (time / 10.)).sin(), [-1., 1.], RAMP))
        }
        assert!(scene.update(&m, Frame::IDENTITY));
        let image = scene.render(32, 16, 5.).unwrap();
        for (i, actual) in image.as_chunks::<4>().0.iter().enumerate() {
            let expected = columns
                .next()
                .unwrap()
                .parse::<u32>()
                .unwrap()
                .to_le_bytes();
            assert_eq!(actual[3], expected[3]);
            for j in 0..3 {
                assert!(
                    actual[j].abs_diff(expected[j]) <= 1,
                    "frame {stage} pixel {i}: {actual:?} {expected:?}"
                );
            }
        }
        assert_eq!(columns.next(), None);
    }
}
