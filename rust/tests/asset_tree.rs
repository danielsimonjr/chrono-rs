//! ChBody hierarchies and shared triangle/material state from asset-tree.sh.
use chrono_rs::{
    assets::{Material, Texture, VisualChannels, VisualModel},
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};

fn sample() -> VisualModel {
    let mut m = VisualModel::default();
    let material = m
        .add_material(Material {
            diffuse: Color::new(0.9, 0.4, 0.2),
            opacity: 1.,
        })
        .unwrap();
    let mesh = TriangleMesh::new(
        vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
        vec![[0, 1, 2], [0, 2, 3]],
    )
    .unwrap();
    let id = m.add_mesh(mesh, material).unwrap();
    assert!(m.set_channels(
        id,
        VisualChannels {
            uv: vec![[0., 0.], [1., 0.], [0., 1.], [0.25, 0.5], [1., 1.]],
            uv_indices: vec![[0, 1, 2], [3, 2, 4]],
            normals: vec![Vec3::Z, Vec3::X],
            normal_indices: vec![[0; 3], [1; 3]],
        }
    ));
    for i in 0..3usize {
        let node = m.add_node(i.checked_sub(1), Frame::IDENTITY).unwrap();
        let local = if i == 2 {
            Frame::new(Vec3::Y, Quat::IDENTITY)
        } else {
            Frame::IDENTITY
        };
        assert_eq!(m.add_instance_on(id, Some(node), local, false), Some(i));
    }
    m
}

#[test]
fn moving_owners_share_a_single_textured_mesh() {
    let mut m = sample();
    let mut rows = include_str!("asset-tree.csv").lines();
    let xyz = |p: Vec3| [p.x, p.y, p.z];
    for stage in 0..5 {
        let t = stage as f64 * 0.375;
        let pose = |p, axis, r| Frame::new(p, Quat::from_axis_angle(axis, r));
        let root = pose(Vec3::new(0.25 + t, -0.5, 1.), Vec3::Z, t / 2.);
        let a = pose(Vec3::new(2., 0., 2.), Vec3::Y, t);
        let b = pose(Vec3::X, Vec3::X, -t);
        let c = pose(-Vec3::X, Vec3::Z, t / 2.);
        assert!(m.set_node_frames(&[(2, c), (0, a), (1, b)]));
        assert_eq!(m.node_frame(2), Some(a * b * c));
        if stage == 0 {
            assert!(m.set_texture(
                0,
                Some(Texture {
                    filename: "textures/checker1.png".into(),
                    scale: [2., 0.5]
                })
            ));
        } else if stage == 2 {
            assert!(m.set_texture(
                0,
                Some(Texture {
                    filename: "textures/checker2.png".into(),
                    scale: [0.75, 3.]
                })
            ));
            assert!(m.set_material(
                0,
                Material {
                    diffuse: Color::new(0.125, 0.25, 0.5),
                    opacity: 0.625
                }
            ));
        }
        let snapshot = m.snapshot(root).unwrap();
        assert_eq!(snapshot.instances.len(), 3);
        for (id, item) in snapshot.instances.iter().enumerate() {
            assert_eq!((item.material, item.mesh), (0, 0));
            let corners = m.instance_corners(id, root).unwrap();
            let tex = m.texture(item.material).unwrap();
            let mat = item.appearance;
            let rgb = mat.diffuse;
            for k in 0..6 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 24);
                assert_eq!(row[..3], [stage as f64, id as f64, k as f64]);
                assert_eq!(tex.filename, format!("textures/checker{}.png", row[3]));
                let mut actual = vec![];
                actual.extend(tex.scale.map(f64::from));
                actual.extend([rgb.r, rgb.g, rgb.b, mat.opacity].map(f64::from));
                actual.extend(xyz(corners.positions[k]));
                actual.extend(xyz(corners.normals[k]));
                actual.extend(corners.uv[k]);
                actual.extend(xyz(item.bounds.min));
                actual.extend(xyz(item.bounds.max));
                for (value, &reference) in actual.into_iter().zip(&row[4..]) {
                    assert!((value - reference).abs() < 1e-13, "{value} vs {reference}");
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn failed_batch_or_attribute_changes_preserve_the_tree() {
    let mut m = sample();
    let big = Frame::new(Vec3::X * f64::MAX, Quat::IDENTITY);
    let old = m.snapshot(Frame::IDENTITY).unwrap();
    assert!(!m.set_node_frames(&[(0, big), (1, big)]));
    assert!(!m.set_node_frames(&[(0, big), (0, Frame::IDENTITY)]));
    assert!(!m.set_node_frames(&[(3, Frame::IDENTITY)]));
    assert!(m.add_node(Some(3), Frame::IDENTITY).is_none());
    assert!(m
        .add_instance_on(0, Some(3), Frame::IDENTITY, false)
        .is_none());
    assert_eq!(m.node_frame(1), Some(Frame::IDENTITY));
    assert_eq!(m.snapshot(Frame::IDENTITY).unwrap(), old);
    let attrs = m.channels(0).unwrap().clone();
    let mut broken = attrs.clone();
    broken.uv_indices[1][2] = 5;
    assert!(!m.set_channels(0, broken));
    assert_eq!(m.channels(0), Some(&attrs));
    assert!(m.set_channels(0, VisualChannels::default()));
    assert!(m.set_frame(0, Frame::new(Vec3::Y, Quat::IDENTITY)));
    assert!(m.set_node_frames(&[(0, Frame::new(Vec3::X, Quat::IDENTITY))]));
    let corners = m.instance_corners(0, Frame::IDENTITY).unwrap();
    assert_eq!(corners.positions[0], Vec3::X + Vec3::Y);
    assert!(corners.uv.is_empty());
    assert_eq!(corners.normals[0], Vec3::Z);
    assert_eq!(corners.normals[3], Vec3::X);
}
