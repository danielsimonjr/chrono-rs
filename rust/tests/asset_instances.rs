//! Shared visual mesh and material identity, independent of physics geometry.
use chrono_rs::{
    assets::{Material, Placement, VisualModel},
    color::Color,
    geometry::Aabb,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};

const ORANGE: Material = Material {
    diffuse: Color::new(0.9, 0.4, 0.2),
    opacity: 1.,
};

fn triangle(a: Vec3, b: Vec3) -> TriangleMesh {
    TriangleMesh::new(vec![Vec3::ZERO, a, b], vec![[0, 1, 2]]).unwrap()
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn bounds(b: Aabb) -> [f64; 6] {
    [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
}

#[test]
fn shared_triangle_instances_match_chrono() {
    let mut rows = include_str!("asset-instances.csv").lines();
    let mut model = VisualModel::default();
    let orange = model.add_material(ORANGE).unwrap();
    let mesh = model.add_mesh(triangle(Vec3::Y, Vec3::X), orange).unwrap();
    let mut root = Frame::IDENTITY;
    for pos in [
        Vec3::new(2., 0., 2.),
        Vec3::new(3., 0., 2.),
        Vec3::new(2., 1., 2.),
    ] {
        model
            .add_instance(mesh, Frame::new(pos, Quat::IDENTITY), false)
            .unwrap();
    }
    for stage in 0..5 {
        match stage {
            1 => {
                root = Frame::new(Vec3::new(0.25, -0.5, 1.), Quat::new(0.8, 0.6, 0., 0.));
                let second = model.add_material(ORANGE).unwrap();
                let extra = model.add_mesh(triangle(Vec3::X, Vec3::Z), second).unwrap();
                let frame = Frame::new(Vec3::new(-2., 1., -1.), Quat::new(0.8, 0., 0.6, 0.));
                model.add_instance(extra, frame, true).unwrap();
            }
            2 => assert!(model.set_material(
                orange,
                Material {
                    diffuse: Color::new(0.125, 0.25, 0.5),
                    opacity: 0.625
                }
            )),
            3 => assert!(model.set_visible(mesh, false)),
            4 => assert!(model.set_visible(1, false)),
            _ => (),
        }
        let snapshot = model.snapshot(root).unwrap();
        assert_eq!(snapshot.instances.len(), if stage == 0 { 3 } else { 4 });
        for (id, instance) in snapshot.instances.iter().enumerate() {
            // One ChVisualShapeInstance: shape, material, frame and wireframe flag.
            let instance: &Placement = instance;
            let Color { r, g, b } = instance.appearance.diffuse;
            let q = instance.frame.rotation;
            let mut actual = vec![
                f64::from(stage),
                id as f64,
                instance.mesh as f64,
                instance.material as f64,
                f64::from(instance.visible),
                f64::from(instance.wireframe),
                r as f64,
                g as f64,
                b as f64,
                instance.appearance.opacity as f64,
            ];
            actual.extend(xyz(instance.frame.position));
            actual.extend([q.w, q.x, q.y, q.z]);
            actual.extend(bounds(instance.bounds));
            actual.extend(bounds(snapshot.bounds.unwrap()));
            actual.push(f64::from(snapshot.visible_bounds.is_some()));
            actual.extend(snapshot.visible_bounds.map_or([0.; 6], bounds));
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), actual.len());
            for (column, (a, b)) in actual.iter().zip(row).enumerate() {
                assert!(
                    (a - b).abs() < 1e-13,
                    "stage {stage} instance {id} field {column}: {a} vs {b}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn local_edits_are_independent_and_invalid_handles_do_not_mutate_the_model() {
    let mut model = VisualModel::default();
    let root = Frame::IDENTITY;
    let empty = model.snapshot(root).unwrap();
    assert_eq!(empty.bounds, None);
    assert_eq!(empty.visible_bounds, None);
    let invalid = Material {
        opacity: f32::NAN,
        ..ORANGE
    };
    assert!(model.add_material(invalid).is_none());
    assert!(model.add_mesh(triangle(Vec3::X, Vec3::Y), 0).is_none());
    assert!(model.add_instance(0, root, false).is_none());
    assert_eq!(model.add_material(ORANGE), Some(0));
    for i in 0..2 {
        assert_eq!(model.add_mesh(triangle(Vec3::X, Vec3::Y), 0), Some(i));
        assert_eq!(model.add_instance(i, root, false), Some(i));
    }
    let before = model.snapshot(root).unwrap();
    assert!(!model.set_material(0, invalid));
    assert!(!model.set_visible(2, true));
    let bad = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    assert!(!model.set_frame(0, bad));
    assert!(model.snapshot(bad).is_none());
    assert_eq!(before, model.snapshot(root).unwrap());
    assert!(model.set_material(
        0,
        Material {
            opacity: 0.25,
            ..ORANGE
        }
    ));
    assert!(model.set_frame(1, Frame::new(Vec3::Z, Quat::IDENTITY)));
    let after = model.snapshot(root).unwrap();
    assert!(after.instances.iter().all(|i| i.appearance.opacity == 0.25));
    assert_eq!(after.instances[0].frame, root);
    assert_eq!(after.instances[1].bounds.min, Vec3::Z);
    assert_eq!(model.mesh(1).unwrap().vertices()[0], Vec3::ZERO);
}
