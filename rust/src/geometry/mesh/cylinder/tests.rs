use super::*;
use crate::{math::Quat, surface::TriangleMesh};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

const ID: Frame = Frame::IDENTITY;

fn cylinder() -> Cylinder {
    Cylinder::new(1., 1.).unwrap()
}

fn triangle(points: [Vec3; 3]) -> CollisionMesh {
    CollisionMesh::new(TriangleMesh::new(points.to_vec(), vec![[0, 1, 2]]).unwrap()).unwrap()
}

fn floor() -> CollisionMesh {
    // Opposite face windings and a diagonal through the contact region.
    CollisionMesh::new(
        TriangleMesh::new(
            vec![
                Vec3::new(-6., -6., 0.),
                Vec3::new(6., -6., 0.),
                Vec3::new(6., 6., 0.),
                Vec3::new(-6., 6., 0.),
            ],
            vec![[0, 1, 2], [0, 3, 2]],
        )
        .unwrap(),
    )
    .unwrap()
}

fn check(c: Contact, n: Vec3, d: f64) {
    assert!((c.normal - n).norm() < 1e-10, "{c:?}");
    assert!((c.depth + d).abs() < 1e-10 && c.depth < 0., "{c:?}");
    assert!((c.point_b - c.point_a + d * n).norm() < 1e-10, "{c:?}");
}

#[test]
fn cap_and_generator_support_both_sides_of_a_transformed_sheet() {
    let mesh = floor();
    let frame = Frame::new(
        Vec3::new(1., -1., 4.),
        Quat::from_axis_angle(Vec3::new(2., 1., -1.), 0.72),
    );
    for side in [1., -1.] {
        for (angle, height, count) in [(0., 0.4, 4), (FRAC_PI_2, 0.9, 2)] {
            let local = Frame::new(
                Vec3::new(0.15, -0.05, height * side),
                Quat::from_axis_angle(Vec3::Y, angle),
            );
            let contacts = mesh
                .cylinder_contacts(frame, frame * local, cylinder())
                .unwrap();
            assert_eq!(contacts.len(), count, "{contacts:?}");
            let center = frame.transform_point(Vec3::new(0.15, -0.05, 0.));
            let mut sum = Vec3::ZERO;
            for &c in &contacts {
                check(c, frame.rotation.rotate(side * Vec3::Z), 0.1);
                let arm = c.point_a - center;
                assert!((arm.norm() - if count == 2 { 0.5 } else { 1. }).abs() < 1e-10);
                sum += arm;
            }
            assert!(sum.norm() < 1e-10, "{contacts:?}");
        }
    }
}

#[test]
fn tilted_face_selects_the_true_rim() {
    let tilt = 0.46_f64;
    let spin = 0.27;
    let rotation = Quat::from_axis_angle(Vec3::Y, tilt) * Quat::from_axis_angle(Vec3::Z, spin);
    let h = tilt.sin() + 0.5 * tilt.cos();
    let contacts = floor()
        .cylinder_contacts(ID, Frame::new((h - 0.07) * Vec3::Z, rotation), cylinder())
        .unwrap();
    assert_eq!(contacts.len(), 1, "{contacts:?}");
    check(contacts[0], Vec3::Z, 0.07);
    assert!((contacts[0].point_a - (tilt.cos() - 0.5 * tilt.sin()) * Vec3::X).norm() < 1e-10);
}

#[test]
fn vertical_edge_crosses_the_curved_side_with_no_mesh_vertex_inside() {
    let mesh = triangle([
        Vec3::new(0.84, 0., -2.),
        Vec3::new(0.84, 0., 2.),
        Vec3::new(3., 0., 0.),
    ]);
    let contacts = mesh.cylinder_contacts(ID, ID, cylinder()).unwrap();
    assert_eq!(contacts.len(), 2, "{contacts:?}");
    for c in contacts {
        check(c, -Vec3::X, 0.16);
        assert!((c.point_a.z.abs() - 0.5).abs() < 1e-10);
    }
}

#[test]
fn sloping_mesh_edge_contacts_a_rim_between_endpoints() {
    let n = -Vec3::new(1., 0., 1.).normalized();
    let rim = Vec3::new(1., 0., 0.5);
    let p = rim + n * 0.05;
    let edge = Vec3::new(0.3, 0.9, -0.3);
    let mesh = triangle([p - 0.6 * edge, p + 0.8 * edge, p - 2. * n]);
    let contacts = mesh.cylinder_contacts(ID, ID, cylinder()).unwrap();
    assert_eq!(contacts.len(), 1, "{contacts:?}");
    check(contacts[0], n, 0.05);
    assert!((contacts[0].point_b - rim).norm() < 1e-10);
}

#[test]
fn strict_overlap_ignores_tangency_holes_and_out_of_slab_features() {
    for (angle, h) in [
        (0., 0.5),
        (FRAC_PI_2, 1.),
        (FRAC_PI_4, 1.5 * FRAC_PI_4.cos()),
    ] {
        let frame = Frame::new(h * Vec3::Z, Quat::from_axis_angle(Vec3::Y, angle));
        assert!(floor()
            .cylinder_contacts(ID, frame, cylinder())
            .unwrap()
            .is_empty());
    }
    // Each triangle overlaps the AABB, but neither intersects the disk.
    let gap = CollisionMesh::new(
        TriangleMesh::new(
            vec![
                1.5 * Vec3::X,
                1.5 * Vec3::Y,
                Vec3::new(2., 2., 0.),
                -1.5 * Vec3::X,
                -1.5 * Vec3::Y,
                Vec3::new(-2., -2., 0.),
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap(),
    )
    .unwrap();
    assert!(gap
        .cylinder_contacts(ID, ID, cylinder())
        .unwrap()
        .is_empty());
    let high = triangle([2. * Vec3::Z, Vec3::new(2., 1., 0.), Vec3::new(2., -1., 0.)]);
    assert!(high
        .cylinder_contacts(ID, ID, cylinder())
        .unwrap()
        .is_empty());
    let invalid = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..ID
    };
    assert!(gap.cylinder_contacts(ID, invalid, cylinder()).is_none());
    assert!(gap
        .cylinder_contacts(
            Frame::new(f64::NAN * Vec3::X, Quat::IDENTITY),
            ID,
            cylinder()
        )
        .is_none());
}

#[test]
fn collinear_vertices_projecting_to_the_same_point_do_not_steal_support() {
    // A 2x2 grid with alternating diagonals. In wheel coordinates, three
    // collinear hull vertices on each side have almost identical XY.
    let mut vertices = Vec::new();
    let mut faces = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            let a = vertices.len();
            vertices.push(Vec3::new(i as f64 - 1., j as f64 - 1., 0.));
            if i > 0 && j > 0 {
                let (b, c, d) = (a - 1, a - 3, a - 4);
                faces.extend(if (i + j) % 2 == 1 {
                    [[a, b, c], [b, c, d]]
                } else {
                    [[a, b, d], [d, a, c]]
                });
            }
        }
    }
    let grid = CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap();
    let q = Quat::new(1., 0.23, -0.54, 0.).normalized();
    let sheet = Frame::new(Vec3::new(1.2, 2., -0.5), q);
    let normal = q.rotate(Vec3::Z);
    let center = sheet.position + q.rotate(0.32 * Vec3::Y);
    let wheel = Frame::new(
        center + 0.1875 * normal,
        q * Quat::new(1., 1., 0., 0.).normalized(),
    );
    let hits = grid
        .cylinder_contacts(sheet, wheel, Cylinder::new(0.25, 0.75).unwrap())
        .unwrap();
    assert_eq!(hits.len(), 2, "{hits:?}");
    for c in hits {
        check(c, normal, 0.0625);
        assert!(((c.point_a - center).norm() - 0.375).abs() < 1e-10);
    }
}
