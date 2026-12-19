use super::*;
use crate::{math::Quat, surface::TriangleMesh};
use std::f64::consts::FRAC_PI_2;

fn mesh(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> CollisionMesh {
    CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
}

// Alternate winding and weld the shared edges by position.
fn floor(strips: &[(f64, f64)]) -> CollisionMesh {
    let mut v = Vec::new();
    let mut faces = Vec::new();
    for &(a, b) in strips {
        let i = v.len();
        for x in [a, b] {
            for y in [-3., 3.] {
                v.push(Vec3::new(x, y, 0.));
            }
        }
        faces.extend([[i, i + 2, i + 3], [i + 3, i, i + 1]]);
    }
    mesh(v, faces)
}

fn cap() -> Capsule {
    Capsule::new(0.5, 2.).unwrap()
}
fn pose(center: Vec3, angle: f64) -> Frame {
    Frame::new(center, Quat::from_axis_angle(Vec3::Y, angle))
}
fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 2e-12, "{a:?} != {b:?}");
}
fn check(hit: Contact, f: Frame, q: Vec3, n: Vec3, depth: f64) {
    near(hit.point_a, q);
    near(hit.normal, n);
    near(hit.point_b, q + n * depth);
    assert!((hit.depth - depth).abs() < 2e-12);
    let local = f.inverse_transform_point(hit.point_b);
    let axis = Vec3::Z * local.z.clamp(-1., 1.);
    assert!(((local - axis).norm() - 0.5).abs() < 2e-12);
}

#[test]
fn parallel_end_contacts_persist_across_rotated_seams() {
    let m = floor(
        &(-20..20)
            .map(|i| (i as f64 * 0.2, (i + 1) as f64 * 0.2))
            .collect::<Vec<_>>(),
    );
    let ramp = Frame::new(
        Vec3::new(2., -7., 3.),
        Quat::from_axis_angle(Vec3::new(3., 5., 1.), 0.72),
    );
    for i in -20..=20 {
        let x = i as f64 * 0.05;
        for side in [-1., 1.] {
            let f = ramp * pose(Vec3::new(x, 0., 0.4 * side), FRAC_PI_2);
            let hits = m.capsule_contacts(ramp, f, cap()).unwrap();
            assert_eq!(hits.len(), 2, "x={x} side={side} {hits:?}");
            for (&hit, end) in hits.iter().zip([-1., 1.]) {
                check(
                    hit,
                    f,
                    ramp.transform_point(Vec3::X * (x + end)),
                    ramp.rotation.rotate(Vec3::Z * side),
                    -0.1,
                );
            }
        }
    }
}

#[test]
fn small_roller_keeps_both_supports_on_large_triangles() {
    let capsule = Capsule::new(0.02, 0.05).unwrap();
    let center = Vec3::new(0.004, 0., 0.015);
    for side in [5., 50.] {
        let sheet = mesh(
            vec![
                Vec3::new(-side, -side, 0.),
                Vec3::new(side, -side, 0.),
                Vec3::new(side, side, 0.),
                Vec3::new(-side, side, 0.),
            ],
            vec![[0, 1, 2], [0, 2, 3]],
        );
        for i in 0..128 {
            let yaw = Quat::from_axis_angle(Vec3::Z, i as f64 * 0.05);
            let spin = Quat::from_axis_angle(Vec3::Z, i as f64 * 0.021);
            let roller = Frame::new(
                center,
                yaw * Quat::from_axis_angle(Vec3::Y, FRAC_PI_2) * spin,
            );
            let hits = sheet
                .capsule_contacts(Frame::IDENTITY, roller, capsule)
                .unwrap();
            assert_eq!(hits.len(), 2, "side={side} angle index={i} {hits:?}");
            for (hit, end) in hits.iter().zip([-0.025, 0.025]) {
                near(
                    hit.point_a,
                    roller.transform_point(end * Vec3::Z) - Vec3::Z * center.z,
                );
                near(hit.normal, Vec3::Z);
                assert!((hit.depth + 0.005).abs() < 1e-13);
            }
        }
        // A small, resolved tilt still has just one deepest endpoint.
        let tilted = pose(center, FRAC_PI_2 - 1e-8);
        let hits = sheet
            .capsule_contacts(Frame::IDENTITY, tilted, capsule)
            .unwrap();
        assert_eq!(hits.len(), 1);
    }
}

#[test]
fn tilted_cap_and_deep_crossings_have_surface_witnesses() {
    let m = floor(&[(-3., 0.), (0., 3.)]);
    for (angle, z, depth) in [
        (0.6_f64, 0.6_f64.cos() + 0.3, -0.2),
        (0., 0.2, -1.3),
        (0.3, 0.2, 0.2 - 0.3_f64.cos() - 0.5),
    ] {
        let f = pose(Vec3::Z * z, angle);
        let hits = m.capsule_contacts(Frame::IDENTITY, f, cap()).unwrap();
        assert_eq!(hits.len(), 1);
        check(hits[0], f, Vec3::X * (-angle.sin()), Vec3::Z, depth);
    }
    let edge = floor(&[(0., 3.)]);
    for x in [0., 0.15] {
        let f = pose(Vec3::new(x, 0., 0.2), 0.);
        let hits = edge.capsule_contacts(Frame::IDENTITY, f, cap()).unwrap();
        assert_eq!(hits.len(), 1);
        check(hits[0], f, Vec3::ZERO, -Vec3::X, -0.5 - x);
    }
}

#[test]
fn sideways_edge_and_disconnected_gap() {
    let m = floor(&[(0., 2.)]);
    let f = Frame::new(
        Vec3::new(-0.18, 0., 0.24),
        Quat::from_axis_angle(-Vec3::X, FRAC_PI_2),
    );
    let hits = m.capsule_contacts(Frame::IDENTITY, f, cap()).unwrap();
    assert_eq!(hits.len(), 2);
    for (&hit, s) in hits.iter().zip([-1., 1.]) {
        check(hit, f, Vec3::Y * s, Vec3::new(-0.6, 0., 0.8), -0.2);
    }
    let gap = floor(&[(-3., -1.5), (1.5, 3.)]);
    let f = pose(Vec3::ZERO, FRAC_PI_2);
    assert!(gap
        .capsule_contacts(Frame::IDENTITY, f, cap())
        .unwrap()
        .is_empty());
    let m = floor(&[(-3., -1.25), (1.25, 3.)]);
    let hits = m.capsule_contacts(Frame::IDENTITY, f, cap()).unwrap();
    assert_eq!(hits.len(), 2);
    for (&hit, s) in hits.iter().zip([-1., 1.]) {
        check(hit, f, Vec3::X * (1.25 * s), -Vec3::X * s, -0.25);
    }
}

#[test]
fn skew_edge_minimum_occurs_away_from_both_caps() {
    let m = mesh(
        vec![
            Vec3::new(-1., 0., -1.),
            Vec3::new(1., 0., 1.),
            Vec3::new(1., -1., 1.),
        ],
        vec![[0, 1, 2]],
    );
    let f = pose(Vec3::new(0.25, 0.3, 0.), 0.);
    let hits = m.capsule_contacts(Frame::IDENTITY, f, cap()).unwrap();
    assert_eq!(hits.len(), 1);
    check(hits[0], f, Vec3::new(0.25, 0., 0.25), Vec3::Y, -0.2);
}

#[test]
fn sphere_limit_tangency_and_invalid_transforms() {
    let m = floor(&[(-3., 3.)]);
    for (angle, z) in [(FRAC_PI_2, 0.5), (0., 1.5), (0.6, 0.6_f64.cos() + 0.5)] {
        assert!(m
            .capsule_contacts(Frame::IDENTITY, pose(Vec3::Z * z, angle), cap())
            .unwrap()
            .is_empty());
    }
    let sphere = Capsule::new(0.5, 0.).unwrap();
    let f = pose(Vec3::Z * 0.25, 0.63);
    assert_eq!(
        m.capsule_contacts(Frame::IDENTITY, f, sphere),
        m.sphere_contacts(Frame::IDENTITY, f.position, 0.5)
    );
    for bad in [
        Frame {
            rotation: Quat::new(0., 0., 0., 0.),
            ..f
        },
        Frame {
            position: Vec3::Z * f64::NAN,
            ..f
        },
    ] {
        assert!(m.capsule_contacts(f, bad, cap()).is_none());
        assert!(m.capsule_contacts(bad, f, cap()).is_none());
    }
}

#[test]
fn intersecting_a_shared_crease_does_not_duplicate_an_edge() {
    let m = mesh(
        vec![-Vec3::Y, Vec3::Y, Vec3::X, Vec3::X + Vec3::Z],
        vec![[0, 1, 2], [1, 0, 3]],
    );
    for x in [-0.25, 0.] {
        let f = pose(Vec3::X * x, 0.);
        let hits = m.capsule_contacts(Frame::IDENTITY, f, cap()).unwrap();
        assert_eq!(hits.len(), 1);
        check(hits[0], f, Vec3::ZERO, -Vec3::X, -0.5 - x);
    }
}

#[test]
fn excessive_non_planar_fan_is_bounded() {
    let mut vertices = vec![Vec3::ZERO, Vec3::Z];
    let mut triangles = Vec::new();
    for i in 0..2100 {
        let angle = i as f64 * 0.001;
        vertices.push(Vec3::new(angle.cos(), angle.sin(), 0.));
        triangles.push([0, 1, i + 2]);
    }
    let m = mesh(vertices, triangles);
    assert!(m
        .capsule_contacts(Frame::IDENTITY, Frame::IDENTITY, cap())
        .is_none());
}
