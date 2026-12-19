use super::*;
use crate::{
    math::Quat,
    urdf::{Robot, Shape},
};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4};

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-12, "{a:?} vs {b:?}");
}

fn check(hit: Contact, normal: Vec3, point_a: Vec3, depth: f64, effective_radius: f64) {
    near(hit.normal, normal);
    near(hit.point_a, point_a);
    near(hit.point_b, point_a + normal * depth);
    assert!((hit.depth - depth).abs() < 1e-12);
    assert!((hit.effective_radius - effective_radius).abs() < 1e-12);
}

#[test]
fn mass_properties_and_invalid_dimensions() {
    let cylinder = Cylinder::new(2., 3.).unwrap();
    assert_eq!((cylinder.radius(), cylinder.height()), (2., 3.));
    assert_eq!(cylinder.volume(), 12. * PI);
    assert_eq!(cylinder.gyration(), Vec3::new(1.75, 1.75, 2.));
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(Cylinder::new(bad, 1.).is_none());
        assert!(Cylinder::new(1., bad).is_none());
    }
}

#[test]
fn rotated_bounds_project_the_round_caps() {
    let cylinder = Cylinder::new(2., 3.).unwrap();
    let aligned = cylinder.bounds(Frame::IDENTITY);
    assert_eq!(aligned.max, Vec3::new(2., 2., 1.5));
    assert_eq!(aligned.min, -aligned.max);
    let frame = Frame::new(
        Vec3::new(3., -4., 1.),
        Quat::from_axis_angle(Vec3::Y, FRAC_PI_4) * Quat::from_axis_angle(Vec3::Z, FRAC_PI_4),
    );
    let bounds = cylinder.bounds(frame);
    let reach = 3.5 * FRAC_1_SQRT_2;
    let half = Vec3::new(reach, 2., reach);
    near(bounds.min, frame.position - half);
    near(bounds.max, frame.position + half);
}

#[test]
fn chrono_rotated_cap_side_and_rim_witnesses() {
    // utest_COLL_narrow_prims.cpp, Collision.cylinder_sphere.
    let cylinder = Cylinder::new(2., 3.).unwrap();
    let frame = Frame::new(1.5 * Vec3::X, Quat::from_axis_angle(Vec3::Y, FRAC_PI_2));
    let query = |x, y| cylinder.contact_sphere(frame, Vec3::new(x, y, 0.), 1., 0.);
    for (x, y) in [(4.5, 1.5), (2.5, 3.5), (4., 3.)] {
        assert!(query(x, y).is_none());
    }
    check(
        query(3.75, 1.5).unwrap(),
        Vec3::X,
        Vec3::new(3., 1.5, 0.),
        -0.25,
        1.,
    );
    check(
        query(2.5, 2.5).unwrap(),
        Vec3::Y,
        Vec3::new(2.5, 2., 0.),
        -0.5,
        2. / 3.,
    );
    check(
        query(3.5, 2.5).unwrap(),
        (Vec3::X + Vec3::Y) * FRAC_1_SQRT_2,
        Vec3::new(3., 2., 0.),
        FRAC_1_SQRT_2 - 1.,
        0.1 / 1.1,
    );
}

#[test]
fn robosimian_wheel_contacts_near_the_outer_radius() {
    let robot = Robot::parse(include_str!("../../../../data/robot/robosimian/rs.urdf")).unwrap();
    let id = robot
        .links
        .iter()
        .position(|link| link.name == "limb1_link8")
        .unwrap();
    let wheel = &robot.links[id].collisions[0];
    let Shape::Cylinder { radius, length } = wheel.shape else {
        panic!();
    };
    assert_eq!((radius, length), (0.12, 0.123));
    let cylinder = Cylinder::new(radius, length).unwrap();
    let poses = robot
        .forward(Frame::IDENTITY, &vec![0.; robot.joints.len()])
        .unwrap();
    let frame = poses[id] * wheel.origin;
    let center = frame.transform_point(Vec3::X * 0.13);
    check(
        cylinder.contact_sphere(frame, center, 0.02, 0.).unwrap(),
        frame.rotation.rotate(Vec3::X),
        frame.transform_point(Vec3::X * radius),
        -0.01,
        0.12 * 0.02 / 0.14,
    );
}

#[test]
fn embedded_and_boundary_centers_use_a_nearest_outward_normal() {
    let cylinder = Cylinder::new(1., 4.).unwrap();
    let query = |p| {
        cylinder
            .contact_sphere(Frame::IDENTITY, p, 0.5, 0.)
            .unwrap()
    };
    check(query(Vec3::ZERO), Vec3::X, Vec3::X, -1.5, 1. / 3.);
    check(query(-0.75 * Vec3::Y), -Vec3::Y, -Vec3::Y, -0.75, 1. / 3.);
    check(query(-1.75 * Vec3::Z), -Vec3::Z, -2. * Vec3::Z, -0.75, 0.5);
    check(query(Vec3::X), Vec3::X, Vec3::X, -0.5, 1. / 3.);
    let rim = Vec3::Y + 2. * Vec3::Z;
    check(query(rim), Vec3::Z, rim, -0.5, 0.5);
    let disk = Cylinder::new(2., 1.).unwrap();
    check(
        disk.contact_sphere(Frame::IDENTITY, Vec3::ZERO, 0.5, 0.)
            .unwrap(),
        Vec3::Z,
        0.5 * Vec3::Z,
        -1.,
        0.5,
    );
}

#[test]
fn margin_is_strict_and_invalid_queries_are_rejected() {
    let cylinder = Cylinder::new(1., 2.).unwrap();
    let query = |p, r, margin| cylinder.contact_sphere(Frame::IDENTITY, p, r, margin);
    let center = Vec3::Z * 1.75;
    assert!(query(center, 0.75, 0.).is_none());
    assert!(query(center, 0.5, 0.25).is_none());
    check(
        query(center, 0.5, 0.5).unwrap(),
        Vec3::Z,
        Vec3::Z,
        0.25,
        0.5,
    );
    assert!(query(Vec3::ZERO, 0., 0.).is_none());
    for bad in [-1., f64::NAN, f64::INFINITY] {
        assert!(query(Vec3::ZERO, bad, 0.).is_none());
        assert!(query(Vec3::ZERO, 1., bad).is_none());
    }
    assert!(query(Vec3::Y * f64::NAN, 1., 0.).is_none());
}
