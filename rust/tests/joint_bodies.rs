//! The two bodies of each joint and torsion link (ChLink::GetBody1 and GetBody2), which the sleeping of linked bodies
//! wakes together: the first body, then the second, in the order of the constructor; a guide to the world names its
//! body twice.
use chrono_rs::{
    coupled::Spindle,
    drive::Drive,
    joints::Joint,
    links::Link,
    math::{Frame, Vec3},
    physics::Body,
};

#[test]
fn each_joint_names_its_two_bodies() {
    let bodies: Vec<Body> = (0..4)
        .map(|i| Body::new(1., Vec3::new(f64::from(i), 0.5, 0.)).unwrap())
        .collect();
    let p = Vec3::new(1.5, 0.5, 0.);
    let joints = [
        Joint::spherical(2, 1, p, &bodies).unwrap(),
        Joint::revolute(3, 0, p, Vec3::Z, &bodies).unwrap(),
        Joint::lock_revolute(1, 3, Frame::new(p, Default::default()), &bodies).unwrap(),
        Joint::prismatic(0, 2, p, Vec3::Y, &bodies).unwrap(),
        Joint::universal(3, 2, p, Vec3::X, Vec3::Y, &bodies).unwrap(),
        Joint::revolute_spherical(
            1,
            0,
            Vec3::new(1., 0.5, 0.),
            Vec3::Z,
            Vec3::new(0., 0.5, 0.),
            &bodies,
        )
        .unwrap(),
        Joint::rotation_speed_spindle(
            2,
            3,
            Frame::new(p, Default::default()),
            1.,
            0.,
            Spindle::Free,
            &bodies,
        )
        .unwrap(),
        Joint::Drive(Drive::rotation(0, 3, Vec3::Z, 1., None, &bodies).unwrap()),
        Joint::Distance {
            a: 3,
            b: 1,
            length: 2.,
            mode: chrono_rs::joints::Mode::Rod,
        },
        Joint::Guide {
            body: 2,
            origin: Vec3::ZERO,
            axis: Vec3::X,
        },
    ];
    let expected = [
        [2, 1],
        [3, 0],
        [1, 3],
        [0, 2],
        [3, 2],
        [1, 0],
        [2, 3],
        [0, 3],
        [3, 1],
        [2, 2],
    ];
    for (joint, pair) in joints.iter().zip(expected) {
        assert_eq!(joint.bodies(), pair, "{joint:?}");
    }
}

#[test]
fn a_torsion_link_names_its_two_bodies() {
    let bodies = [
        Body::new(1., Vec3::ZERO).unwrap(),
        Body::new(1., Vec3::X).unwrap(),
    ];
    let link = Link::torsion(1, 0, Vec3::Z, 10., 1., &bodies).unwrap();
    assert_eq!(link.bodies(), [1, 0]);
}
