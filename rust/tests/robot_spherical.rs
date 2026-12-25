//! Replay the demo geometry and a transformed, calibrated variant.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    spherical_arm::SphericalArm,
};
use std::f64::consts::FRAC_PI_2;

const LENGTHS: [f64; 4] = [0.18, 0.25, 0.317, 0.258];
const VERTICAL: [f64; 2] = [0., FRAC_PI_2];

fn demo_frames() -> [Frame; 7] {
    let [h, a, b, c] = LENGTHS;
    let x = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
    let y = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
    let z = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    let tcp = x * Quat::new(0., 0., 0., 1.);
    [
        Frame::new(Vec3::ZERO, x.conjugate()),
        Frame::new(Vec3::Y * h, Quat::IDENTITY),
        Frame::new(Vec3::Y * (h + a), Quat::IDENTITY),
        Frame::new(Vec3::Y * (h + a), y * z),
        Frame::new(Vec3::new(b, h + a, 0.), z),
        Frame::new(Vec3::new(b, h + a, 0.), tcp),
        Frame::new(Vec3::new(b, h + a - c, 0.), tcp),
    ]
}

fn models() -> [SphericalArm; 2] {
    let demo = SphericalArm::infer(demo_frames(), VERTICAL).unwrap();
    let base = Frame::new(
        Vec3::new(-0.75, 0.125, 1.),
        Quat::from_axis_angle(Vec3::Z, 0.625) * Quat::from_axis_angle(Vec3::X, -0.375),
    );
    let offset = [0., -0.125, 0.25, 0., 0., 0.];
    let frames = std::array::from_fn(|i| base * demo.link(offset, i).unwrap());
    let adjusted = SphericalArm::new(frames, [0.125, FRAC_PI_2 - 0.25], LENGTHS).unwrap();
    [demo, adjusted]
}

fn pose(v: &[f64]) -> Frame {
    Frame::new(
        Vec3::new(v[0], v[1], v[2]),
        Quat::new(v[3], v[4], v[5], v[6]),
    )
}

fn fields(frame: Frame) -> [f64; 7] {
    let p = frame.position;
    let q = frame.rotation;
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

fn near(actual: &[f64], expected: &[f64], tolerance: f64) {
    assert_eq!(actual.len(), expected.len());
    for (&a, &b) in actual.iter().zip(expected) {
        assert!((a - b).abs() < tolerance, "{a} vs {b} (tol {tolerance})");
    }
}

#[test]
fn industrial_kinematics_replay() {
    let right = models();
    let mut arms = models();
    arms.iter_mut()
        .for_each(|arm| arm.set_compiled_quirks(true));
    let rows = include_str!("robot-spherical.csv").lines();
    assert_eq!(rows.clone().count(), 18);
    for (i, row) in rows.enumerate() {
        let v: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(v.len(), 77);
        let id = i % 9;
        assert_eq!(&v[..2], &[(i / 9) as f64, id as f64]);
        let arm = &arms[i / 9];
        let angles = v[2..8].try_into().unwrap();
        for (link, expected) in v[8..57].as_chunks::<7>().0.iter().enumerate() {
            near(&fields(arm.link(angles, link).unwrap()), expected, 1e-12);
        }
        assert_eq!(arm.forward(angles), arm.link(angles, 6));
        let target = pose(&v[57..64]);
        let inverse = arm.inverse(target).unwrap();
        near(&inverse, &v[64..70], 1e-11);
        let reconstructed = fields(arm.forward(inverse).unwrap());
        near(&reconstructed, &v[70..], 1e-11);
        match id {
            5 => {
                // The original negative wrist lock branch loses orientation.
                assert_eq!(&inverse[4..], &[-FRAC_PI_2, 0.]);
                assert!(reconstructed[3..]
                    .iter()
                    .zip(&v[60..64])
                    .any(|(a, b)| (a - b).abs() > 0.5));
                // The default keeps it (IndustrialKinematics6dofSpherical.cpp:146).
                let q = right[i / 9].inverse(target).unwrap();
                assert_eq!(&q[4..], &[-FRAC_PI_2, 0.]);
                let reached = fields(right[i / 9].forward(q).unwrap());
                let turn = target.rotation.conjugate() * pose(&reached).rotation;
                assert!(turn.vector().norm() < 1e-11);
                near(&reached[..3], &v[57..60], 1e-11);
            }
            6 => assert_eq!(&inverse[4..], &[FRAC_PI_2, 0.]),
            8 => assert!((target.position - pose(&reconstructed).position).norm() > 2.),
            _ => near(&reconstructed, &v[57..64], 1e-11),
        }
    }
}

#[test]
fn link_origins_and_invalid_inputs() {
    for arm in models() {
        near(&arm.lengths(), &LENGTHS, 1e-15);
        let mut frame = Frame::IDENTITY;
        for (&local, &world) in arm.relative_frames().iter().zip(arm.absolute_frames()) {
            frame = frame * local;
            near(&fields(frame), &fields(world), 1e-14);
        }
        assert!(arm.link([0.; 6], 7).is_none());
        assert!(arm.forward([f64::NAN; 6]).is_none());
        assert!(arm
            .inverse(Frame::new(Vec3::X * f64::MAX, Quat::IDENTITY))
            .is_none());
    }
    for (i, value) in [(0, -1.), (1, 0.), (2, 0.), (3, f64::INFINITY)] {
        let mut lengths = LENGTHS;
        lengths[i] = value;
        assert!(SphericalArm::new(demo_frames(), VERTICAL, lengths).is_none());
    }
    let mut frames = demo_frames();
    let arm = SphericalArm::infer(frames, VERTICAL).unwrap();
    frames[0].rotation = Quat::new(0., 0., 0., 0.);
    assert!(arm.inverse(frames[0]).is_none());
    assert!(SphericalArm::infer(frames, VERTICAL).is_none());
    assert!(SphericalArm::infer(demo_frames(), [f64::NAN, 0.]).is_none());
    assert!(SphericalArm::infer([Frame::IDENTITY; 7], VERTICAL).is_none());
}
