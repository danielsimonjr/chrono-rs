//! IndustrialKinematicsSCARA analytical forward and inverse reference cases.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    scara::Scara,
};

const LENGTHS: [f64; 5] = [0.5, 1., 0.75, 0.25, 0.125];

fn frames(setup: usize) -> [Frame; 5] {
    let base = match setup {
        0 => Frame::IDENTITY,
        1 => Frame::new(Vec3::new(0.5, -0.25, 0.5), Quat::new(0.8, -0.6, 0., 0.)),
        2 => Frame::new(Vec3::new(-0.25, 0.5, 0.5), Quat::new(0.8, 0., 0., 0.6)),
        _ => unreachable!(),
    };
    let points = [
        Vec3::ZERO,
        Vec3::X,
        Vec3::X * 1.75,
        Vec3::new(1.75, 0., -0.25),
        Vec3::new(1.875, 0., -0.25),
    ];
    std::array::from_fn(|i| {
        let rot = if setup == 2 && i == 4 {
            Quat::from_axis_angle(Vec3::X, 0.375)
        } else {
            Quat::IDENTITY
        };
        base * Frame::new(points[i], rot)
    })
}

fn pose(r: &[f64]) -> Frame {
    Frame::new(
        Vec3::new(r[0], r[1], r[2]),
        Quat::new(r[3], r[4], r[5], r[6]),
    )
}

fn check(actual: Frame, expected: Frame) {
    assert!((actual.position - expected.position).norm() < 1e-12);
    // Quaternion sign matters to the upstream rotation-vector convention.
    assert!((actual.rotation.vector() - expected.rotation.vector()).norm() < 1e-12);
    assert!((actual.rotation.w - expected.rotation.w).abs() < 1e-12);
}

/// The same pose; the quaternion may have the other sign.
fn same(actual: Frame, expected: Frame) {
    assert!((actual.position - expected.position).norm() < 1e-12);
    let turn = expected.rotation.conjugate() * actual.rotation;
    assert!(turn.vector().norm() < 1e-12, "{actual:?} vs {expected:?}");
}

#[test]
fn matches_chrono_for_both_elbows_and_tool_frames() {
    let mut rows = include_str!("robot-scara.csv").lines();
    for setup in 0..3 {
        let right = Scara::new(frames(setup), LENGTHS).unwrap();
        let mut robot = right.clone();
        robot.set_compiled_quirks(true);
        for trial in 0..6 {
            let r: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(r.len(), 27);
            assert_eq!(r[0], setup as f64);
            check(
                robot.forward(r[1..5].try_into().unwrap()).unwrap(),
                pose(&r[5..12]),
            );
            let target = pose(&r[12..19]);
            for (right_elbow, ref_q) in [(true, &r[19..23]), (false, &r[23..27])] {
                let q = robot.inverse(target, right_elbow).unwrap();
                for (actual, &expected) in q.into_iter().zip(ref_q) {
                    assert!(
                        (actual - expected).abs() < 1e-12,
                        "setup {setup}, trial {trial}: {actual} vs {expected}"
                    );
                }
                // The compiled result loses the sign of the tool turn (IndustrialKinematicsSCARA.cpp:81) and
                // the travel of a home tool that is turned about x (:98). The default does not.
                if trial != 5 {
                    let q = right.inverse(target, right_elbow).unwrap();
                    same(right.forward(q).unwrap(), target);
                }
                if trial == 5 {
                    assert_eq!(q[1], 0.);
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn rejects_bad_poses_and_axes_without_poisoning_later_calls() {
    for (axis, value) in [
        (0, -1.),
        (1, 0.),
        (2, 0.),
        (3, f64::NAN),
        (4, f64::INFINITY),
    ] {
        let mut lengths = LENGTHS;
        lengths[axis] = value;
        assert!(Scara::new(frames(0), lengths).is_none());
    }
    let mut invalid = frames(0);
    invalid[1].rotation = Quat::new(0., 0., 0., 0.);
    assert!(Scara::new(invalid, LENGTHS).is_none());
    let mut scaled = frames(0);
    scaled[2].rotation = Quat::new(2., 0., 0., 0.);
    let robot = Scara::new(scaled, LENGTHS).unwrap();
    assert!(robot.inverse(invalid[1], true).is_none());
    invalid[3].position.y = f64::NAN;
    assert!(robot.inverse(invalid[3], false).is_none());
    assert!(robot.forward([0., 0., 0., f64::INFINITY]).is_none());
    check(robot.forward([0.; 4]).unwrap(), frames(0)[4]);
}
