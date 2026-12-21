//! Prescribed configurations of the C++ IndustrialRobot6dof demo arm.
use chrono_rs::{
    industrial_arm::IndustrialArm,
    math::{Frame, Quat, Vec3},
};

const LENGTHS: [f64; 4] = [0.180, 0.250, 0.317, 0.258];

fn rotated() -> Frame {
    Frame::new(
        Vec3::new(0.125, -0.5, 1.25),
        Quat::from_axis_angle(Vec3::X, 0.5) * Quat::from_axis_angle(Vec3::Y, -0.375),
    )
}

#[test]
fn assembled_cpp_arm() {
    let arms = [Frame::IDENTITY, rotated()].map(|base| IndustrialArm::new(LENGTHS, base).unwrap());
    let rows = include_str!("robot-arm.csv").lines();
    assert_eq!(rows.clone().count(), 50);
    for (index, line) in rows.enumerate() {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(r.len(), 38);
        assert_eq!(r[0], (index / 25) as f64);
        let arm = &arms[index / 25];
        let joints = r[1..7].try_into().unwrap();
        let state = arm.sample(joints, Vec3::Y * -9.81).unwrap();
        assert_eq!(arm.kinematics().forward(joints).unwrap(), state.tool);
        let p = state.tool.position;
        let q = state.tool.rotation;
        let sign = (q.w * r[16] + q.x * r[17] + q.y * r[18] + q.z * r[19]).signum();
        let actual = state
            .compensation
            .into_iter()
            .chain([
                p.x,
                p.y,
                p.z,
                q.w * sign,
                q.x * sign,
                q.y * sign,
                q.z * sign,
            ])
            .chain(state.centers.into_iter().flat_map(|v| [v.x, v.y, v.z]));
        for (col, (a, b)) in actual.zip(&r[7..]).enumerate() {
            assert!(
                (a - b).abs() < 1e-10,
                "pose {index} field {col}: {a} vs {b}"
            );
        }
    }
}

#[test]
fn virtual_work_nonuniform_masses() {
    let masses = [3., 1., 0.75, 2., 0.25, 1.5];
    let arm = IndustrialArm::new(LENGTHS, rotated())
        .unwrap()
        .with_masses(masses)
        .unwrap();
    let joints = [0.4, -0.1, 0.3, 0.5, -0.75, 0.65];
    let gravity = Vec3::new(-1., 2., -9.);
    let state = arm.sample(joints, gravity).unwrap();
    for (i, torque) in state.compensation.into_iter().enumerate() {
        let potential = |delta| {
            let mut q = joints;
            q[i] += delta;
            arm.sample(q, gravity)
                .unwrap()
                .centers
                .into_iter()
                .zip(masses)
                .map(|(p, m)| -m * p.dot(gravity))
                .sum::<f64>()
        };
        let h = 1e-5;
        let derivative = (potential(h) - potential(-h)) / (2. * h);
        assert!(
            (torque - derivative).abs() < 5e-9,
            "joint {i}: {torque} vs {derivative}"
        );
    }
    assert_eq!(
        arm.sample(joints, Vec3::ZERO).unwrap().compensation,
        [0.; 6]
    );
}

#[test]
fn invalid_arm_inputs() {
    let arm = IndustrialArm::new(LENGTHS, Frame::IDENTITY).unwrap();
    assert!(arm.sample([f64::NAN; 6], Vec3::Y).is_none());
    assert!(arm.sample([0.; 6], Vec3::X * f64::INFINITY).is_none());
    assert!(arm.with_masses([0.; 6]).is_none());
    assert!(IndustrialArm::new([0.; 4], Frame::IDENTITY).is_none());
    assert!(IndustrialArm::new(
        LENGTHS,
        Frame {
            rotation: Quat::new(2., 0., 0., 0.),
            ..Frame::IDENTITY
        }
    )
    .is_none());
}
