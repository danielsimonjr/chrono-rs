use chrono_rs::{
    linear::LinearError,
    math::{Frame, Quat, Vec3},
    numerical_arm::{IkOptions, NumericalArm},
};

fn frame(row: &[f64]) -> Frame {
    Frame {
        position: Vec3::new(row[3], row[4], row[5]),
        rotation: Quat::new(row[6], row[7], row[8], row[9]),
    }
}

fn check_frame(actual: Frame, expected: Frame, tolerance: f64) {
    assert!((actual.position - expected.position).norm() < tolerance);
    let q = actual.rotation;
    let p = expected.rotation;
    assert!((q.w - p.w).abs() < tolerance && (q.vector() - p.vector()).norm() < tolerance);
}

#[test]
fn cpp_joint_frames_and_newton_solutions() {
    let data: Vec<Vec<f64>> = include_str!("robot-numerical.csv")
        .lines()
        .map(|line| line.split(',').map(|cell| cell.parse().unwrap()).collect())
        .collect();
    assert_eq!(data.len(), 46);
    for n in [1, 3, 6, 7] {
        let rows = |kind: usize| {
            data.iter()
                .filter(move |row| row[0] == n as f64 && row[1] == kind as f64)
        };
        let home: Vec<_> = rows(0).map(|row| frame(row)).collect();
        let arm = NumericalArm::new(&home).unwrap();
        assert_eq!(arm.dof(), n);
        for row in rows(1) {
            check_frame(
                arm.forward_to(&row[10..], row[2] as usize).unwrap(),
                frame(row),
                2e-12,
            );
        }
        let ik = rows(2).next().unwrap();
        let target = frame(ik);
        let mut seed = vec![0.; n];
        if n == 3 {
            seed[1] = -0.25;
        }
        if n == 7 {
            seed[6] = 0.195;
        }
        let mut options = IkOptions {
            tolerance: 1e-8,
            max_iterations: 20,
            substeps: 0,
        };
        if n == 1 {
            options.max_iterations = 3;
            assert_eq!(
                arm.inverse(target, &seed, options),
                Err(LinearError::NoConvergence)
            );
            options.substeps = 24;
        }
        let result = arm.inverse(target, &seed, options).unwrap();
        for (&angle, &expected) in result.iter().zip(&ik[10..]) {
            assert!(
                (angle - expected).abs() < 1e-6,
                "{n} joints: {angle} vs {expected}"
            );
        }
        check_frame(arm.forward(&result).unwrap(), target, 3e-8);
    }
}

#[test]
fn unreachable_target_and_malformed_input() {
    let home = Frame::IDENTITY;
    let invalid = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..home
    };
    assert!(NumericalArm::new(&[home]).is_err());
    assert!(NumericalArm::new(&[home, invalid]).is_err());
    let arm = NumericalArm::new(&[home, home]).unwrap();
    assert!(arm.forward_to(&[0.], 2).is_err());
    assert!(arm.forward(&[f64::NAN]).is_err());
    let target = Frame {
        position: Vec3::X,
        ..home
    };
    assert_eq!(
        arm.inverse(target, &[0.], IkOptions::default()),
        Err(LinearError::NoConvergence)
    );
    assert!(arm
        .inverse(
            home,
            &[0.],
            IkOptions {
                substeps: usize::MAX,
                ..Default::default()
            }
        )
        .is_err());
}
