//! Transient reversal of the C++ IndustrialRobot6dof demo arm.
use chrono_rs::{
    industrial_arm::{IndustrialArm, ToolWrench},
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
fn measured_cpp_trajectory() {
    let arms = [
        IndustrialArm::new(LENGTHS, Frame::IDENTITY).unwrap(),
        IndustrialArm::new(LENGTHS, rotated())
            .unwrap()
            .with_masses([0.5, 0.75, 1., 1.25, 1.5, 1.75])
            .unwrap(),
    ];
    let payload = |arm: &IndustrialArm| {
        arm.clone()
            .with_payload(
                2.75,
                Vec3::new(-0.12, 0.08, 0.155),
                Vec3::new(0.04, 0.065, 0.085),
            )
            .unwrap()
    };
    let arms = [&arms[0], &arms[1], &payload(&arms[0]), &payload(&arms[1])];
    let rows = include_str!("robot-reversal.csv").lines();
    assert_eq!(rows.clone().count(), 132);
    // C++ assembly finite-differences the velocity constraints to obtain
    // accelerations and reactions. The analytical recursion does not.
    let tolerance = [2e-12, 1e-11, 1e-7, 2e-7];
    for (index, line) in rows.enumerate() {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(r.len(), 44);
        assert_eq!(r[0], (index / 33) as f64);
        let t = (index % 33) as f64 / 32.;
        assert_eq!(r[1], t);
        let amplitudes = [0.5, 0.25, -0.375, 0.625, 0.375, -0.5];
        let w = std::f64::consts::TAU;
        let rates = [w, w, 2. * w, 2. * w, w, w];
        let q = std::array::from_fn(|i| amplitudes[i] * (rates[i] * t).sin());
        let v = std::array::from_fn(|i| amplitudes[i] * rates[i] * (rates[i] * t).cos());
        let a = std::array::from_fn(|i| -q[i] * rates[i].powi(2));
        let tau = arms[index / 33]
            .inverse_dynamics(q, v, a, Vec3::Y * -9.81)
            .unwrap();
        for (field, values) in [q, v, a, tau].iter().enumerate() {
            for (j, value) in values.iter().enumerate() {
                let expected = r[2 + field * 6 + j];
                assert!(
                    (value - expected).abs() < tolerance[field],
                    "sample {index} field {field} motor {j}: {value} vs {expected}"
                );
            }
        }
        let force = Vec3::new(14., -27., 8.);
        let moment = Vec3::new(-1.5, 0.75, 3.5);
        let offset = Vec3::new(0.125, -0.0625, 0.25);
        let loads = [
            ToolWrench {
                moment,
                ..ToolWrench::default()
            },
            ToolWrench {
                force,
                offset,
                ..ToolWrench::default()
            },
            ToolWrench {
                force: -force,
                moment: -moment,
                offset,
            },
        ];
        for (trial, load) in loads.into_iter().enumerate() {
            let loaded = arms[index / 33]
                .inverse_dynamics_loaded(q, v, a, Vec3::Y * -9.81, load)
                .unwrap();
            for (j, value) in loaded.iter().enumerate() {
                let expected = r[26 + 6 * trial + j];
                assert!(
                    (value - expected).abs() < 2e-7,
                    "sample {index} trial {trial} motor {j}: {value} vs {expected}"
                );
            }
        }
    }
}

#[test]
fn stationary_limit_and_inertia_reciprocity() {
    let arm = IndustrialArm::new(LENGTHS, rotated()).unwrap();
    let q = [-0.7, 0.2, 0.5, 0., -0.3, 0.6];
    let g = Vec3::new(0., -4., -9.);
    assert_eq!(
        arm.inverse_dynamics(q, [0.; 6], [0.; 6], g).unwrap(),
        arm.sample(q, g).unwrap().compensation
    );
    // Cross-accelerations of the same mechanism give a symmetric mass matrix.
    let columns: [[f64; 6]; 6] = std::array::from_fn(|i| {
        let mut a = [0.; 6];
        a[i] = 1.;
        arm.inverse_dynamics(q, [0.; 6], a, Vec3::ZERO).unwrap()
    });
    for (i, column) in columns.iter().enumerate() {
        assert!(column[i] > 0.);
        for (j, entry) in column.iter().enumerate() {
            assert!((entry - columns[j][i]).abs() < 1e-12);
        }
    }
    // The final motor drives unit central inertia along its own tool axis.
    assert!((columns[5][5] - 1.).abs() < 1e-12);
    assert!(arm
        .inverse_dynamics(q, [f64::INFINITY; 6], [0.; 6], g)
        .is_none());
    assert!(arm.inverse_dynamics(q, [0.; 6], [f64::NAN; 6], g).is_none());
    assert!(arm.inverse_dynamics(q, [f64::MAX; 6], [0.; 6], g).is_none());
}

#[test]
fn tool_load_opposes_external_work() {
    let arm = IndustrialArm::new(LENGTHS, rotated()).unwrap();
    let q = [0.35, -0.2, 0.4, 0.9, 0.3, -0.15];
    let load = ToolWrench {
        force: Vec3::new(4., 8., -12.),
        offset: Vec3::new(0.17, -0.03, 0.09),
        ..ToolWrench::default()
    };
    let evaluate = |load| arm.inverse_dynamics_loaded(q, [0.; 6], [0.; 6], Vec3::ZERO, load);
    for (i, tau) in evaluate(load).unwrap().into_iter().enumerate() {
        let work = |angle| {
            let mut moved = q;
            moved[i] += angle;
            let tool = arm.kinematics().forward(moved).unwrap();
            load.force.dot(tool.transform_point(load.offset))
        };
        let h = 1e-5;
        assert!((tau + (work(h) - work(-h)) / (2. * h)).abs() < 1e-8);
    }
    let axis = arm
        .kinematics()
        .forward(q)
        .unwrap()
        .rotation
        .rotate(Vec3::Z);
    let pure = ToolWrench {
        moment: axis * 3.,
        ..ToolWrench::default()
    };
    assert!((evaluate(pure).unwrap()[5] + 3.).abs() < 1e-12);
    assert!(evaluate(ToolWrench {
        offset: Vec3::new(f64::NAN, 0., 0.),
        ..pure
    })
    .is_none());
}

#[test]
fn static_payload_and_point_mass_limit() {
    let arm = IndustrialArm::new(LENGTHS, rotated()).unwrap();
    let q = [0.3, -0.7, 0.9, -0.15, 0.45, -0.6];
    let g = Vec3::new(-0.5, 0.3, -9.8);
    let offset = Vec3::X * 0.125;
    let point = arm.clone().with_payload(3., offset, Vec3::ZERO).unwrap();
    let static_torque = point.sample(q, g).unwrap().compensation;
    let weight = ToolWrench {
        force: g * 3.,
        offset,
        ..ToolWrench::default()
    };
    let equivalent = arm
        .inverse_dynamics_loaded(q, [0.; 6], [0.; 6], g, weight)
        .unwrap();
    for (tau, expected) in static_torque.into_iter().zip(equivalent) {
        assert!((tau - expected).abs() < 1e-12);
    }
    let accel = [0., 0., 0., 0., 0., 4.];
    let tau = point
        .inverse_dynamics(q, [0.; 6], accel, Vec3::ZERO)
        .unwrap();
    assert!((tau[5] - 4. * (1. + 3. * 0.125_f64.powi(2))).abs() < 1e-12);
    for mass in [0., -1., f64::INFINITY] {
        assert!(arm.clone().with_payload(mass, offset, Vec3::ZERO).is_none());
    }
    assert!(arm
        .with_payload(3., offset, Vec3::new(1., 1., 3.))
        .is_none());
}
