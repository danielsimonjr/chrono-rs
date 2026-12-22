//! Active ChSystemNSC rows from system-residuals.sh BUILD OUT.
use chrono_rs::{
    math::Vec3,
    physics::{Body, Spring, System},
};

fn world(model: i32, motion: &[f64]) -> System {
    let mut sys = System::new(Vec3::new(0.125, -3.5, 0.75));
    for i in 0..3 {
        let k = f64::from(i);
        let mut body = Body::new(1.25 + k, Vec3::ZERO).unwrap();
        body.fixed = i == 1;
        body.inertia = Vec3::new(0.75 + k, 1.5 + k, 2.25 + k);
        body.use_gyro_torque = model & 1 != 0;
        body.add_accumulator().unwrap();
        body.add_accumulator().unwrap();
        sys.add_body(body);
    }
    sys.state_scatter_packed(motion, 0.).unwrap();
    if model & 2 != 0 {
        sys.add_link(Spring {
            a: 0,
            b: 2,
            local_a: Vec3::new(0.25, 0.125, 0.),
            local_b: Vec3::new(0., -0.125, 0.25),
            rest_length: 1.375,
            stiffness: 12.,
            damping: 2.,
        })
        .unwrap();
    }
    sys
}

fn near(got: &[f64], expected: &[f64]) {
    assert_eq!(got.len(), expected.len());
    for (a, b) in got.iter().zip(expected) {
        assert!((a - b).abs() < 2e-13, "{a} vs {b}");
    }
}

#[test]
fn force_external_mass_and_diagonal_in_velocity_order() {
    let mut rows = include_str!("system-residuals.csv")
        .lines()
        .map(|s| {
            s.split(',')
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        })
        .peekable();
    for model in 0..4 {
        let mut sys = world(model, &rows.peek().unwrap()[5..31]);
        for update in 0..3 {
            for id in 0..3 {
                let body = sys.body_mut(id).unwrap();
                if update == 1 {
                    assert!(body.accumulate_force(
                        0,
                        Vec3::new(2.5, -0.25, 0.75),
                        Vec3::new(0., 1., -0.25),
                        id == 0
                    ));
                    assert!(body.accumulate_torque(1, Vec3::new(1., -1.25, 0.5), id != 0));
                } else if update == 2 {
                    assert!(body.empty_accumulator(0));
                    assert!(body.accumulate_torque(1, Vec3::new(0.25, -0.5, 0.125), true));
                }
            }
            let before = sys.checkpoint().unwrap();
            for scale in [1., -0.375, 0., 2.5] {
                let row = rows.next().unwrap();
                assert_eq!(row.len(), 103);
                assert_eq!(row[..3], [f64::from(model), f64::from(update), scale]);
                let mut r = row[31..43].to_vec();
                sys.load_residual_f(&mut r, scale).unwrap();
                near(&r, &row[55..67]);
                r.copy_from_slice(&row[31..43]);
                sys.load_residual_f_applied(&mut r, scale).unwrap();
                near(&r, &row[67..79]);
                r.copy_from_slice(&row[31..43]);
                sys.load_residual_mv(&mut r, &row[43..55], scale).unwrap();
                near(&r, &row[79..91]);
                r.copy_from_slice(&row[31..43]);
                assert_eq!(
                    sys.load_lumped_mass_md(&mut r, row[3], scale).unwrap(),
                    row[4]
                );
                near(&r, &row[91..]);
            }
            assert_eq!(before, sys.checkpoint().unwrap());
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_rows_and_nonfinite_results_preserve_residuals() {
    let mut sys = System::default();
    sys.load_residual_f(&mut [], 1.).unwrap();
    sys.load_residual_mv(&mut [], &[], 1.).unwrap();
    assert_eq!(sys.load_lumped_mass_md(&mut [], 2., 1.).unwrap(), 2.);
    for mass in [1., 3.] {
        sys.add_body(Body::new(mass, Vec3::ZERO).unwrap());
    }
    sys.body_mut(1).unwrap().apply_force(2. * Vec3::Y);
    let mut r = [1.; 12];
    assert!(sys.load_residual_f(&mut r[..11], 1.).is_err());
    assert!(sys.load_residual_f(&mut r, f64::MAX).is_err());
    assert!(sys.load_residual_f_applied(&mut r, f64::MAX).is_err());
    assert!(sys.load_residual_mv(&mut r, &[1.; 11], 1.).is_err());
    assert!(sys.load_residual_mv(&mut r, &[f64::NAN; 12], 1.).is_err());
    assert!(sys.load_residual_mv(&mut r, &[1.; 12], f64::MAX).is_err());
    assert!(sys.load_lumped_mass_md(&mut r, 0., f64::MAX).is_err());
    assert!(sys.load_lumped_mass_md(&mut r, f64::NAN, 1.).is_err());
    assert_eq!(r, [1.; 12]);
    sys.load_residual_f_applied(&mut r, 1.).unwrap();
    assert_eq!(r[7], 3.);
    sys.load_residual_f(&mut r, 0.5).unwrap();
    assert_eq!(r[7], 4.);
}
