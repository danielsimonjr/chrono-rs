//! The rotational torque functors of ChForceFunctors against
//! src/tests/rust/utils-torque-functors.sh: torques to the bit and the
//! exportJSON text byte for byte, apart from the digits of numbers that
//! rapidjson's Grisu2 does not write in shortest form (functor 7), which
//! are compared by value.
use chrono_rs::{json::Value, torque_functors::TorqueFunctor};

const K: [(f64, f64); 4] = [(-0.5, -40.), (0., 0.), (0.2, 10.), (0.6, 50.)];
const C: [(f64, f64); 4] = [(-2., -30.), (-0.5, -5.), (0.5, 4.), (3., 20.)];

fn functors() -> Vec<TorqueFunctor> {
    let mut nk = TorqueFunctor::nonlinear_spring(&[], 1.5).unwrap();
    for (x, y) in K {
        nk.add_point_k(x, y).unwrap();
    }
    vec![
        TorqueFunctor::linear_spring(120., 2.5).unwrap(),
        nk,
        TorqueFunctor::linear_damper(8.5).unwrap(),
        TorqueFunctor::nonlinear_damper(&C).unwrap(),
        TorqueFunctor::linear_spring_damper(90., 4., -1.).unwrap(),
        TorqueFunctor::nonlinear_spring_damper(&K, &C, -0.75).unwrap(),
        TorqueFunctor::linear_spring_damper(1e17, 2e-6, -1.5e-7).unwrap(),
        TorqueFunctor::linear_spring_damper(
            1.25e22,
            123456789012345680000.0,
            3.0000000000000004e-5,
        )
        .unwrap(),
    ]
}

#[test]
fn constructors_give_the_six_classes() {
    let f = functors();
    assert!(matches!(f[0], TorqueFunctor::LinearSpring { .. }));
    assert!(matches!(f[1], TorqueFunctor::NonlinearSpring { .. }));
    assert!(matches!(f[2], TorqueFunctor::LinearDamper { .. }));
    assert!(matches!(f[3], TorqueFunctor::NonlinearDamper { .. }));
    assert!(matches!(f[4], TorqueFunctor::LinearSpringDamper { .. }));
    assert!(matches!(f[5], TorqueFunctor::NonlinearSpringDamper { .. }));
}

fn modify(f: &mut [TorqueFunctor]) {
    f[0].set_spring_coefficient(75.).unwrap();
    f[0].set_preload(-3.).unwrap();
    f[1].set_preload(0.5).unwrap();
    f[1].add_point_k(1.0, 90.).unwrap();
    f[2].set_damping_coefficient(2.).unwrap();
    f[3].add_point_c(5., 26.).unwrap();
    f[4].set_spring_coefficient(60.).unwrap();
    f[4].set_damping_coefficient(6.).unwrap();
    f[4].set_preload(2.).unwrap();
    f[5].set_preload(1.25).unwrap();
    f[5].add_point_k(-1., -100.).unwrap();
    f[5].add_point_c(0., 0.).unwrap();
}

#[test]
fn torques_match_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("utils-torque-functors.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut f = functors();
    let mut compared = 0;
    for step in 0..2 {
        if step == 1 {
            modify(&mut f);
        }
        for r in rows.iter().filter(|r| r[0] == step as f64) {
            let t = f[r[1] as usize].evaluate(0.25, r[2], r[3], r[4]);
            assert_eq!(t.to_bits(), r[5].to_bits(), "{r:?} gave {t}");
            compared += 1;
        }
    }
    assert_eq!(compared, 160);
    for r in rows.iter().filter(|r| r[0] == 2.) {
        let text: String = r[2..].iter().map(|&b| b as u8 as char).collect();
        let functor = &f[r[1] as usize];
        if r[1] == 7. {
            // rapidjson writes 1.2499999999999999e22 and 0.000030000000000000005
            // where the shortest digits are 1.25e22 and 0.000030000000000000004.
            assert_eq!(
                Value::parse(&functor.export_json()).unwrap(),
                Value::parse(&text).unwrap()
            );
            assert_ne!(functor.export_json(), text);
        } else {
            assert_eq!(functor.export_json(), text);
        }
        assert_eq!(
            Value::parse(&text).unwrap().get("type").unwrap().as_str(),
            Some(functor.type_name())
        );
    }
}

#[test]
fn rejected_input_keeps_state() {
    let mut f = functors();
    assert!(f[0].set_damping_coefficient(1.).is_none());
    assert!(f[0].add_point_k(1., 1.).is_none());
    assert!(f[0].set_spring_coefficient(f64::NAN).is_none());
    assert!(f[2].set_preload(1.).is_none());
    assert!(f[3].add_point_k(1., 1.).is_none());
    assert!(f[1].add_point_k(0.2, 99.).is_none());
    assert!(f[5].add_point_c(0.5, 99.).is_none());
    assert!(f[1].add_point_c(0., 0.).is_none());
    assert!(TorqueFunctor::nonlinear_damper(&[(1., 1.), (1., 2.)]).is_none());
    assert!(TorqueFunctor::linear_spring(f64::INFINITY, 0.).is_none());
    let fresh = functors();
    for (a, b) in f.iter().zip(&fresh) {
        assert_eq!(a.export_json(), b.export_json());
    }
    // An empty table gives zero, as ChFunctionInterp::GetVal.
    assert_eq!(
        TorqueFunctor::nonlinear_damper(&[])
            .unwrap()
            .evaluate(0., 0., 0., 3.),
        -0.
    );
}
