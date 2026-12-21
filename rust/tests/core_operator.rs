//! Scalar-only C++ operands exercise nested ChFunctionBase differences.
use chrono_rs::function_operator::Operator;

#[test]
fn all_chrono_operator_samples() {
    let ops = [
        Operator::Add,
        Operator::Sub,
        Operator::Mul,
        Operator::Div,
        Operator::Pow,
        Operator::Max,
        Operator::Min,
        Operator::Modulo,
        Operator::Abs,
        Operator::Compose,
        Operator::Mirror { axis: 0.5 },
        Operator::Repeat {
            start: -0.25,
            width: 1.5,
            shift: 0.25,
        },
        Operator::Derivative,
    ];
    let first = |t: f64| t * t - 0.25;
    let second = |t: f64| 0.5 * t + 1.25;
    let rows = include_str!("core-operator.csv").lines();
    assert_eq!(rows.clone().count(), 104);
    for row in rows {
        let mut fields = row.split(',');
        let code: usize = fields.next().unwrap().parse().unwrap();
        let x: f64 = fields.next().unwrap().parse().unwrap();
        let rhs: Option<&dyn Fn(f64) -> f64> = match code {
            4 => Some(&|_| 2.),
            8 | 10..=12 => None,
            _ => Some(&second),
        };
        let expected: Vec<f64> = fields.map(|s| s.parse().unwrap()).collect();
        assert_eq!(expected.len(), 4);
        for (actual, reference) in ops[code].sample(x, &first, rhs).into_iter().zip(expected) {
            assert!(
                (actual - reference).abs() <= 1e-12 * reference.abs().max(1.),
                "{row}: {actual}"
            );
        }
    }
}

#[test]
fn analytic_slope_and_domains() {
    let ramp = |x| 3. * x + 1.;
    assert_eq!(
        Operator::Derivative.sample(1., &ramp, Some(&|_| 3.)),
        [3., 0., 0., 0.]
    );
    assert!(Operator::Div.value(1., &ramp, Some(&|_| 0.)).is_nan());
    assert!(Operator::Add.value(1., &ramp, None).is_nan());
    let invalid = Operator::Repeat {
        start: 0.,
        width: 0.,
        shift: 0.,
    };
    assert!(invalid.value(1., &ramp, None).is_nan());
    let repeated = Operator::Repeat {
        start: 1.,
        width: 2.,
        shift: 0.,
    };
    assert_eq!(repeated.value(-0.5, &ramp, None), 2.5);
    assert!((Operator::Mirror { axis: 2. }.sample(2., &ramp, None)[1] + 3.).abs() < 1e-8);
}
