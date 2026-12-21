//! ChFunction defaults, overrides, live setup and stream precision.
use chrono_rs::function_analysis::{analyze, output_ascii, sample_up_to};
use chrono_rs::functions::{
    poly23, poly345, MotionCoefficients as Factors, Sample, ScalarFunction,
};
use chrono_rs::integral::Integral;
use chrono_rs::motion_profile::const_acc;

fn cubic(x: f64) -> f64 {
    ((x - 2.) * x + 1.) * x - 4.
}
struct Slope;
impl ScalarFunction for Slope {
    fn value(&self, x: f64) -> f64 {
        cubic(x)
    }
    fn first(&self, x: f64) -> f64 {
        (3. * x - 4.) * x + 1.
    }
}
struct Acceleration;
impl ScalarFunction for Acceleration {
    fn value(&self, x: f64) -> f64 {
        cubic(x)
    }
    fn second(&self, x: f64) -> f64 {
        6. * x - 4.
    }
}

#[test]
fn native_callback_and_integral_replay() {
    let traces = include_str!("core-function.csv")
        .lines()
        .map(|line| {
            let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
            assert_eq!(row.len(), 18);
            row
        })
        .collect::<Vec<_>>();
    assert_eq!(traces.len(), 54);
    let mut original = Integral::new(-0.5, 1., 9, 0.5, cubic).unwrap();
    let initial = original.clone();
    assert_eq!(initial.order(), 1);
    original.set_order(3);
    original
        .setup(-0.125, 0.625, 7, -1., |x| 3. - 0.25 * x)
        .unwrap();
    assert_eq!(
        (
            original.order(),
            original.start(),
            original.end(),
            original.sample_count(),
            original.offset()
        ),
        (3, -0.125, 0.625, 7, -1.)
    );
    let mut text = String::new();
    let mut peak: f64 = 0.;
    for id in 0..9 {
        let function: Option<&dyn ScalarFunction> = match id {
            0 => Some(&cubic),
            1 => Some(&Slope),
            2 => Some(&Acceleration),
            7 => Some(&initial),
            8 => Some(&original),
            _ => None,
        };
        let factors = match id {
            3 => Factors::POLY23,
            4 => Factors::POLY345,
            5 => Factors::const_acc(0.25, 0.75, 1.).unwrap(),
            6 => Factors::const_acc(0.375, 0.375, 1.25).unwrap(),
            _ => function.unwrap().coefficients(),
        };
        let sample = |x| -> Sample {
            match id {
                3 => poly23(x, 3., -0.25, 0.75),
                4 => poly345(x, -2., 1.),
                5 => const_acc(x, 2., 0.25, 0.75, 1.),
                6 => const_acc(x, -1.25, 0.375, 0.375, 1.25),
                _ => function.unwrap().sample(x),
            }
        };
        let table = sample_up_to(sample, -0.375, 0.75, 0.1875, 3).unwrap();
        assert_eq!(table.len(), 6);
        for (i, r) in table.iter().enumerate() {
            let expected = &traces[id * 6 + i];
            let order = i as i32 - 1;
            let (x, weight) = (r[0], function.map_or(1., |f| f.weight(r[0])));
            let y = function.map_or_else(
                || {
                    r[1 + if (1..=3).contains(&order) {
                        order as usize
                    } else {
                        0
                    }]
                },
                |f| f.derivative(x, order),
            );
            let stats = analyze(sample, -0.375, 0.75, 0.1875, order).unwrap();
            let actual = [
                id as f64,
                x,
                weight,
                factors.positive_acceleration,
                factors.negative_acceleration,
                factors.velocity,
                order as f64,
                y,
                stats.max,
                stats.min,
                stats.mean,
                stats.squared_mean,
                stats.integral,
                table.len() as f64,
                r[1],
                r[2],
                r[3],
                r[4],
            ];
            for (j, (got, want)) in actual.iter().zip(expected).enumerate() {
                let error = (got - want).abs();
                peak = peak.max(error);
                assert!(error < 1e-12, "case {id} row {i} col {j} {got} vs {want}");
            }
        }
        text.push_str(
            &output_ascii(
                |x| sample(x)[0],
                -0.45,
                0.933,
                12,
                if id % 2 == 0 { ',' } else { '\t' },
            )
            .unwrap(),
        );
    }
    for (start, end, n, separator) in [
        (-0., 0.00013, 9, '|'),
        (99999996., 100000004., 9, ','),
        (9.99999999e-5, 1.00000003e-4, 3, ':'),
        (-1.25e108, 1.25e108, 5, ' '),
    ] {
        text.push_str(&output_ascii(|x| x, start, end, n, separator).unwrap());
    }
    assert_eq!(text, include_str!("core-function.txt"));
    eprintln!("ChFunction maximum error: {peak:e}");
}

#[test]
fn explicit_derivatives_and_rollback() {
    struct User(f64);
    impl ScalarFunction for User {
        fn value(&self, _: f64) -> f64 {
            self.0
        }
        fn update(&mut self, x: f64) {
            self.0 = x;
        }
        fn weight(&self, x: f64) -> f64 {
            x + self.0
        }
        fn third(&self, _: f64) -> f64 {
            7.
        }
    }
    let mut user = User(1.);
    user.update(3.);
    assert_eq!(user.sample(0.), [3., 0., 0., 7.]);
    assert_eq!(user.weight(1.), 4.);
    assert_eq!(user.derivative(3., i32::MAX), 3.);
    assert!(user.derivative(f64::NAN, 0).is_nan());
    assert!(Factors::const_acc(0.5, 1., 1.).is_none());
    assert!(Factors::const_acc(0.75, 0.25, 1.).is_none());
    let mut integral = Integral::new(0., 1., 10, 0., cubic).unwrap();
    let saved = integral.clone();
    assert!(integral.setup(0., 1., 3, 4., |_| f64::MAX).is_none());
    assert!(integral.setup(0., 1., 1, 4., cubic).is_none());
    assert_eq!(integral, saved);
    for (a, b, n, c) in [
        (1., 1., 3, ','),
        (0., 1., 1, ','),
        (0., 1., 1_000_001, ','),
        (0., 1., 2, '\n'),
        (1e20, 1e20 + 16384., 10, ','),
    ] {
        assert!(output_ascii(|_| unreachable!(), a, b, n, c).is_none());
    }
    assert!(output_ascii(|_| f64::NAN, 0., 1., 3, ',').is_none());
}
