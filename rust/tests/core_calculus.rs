// ChFunctionDerivative applied to an integral of another derivative.
use chrono_rs::{
    function_operator::Derivative,
    functions::{polynomial, ScalarFunction},
    integral::{Integral, LinkedIntegral},
};

#[derive(Clone, Copy)]
struct Poly([f64; 3]);

impl ScalarFunction for Poly {
    fn value(&self, x: f64) -> f64 {
        polynomial(x, &self.0)[0]
    }
    fn first(&self, x: f64) -> f64 {
        self.0[1] + 2. * self.0[2] * x
    }
}

#[test]
fn derivative_of_live_table() {
    let p = Poly([2., -0.75, 0.25]);
    let q = Poly([0., 0.5, -1.]);
    let i = LinkedIntegral::new(-0.5, 1., 9, 0.25, Derivative::new(p)).unwrap();
    let mut outer = Derivative::new(i);
    let clone = outer.clone();
    let mut lines = include_str!("core-calculus.csv").lines();
    let mut peak = 0.0_f64;
    for phase in 0..9 {
        let i = outer.operand_mut();
        match phase {
            0 | 8 => (),
            1 => {
                i.integrand_mut().set_order(-3);
                i.integrand_mut().set_operand(q);
                i.table_mut().set_order(0);
                i.table_mut().set_offset(-2.).unwrap();
                outer.set_order(8);
            }
            2 => i.table_mut().set_interval(-1., 0.75).unwrap(),
            3 | 7 => i.setup().unwrap(),
            4 => i.table_mut().set_sample_count(9).unwrap(),
            5 => {
                i.table_mut().set_sample_count(5).unwrap();
                i.setup().unwrap();
            }
            6 => {
                i.set_integrand(Derivative::new(p));
                i.table_mut().set_start(-0.75).unwrap();
                i.table_mut().set_end(0.625).unwrap();
            }
            _ => unreachable!(),
        }
        let current = if phase == 8 { &clone } else { &outer };
        let integral = current.operand();
        let t = integral.table();
        let d = integral.integrand();
        for _ in 0..11 {
            let line = lines.next().unwrap();
            let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert_eq!(r.len(), 21);
            assert_eq!(
                r[..8],
                [
                    f64::from(phase),
                    t.start(),
                    t.end(),
                    t.sample_count() as f64,
                    t.offset(),
                    f64::from(t.order()),
                    f64::from(d.order()),
                    f64::from(current.order())
                ]
            );
            let x = r[8];
            let actual = [d.sample(x), integral.sample(x), current.sample(x)];
            for (&value, &expected) in actual.iter().flatten().zip(&r[9..]) {
                let error = (value - expected).abs();
                peak = peak.max(error);
                assert!(error < 1e-12, "phase {phase} x={x}: {value} vs {expected}");
            }
        }
    }
    assert!(lines.next().is_none());
    println!("Peak linked calculus error {peak}");
}

#[test]
fn integral_settings_and_rollback() {
    let mut table = Integral::default();
    assert_eq!(
        (
            table.start(),
            table.end(),
            table.order(),
            table.sample_count()
        ),
        (0., 1., 1, 2000)
    );
    let saved = table.clone();
    for n in [0, 1, 1_000_001, usize::MAX] {
        assert!(table.set_sample_count(n).is_none());
    }
    for x in [f64::NAN, f64::NEG_INFINITY, f64::INFINITY] {
        assert!(table.set_offset(x).is_none());
        assert!(table.set_start(x).is_none());
        assert!(table.set_end(x).is_none());
    }
    assert!(table.set_start(1.).is_none());
    assert!(table.set_end(-1.).is_none());
    assert_eq!(table, saved);

    let mut linked = LinkedIntegral::new(-1., 1., 3, 2., (|x| 2. * x) as fn(f64) -> f64).unwrap();
    let expected = linked.table().clone();
    linked.set_integrand(|_| f64::NAN);
    assert!(linked.setup().is_none());
    assert_eq!(linked.table(), &expected);
    let derivative = Derivative::new(|x| 3. * x);
    assert!((derivative.value(0.25) - 3.).abs() < 1e-9);
    assert!(derivative.value(f64::NAN).is_nan());
}
