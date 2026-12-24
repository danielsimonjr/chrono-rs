//! Compare each scalar domain with src/tests/rust/core-quadrature.sh.
use chrono_rs::quadrature::{tetrahedron, triangle, GaussLegendre};

#[test]
fn chrono_integrals() {
    let rows = include_str!("core-quadrature.csv").lines();
    assert_eq!(rows.clone().count(), 46);
    let x = [-0.5, 1.5];
    let y = [1., 0.25];
    let z = [0.5, 2.];
    let f = |x: f64, y: f64| (x - 2. * y).exp() + x * y;
    let g = |x: f64, y: f64, z: f64| (2. * x + y - z).cos() + x * y * z;
    for row in rows {
        let mut values = row.split(',');
        let domain = values.next().unwrap();
        let order: usize = values.next().unwrap().parse().unwrap();
        let expected: f64 = values.next().unwrap().parse().unwrap();
        let rule = GaussLegendre::new(order).unwrap();
        let value = match domain {
            "1" => rule.integrate(x[0], x[1], |x| x.cos() + x * x * x),
            "2" => rule.integrate_2d(x, y, f),
            "3" => rule.integrate_3d(x, y, z, g),
            "4" => triangle(order, f),
            "5" => tetrahedron(order, g),
            _ => panic!("unexpected domain"),
        }
        .unwrap();
        // Chrono evaluates the high-order Legendre polynomials in monomial form.
        let tolerance = if order > 10 { 2e-11 } else { 1e-12 };
        assert!((value - expected).abs() < tolerance, "{row}: {value}");
    }
}

#[test]
fn polynomial_moments_and_limits() {
    for n in 1..=64 {
        let rule = GaussLegendre::new(n).unwrap();
        assert_eq!(rule.points().len(), n);
        let power = 2 * n as i32 - 1;
        let integral = rule.integrate(0., 1., |x| x.powi(power)).unwrap();
        assert!((integral - 1. / (power + 1) as f64).abs() < 1e-13);
    }
    for n in 1..=5 {
        let p = n as i32;
        let a = triangle(n, |x, _| x.powi(p)).unwrap();
        let v = tetrahedron(n, |x, _, _| x.powi(p)).unwrap();
        let d = ((n + 1) * (n + 2)) as f64;
        assert!((a - 1. / d).abs() < 1e-13);
        assert!((v - 1. / (d * (n + 3) as f64)).abs() < 1e-13);
    }
    for n in [0, 65] {
        assert!(GaussLegendre::new(n).is_none());
    }
    assert!(triangle(6, |_, _| 1.).is_none());
    assert!(tetrahedron(0, |_, _, _| 1.).is_none());
    let rule = GaussLegendre::new(4).unwrap();
    assert_eq!(rule.integrate(2., 2., |_| 1.), Some(0.));
    assert!(rule.integrate(0., f64::INFINITY, |_| 1.).is_none());
    assert!(rule.integrate(0., 1., |_| f64::NAN).is_none());
}

#[test]
fn print_tables_matches_cpp_stream_including_whitespace() {
    let reports: Vec<Vec<u8>> = include_str!("core-quadrature-report.csv")
        .lines()
        .map(|row| row.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(reports.len(), 3);
    for ((first, last), expected) in [(1, 10), (4, 7), (12, 16)].into_iter().zip(reports) {
        assert_eq!(
            GaussLegendre::print_tables(first, last).unwrap().as_bytes(),
            expected
        );
    }
    assert!(GaussLegendre::print_tables(0, 1).is_none());
    assert!(GaussLegendre::print_tables(3, 2).is_none());
    assert!(GaussLegendre::print_tables(1, 65).is_none());
}
