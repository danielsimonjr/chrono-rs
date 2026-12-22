//! ChBasisToolsBSpline knot generators and ChBasisToolsNurbs rational bases.
use chrono_rs::bspline::{uniform_knots, Basis};

// Knots are exact. Rational bases are closed-form quotients of the B-spline
// table: 1e-12 relative to max(1, |value|), as the second derivatives reach 50.
const TOL: f64 = 1e-12;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-basis-tools.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

const COUNTS: [usize; 4] = [5, 7, 2, 4];

#[test]
fn knot_vectors_match_chrono() {
    let rows = rows();
    for r in rows.iter().filter(|r| r[0] < 2.) {
        let count = COUNTS[r[1] as usize];
        let knots = uniform_knots(count, r[2] as usize, r[0] == 0., [r[3], r[4]]).unwrap();
        assert_eq!(knots, r[5..], "{r:?}");
    }
    // The unit clamped vector is the default of Basis::new.
    let basis = Basis::new(2, 5, None).unwrap();
    assert_eq!(basis.knots(), &rows[0][5..]);
}

#[test]
fn degree_zero_knots_are_the_squad_spacing() {
    // Squad takes one uniform knot per control, i / last, from uniform_knots.
    for last in 1..300_usize {
        let expected: Vec<f64> = (0..=last).map(|i| i as f64 / last as f64).collect();
        assert_eq!(uniform_knots(last, 0, false, [0., 1.]).unwrap(), expected);
    }
}

#[test]
fn rational_bases_match_chrono() {
    let curves = [
        (
            Basis::new(2, 4, Some(vec![0., 0., 0., 0.5, 2., 2., 2.])).unwrap(),
            vec![1., 0.5, 2., 1.],
        ),
        (
            Basis::new(3, 6, Some(vec![-2., -2., -2., -2., 1., 1., 4., 4., 4., 4.])).unwrap(),
            vec![1., 2., 0.5, 1., 3., 1.],
        ),
    ];
    let rows = rows();
    let samples: Vec<_> = rows.iter().filter(|r| r[0] == 2.).collect();
    assert_eq!(samples.len(), 14);
    for r in samples {
        let (basis, weights) = &curves[r[1] as usize];
        let width = basis.degree() + 1;
        // R alone, R with dR/du, then all three, as the three C++ overloads.
        let mut offset = 4;
        for derivatives in 0..3 {
            let (first, table) = basis.rational(r[2], weights, derivatives).unwrap();
            assert_eq!(first as f64, r[3]);
            for row in &table {
                for (a, b) in row.iter().zip(&r[offset..offset + width]) {
                    assert!(
                        (a - b).abs() <= TOL * b.abs().max(1.),
                        "{a} vs {b} in {r:?}"
                    );
                }
                offset += width;
            }
        }
        assert_eq!(offset, r.len());
    }
}

#[test]
fn rejects_invalid_input() {
    assert_eq!(uniform_knots(2, 2, true, [0., 1.]), None);
    assert_eq!(uniform_knots(3, 1, true, [1., 0.]), None);
    assert_eq!(uniform_knots(3, 1, false, [0., f64::INFINITY]), None);
    assert_eq!(uniform_knots(3, 1, false, [f64::NAN, 1.]), None);
    assert_eq!(uniform_knots(2, 1, true, [2., 2.]), Some(vec![2.; 4]));
    let basis = Basis::new(2, 4, None).unwrap();
    assert_eq!(basis.rational(0.5, &[1., 1., 1.], 0), None);
    assert_eq!(basis.rational(0.5, &[1., 0., 1., 1.], 0), None);
    assert_eq!(basis.rational(0.5, &[1., 1., 1., 1.], 3), None);
    assert_eq!(basis.rational(f64::NAN, &[1.; 4], 1), None);
    // Unit weights reproduce the polynomial basis.
    let (first, rows) = basis.rational(0.3, &[1.; 4], 2).unwrap();
    let (first_n, n) = basis.evaluate(0.3, 2).unwrap();
    assert_eq!(first, first_n);
    for (a, b) in rows.iter().flatten().zip(n.iter().flatten()) {
        assert!((a - b).abs() < 1e-14);
    }
}
