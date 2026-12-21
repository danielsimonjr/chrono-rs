//! Matrix integrands and public tables from src/tests/rust/core-quadrature-values.sh.
use chrono_rs::{
    math::Vec3,
    quadrature::{tetrahedron, tetrahedron_rule, triangle, triangle_rule, GaussLegendre},
};

fn row<const N: usize>(s: &str) -> [f64; N] {
    s.split(',')
        .map(|v| v.parse::<f64>().unwrap())
        .collect::<Vec<_>>()
        .try_into()
        .unwrap()
}

#[test]
fn table_order_and_normalized_weights() {
    let lines = GaussLegendre::tables(1, 10)
        .unwrap()
        .into_iter()
        .chain(GaussLegendre::tables(11, 20).unwrap())
        .collect::<Vec<_>>();
    let points = include_str!("core-quadrature-points.csv").lines();
    assert_eq!(points.clone().count(), 267);
    for s in points {
        let [domain, n, index, x, y, z, w] = row(s);
        let n = n as usize;
        let i = index as usize;
        match domain as usize {
            1 => {
                let [u, t] = lines[n - 1].points()[i];
                let tol = if n <= 10 {
                    1e-13
                } else if n <= 16 {
                    1e-11
                } else {
                    1e-9
                };
                assert!(
                    (x - u).abs() < tol && (w - t).abs() < tol,
                    "{s} vs {u}, {t}"
                );
            }
            4 => assert_eq!(triangle_rule(n).unwrap()[i], [x, y, w]),
            5 => assert_eq!(tetrahedron_rule(n).unwrap()[i], [x, y, z, w]),
            _ => panic!("{s}"),
        }
    }
}

#[test]
fn chrono_matrix_integrands() {
    let lines = include_str!("core-quadrature-values.csv").lines();
    assert_eq!(lines.clone().count(), 70);
    let x = [-0.75, 1.25];
    let y = [0.5, -1.];
    let z = [-0.25, 1.];
    for s in lines {
        let values = row::<9>(s);
        let n = values[1] as usize;
        let rule = GaussLegendre::new(n).unwrap();
        let mut calls = 0;
        let mut f = |x: f64, y: f64, z: f64| {
            let ordinal = (calls % 17) as f64 - 8.;
            calls += 1;
            [
                [1., x, y],
                [
                    z,
                    (-x * x - y * y - z * z).exp() + x * y * z,
                    ordinal * (x + 2. * y - z),
                ],
            ]
        };
        let result = match values[0] as usize {
            1 => rule.integrate(x[0], x[1], |x| f(x, 0., 0.)),
            2 => rule.integrate_2d(x, y, |x, y| f(x, y, 0.)),
            3 => rule.integrate_3d(x, y, z, f),
            4 => triangle(n, |x, y| f(x, y, 0.)),
            5 => tetrahedron(n, f),
            _ => panic!("{s}"),
        }
        .unwrap();
        assert_eq!(calls, values[2] as usize);
        // The monomial expansion in C++ progressively loses precision.
        let tol = if n <= 10 {
            1e-12
        } else if n <= 16 {
            1e-10
        } else {
            1e-8
        };
        for (a, b) in result.as_flattened().iter().zip(&values[3..]) {
            assert!((a - b).abs() < tol, "{s}: {a} vs {b}");
        }
    }
}

#[test]
fn high_order_tensor_moments_and_vector_callbacks() {
    // At high orders use exact polynomial moments. The C++ tables lose
    // even the constant moment, as shown by the generator diagnostics.
    for n in [24, 32, 48, 64] {
        let rule = GaussLegendre::new(n).unwrap();
        let k = (2 * n - 1) as i32;
        let result = rule
            .integrate_2d([0., 1.], [1., 0.], |x, y| {
                [[1., x.powi(k)], [y.powi(k), (x * y).powi(k)]]
            })
            .unwrap();
        let a = -1. / (k + 1) as f64;
        for (u, v) in result.as_flattened().iter().zip([-1., a, a, -a * a]) {
            assert!((u - v).abs() < 1e-13, "{n}: {u} vs {v}");
        }
    }
    let centroids = tetrahedron(3, Vec3::new).unwrap();
    assert!((centroids - Vec3::new(1., 1., 1.) / 24.).norm() < 1e-14);
    let rule = GaussLegendre::new(3).unwrap();
    let nested = rule
        .integrate(0., 1., |t| triangle(2, |x, y| [t, x, y]).unwrap())
        .unwrap();
    for (a, b) in nested.into_iter().zip([0.25, 1. / 6., 1. / 6.]) {
        assert!((a - b).abs() < 1e-14);
    }
    assert_eq!(rule.integrate(1., 1., |_| [1., 2.]), Some([0., 0.]));
}

#[test]
fn reject_invalid_rules_and_components() {
    for (a, b) in [(0, 1), (8, 7), (1, 65), (2, usize::MAX)] {
        assert!(GaussLegendre::tables(a, b).is_none());
    }
    assert!(triangle_rule(0).is_none());
    assert!(tetrahedron_rule(6).is_none());
    assert!(triangle(2, |_, _| [0.; 0]).is_none());
    assert!(triangle(3, |_, _| [[1., 2.], [3., f64::NAN]]).is_none());
    assert!(tetrahedron(4, |_, _, _| Vec3::new(f64::INFINITY, 0., 0.)).is_none());
    assert!(GaussLegendre::new(2)
        .unwrap()
        .integrate(-1., 1., |_| [f64::MAX])
        .is_none());
}
