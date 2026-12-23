//! Replays field-materials.csv, the stress materials of
//! src/chrono/fea/multiphysics, through `chrono_rs::field::stress`.
//!
//! Tolerances, declared before the comparison. Every entry is compared
//! relative to the largest entry of its row (stress, C, D and the difference
//! tangent together), which carries the modulus scale (up to 2e7 Pa):
//! - moduli and the closed-form S, C and D: 1e-12;
//! - the forward-difference tangent of ChMaterial3DHyperelastic (the C of
//!   the Ogden law and the difference tangent of every hyperelastic law):
//!   column j gets 1e-12 plus [DIFFERENCE_ULPS] ε / h_j, with the step
//!   h_j = 1e-6 |C_j| (1e-6 below 1e-8) of the class on the engineering
//!   entry j of C = FᵀF. The column is 2 (S⁺ − S⁰) / h_j. The stress terms
//!   have the size of the row scale even where they cancel (the identity),
//!   and each evaluation of S may differ from the compiled one by 16 ulps
//!   of that scale (another eigenvector basis, other cofactor sums), so the
//!   numerator differs by at most 32 ε and the column by 64 ε / h_j. The
//!   measured value of |error| h_j / scale is at most 2 ε and is printed.
use chrono_rs::field::stress::{Elastic, Error, Modulus, Ogden, StressMaterial, Viscous};

const CLOSED: f64 = 1e-12;
const DIFFERENCE_ULPS: f64 = 64.;

// Bound of column j of a forward-difference tangent at C = FᵀF, relative
// to the row scale.
fn difference_bounds(f: &[[f64; 3]; 3]) -> [f64; 6] {
    let c = |i: usize, j: usize| (0..3).map(|k| f[k][i] * f[k][j]).sum::<f64>();
    let base = [
        c(0, 0),
        c(1, 1),
        c(2, 2),
        2. * c(1, 2),
        2. * c(0, 2),
        2. * c(0, 1),
    ];
    base.map(|v| {
        let h = if v.abs() > 1e-8 { 1e-6 * v.abs() } else { 1e-6 };
        CLOSED + DIFFERENCE_ULPS * f64::EPSILON / h
    })
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-materials.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn material(kind: usize, p: &[f64]) -> StressMaterial {
    let elastic = |e: f64, nu: f64| Elastic::new(e, nu, 1000.).unwrap();
    let visco = |v: f64, d: f64| Viscous::new(v, d).unwrap();
    match kind {
        1 => StressMaterial::StVenant(elastic(p[0], p[1])),
        2 => StressMaterial::NeoHookean(elastic(p[0], p[1])),
        3 => {
            let pairs: Vec<_> = (0..p[1] as usize)
                .map(|i| (p[2 + 2 * i], p[3 + 2 * i]))
                .collect();
            StressMaterial::Ogden(Ogden::new(&pairs, p[0]).unwrap())
        }
        4 => StressMaterial::ViscoLinear(visco(p[0], p[1])),
        5 => StressMaterial::ViscoNewton(visco(p[0], p[1])),
        6 => StressMaterial::parallel(
            StressMaterial::StVenant(elastic(p[0], p[1])),
            StressMaterial::ViscoLinear(visco(p[2], p[3])),
        )
        .unwrap(),
        7 => StressMaterial::parallel(
            StressMaterial::NeoHookean(elastic(p[0], p[1])),
            StressMaterial::ViscoNewton(visco(p[2], p[3])),
        )
        .unwrap(),
        8 => StressMaterial::parallel(
            StressMaterial::StVenant(elastic(p[0], p[1])),
            StressMaterial::Ogden(Ogden::equivalent_neo_hookean(p[2], p[3]).unwrap()),
        )
        .unwrap(),
        _ => panic!("material {kind}"),
    }
}

fn matrix(v: &[f64]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| v[3 * i + j]))
}

fn flat(m: &Modulus) -> Vec<f64> {
    m.iter().flatten().copied().collect()
}

fn close(actual: f64, expected: f64, scale: f64, tolerance: f64, what: &str) -> f64 {
    let error = (actual - expected).abs() / scale;
    assert!(
        error <= tolerance,
        "{what}: {actual} vs {expected} ({error:e})"
    );
    error
}

#[test]
fn moduli_match_the_compiled_classes() {
    let mut count = 0;
    for row in rows().iter().filter(|r| r[0] == 0.) {
        assert_eq!(row.len(), 13);
        let (young, nu, rho) = (row[2], row[3], row[4]);
        let mut e = Elastic::with_quirks(young, nu, rho, true).unwrap();
        assert_eq!(Elastic::new(young, nu, rho).unwrap().density(), rho);
        let values = [
            e.shear_modulus(),
            e.lame_first(),
            e.bulk_modulus(),
            e.p_wave_modulus(true),
            e.density(),
        ];
        for (a, b) in values.iter().zip(&row[5..10]) {
            close(*a, *b, b.abs().max(1.), CLOSED, "modulus");
        }
        // The documented P-wave modulus is λ + 2G; the compiled one is not.
        let documented = e.lame_first() + 2. * e.shear_modulus();
        close(
            e.p_wave_modulus(false),
            documented,
            documented,
            CLOSED,
            "P-wave",
        );
        if nu != 0. {
            assert!(
                (row[8] - documented).abs() > 1e-3 * documented,
                "compiled P-wave quirk at nu = {nu}"
            );
        }
        e.set_shear_modulus(0.45 * young).unwrap();
        close(e.poisson_ratio(), row[10], 1., CLOSED, "poisson from G");
        close(
            e.lame_first(),
            row[11],
            row[11].abs(),
            CLOSED,
            "lambda from G",
        );
        e.set_young_modulus(2. * young).unwrap();
        close(
            e.lame_first(),
            row[12],
            row[12].abs(),
            CLOSED,
            "lambda from E",
        );
        count += 1;
    }
    assert_eq!(count, 8);
    for row in rows().iter().filter(|r| r[0] == 1.) {
        let o = Ogden::equivalent_neo_hookean(row[1], row[2]).unwrap();
        let c: Vec<_> = o.coefficients().collect();
        let values = [c[0].0, c[1].0, c[0].1, c[1].1, o.kappa()];
        for (a, b) in values.iter().zip(&row[3..8]) {
            close(*a, *b, b.abs(), CLOSED, "Ogden");
        }
    }
}

#[test]
fn stress_and_tangents_match_the_compiled_classes() {
    let (mut compared, mut worst, mut worst_difference) = (0, 0f64, 0f64);
    let rows: Vec<_> = rows().into_iter().filter(|r| r[0] == 2.).collect();
    assert_eq!(rows.len(), 168);
    for row in &rows {
        assert_eq!(row.len(), 143);
        let m = material(row[1] as usize, &row[2..10]);
        let (f, l) = (matrix(&row[10..19]), matrix(&row[19..28]));
        assert_eq!(m.needs_velocity_gradient(), row[28] == 1.);
        let expected = &row[29..];
        let scale = expected
            .iter()
            .fold(f64::MIN_POSITIVE, |a, b| a.max(b.abs()));
        let s = m.stress(&f, Some(&l)).unwrap();
        let (c, d) = m.tangent(&f, Some(&l)).unwrap();
        let difference = match m.difference_tangent(&{
            let ft: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| f[j][i]));
            std::array::from_fn(|i| {
                std::array::from_fn(|j| (0..3).map(|k| ft[i][k] * f[k][j]).sum())
            })
        }) {
            Ok(n) => flat(&n),
            Err(Error::NotHyperelastic) => vec![0.; 36],
            Err(e) => panic!("{e:?}"),
        };
        // The Ogden law, alone (3) or in parallel (8), uses the difference tangent for C.
        let ogden = [3., 8.].contains(&row[1]);
        let bounds = difference_bounds(&f);
        let values: Vec<f64> = s.iter().copied().chain(flat(&c)).chain(flat(&d)).collect();
        for (i, (a, b)) in values.iter().zip(&expected[..78]).enumerate() {
            let tolerance = if ogden && (6..42).contains(&i) {
                bounds[(i - 6) % 6]
            } else {
                CLOSED
            };
            let error = close(
                *a,
                *b,
                scale,
                tolerance,
                &format!("material {} entry {i}", row[1]),
            );
            if tolerance == CLOSED {
                worst = worst.max(error);
            } else {
                worst_difference = worst_difference.max(error / tolerance);
            }
            compared += 1;
        }
        for (i, (a, b)) in difference.iter().zip(&expected[78..]).enumerate() {
            let error = close(
                *a,
                *b,
                scale,
                bounds[i % 6],
                &format!("difference tangent {}", row[1]),
            );
            worst_difference = worst_difference.max(error / bounds[i % 6]);
            compared += 1;
        }
        if !m.needs_velocity_gradient() {
            assert_eq!(m.stress(&f, None).unwrap(), s);
        } else {
            assert_eq!(m.stress(&f, None), Err(Error::MissingVelocityGradient));
        }
    }
    println!("field-materials: {compared} values, largest scaled error {worst:e}, difference tangent at {worst_difference:.3} of its bound");
}
