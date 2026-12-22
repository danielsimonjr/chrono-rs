//! Replay of `ChGeneralizedEigenSolverKrylovSchur::Solve` and `ChGeneralizedEigenSolverLanczos::Solve`
//! on generic problems `A x = λ B x` (modal-generic.sh). The iterations differ from Chrono's (the
//! start vectors of Chrono come from `std::rand`), so converged quantities are compared with
//! tolerances from the convergence test of the solvers, `|r| <= tol |θ|` for an eigenvalue
//! `θ = 1 / (λ - σ)` of the operator:
//! - eigenvalue: `|Δλ| <= 100 tol |λ - σ| + 1e-12 |λ|` (the operator error `tol |θ|` maps to
//!   `tol |λ - σ|`; the factor 100 is the accuracy check of Chrono's `SolveEigenProblem`);
//! - eigenvector: the sine of the angle to Chrono's vector at most `1e4 tol` (the residual over the
//!   relative gap, which is above 1e-2 in all cases), and the residual `|A v - λ B v|` at most
//!   `100 tol (|A| + |λ| |B|) |v|` with Frobenius norms.
use chrono_rs::modal_eigen::{KrylovSchurSolver, LanczosSolver, ModalError, SparseMatrix, C64};

struct Case {
    id: usize,
    lanczos: bool,
    sort: bool,
    num_modes: usize,
    shift: C64,
    tolerance: f64,
    a: SparseMatrix,
    b: SparseMatrix,
    count: i64,
    values: Vec<C64>,
    vectors: Vec<Vec<C64>>,
}

fn parse(line: &str) -> Case {
    let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
    let mut at = 0;
    let mut next = || {
        at += 1;
        v[at - 1]
    };
    let id = next() as usize;
    let lanczos = next() == 1.;
    let sort = next() == 1.;
    let num_modes = next() as usize;
    let shift = C64::new(next(), next());
    let tolerance = next();
    let n = next() as usize;
    let mut matrix = || {
        let count = next() as usize;
        let entries: Vec<_> = (0..count)
            .map(|_| (next() as usize, next() as usize, next()))
            .collect();
        SparseMatrix::from_triplets(n, n, entries).unwrap()
    };
    let a = matrix();
    let b = matrix();
    let count = next() as i64;
    let k = count.max(0) as usize;
    let values = (0..k).map(|_| C64::new(next(), next())).collect();
    let vectors = (0..k)
        .map(|_| (0..n).map(|_| C64::new(next(), next())).collect())
        .collect();
    assert_eq!(at, v.len(), "case {id}");
    Case {
        id,
        lanczos,
        sort,
        num_modes,
        shift,
        tolerance,
        a,
        b,
        count,
        values,
        vectors,
    }
}

fn frobenius(a: &SparseMatrix) -> f64 {
    a.entries().map(|(_, _, v)| v * v).sum::<f64>().sqrt()
}

fn sine(a: &[C64], b: &[C64]) -> f64 {
    let dot = a
        .iter()
        .zip(b)
        .fold(C64::ZERO, |s, (x, y)| s + x.conj() * *y);
    let na: f64 = a.iter().map(|z| z.norm_sqr()).sum();
    let nb: f64 = b.iter().map(|z| z.norm_sqr()).sum();
    (1. - dot.norm_sqr() / (na * nb)).max(0.).sqrt()
}

fn solve(c: &Case) -> Result<chrono_rs::modal_eigen::ModalSolution, ModalError> {
    if c.lanczos {
        LanczosSolver {
            tolerance: c.tolerance,
            max_iterations: 500,
        }
        .solve(&c.a, &c.b, c.num_modes, c.shift.re, c.sort)
    } else {
        KrylovSchurSolver {
            tolerance: c.tolerance,
            max_iterations: 500,
        }
        .solve(&c.a, &c.b, c.num_modes, c.shift, c.sort)
    }
}

#[test]
fn generic_problems_match_chrono() {
    let cases: Vec<Case> = include_str!("modal-generic.csv")
        .lines()
        .map(parse)
        .collect();
    assert_eq!(cases.len(), 17);
    let (mut worst_value, mut worst_vector, mut worst_residual) = (0_f64, 0_f64, 0_f64);
    for c in &cases {
        let solution = solve(c);
        if c.count < 0 {
            assert!(solution.is_err(), "case {}", c.id);
            continue;
        }
        let s = solution.unwrap();
        assert_eq!(s.eigenvalues.len(), c.count as usize, "case {}", c.id);
        let (na, nb) = (frobenius(&c.a), frobenius(&c.b));
        for (k, (lambda, v)) in s.eigenvalues.iter().zip(&s.eigenvectors).enumerate() {
            // Unsorted results come in the order of each iteration: match by eigenvalue.
            let j = if c.sort {
                k
            } else {
                (0..c.values.len())
                    .min_by(|&x, &y| {
                        (c.values[x] - *lambda)
                            .abs()
                            .total_cmp(&(c.values[y] - *lambda).abs())
                    })
                    .unwrap()
            };
            let reference = c.values[j];
            let tol_value =
                100. * c.tolerance * (reference - c.shift).abs() + 1e-12 * reference.abs();
            let error = (*lambda - reference).abs();
            worst_value = worst_value.max(error / tol_value);
            assert!(
                error <= tol_value,
                "case {} mode {k}: {lambda:?} vs {reference:?}",
                c.id
            );
            let angle = sine(v, &c.vectors[j]);
            worst_vector = worst_vector.max(angle / (1e4 * c.tolerance));
            assert!(
                angle <= 1e4 * c.tolerance,
                "case {} mode {k}: sine {angle:e}",
                c.id
            );
            let av = c.a.multiply_complex(v);
            let bv = c.b.multiply_complex(v);
            let r: f64 = av
                .iter()
                .zip(&bv)
                .map(|(x, y)| (*x - *lambda * *y).norm_sqr())
                .sum::<f64>()
                .sqrt();
            let length: f64 = v.iter().map(|z| z.norm_sqr()).sum::<f64>().sqrt();
            let tol_residual = 100. * c.tolerance * (na + lambda.abs() * nb) * length;
            worst_residual = worst_residual.max(r / tol_residual);
            assert!(r <= tol_residual, "case {} mode {k}: residual {r:e}", c.id);
        }
        if c.sort {
            let magnitudes: Vec<f64> = s.eigenvalues.iter().map(|z| z.abs()).collect();
            assert!(magnitudes.windows(2).all(|w| w[0] <= w[1]), "case {}", c.id);
        }
        if c.lanczos {
            // Real eigenvectors, orthonormal in B.
            for (i, x) in s.eigenvectors.iter().enumerate() {
                assert!(x.iter().all(|z| z.im == 0.));
                let bx = c.b.multiply_complex(x);
                for (j, y) in s.eigenvectors.iter().enumerate() {
                    let d = y.iter().zip(&bx).fold(0., |a, (p, q)| a + p.re * q.re);
                    let expected = if i == j { 1. } else { 0. };
                    assert!((d - expected).abs() < 1e-8, "case {}", c.id);
                }
            }
        }
    }
    eprintln!(
        "worst fractions of the tolerance: eigenvalue {worst_value:.3e}, vector {worst_vector:.3e}, residual {worst_residual:.3e}"
    );
}

#[test]
fn invalid_problems_are_rejected() {
    let b = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.), (1, 1, 1.)]).unwrap();
    let a = SparseMatrix::from_triplets(2, 2, [(0, 0, 2.), (0, 1, -1.), (1, 0, -1.), (1, 1, 2.)])
        .unwrap();
    let ks = KrylovSchurSolver::default();
    let lz = LanczosSolver::default();
    // Eigenvalues 1 and 3: a shift on one of them cannot be factorized.
    assert_eq!(
        ks.solve(&a, &b, 1, C64::real(1.), true).unwrap_err(),
        ModalError::Factorization
    );
    assert_eq!(
        lz.solve(&a, &b, 1, 3., true).unwrap_err(),
        ModalError::Factorization
    );
    let wrong = SparseMatrix::from_triplets(3, 3, []).unwrap();
    assert_eq!(
        ks.solve(&a, &wrong, 1, C64::ZERO, true).unwrap_err(),
        ModalError::InvalidInput
    );
    assert_eq!(
        lz.solve(&wrong, &b, 1, 0., true).unwrap_err(),
        ModalError::InvalidInput
    );
    assert_eq!(
        ks.solve(&a, &b, 1, C64::new(f64::NAN, 0.), true)
            .unwrap_err(),
        ModalError::InvalidInput
    );
    let bad = KrylovSchurSolver {
        tolerance: 0.,
        max_iterations: 10,
    };
    assert!(bad.solve(&a, &b, 1, C64::ZERO, true).is_err());
    // A zero B has no finite eigenvalue: no modes, as in Chrono.
    let zero = SparseMatrix::from_triplets(2, 2, []).unwrap();
    assert!(ks
        .solve(&a, &zero, 2, C64::ZERO, true)
        .unwrap()
        .eigenvalues
        .is_empty());
    assert!(lz
        .solve(&a, &zero, 2, 0., true)
        .unwrap()
        .eigenvalues
        .is_empty());
    // The two eigenvalues, closest to the shift first when unsorted.
    let s = ks.solve(&a, &b, 2, C64::real(2.9), false).unwrap();
    assert!((s.eigenvalues[0].re - 3.).abs() < 1e-12 && (s.eigenvalues[1].re - 1.).abs() < 1e-12);
    let s = lz.solve(&a, &b, 2, 2.9, true).unwrap();
    assert!((s.eigenvalues[0].re - 1.).abs() < 1e-12 && (s.eigenvalues[1].re - 3.).abs() < 1e-12);
}
