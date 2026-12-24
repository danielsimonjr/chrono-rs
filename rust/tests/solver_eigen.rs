//! Replays solver-eigen.sh: the shared part of the generalized eigenvalue solvers (ChGeneralizedEigenSolverBase), the operators
//! and counters of ChKrylovSchurEig, and the queries of ChModalProblem and ChRigidBodyModes.
//!
//! Closed forms (pencils, scaled matrices, residuals, products of the operators, shifts of a given frequency) are compared
//! within 1e-11 of the largest reference value of their group. Iterations use the tolerance 1e-10 and other start vectors than
//! C++, so converged quantities are compared: eigenvalues within 1e-8 (relative to the larger of 1 and their size) and the
//! span of the vectors of each group of equal eigenvalues within 1e-6.
use chrono_rs::modal_eigen::{
    dotc, norm, ConstrainedShiftInvertOperator, ConstrainedSystem, KrylovSchur, ModalError,
    ModalProblem, ModalSolution, ModeRequest, Operator, QuadraticShiftInvertOperator,
    RigidBodyModes, SparseMatrix, C64,
};
use chrono_rs::solver::{
    count_nonzeros_per_row, count_nonzeros_per_row_transposed, max_residual_damped,
    max_residual_undamped, permutation_order, place_matrix, sort_ritz_pairs, sort_ritz_pairs_by,
    EigenMethod, EigenPencil, EigenSolver, EigenTimer, ShiftInvertOperator,
};
use std::collections::BTreeMap;
use std::f64::consts::TAU;

const CLOSED: f64 = 1e-11;
const VALUES: f64 = 1e-8;
const VECTORS: f64 = 1e-6;

struct Row(std::vec::IntoIter<f64>);
impl Row {
    fn next(&mut self) -> f64 {
        self.0.next().unwrap()
    }
    fn index(&mut self) -> usize {
        self.next() as usize
    }
    fn flag(&mut self) -> bool {
        self.next() != 0.
    }
    fn reals(&mut self, n: usize) -> Vec<f64> {
        (0..n).map(|_| self.next()).collect()
    }
    fn complex(&mut self) -> C64 {
        C64::new(self.next(), self.next())
    }
    fn vector(&mut self, n: usize) -> Vec<C64> {
        (0..n).map(|_| self.complex()).collect()
    }
    fn matrix(&mut self, rows: usize, cols: usize) -> SparseMatrix {
        let n = self.index();
        let entries: Vec<_> = (0..n)
            .map(|_| (self.index(), self.index(), self.next()))
            .collect();
        SparseMatrix::from_triplets(rows, cols, entries).unwrap()
    }
    fn modes(&mut self) -> Option<ModalSolution> {
        let count = self.next();
        let n = count.max(0.) as usize;
        let eigenvalues = self.vector(n);
        let size = self.index();
        let eigenvectors = (0..n).map(|_| self.vector(size)).collect();
        (count >= 0.).then_some(ModalSolution {
            eigenvalues,
            eigenvectors,
        })
    }
    fn end(mut self) {
        assert!(self.0.next().is_none());
    }
}

fn rows(kind: f64) -> impl Iterator<Item = Row> {
    include_str!("solver-eigen.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(move |l| l[0] == kind)
        .map(|l| {
            let mut row = Row(l.into_iter());
            row.next();
            row
        })
}

/// M, R, K, Cq.
fn systems() -> BTreeMap<usize, [SparseMatrix; 4]> {
    rows(0.)
        .map(|mut l| {
            let (s, n, m) = (l.index(), l.index(), l.index());
            let system = [
                l.matrix(n, n),
                l.matrix(n, n),
                l.matrix(n, n),
                l.matrix(m, n),
            ];
            l.end();
            (s, system)
        })
        .collect()
}

fn close(got: &[f64], expected: &[f64], what: &str) {
    assert_eq!(got.len(), expected.len(), "{what}");
    let size = expected.iter().fold(1_f64, |m, v| m.max(v.abs()));
    for (a, b) in got.iter().zip(expected) {
        assert!((a - b).abs() <= CLOSED * size, "{what}: {a} and {b}");
    }
}

fn flat(x: &[C64]) -> Vec<f64> {
    x.iter().flat_map(|z| [z.re, z.im]).collect()
}

fn same_matrix(got: &SparseMatrix, expected: &SparseMatrix, what: &str) {
    assert_eq!(
        (got.rows(), got.cols()),
        (expected.rows(), expected.cols()),
        "{what}"
    );
    let places = |m: &SparseMatrix| m.entries().map(|(i, j, _)| (i, j)).collect::<Vec<_>>();
    assert_eq!(places(got), places(expected), "{what}");
    let values = |m: &SparseMatrix| m.entries().map(|e| e.2).collect::<Vec<_>>();
    close(&values(got), &values(expected), what);
}

fn trial(n: usize) -> Vec<C64> {
    (0..n)
        .map(|i| C64::new((0.7 * i as f64).cos(), (0.3 * i as f64).sin()))
        .collect()
}

/// Distance of `x` from the span of `vectors`, relative to `x`.
fn distance(x: &[C64], vectors: &[&Vec<C64>]) -> f64 {
    let mut basis: Vec<Vec<C64>> = vec![];
    let project = |basis: &[Vec<C64>], x: &mut [C64]| {
        for q in basis.iter().chain(basis) {
            let c = dotc(q, x);
            x.iter_mut().zip(q).for_each(|(r, q)| *r -= c * *q);
        }
    };
    for v in vectors {
        let mut v = v.to_vec();
        project(&basis, &mut v);
        let size = norm(&v);
        basis.push(v.iter().map(|z| *z / size).collect());
    }
    let mut rest = x.to_vec();
    project(&basis, &mut rest);
    norm(&rest) / norm(x)
}

#[derive(Default)]
struct Worst(usize, f64, f64);

/// `copies` is the multiplicity of each eigenvalue: a request that ends within a group returns an arbitrary vector of its space.
fn same_modes(
    got: &ModalSolution,
    expected: &ModalSolution,
    copies: usize,
    worst: &mut Worst,
    what: &str,
) {
    assert_eq!(got.eigenvalues.len(), expected.eigenvalues.len(), "{what}");
    let limit = |z: C64| VALUES * z.abs().max(1.);
    let mut free: Vec<usize> = (0..got.eigenvalues.len()).collect();
    for (&lambda, x) in expected.eigenvalues.iter().zip(&expected.eigenvectors) {
        let error = |i: usize| (got.eigenvalues[i] - lambda).abs();
        let k = (0..free.len())
            .min_by(|&a, &b| error(free[a]).total_cmp(&error(free[b])))
            .unwrap();
        let best = error(free.remove(k));
        assert!(best <= limit(lambda), "{what}: {lambda:?} by {best}");
        // The group of equal eigenvalues.
        let group: Vec<&Vec<C64>> = got
            .eigenvalues
            .iter()
            .zip(&got.eigenvectors)
            .filter(|(&l, _)| (l - lambda).abs() <= 10. * limit(lambda))
            .map(|p| p.1)
            .collect();
        assert_eq!(x.len(), group[0].len(), "{what}");
        let angle = if group.len() < copies {
            0.
        } else {
            distance(x, &group)
        };
        assert!(angle <= VECTORS, "{what}: vector of {lambda:?} by {angle}");
        *worst = Worst(worst.0 + 1, worst.1.max(best), worst.2.max(angle));
    }
}

fn solver(method: f64) -> EigenSolver {
    let mut s = EigenSolver::new([EigenMethod::KrylovSchur, EigenMethod::Lanczos][method as usize]);
    s.set_tolerance(1e-10).unwrap();
    s
}

#[test]
fn pencils_and_residuals_match_compiled_chrono() {
    let systems = systems();
    for kind in [1., 2.] {
        for mut l in rows(kind) {
            let s = l.index();
            let (scale, scaling) = (l.flag(), l.next());
            let [m, r, k, cq] = &systems[&s];
            let pencil = if kind == 1. {
                EigenPencil::undamped(m, k, cq, scale)
            } else {
                EigenPencil::damped(m, r, k, cq, scale)
            }
            .unwrap();
            close(&[pencil.scaling], &[scaling], "scaling");
            let n = pencil.a.rows();
            same_matrix(&pencil.a, &l.matrix(n, n), "A");
            same_matrix(&pencil.b, &l.matrix(n, n), "B");
            l.end();
        }
    }
    for mut l in rows(3.) {
        let [m, r, k, cq] = &systems[&l.index()];
        let expected = l.reals(3);
        let (n, c) = (m.rows(), cq.rows());
        let modes = |size: usize| ModalSolution {
            eigenvalues: (0..3)
                .map(|j| C64::new(-0.4 * (j + 1) as f64, 0.3 * j as f64))
                .collect(),
            eigenvectors: (0..3)
                .map(|j| {
                    (0..size)
                        .map(|i| {
                            C64::new(
                                (0.7 * i as f64 + j as f64).cos(),
                                (0.3 * (i * j) as f64).sin(),
                            )
                        })
                        .collect()
                })
                .collect(),
        };
        let pencil = EigenPencil::undamped(m, k, cq, true).unwrap();
        let got = [
            pencil.max_residual(&modes(n + c)).unwrap(),
            max_residual_undamped(m, k, cq, &modes(n + c)).unwrap(),
            max_residual_damped(m, r, k, cq, &modes(2 * n + c)).unwrap(),
        ];
        close(&got, &expected, "residuals");
        assert_eq!(
            pencil.max_residual(&modes(n)),
            Err(ModalError::InvalidInput)
        );
        assert_eq!(
            max_residual_undamped(m, k, cq, &modes(n)),
            Err(ModalError::InvalidInput)
        );
        assert_eq!(
            EigenPencil::undamped(m, cq, k, true),
            Err(ModalError::InvalidInput)
        );
    }
}

#[test]
fn solves_match_compiled_chrono() {
    let systems = systems();
    let mut worst = Worst::default();
    for mut l in rows(4.) {
        let (method, s) = (l.next(), l.index());
        let (scale, positions, count) = (l.flag(), l.flag(), l.index());
        let requests: Vec<ModeRequest> = (0..count)
            .map(|_| ModeRequest {
                count: l.index(),
                frequency: l.next() / TAU,
            })
            .collect();
        let expected = l.modes();
        let [m, _, k, cq] = &systems[&s];
        let what = format!("SolveUndampedGeneralized {method} {s}");
        let copies = 1 + usize::from(s == 11); // two equal chains
        let mut solver = solver(method);
        let got = solver.solve_undamped_generalized(m, k, cq, &requests, scale, positions);
        match expected {
            None => assert!(got.is_err(), "{what}"),
            Some(expected) => {
                let got = got.unwrap();
                same_modes(&got, &expected, copies, &mut worst, &what);
                if !positions {
                    assert!(max_residual_undamped(m, k, cq, &got).unwrap() < 1e-8);
                }
                assert!(
                    solver.time(EigenTimer::MatrixAssembly) > 0.
                        && solver.time(EigenTimer::PostProcessing) > 0.
                );
                // The solver that separates the rigid-body modes finds the same ones for one request. Of several, it returns only
                // the modes closest to each, and this one goes on to further modes in the place of repeated ones.
                if count == 1 {
                    let direct = solver
                        .solve_undamped(m, k, cq, &requests, scale, positions)
                        .unwrap();
                    same_modes(&direct, &expected, copies, &mut worst, &what);
                }
            }
        }
        l.end();
    }
    for mut l in rows(5.) {
        let (method, s, damped, uniquify, clip) =
            (l.next(), l.index(), l.flag(), l.flag(), l.index());
        let count = l.index();
        let requests: Vec<(usize, C64)> = (0..count).map(|_| (l.index(), l.complex())).collect();
        let expected = l.modes().unwrap();
        l.end();
        let [m, r, k, cq] = &systems[&s];
        let pencil = if damped {
            EigenPencil::damped(m, r, k, cq, false)
        } else {
            EigenPencil::undamped(m, k, cq, false)
        }
        .unwrap();
        let clip = (clip > 0).then_some(clip);
        let got = solver(method)
            .solve_eigen_problem(&pencil.a, &pencil.b, &requests, uniquify, clip)
            .unwrap();
        same_modes(
            &got,
            &expected,
            1 + usize::from(s == 11),
            &mut worst,
            &format!("SolveEigenProblem {method} {s} {damped} {uniquify}"),
        );
        if clip.is_none() {
            assert!(pencil.max_residual(&got).unwrap() < 1e-8);
        }
    }
    println!(
        "{} modes, eigenvalues within {:e}, vectors within {:e}",
        worst.0, worst.1, worst.2
    );
}

#[test]
fn operators_match_compiled_chrono() {
    let systems = systems();
    for mut l in rows(6.) {
        let s = l.index();
        let sigma = l.complex();
        let [m, r, k, cq] = &systems[&s];
        let (n, c) = (m.rows(), cq.rows());
        let mut check =
            |got: &[C64], what: &str| close(&flat(got), &flat(&l.vector(got.len())), what);
        let pencil = EigenPencil::undamped(m, k, cq, false).unwrap();
        let mut generic = ShiftInvertOperator::new(&pencil.a, &pencil.b, sigma).unwrap();
        check(
            &generic.apply(&trial(n + c)).unwrap(),
            "ShiftInvertOperator",
        );
        assert_eq!(generic.apply(&trial(n)), Err(ModalError::InvalidInput));
        let (u, lambda) = (trial(n), C64::new(-0.2, 0.1));
        let mut linear = ConstrainedShiftInvertOperator::new(m, k, cq, sigma).unwrap();
        check(&linear.apply(&u).unwrap(), "ConstrainedShiftInvertOperator");
        check(&linear.multipliers(lambda, &u).unwrap(), "multipliers");
        let mut quadratic = QuadraticShiftInvertOperator::new(m, r, k, cq, sigma, 1.5).unwrap();
        check(
            &quadratic.apply(&trial(2 * n)).unwrap(),
            "QuadraticShiftInvertOperator",
        );
        check(
            &quadratic.multipliers(lambda, &u).unwrap(),
            "quadratic multipliers",
        );
        let system = ConstrainedSystem::new(&[(sigma, m), (C64::real(2.), k)], cq).unwrap();
        let x = system.solve(&u).unwrap();
        check(&system.positions(&x), "positions");
        check(&system.multipliers(&x), "system multipliers");
        l.end();
    }
    let zero = SparseMatrix::from_triplets(2, 2, []).unwrap();
    let one = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.), (1, 1, 2.)]).unwrap();
    assert_eq!(
        ShiftInvertOperator::new(&one, &one, C64::real(1.)).err(),
        Some(ModalError::Factorization)
    );
    assert_eq!(
        ShiftInvertOperator::new(&one, &zero, C64::real(f64::NAN)).err(),
        Some(ModalError::InvalidInput)
    );
}

#[test]
fn krylov_schur_counters_match_compiled_chrono() {
    let systems = systems();
    for mut l in rows(7.) {
        let s = l.index();
        let sigma = l.complex();
        let (count, subspace, rigid, limit) = (l.index(), l.index(), l.flag(), l.index());
        let expected = l.reals(5);
        let values = l.vector(expected[1] as usize);
        l.end();
        let [m, _, k, cq] = &systems[&s];
        let mut op = ConstrainedShiftInvertOperator::new(m, k, cq, sigma).unwrap();
        let mut eig = KrylovSchur::default();
        eig.max_iterations = limit;
        eig.tolerance = 1e-8;
        if rigid {
            let found = RigidBodyModes::find_system(m, k, cq).unwrap();
            eig.invariant_subspace = found
                .modes()
                .iter()
                .map(|x| {
                    let size = x.iter().map(|v| v * v).sum::<f64>().sqrt();
                    x.iter().map(|v| C64::real(v / size)).collect()
                })
                .collect();
        }
        let got = eig
            .solve(&mut op, &trial(m.rows()), count, subspace)
            .unwrap();
        let what = format!("system {s} limit {limit}");
        let counts = [
            u8::from(got.converged) as f64,
            got.eigenvalues.len() as f64,
            eig.num_iterations() as f64,
            eig.num_missed() as f64,
        ];
        assert_eq!(counts, expected[..4], "{what}");
        // Without convergence the magnitude is an estimate that moves by 3 % for a change of 1e-15 in the start vector.
        let limit = if got.converged { 1e-6 } else { 0.05 };
        assert!(
            (eig.complete_magnitude() / expected[4] - 1.).abs() < limit,
            "{what}: {}",
            eig.complete_magnitude()
        );
        for (a, b) in got.eigenvalues.iter().zip(&values) {
            assert!((*a - *b).abs() <= 1e-7 * b.abs(), "{what}: {a:?} {b:?}");
        }
    }
}

#[test]
fn modal_problems_match_compiled_chrono() {
    let systems = systems();
    for mut l in rows(8.) {
        let s = l.index();
        let scale = l.flag();
        let [m, r, k, cq] = &systems[&s];
        let mut p = ModalProblem::new(m, k, cq, scale).unwrap();
        let (n, c) = (m.rows(), cq.rows());
        let sizes = [p.num_coordinates(), p.num_constraints(), p.num_masses()];
        assert_eq!(sizes, [l.index(), l.index(), l.index()]);
        close(&[p.frequency_limit()], &[l.next()], "frequency_limit");
        same_matrix(p.mass(), &l.matrix(n, n), "mass");
        same_matrix(p.stiffness(), &l.matrix(n, n), "stiffness");
        same_matrix(p.jacobian(), &l.matrix(c, n), "jacobian");
        same_matrix(&p.scale(r), &l.matrix(n, n), "scale");
        assert_eq!(p.is_factorized(0.3), l.flag());
        p.factorize(0.3).unwrap();
        assert_eq!(
            [p.is_factorized(0.3), p.is_factorized(0.4)],
            [l.flag(), l.flag()]
        );
        assert_eq!(p.shift(), l.next());
        p.clear_factorization();
        assert_eq!(p.is_factorized(0.3), l.flag());
        l.end();
    }
}

#[test]
fn rigid_body_shifts_match_compiled_chrono() {
    let systems = systems();
    for mut l in rows(9.) {
        let s = l.index();
        let [m, _, k, cq] = &systems[&s];
        let mut p = ModalProblem::new(m, k, cq, true).unwrap();
        let r = RigidBodyModes::find(&mut p).unwrap();
        assert_eq!(r.num_modes(), l.index(), "system {s}");
        // The frequencies are estimates of an iteration (1e-5 as in modal_rigid.rs), the rounding error is a measure of it.
        let first = l.next();
        assert!(
            (r.first_elastic_frequency() / first - 1.).abs() < 1e-5,
            "system {s}: {} {first}",
            r.first_elastic_frequency()
        );
        let rounding = l.next();
        assert!(r.rounding_error() < 10. * rounding && rounding < 10. * r.rounding_error());
        let count = l.index();
        l.reals(count);
        for _ in 0..3 {
            let (w2, distance, shift) = (l.next(), l.next(), l.next());
            // The distance is either a multiple of the rounding error or of w2.
            let got = r.shift_distance(w2);
            assert!(
                got < 10. * distance && distance < 10. * got,
                "system {s}: {got} {distance}"
            );
            assert!(
                (r.shift(w2) - shift).abs() <= 1e-5 * shift.max(1e-3),
                "system {s} {w2}: {} {shift}",
                r.shift(w2)
            );
        }
        let shift = l.next();
        assert!(
            (p.shift() / shift - 1.).abs() < 1e-5,
            "system {s}: {} {shift}",
            p.shift()
        );
        l.end();
    }
}

#[test]
fn settings_timers_and_text() {
    let expected: Vec<f64> = rows(10.).next().unwrap().0.collect();
    let mut s = EigenSolver::new(EigenMethod::KrylovSchur);
    assert_eq!(
        [
            s.tolerance(),
            s.max_iterations() as f64,
            u8::from(s.is_verbose()) as f64
        ],
        expected[..3]
    );
    assert!(
        s.set_tolerance(0.).is_err()
            && s.set_tolerance(f64::NAN).is_err()
            && s.set_max_iterations(0).is_err()
    );
    s.set_tolerance(1e-9).unwrap();
    s.set_max_iterations(77).unwrap();
    assert_eq!([s.tolerance(), s.max_iterations() as f64], expected[3..5]);
    let systems = systems();
    let [m, r, k, cq] = &systems[&1];
    let request = |count, w: f64| ModeRequest {
        count,
        frequency: w / TAU,
    };
    s.solve_undamped(m, k, cq, &[request(4, 0.3)], true, true)
        .unwrap();
    let times = [
        EigenTimer::MatrixAssembly,
        EigenTimer::Setup,
        EigenTimer::Solver,
        EigenTimer::PostProcessing,
    ];
    // C++ never starts the timer of the assembly.
    assert_eq!(
        times.map(|t| u8::from(s.time(t) > 0.) as f64),
        expected[5..]
    );
    assert!(s.log().is_empty());
    let two = [request(3, 0.5), request(3, 0.9)];
    for section in include_str!("solver-eigen.txt").split("@@ ").skip(1) {
        let (name, text) = section.split_once('\n').unwrap();
        let (method, system) = name.split_once(' ').unwrap();
        let system: usize = system.parse().unwrap();
        let [m, _, k, cq] = &systems[&system];
        let mut s = solver(method.parse().unwrap());
        s.set_verbose(true);
        let requests = if system == 1 {
            &two[..]
        } else {
            &[request(4, 0.3)][..]
        };
        s.solve_undamped(m, k, cq, requests, true, true).unwrap();
        assert_eq!(s.log(), text, "{name}");
        assert_eq!(
            s.rigid_body_modes().unwrap().modes.len(),
            usize::from(system == 3)
        );
    }
    for mut l in rows(11.) {
        let method = l.next();
        let values = l.vector(4);
        close(
            &solver(method).natural_frequencies(&values),
            &l.reals(4),
            "natural_frequencies",
        );
        l.end();
    }
    // Refused problems keep the solver.
    let mut lanczos = solver(1.);
    assert_eq!(
        lanczos.solve_quadratic(m, r, k, cq, &two, true, true).err(),
        Some(ModalError::InvalidInput)
    );
    let shift = [(2, C64::new(0., 1.))];
    assert_eq!(
        lanczos.solve_eigen_problem(k, m, &shift, true, None).err(),
        Some(ModalError::InvalidInput)
    );
    assert_eq!(
        lanczos
            .solve_eigen_problem(k, m, &[(2, C64::ZERO)], true, Some(0))
            .err(),
        Some(ModalError::InvalidInput)
    );
    // Unsorted modes come by distance from the shift.
    s.set_sort_ritz_pairs(false);
    let far = s
        .solve_eigen_problem(k, m, &[(3, C64::real(3.))], true, None)
        .unwrap();
    let distance: Vec<f64> = far
        .eigenvalues
        .iter()
        .map(|z| (*z - C64::real(3.)).abs())
        .collect();
    assert!(distance.is_sorted() && !far.eigenvalues.iter().map(|z| z.abs()).is_sorted());
    // The damped problem with its states.
    let damped = s.solve_quadratic(m, r, k, cq, &two, true, false).unwrap();
    assert!(max_residual_damped(m, r, k, cq, &damped).unwrap() < 1e-7);
}

#[test]
fn an_unsymmetric_matrix_is_reported_as_an_inaccurate_mode() {
    // The Lanczos method takes A as symmetric; the Rayleigh quotient shows that it is not.
    let n = 6;
    let a = (0..n).flat_map(|i| {
        let next = (i + 1 < n).then_some([(i, i + 1, 3.), (i + 1, i, -0.5)]);
        [(i, i, 1. + i as f64)]
            .into_iter()
            .chain(next.into_iter().flatten())
    });
    let a = SparseMatrix::from_triplets(n, n, a).unwrap();
    let b = SparseMatrix::from_triplets(n, n, (0..n).map(|i| (i, i, 1.))).unwrap();
    let got = solver(1.).solve_eigen_problem(&a, &b, &[(3, C64::real(0.2))], true, None);
    assert!(got.is_err());
}

#[test]
fn count_nonzeros_per_row_and_transposed_add_at_an_offset() {
    let q = SparseMatrix::from_triplets(2, 3, [(0, 0, 1.), (0, 2, 2.), (1, 1, 3.)]).unwrap();
    let mut counts = vec![1; 5];
    count_nonzeros_per_row(&q, &mut counts, 2).unwrap();
    assert_eq!(counts, [1, 1, 3, 2, 1]);
    count_nonzeros_per_row_transposed(&q, &mut counts, 1).unwrap();
    assert_eq!(counts, [1, 2, 4, 3, 1]);
    // Past the end of the counts: refused, counts unchanged.
    assert_eq!(
        count_nonzeros_per_row(&q, &mut counts, 4),
        Err(ModalError::InvalidInput)
    );
    assert_eq!(
        count_nonzeros_per_row_transposed(&q, &mut counts, 3),
        Err(ModalError::InvalidInput)
    );
    assert_eq!(
        count_nonzeros_per_row(&q, &mut counts, usize::MAX),
        Err(ModalError::InvalidInput)
    );
    assert_eq!(counts, [1, 2, 4, 3, 1]);
}

#[test]
fn place_matrix_overwrites_the_stored_entries_of_the_block() {
    let mut target =
        SparseMatrix::from_triplets(3, 3, [(0, 0, 5.), (2, 2, 7.), (1, 2, 9.)]).unwrap();
    let h = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.), (1, 1, 2.), (0, 1, -3.)]).unwrap();
    place_matrix(&mut target, &h, 1, 1, 2.).unwrap();
    let expected =
        SparseMatrix::from_triplets(3, 3, [(0, 0, 5.), (1, 1, 2.), (1, 2, -6.), (2, 2, 4.)])
            .unwrap();
    assert_eq!(target, expected);
    // An entry outside the target or a scale that is not finite: refused, target unchanged.
    assert_eq!(
        place_matrix(&mut target, &h, 2, 1, 1.),
        Err(ModalError::InvalidInput)
    );
    assert_eq!(
        place_matrix(&mut target, &h, 0, usize::MAX, 1.),
        Err(ModalError::InvalidInput)
    );
    assert_eq!(
        place_matrix(&mut target, &h, 0, 0, f64::NAN),
        Err(ModalError::InvalidInput)
    );
    assert_eq!(target, expected);
    // A block whose empty last row falls outside the target is accepted, as in C++.
    let corner = SparseMatrix::from_triplets(2, 1, [(0, 0, 8.)]).unwrap();
    place_matrix(&mut target, &corner, 2, 0, 1.).unwrap();
    assert_eq!(target.get(2, 0), 8.);
}

#[test]
fn permutation_order_sorts_indices_and_sort_ritz_pairs_uses_it() {
    let keys = [3., 1., 2., 1.];
    assert_eq!(permutation_order(4, |a, b| keys[a] < keys[b]), [1, 3, 2, 0]);
    assert_eq!(permutation_order(0, |_, _| true), Vec::<usize>::new());
    let mut modes = ModalSolution {
        eigenvalues: vec![C64::new(0., 3.), C64::new(-1., 0.), C64::new(2., 0.)],
        eigenvectors: vec![
            vec![C64::new(3., 0.)],
            vec![C64::new(1., 0.)],
            vec![C64::new(2., 0.)],
        ],
    };
    sort_ritz_pairs(&mut modes);
    assert_eq!(
        modes.eigenvalues,
        [C64::new(-1., 0.), C64::new(2., 0.), C64::new(0., 3.)]
    );
    assert_eq!(
        modes.eigenvectors,
        [
            vec![C64::new(1., 0.)],
            vec![C64::new(2., 0.)],
            vec![C64::new(3., 0.)]
        ]
    );
    // A custom ordering: decreasing real part.
    sort_ritz_pairs_by(&mut modes, |v, a, b| v[a].re > v[b].re).unwrap();
    assert_eq!(
        modes.eigenvalues,
        [C64::new(2., 0.), C64::new(0., 3.), C64::new(-1., 0.)]
    );
    assert_eq!(
        modes.eigenvectors,
        [
            vec![C64::new(2., 0.)],
            vec![C64::new(3., 0.)],
            vec![C64::new(1., 0.)]
        ]
    );
    modes.eigenvectors.pop();
    let before = modes.clone();
    assert_eq!(
        sort_ritz_pairs_by(&mut modes, |_, _, _| true),
        Err(ModalError::InvalidInput)
    );
    assert_eq!(modes.eigenvalues, before.eigenvalues);
    assert_eq!(modes.eigenvectors, before.eigenvectors);
}
