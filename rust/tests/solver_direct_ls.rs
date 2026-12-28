//! Replays solver-direct-ls.sh: the direct solvers of ChDirectSolverLS and ChDirectSolverLScomplex, the queries of
//! ChSolver and the debugging checks of ChIterativeSolver.
use chrono_rs::descriptor::{ConstraintFlags, DescriptorRow, KrmBlock, SystemDescriptor};
use chrono_rs::linear::LinearError;
use chrono_rs::solver::{
    check_solution, write_matrices, ComplexDirectLs, ComputationInfo, DirectKind, DirectLs,
    DirectTimer, MatrixSymmetry, SolverType, MAX_SINGULAR_QR,
};
use chrono_rs::sparsity::SparseMatrix;
use chrono_rs::variables::Variables;
use std::collections::BTreeMap;

const REFERENCE: &str = include_str!("solver-direct-ls.csv");
const TEXT: &str = include_str!("solver-direct-ls.txt");
const ARCHIVES: [&str; 2] = [
    include_str!("solver-direct-ls-0.json"),
    include_str!("solver-direct-ls-1.json"),
];
/// Relative to the larger of 1 and the reference.
const TOLERANCE: f64 = 1e-12;

fn lines(kind: f64) -> impl Iterator<Item = Vec<f64>> {
    REFERENCE
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(move |l| l[0] == kind)
}

fn sections() -> BTreeMap<&'static str, &'static str> {
    TEXT.split("@@ ")
        .skip(1)
        .map(|s| s.split_once('\n').unwrap())
        .collect()
}

/// The text without the timer lines and the residual values.
fn stable(log: &str) -> String {
    log.lines()
        .filter(|l| !l.contains("timer"))
        .map(|l| match l.find("|residual| = ") {
            Some(k) => format!("{}\n", &l[..k + 13]),
            None => format!("{l}\n"),
        })
        .collect()
}

fn wave(i: usize, s: usize) -> f64 {
    ((7 * i + 3 * s) % 11) as f64 / 8. - 5. / 8.
}

fn problem(p: usize) -> SystemDescriptor {
    let variables: Vec<Variables> = (0..3)
        .map(|i| {
            let mut v = Variables::diagonal(3).unwrap();
            let mass: Vec<f64> = (0..3).map(|j| 1. + i as f64 + 0.5 * j as f64).collect();
            let force: Vec<f64> = (0..3).map(|j| wave(j, i + 2)).collect();
            v.set_mass(&mass).unwrap();
            v.set_force(&force).unwrap();
            v
        })
        .collect();
    let on: Vec<usize> = (0..if p == 4 { 3 } else { 2 }).collect();
    let n = 3 * on.len();
    let matrix = (0..n * n)
        .map(|k| match (k / n, k % n) {
            (r, c) if r == c => 2. + 0.1 * r as f64,
            (r, c) => 0.1 * wave(r + c, 1) + if c > r { 0.05 } else { 0. },
        })
        .collect();
    let block = KrmBlock {
        variables: on,
        matrix,
        has_kr: true,
    };
    let rows = (0..if p == 1 { 5 } else { 4 })
        .map(|r| {
            let (copy, clear) = (r == 3 && (p == 2 || p == 3), r == 3 && p == 5);
            let s = if copy { 2 } else { r };
            let side = |shift: usize| {
                (0..3)
                    .map(|j| if clear { 0. } else { wave(j, s + shift) })
                    .collect()
            };
            let mut flags = ConstraintFlags::valid();
            assert!(flags.set_compliance(if r == 1 { 1e-3 } else { 0. }));
            DescriptorRow {
                variables: [s % 3, (s + 1) % 3],
                jacobian: [side(0), side(5)],
                bias: match (clear, copy && p == 3) {
                    (true, _) => 0.,
                    (_, true) => 0.1 * wave(s, 3) + 0.2,
                    _ => 0.1 * wave(s, 3),
                },
                lambda: 0.,
                flags,
            }
        })
        .collect();
    SystemDescriptor::new(variables, vec![block], rows).unwrap()
}

#[derive(Default)]
struct Worst(usize, f64);
impl Worst {
    fn close(&mut self, got: &[f64], expected: &[f64], what: &str) {
        assert_eq!(got.len(), expected.len(), "{what}");
        for (a, b) in got.iter().zip(expected) {
            let error = (a - b).abs() / b.abs().max(1.);
            assert!(error <= TOLERANCE, "{what}: {a} and {b}");
            self.0 += 1;
            self.1 = self.1.max(error);
        }
    }
}

fn product(a: &SparseMatrix, x: &[f64]) -> Vec<f64> {
    let mut y = vec![0.; a.rows()];
    for (i, j, v, _) in a.entries() {
        y[i] += v * x[j];
    }
    y
}

// Kind, lock, learner, permutation, conditioning factor, sparsity estimate.
const SEQUENCES: [(DirectKind, bool, bool, bool, f64, f64); 6] = [
    (DirectKind::SparseLu, false, true, false, 1., 0.9),
    (DirectKind::SparseLu, true, true, false, 1., 0.9),
    (DirectKind::SparseLu, false, false, true, 0.5, 0.75),
    (DirectKind::SparseLu, true, false, false, 1., 0.5),
    (DirectKind::SparseQr, false, true, false, 1., 0.9),
    (DirectKind::SparseQr, true, false, false, 0.25, 0.),
];

#[test]
fn setups_and_solves_match_compiled_chrono() {
    let text = sections();
    let mut worst = Worst::default();
    for (s, (kind, lock, learner, perm, factor, sparsity)) in SEQUENCES.into_iter().enumerate() {
        let mut solver = DirectLs::new(kind);
        solver.lock_sparsity_pattern(lock);
        solver.use_sparsity_pattern_learner(learner);
        solver.use_permutation_vector(perm);
        solver.set_conditioning_factor(factor).unwrap();
        solver.set_sparsity_estimate(sparsity).unwrap();
        solver.set_verbose(true);
        for line in lines(1.).filter(|l| l[1] == s as f64) {
            let (step, p) = (line[2] as usize, line[3] as usize);
            let what = format!("sequence {s} step {step}");
            if step == 6 {
                solver.force_sparsity_pattern_update();
            }
            let mut system = problem(p);
            let result = solver.setup(&system, line[4] != 0.);
            let mut log = solver.log().to_owned();
            assert_eq!(result.is_ok(), line[5] != 0., "{what}: {result:?}");
            assert_eq!(solver.setup_calls(), line[6] as u32, "{what}");
            let matrix = solver.matrix().unwrap();
            assert_eq!(
                [matrix.rows(), matrix.entries().len()],
                [line[8] as usize, line[9] as usize],
                "{what}"
            );
            if let Ok(report) = result {
                assert_eq!(
                    [report.size, report.nonzeros],
                    [line[10] as usize, line[11] as usize]
                );
                let expected = if sparsity > 0. { 1. - sparsity } else { 0.1 };
                if let Some(width) = report.reserved {
                    assert_eq!(width, (report.size as f64 * expected) as usize);
                }
                solver.solve(&mut system).unwrap();
                log += solver.log();
                let n = report.size;
                let states = [system.state(), system.multipliers()].concat();
                assert_eq!(solver.is_rank_deficient(), matches!(p, 2 | 3 | 5), "{what}");
                let image = product(solver.matrix().unwrap(), solver.solution());
                worst.close(&image, &line[13 + n..13 + 2 * n], &what);
                if solver.is_rank_deficient() {
                    // The velocities are unique, the multipliers of the dependent rows are not.
                    worst.close(&states[..9], &line[13 + 2 * n..22 + 2 * n], &what);
                } else {
                    worst.close(solver.solution(), &line[13..13 + n], &what);
                    worst.close(&states, &line[13 + 2 * n..], &what);
                }
            } else {
                assert_eq!(solver.computation_info(), ComputationInfo::NumericalIssue);
                let before = system.unknowns();
                assert_eq!(solver.solve(&mut system), Err(LinearError::InvalidInput));
                assert_eq!(system.unknowns(), before);
            }
            assert_eq!(solver.solve_calls(), line[7] as u32, "{what}");
            assert_eq!(
                stable(&log),
                text[format!("log {s} {step}").as_str()],
                "{what}"
            );
        }
        let timers = [
            DirectTimer::SetupAssembly,
            DirectTimer::SetupSolverCall,
            DirectTimer::SolveAssembly,
            DirectTimer::SolveSolverCall,
        ];
        assert!(timers.iter().all(|&t| solver.time(t) > 0.));
        solver.reset_timers();
        assert!(timers.iter().all(|&t| solver.time(t) == 0.));
    }
    println!("{} values, largest relative error {:e}", worst.0, worst.1);
}

#[test]
fn current_matrix_matches_compiled_chrono() {
    let text = sections();
    let mut worst = Worst::default();
    for kind in [DirectKind::SparseLu, DirectKind::SparseQr] {
        let mut solver = DirectLs::new(kind);
        solver.set_verbose(true);
        solver.compiled_quirks = true;
        assert_eq!(solver.setup_current(true), Err(LinearError::InvalidInput));
        assert_eq!(solver.setup_calls(), 0);
        solver.set_matrix(problem(0).matrix(1.).unwrap()).unwrap();
        let rhs: Vec<f64> = (1..14).map(|i| 0.1 * i as f64).collect();
        solver.set_rhs(&rhs).unwrap();
        for (call, line) in lines(2.).filter(|l| l[1] == kind as u32 as f64).enumerate() {
            let report = solver.setup_current(line[2] != 0.).unwrap();
            assert_eq!(report.analyzed, call != 1);
            let mut log = solver.log().to_owned();
            solver.solve_current().unwrap();
            log += solver.log();
            assert_eq!(
                [solver.setup_calls(), solver.solve_calls()],
                [line[4] as u32, line[5] as u32]
            );
            assert_eq!(
                [report.size, report.nonzeros],
                [line[6] as usize, line[7] as usize]
            );
            worst.close(solver.solution(), &line[8..], "current");
            assert_eq!(
                stable(&log),
                text[format!("current {} {call}", kind as u32).as_str()]
            );
            assert_eq!(solver.rhs(), rhs);
        }
        // The size of the matrix without the quirk.
        solver.compiled_quirks = false;
        solver.setup_current(false).unwrap();
        assert_eq!(solver.log(), "  Solver setup [3] n = 13  nnz = 91\n");
        assert_eq!(solver.error_message(), "computation was successful");
    }
    println!("{} values, largest relative error {:e}", worst.0, worst.1);
}

#[test]
fn a_new_pattern_with_the_same_number_of_entries_is_analyzed() {
    let matrix = |entries: &[(usize, usize, f64)]| {
        let mut m = SparseMatrix::new(3, 3, false).unwrap();
        entries
            .iter()
            .for_each(|&(i, j, v)| m.set_element(i, j, v, 0., true).unwrap());
        m
    };
    let mut solver = DirectLs::new(DirectKind::SparseLu);
    solver.set_rhs(&[2., 3., 4.]).unwrap();
    solver
        .set_matrix(matrix(&[(0, 0, 2.), (1, 1, 1.), (2, 2, 4.), (0, 1, 1.)]))
        .unwrap();
    solver.setup_current(true).unwrap();
    solver.solve_current().unwrap();
    assert_eq!(solver.solution(), [-0.5, 3., 1.]);
    solver
        .set_matrix(matrix(&[(0, 2, 2.), (1, 1, 1.), (2, 0, 4.), (0, 1, 1.)]))
        .unwrap();
    solver.setup_current(false).unwrap();
    solver.solve_current().unwrap();
    assert_eq!(solver.solution(), [1., 3., -0.5]);
}

#[test]
fn sparse_lu_empty_system_and_transitions() {
    let mut solver = DirectLs::new(DirectKind::SparseLu);
    solver.enable_write(true, "0", "out");
    let mut descriptor = SystemDescriptor::default();
    let report = solver.setup(&descriptor, false).unwrap();
    assert_eq!((report.size, report.nonzeros), (0, 0));
    solver.solve(&mut descriptor).unwrap();
    assert!(solver.solution().is_empty());
    assert_eq!(solver.residual_norm(), Some(0.));
    assert_eq!(solver.files().len(), 4);
    assert!(solver.files().values().all(String::is_empty));

    for coefficient in [2., 0., 3.] {
        let (matrix, rhs, expected) = if coefficient == 0. {
            (SparseMatrix::default(), vec![], vec![])
        } else {
            let mut matrix = SparseMatrix::new(1, 1, false).unwrap();
            matrix.set_element(0, 0, coefficient, 0., true).unwrap();
            (matrix, vec![6.], vec![6. / coefficient])
        };
        solver.set_matrix(matrix).unwrap();
        solver.set_rhs(&rhs).unwrap();
        let report = solver.setup_current(false).unwrap();
        assert!(report.analyzed);
        assert_eq!(report.size, expected.len());
        solver.solve_current().unwrap();
        assert_eq!(solver.solution(), expected);
        if coefficient == 0. {
            solver.set_rhs(&[1.]).unwrap();
            assert_eq!(solver.solve_current(), Err(LinearError::InvalidInput));
        }
    }
    assert_eq!((solver.setup_calls(), solver.solve_calls()), (4, 4));
    let mut qr = DirectLs::new(DirectKind::SparseQr);
    assert!(qr.set_matrix(SparseMatrix::default()).is_err());
}

#[test]
fn settings_and_refused_inputs() {
    let mut solver = DirectLs::new(DirectKind::SparseLu);
    assert!(!solver.is_sparsity_pattern_locked() && solver.uses_sparsity_pattern_learner());
    assert_eq!(solver.sparsity_estimate(), 0.9);
    for bad in [-0.1, 1.1, f64::NAN] {
        assert!(solver.set_sparsity_estimate(bad).is_err());
    }
    assert_eq!(solver.sparsity_estimate(), 0.9);
    assert!(
        solver.set_conditioning_factor(0.).is_err()
            && solver.set_conditioning_factor(f64::INFINITY).is_err()
    );
    assert_eq!(solver.conditioning_factor(), 1.);
    solver.set_matrix_symmetry_type(MatrixSymmetry::SymmetricIndef);
    assert_eq!(
        solver.matrix_symmetry_type(),
        MatrixSymmetry::SymmetricIndef
    );
    solver.leverage_rhs_sparsity(true);
    assert!(solver.leverages_rhs_sparsity());
    assert!(solver.enable_null_pivot_detection(true, -1.).is_err());
    assert_eq!(solver.null_pivot_detection(), None);
    // The zero row of problem 5 is unknown 12 with the multiplier of row 3.
    solver.enable_null_pivot_detection(true, 1e-12).unwrap();
    assert_eq!(
        solver.setup(&problem(5), true),
        Err(LinearError::RankDeficient)
    );
    assert_eq!(solver.null_pivots(), [12]);
    assert_eq!(solver.matrix().unwrap().rows(), 13);
    solver.enable_null_pivot_detection(false, 0.).unwrap();
    assert!(solver.setup(&problem(5), true).is_err());
    assert!(solver.null_pivots().is_empty());
    // SparseQR still rejects an empty system. Both solvers require real, square matrices.
    assert_eq!(
        DirectLs::new(DirectKind::SparseQr).setup(&SystemDescriptor::default(), true),
        Err(LinearError::InvalidInput)
    );
    assert!(solver
        .set_matrix(SparseMatrix::new(2, 2, true).unwrap())
        .is_err());
    assert!(solver
        .set_matrix(SparseMatrix::new(2, 3, false).unwrap())
        .is_err());
    assert!(solver.set_rhs(&[f64::NAN]).is_err());
    solver.setup(&problem(0), true).unwrap();
    let mut other = problem(1);
    assert_eq!(solver.solve(&mut other), Err(LinearError::InvalidInput));
    assert_eq!(other.unknowns(), problem(1).unknowns());
    assert_eq!(solver.solve_calls(), 0);
    solver.set_rhs(&[1.]).unwrap();
    assert!(solver.solve_current().is_err());
    // A factorization that needs more entries than allowed.
    assert!(solver.set_max_entries(0).is_err());
    solver.set_max_entries(20).unwrap();
    assert_eq!(
        solver.setup(&problem(0), true),
        Err(LinearError::StorageLimit)
    );
}

#[test]
fn solver_types_match_compiled_chrono() {
    let text = sections();
    let names: Vec<&str> = SolverType::ALL.iter().map(|t| t.as_str()).collect();
    assert_eq!(names, text["types"].lines().collect::<Vec<_>>());
    assert_eq!(names.len(), lines(6.).next().unwrap()[1] as usize);
    for line in lines(3.) {
        let t = SolverType::ALL[line[1] as usize];
        let got = [
            t.is_iterative(),
            t.is_direct(),
            t.is_iterative(),
            t.is_direct(),
            t.solve_requires_matrix(),
        ];
        assert_eq!(got.map(|b| b as u8 as f64), line[2..], "{}", t.as_str());
        assert_eq!(SolverType::parse(t.as_str()), Some(t));
    }
    assert_eq!(SolverType::parse("psor"), None);
    assert_eq!(
        DirectLs::new(DirectKind::SparseQr).solver_type(),
        SolverType::SparseQr
    );
    let info = [
        ComputationInfo::Success,
        ComputationInfo::NumericalIssue,
        ComputationInfo::NoConvergence,
        ComputationInfo::InvalidInput,
    ];
    assert_eq!(
        info.map(ComputationInfo::as_str).to_vec(),
        text["info"].lines().collect::<Vec<_>>()
    );
}

#[test]
fn debugging_checks_match_compiled_chrono() {
    let text = sections();
    for line in lines(4.) {
        let system = problem(line[1] as usize);
        let n = system.active_dofs() + system.active_constraints();
        let x: Vec<f64> = (1..=n).map(|i| 0.1 * i as f64).collect();
        let [full, products] = check_solution(&system, &x).unwrap();
        assert!((full / line[2] - 1.).abs() < 1e-14);
        assert!((products / line[3] - 1.).abs() < 1e-5); // C++ prints six digits
        assert!((full / products - 1.).abs() < 1e-14);
        assert!(check_solution(&system, &x[1..]).is_err());
    }
    let dump = write_matrices(&problem(0), true).unwrap();
    assert_eq!(dump.z1, text["Z1"]);
    assert_eq!(dump.z2, text["Z2"]);
    assert_eq!(dump.rhs1, text["rhs1"]);
    assert_eq!(dump.rhs2, text["rhs2"]);
    assert!(write_matrices(&problem(0), false)
        .unwrap()
        .z1
        .starts_with("0 0 "));
}

#[test]
fn written_files_match_compiled_chrono() {
    let text = sections();
    let mut solver = DirectLs::new(DirectKind::SparseLu);
    solver.enable_write(true, "7", "out");
    let mut system = problem(0);
    solver.setup(&system, true).unwrap();
    solver.solve(&mut system).unwrap();
    let names: Vec<&str> = solver.files().keys().map(String::as_str).collect();
    assert_eq!(
        names,
        [
            "out/LS_7_A.dat",
            "out/LS_7_F.dat",
            "out/LS_7_b.dat",
            "out/LS_7_x.dat"
        ]
    );
    for name in ["A", "F", "b"] {
        assert_eq!(
            solver.files()[&format!("out/LS_7_{name}.dat")],
            text[format!("LS {name}").as_str()]
        );
    }
    // The solution differs in the last digits.
    let numbers = |s: &str| {
        s.lines()
            .map(|l| l.parse::<f64>().unwrap())
            .collect::<Vec<_>>()
    };
    for (a, b) in numbers(&solver.files()["out/LS_7_x.dat"])
        .iter()
        .zip(numbers(text["LS x"]))
    {
        assert!((a - b).abs() < 1e-11);
    }
    solver.enable_write(false, "", "");
    solver.setup(&problem(4), true).unwrap();
    assert_eq!(solver.files()["out/LS_7_A.dat"], text["LS A"]);
}

#[test]
fn archives_match_compiled_chrono() {
    let clean = |s: &str| {
        s.lines()
            .map(|l| format!("{}\n", l.trim_end()))
            .collect::<String>()
    };
    let mut solver = DirectLs::new(DirectKind::SparseLu);
    let mut changed = DirectLs::new(DirectKind::SparseQr);
    changed.lock_sparsity_pattern(true);
    changed.use_sparsity_pattern_learner(false);
    changed.use_permutation_vector(true);
    changed.leverage_rhs_sparsity(true);
    changed.set_verbose(true);
    assert_eq!(
        keys(&solver.archive_json().unwrap()),
        keys(&clean(ARCHIVES[0]))
    );
    assert_eq!(
        keys(&changed.archive_json().unwrap()),
        keys(&clean(ARCHIVES[1]))
    );
    // A record of another type or with a missing flag is refused.
    assert!(solver.read_archive(ARCHIVES[1]).is_none());
    assert!(changed
        .read_archive(&ARCHIVES[1].replace("\"m_lock\"\t: true,", ""))
        .is_none());
    assert!(changed
        .read_archive(&ARCHIVES[1].replace("LSE\"\t: 0", "LSE\"\t: 1"))
        .is_none());
    assert!(changed.is_sparsity_pattern_locked() && changed.uses_permutation_vector());
    let mut read = DirectLs::new(DirectKind::SparseQr);
    read.read_archive(ARCHIVES[1]).unwrap();
    assert_eq!(read.archive_json(), changed.archive_json());
    assert!(
        read.is_verbose() && read.leverages_rhs_sparsity() && !read.uses_sparsity_pattern_learner()
    );
}

fn keys(json: &str) -> Vec<String> {
    let text: String = json.chars().filter(|c| !c.is_whitespace()).collect();
    let mut fields: Vec<String> = text
        .trim_matches(['{', '}'])
        .replace("\"solver\":{", "")
        .split(',')
        .map(str::to_owned)
        .collect();
    fields.sort();
    fields
}

#[test]
fn complex_solvers_match_compiled_chrono() {
    let text = sections();
    let mut worst = Worst::default();
    let n = 5;
    for line in lines(5.) {
        let (kind, case) = (line[1] as usize, line[2] as usize);
        let coefficient = |r: usize, c: usize| -> [f64; 2] {
            let c = if case == 1 && c == 3 { 1 } else { c };
            if case == 2 && (r == 3 || c == 3) {
                [0.; 2]
            } else if r == c {
                [3. + 0.2 * r as f64, 0.5 - 0.1 * r as f64]
            } else if (r + c) % 3 == 1 {
                [wave(r + 2 * c, 1), wave(r + c, 4)]
            } else {
                [0.; 2]
            }
        };
        let mut matrix = SparseMatrix::new(n, n, true).unwrap();
        for k in 0..n * n {
            let [a, b] = coefficient(k / n, k % n);
            if a != 0. || b != 0. {
                matrix.set_element(k / n, k % n, a, b, true).unwrap();
            }
        }
        let b: [Vec<f64>; 2] = [2, 7].map(|s| (0..n).map(|i| wave(i, s)).collect());
        let mut solver = ComplexDirectLs::new([DirectKind::SparseLu, DirectKind::SparseQr][kind]);
        solver.verbose = true;
        solver.compiled_quirks = true;
        assert!(solver.setup().is_err() && solver.solve(&b[0], &b[1]).is_err());
        solver.set_matrix(matrix).unwrap();
        assert!(solver.solve(&b[0], &b[1]).is_err());
        if kind == 0 && case == 1 {
            // Eigen accepts the pivot of 1e-17 and returns values near 1e16. This LU keeps such a result finite or refuses.
            if solver.setup().is_ok() {
                assert!(
                    solver.solve(&b[0], &b[1]).is_err() || solver.solution()[0][1].abs() > 1e13
                );
            }
            continue;
        }
        let ok = solver.setup().is_ok();
        let mut log = solver.log().to_owned();
        assert_eq!(ok, line[3] != 0., "{kind} {case}");
        if ok {
            solver.solve(&b[0], &b[1]).unwrap();
            log += solver.log();
            let [x, y] = solver.solution();
            let solution: Vec<f64> = x.iter().zip(y).flat_map(|(&a, &b)| [a, b]).collect();
            if case == 0 {
                worst.close(&solution, &line[5..15], "x");
            }
            assert_eq!(solver.is_rank_deficient(), case > 0);
            let mut image = vec![0.; 2 * n];
            for (i, j, a, b) in solver.matrix().unwrap().entries() {
                image[2 * i] += a * x[j] - b * y[j];
                image[2 * i + 1] += a * y[j] + b * x[j];
            }
            worst.close(&image, &line[15..], "A x");
            assert!(solver.solve(&b[0], &b[1][1..]).is_err());
        } else {
            assert_eq!(solver.computation_info(), ComputationInfo::NumericalIssue);
        }
        assert_eq!(
            stable(&log),
            text[format!("complex {kind} {case}").as_str()],
            "{kind} {case}"
        );
    }
    let mut solver = ComplexDirectLs::new(DirectKind::SparseLu);
    assert!(solver
        .set_matrix(SparseMatrix::new(2, 2, false).unwrap())
        .is_err());
    let mut one = SparseMatrix::new(1, 1, true).unwrap();
    one.set_element(0, 0, 0., 2., true).unwrap();
    solver.set_matrix(one).unwrap();
    solver.verbose = true;
    solver.setup().unwrap();
    assert_eq!(solver.log(), " Solver Setup()  n = 1  nnz = 1\n");
    solver.solve(&[4.], &[0.]).unwrap();
    assert_eq!(solver.solution(), [&[0.][..], &[-2.][..]]);
    println!("{} values, largest relative error {:e}", worst.0, worst.1);
}

#[test]
fn singular_qr_at_the_largest_accepted_size_and_one_above() {
    // Rows 0 and 1 are equal, the rest is the identity: rank n - 1. The dense QR solves the consistent right side with
    // x0 = x1 = 1 (least norm); one unknown more is refused with the solution and the counters unchanged.
    for n in [MAX_SINGULAR_QR, MAX_SINGULAR_QR + 1] {
        let mut matrix = SparseMatrix::new(n, n, false).unwrap();
        for (i, j) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
            matrix.set_element(i, j, 1., 0., true).unwrap();
        }
        for i in 2..n {
            matrix.set_element(i, i, 1., 0., true).unwrap();
        }
        let mut solver = DirectLs::new(DirectKind::SparseQr);
        solver.set_matrix(matrix).unwrap();
        let rhs: Vec<f64> = (0..n).map(|i| if i < 2 { 2. } else { i as f64 }).collect();
        solver.set_rhs(&rhs).unwrap();
        let result = solver.setup_current(true);
        if n == MAX_SINGULAR_QR {
            result.unwrap();
            assert!(solver.is_rank_deficient());
            solver.solve_current().unwrap();
            let x = solver.solution();
            assert!(
                (x[0] - 1.).abs() < 1e-12 && (x[1] - 1.).abs() < 1e-12,
                "{} {}",
                x[0],
                x[1]
            );
            assert!(x[2..]
                .iter()
                .zip(&rhs[2..])
                .all(|(a, b)| (a - b).abs() < 1e-12));
        } else {
            assert_eq!(result, Err(LinearError::StorageLimit));
            let before = solver.solution().to_vec();
            assert!(solver.solve_current().is_err());
            assert_eq!(solver.solution(), &before[..]);
            assert_eq!(solver.solve_calls(), 0);
        }
    }
}
