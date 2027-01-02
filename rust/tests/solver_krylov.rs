//! ChSolverGMRES, ChSolverBiCGSTAB and ChSolverMINRES iterates from
//! solver-krylov.sh: five ChSystemDescriptor problems at 1, 5, 50, 500 and
//! the default number of iterations, with and without the diagonal
//! preconditioner and warm start, plus a 1e-8 tolerance. Problems 5 and 6
//! restart BiCGSTAB after its residual becomes orthogonal to r0.
use chrono_rs::{
    descriptor::{ConstraintFlags, ConstraintMode, DescriptorRow, KrmBlock, SystemDescriptor},
    linear::{IterativeLsMethod, IterativeLsOptions, LinearError},
    variables::Variables,
};

fn wave(i: usize, seed: usize) -> f64 {
    ((7 * i + 3 * seed) % 11) as f64 / 8. - 5. / 8.
}

#[derive(Default)]
struct Scene {
    variables: Vec<Variables>,
    blocks: Vec<KrmBlock>,
    rows: Vec<DescriptorRow>,
}

impl Scene {
    fn dense(&mut self, n: usize, mass: f64, seed: usize) -> usize {
        let mut v = Variables::dense(n).unwrap();
        let mut m = vec![0.; n * n];
        for i in 0..n {
            m[i * n + i] = mass * (1. + 0.25 * i as f64);
            if i + 1 < n {
                m[i * n + i + 1] = 0.05 * mass * wave(i, seed);
                m[(i + 1) * n + i] = m[i * n + i + 1];
            }
        }
        v.set_mass(&m).unwrap();
        self.fill(v, seed)
    }

    fn diagonal(&mut self, n: usize, mass: f64, seed: usize) -> usize {
        let mut v = Variables::diagonal(n).unwrap();
        let m: Vec<_> = (0..n).map(|i| mass * (1. + 0.5 * i as f64)).collect();
        v.set_mass(&m).unwrap();
        self.fill(v, seed)
    }

    fn fill(&mut self, mut v: Variables, seed: usize) -> usize {
        let n = v.dof();
        let state: Vec<_> = (0..n).map(|i| 0.1 * wave(i, seed + 1)).collect();
        let force: Vec<_> = (0..n).map(|i| wave(i, seed + 2)).collect();
        v.set_state(&state).unwrap();
        v.set_force(&force).unwrap();
        self.variables.push(v);
        self.variables.len() - 1
    }

    fn row(&mut self, a: usize, b: usize, seed: usize, bias: f64, compliance: f64) -> usize {
        let side = |id: usize, s: usize| -> Vec<f64> {
            (0..self.variables[id].dof()).map(|i| wave(i, s)).collect()
        };
        let jacobian = [side(a, seed), side(b, seed + 5)];
        self.rows.push(DescriptorRow {
            variables: [a, b],
            jacobian,
            bias,
            lambda: 0.25 * wave(seed, 3),
            flags: ConstraintFlags::valid()
                .with_compliance(compliance)
                .unwrap(),
        });
        self.rows.len() - 1
    }

    fn finish(self) -> SystemDescriptor {
        SystemDescriptor::new(self.variables, self.blocks, self.rows).unwrap()
    }
}

fn redundant_loop() -> SystemDescriptor {
    let mut s = Scene::default();
    let b: Vec<_> = (0..4).map(|i| s.dense(3, 1. + i as f64, i)).collect();
    for j in 0..4 {
        for k in 0..2 {
            let r = s.row(b[j], b[(j + 1) % 4], 2 * j + k, 0.1 * wave(j, k), 0.);
            let (x, y) = (f64::from(k == 0), f64::from(k == 1));
            let sign = if k == 1 { 1. } else { -1. };
            let jf = j as f64;
            s.rows[r].jacobian = [
                vec![x, y, 0.3 * sign * (1. + 0.1 * jf)],
                vec![-x, -y, 0.2 * -sign * (1. + 0.2 * jf)],
            ];
        }
    }
    for k in 0..2 {
        let (bias, jacobian) = (s.rows[k].bias, s.rows[k].jacobian.clone());
        let r = s.row(b[0], b[1], 9 + k, bias, 0.);
        s.rows[r].jacobian = jacobian;
    }
    s.finish()
}

fn cross(q: [f64; 3], t: [f64; 3], axis: usize) -> f64 {
    match axis {
        0 => q[1] * t[2] - q[2] * t[1],
        1 => q[2] * t[0] - q[0] * t[2],
        _ => q[0] * t[1] - q[1] * t[0],
    }
}

fn stack() -> SystemDescriptor {
    let mut s = Scene::default();
    let ground = s.diagonal(6, 100., 0);
    s.variables[ground].set_disabled(true);
    let mut b = vec![ground];
    for i in 0..3 {
        b.push(s.diagonal(6, 2. + i as f64, i + 1));
    }
    let normals = [[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]];
    for i in 0..3 {
        for c in 0..2 {
            let x = if c == 1 { 0.4 } else { -0.4 };
            let y = 0.1 * (i + 1) as f64 * if c == 1 { -1. } else { 1. };
            let h = 0.25;
            for (k, &t) in normals.iter().enumerate() {
                let bias = if k == 0 {
                    -0.02 * (i + 1 + c) as f64
                } else {
                    0.
                };
                let r = s.row(b[i], b[i + 1], 6 * i + 3 * c + k, bias, 0.);
                let (ra, rb) = ([x, y, h], [x, y, -h]);
                let row = &mut s.rows[r];
                for a in 0..3 {
                    row.jacobian[0][a] = -t[a];
                    row.jacobian[0][3 + a] = -cross(ra, t, a);
                    row.jacobian[1][a] = t[a];
                    row.jacobian[1][3 + a] = cross(rb, t, a);
                }
                if k == 0 {
                    row.flags.set_mode(ConstraintMode::Unilateral);
                }
            }
        }
    }
    s.finish()
}

fn mixed(compliance: f64, zero: bool) -> SystemDescriptor {
    let mut s = Scene::default();
    let body = s.dense(6, 3., 0);
    let node = s.diagonal(3, 0.5, 1);
    let shaft = s.dense(2, 0.2, 2);
    for (ids, seed) in [(vec![node, body], 1), (vec![shaft, node], 4)] {
        let n: usize = ids.iter().map(|&i| s.variables[i].dof()).sum();
        let mut m = vec![0.; n * n];
        for r in 0..n {
            for c in 0..=r {
                let value = if r == c { 2.5 } else { 0. } + 0.125 * wave(r + c, seed);
                m[r * n + c] = value;
                m[c * n + r] = value;
            }
        }
        s.blocks.push(KrmBlock {
            variables: ids,
            matrix: m,
            has_kr: true,
        });
    }
    s.row(body, node, 0, 0.05, 0.);
    s.row(node, shaft, 1, -0.1, compliance);
    s.row(shaft, body, 2, 0.02, 0.);
    s.row(body, shaft, 3, 0.0, compliance);
    if zero {
        for v in &mut s.variables {
            v.set_force(&vec![0.; v.dof()]).unwrap();
        }
        for r in &mut s.rows {
            r.bias = 0.;
        }
    }
    s.finish()
}

fn orthogonal(converging: bool) -> SystemDescriptor {
    let mut s = Scene::default();
    let v = s.dense(3, 1., 0);
    let block = &mut s.variables[v];
    if converging {
        block
            .set_mass(&[-2., -2., -2., -2., 1., -2., -2., 2., 2.])
            .unwrap();
        block.set_force(&[0., 0., -1.]).unwrap();
    } else {
        block
            .set_mass(&[-2., -2., -2., 0., -1., 0., 0., 2., -1.])
            .unwrap();
        block.set_force(&[1., -1., 1.]).unwrap();
    }
    s.finish()
}

fn problem(id: usize) -> SystemDescriptor {
    match id {
        0 => redundant_loop(),
        1 => stack(),
        2 => mixed(0., false),
        3 => mixed(1e-3, false),
        4 => mixed(0., true),
        _ => orthogonal(id == 6),
    }
}

const METHODS: [IterativeLsMethod; 3] = [
    IterativeLsMethod::Gmres,
    IterativeLsMethod::Bicgstab,
    IterativeLsMethod::Minres,
];

fn options(row: &[f64]) -> IterativeLsOptions {
    IterativeLsOptions {
        method: METHODS[row[1] as usize],
        max_iterations: (row[2] > 0.).then_some(row[2] as usize),
        tolerance: (row[3] > 0.).then_some(row[3]),
        precondition: row[4] != 0.,
        warm_start: row[5] != 0.,
        compiled_quirks: true,
        ..Default::default()
    }
}

/// Solve one table row. Returns the iteration count, error, result and unknowns.
fn replay(row: &[f64]) -> (usize, f64, bool, Vec<f64>) {
    let mut d = problem(row[0] as usize);
    let report = options(row).solve_descriptor(&mut d).unwrap();
    (
        report.iterations,
        report.error,
        report.converged,
        d.unknowns(),
    )
}

fn table() -> Vec<Vec<f64>> {
    include_str!("solver-krylov.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn iterates_match_chrono() {
    // Eigen sums dot products in SIMD lanes and blocks its triangular solve;
    // the port sums in index order, so iterates differ by rounding. The
    // generator measures how far C++ moves when the right-hand side moves by
    // 4 units in the last place (column 10). Where C++ moves at most 1e-12,
    // the replay must match within 1e-11 with the same result, the same
    // error within 1e-12 + 1e-9 e, and the same count wherever the error is
    // above 1e-9 or the right-hand side is zero (problem 4). Elsewhere (the
    // singular loop, the slow stack and BiCGSTAB in mid-iteration) it must
    // stay within 100 times that C++ change. Where C++ drives unknowns of the
    // singular loop beyond 1e6, the replay must also exceed 1e6 in each.
    const X_TOL: f64 = 1e-11;
    const SENSITIVE: f64 = 1e-12;
    const FACTOR: f64 = 100.;
    let rows = table();
    assert_eq!(rows.len(), 504);
    let (mut exact, mut loose, mut diverged, mut nan) = (0, 0, 0, 0);
    let (mut worst, mut ratio) = (0_f64, 0_f64);
    for row in &rows {
        let n = row[6] as usize;
        let (iterations, error, converged, x) = replay(row);
        let label = format!("{:?}", &row[..6]);
        let (cpp_error, s, cpp_x) = (row[8], row[10], &row[11..]);
        assert_eq!(cpp_x.len(), n, "{label}");
        if cpp_error < 0. {
            // MINRES with a negative preconditioner and BiCGSTAB breakdowns
            // give a non-finite Eigen estimate. Both preserve the descriptor. See
            // minres_negative_preconditioner and bicgstab_restart.
            assert!(!error.is_finite() && !converged, "{label}");
            assert_eq!(iterations, row[7] as usize, "{label}");
            nan += 1;
            continue;
        }
        let dx = x
            .iter()
            .zip(cpp_x)
            .map(|(a, b)| (a - b).abs())
            .fold(0., f64::max);
        if s <= SENSITIVE {
            exact += 1;
            worst = worst.max(dx);
            assert!(dx <= X_TOL, "{label} dx {dx:e}");
            assert!(
                (error - cpp_error).abs() <= 1e-12 + 1e-9 * cpp_error,
                "{label} {error} {cpp_error}"
            );
            assert_eq!(converged, row[9] != 0., "{label}");
            if cpp_error > 1e-9 || row[0] == 4. {
                assert_eq!(iterations, row[7] as usize, "{label}");
            }
        } else if cpp_x.iter().all(|b| b.abs() <= 1e6) {
            loose += 1;
            ratio = ratio.max(dx / s);
            assert!(dx <= FACTOR * s, "{label} dx {dx:e} sensitivity {s:e}");
        } else {
            diverged += 1;
            for (a, b) in x.iter().zip(cpp_x) {
                assert!(b.abs() <= 1e6 || a.abs() > 1e6, "{label} {a} {b}");
            }
        }
    }
    println!("{exact} rows within {worst:e}, {loose} rows within {ratio:.1} times the C++ sensitivity, {diverged} diverged rows, {nan} NaN rows");
    assert_eq!(exact + loose + diverged + nan, 504);
}

#[test]
fn zero_rhs_and_guess_branches() {
    for method in METHODS {
        for warm in [false, true] {
            let mut d = problem(4);
            let report = IterativeLsOptions {
                method,
                max_iterations: Some(7),
                warm_start: warm,
                ..Default::default()
            }
            .solve_descriptor(&mut d)
            .unwrap();
            // Eigen leaves GMRES and BiCGSTAB counts at the maximum.
            let expected = if method == IterativeLsMethod::Minres {
                0
            } else {
                7
            };
            assert_eq!(report.iterations, expected);
            assert!(d.unknowns().iter().all(|&v| v == 0.));
        }
    }
}

#[test]
fn minres_negative_preconditioner() {
    // ChSolverMINRES inverts the diagonal, whose constraint part is -E.
    // With E = 1e-3 the preconditioner is indefinite and Eigen's MINRES
    // returns NaN (its assertion is compiled out). Without compiled quirks
    // the port rejects the solve and keeps the descriptor.
    let mut d = problem(3);
    let before = d.unknowns();
    let options = IterativeLsOptions {
        method: IterativeLsMethod::Minres,
        ..Default::default()
    };
    assert_eq!(
        options.solve_descriptor(&mut d),
        Err(LinearError::NumericalBreakdown)
    );
    assert_eq!(d.unknowns(), before);
    let quirk = IterativeLsOptions {
        compiled_quirks: true,
        ..options
    }
    .solve_descriptor(&mut d)
    .unwrap();
    assert!(quirk.error.is_nan() && !quirk.converged);
    assert_eq!(d.unknowns(), before);
    // The other methods solve the same compliant problem.
    for method in [IterativeLsMethod::Gmres, IterativeLsMethod::Bicgstab] {
        let mut d = problem(3);
        let r = IterativeLsOptions {
            method,
            tolerance: Some(1e-12),
            ..Default::default()
        }
        .solve_descriptor(&mut d)
        .unwrap();
        assert!(r.converged);
        let x = d.unknowns();
        let ax = d.product(&x).unwrap();
        let b = d.rhs(1.).unwrap();
        let res: f64 = ax.iter().zip(&b).map(|(a, b)| (a - b).powi(2)).sum();
        let size: f64 = b.iter().map(|v| v * v).sum();
        assert!(
            (res / size).sqrt() < 1e-9,
            "{method:?} {}",
            (res / size).sqrt()
        );
    }
}

#[test]
fn rejected_options_keep_the_descriptor() {
    let mut d = problem(2);
    let before = d.unknowns();
    for bad in [
        IterativeLsOptions {
            max_iterations: Some(0),
            ..Default::default()
        },
        IterativeLsOptions {
            tolerance: Some(f64::NAN),
            ..Default::default()
        },
        IterativeLsOptions {
            restart: usize::MAX,
            ..Default::default()
        },
    ] {
        assert_eq!(bad.solve_descriptor(&mut d), Err(LinearError::InvalidInput));
        assert_eq!(d.unknowns(), before);
    }
}

#[test]
fn singular_loop_reports_the_true_residual() {
    // The redundant loop makes the matrix singular. At 500 iterations C++
    // GMRES reports error 0 and success with unknowns near 1e29, and MINRES
    // reports 2e-4 (the replay 6.2e-6, for a true relative residual of 1.9e12). The report keeps
    // these values and adds the residual of the returned iterate. By default
    // a solve converges only when that residual is also small; compiled
    // quirks give the C++ result, success for GMRES and 1e-5 for MINRES.
    for (method, estimate, tolerance) in [
        (IterativeLsMethod::Gmres, 0., None),
        (IterativeLsMethod::Minres, 1e-5, Some(1e-5)),
    ] {
        for quirks in [false, true] {
            let mut d = problem(0);
            let r = IterativeLsOptions {
                method,
                max_iterations: Some(500),
                tolerance,
                compiled_quirks: quirks,
                ..Default::default()
            }
            .solve_descriptor(&mut d)
            .unwrap();
            assert!(r.error <= estimate && r.residual > 1e9, "{method:?} {r:?}");
            assert_eq!(r.converged, quirks, "{method:?} {r:?}");
        }
    }
    // On the regular KRM problem the residual follows the estimate.
    for method in METHODS {
        let mut d = problem(2);
        let r = IterativeLsOptions {
            method,
            tolerance: Some(1e-10),
            ..Default::default()
        }
        .solve_descriptor(&mut d)
        .unwrap();
        assert!(r.converged && r.residual <= 2e-10, "{method:?} {r:?}");
    }
}

#[test]
fn bicgstab_restart() {
    // Problem 5, A = [[-2,-2,-2],[0,-1,0],[0,2,-1]], b = [1,-1,1]: after one
    // step the residual r is exactly orthogonal to r0, and Eigen restarts with
    // r0 = r. As r.A r = 0 too, the next alpha divides by zero and Eigen
    // returns NaN after one counted iteration. Both C++ and the port reject
    // the solve and keep the descriptor.
    let options = IterativeLsOptions {
        method: IterativeLsMethod::Bicgstab,
        precondition: false,
        max_iterations: Some(50),
        ..Default::default()
    };
    let mut d = problem(5);
    let before = d.unknowns();
    assert_eq!(
        options.solve_descriptor(&mut d),
        Err(LinearError::NumericalBreakdown)
    );
    assert_eq!(d.unknowns(), before);
    let q = IterativeLsOptions {
        compiled_quirks: true,
        ..options
    }
    .solve_descriptor(&mut d)
    .unwrap();
    assert!(q.error.is_nan() && q.iterations == 1 && !q.converged);
    assert_eq!(d.unknowns(), before);
    // Problem 6 restarts at the second step and converges to (0.25, 0,
    // -0.25), as in C++. The step before the restart is not counted.
    let mut d = problem(6);
    let r = IterativeLsOptions {
        tolerance: Some(1e-12),
        ..options
    }
    .solve_descriptor(&mut d)
    .unwrap();
    assert!(r.converged && r.iterations == 3, "{r:?}");
    for (a, b) in d.unknowns().iter().zip([0.25, 0., -0.25]) {
        assert!((a - b).abs() < 1e-15, "{a} {b}");
    }
}

#[test]
fn constraint_only_rhs_preserves_unknowns_on_breakdown() {
    // The two unit masses and rigid row from utest_CH_iterative_solver_ls.
    let mut scene = Scene::default();
    for state in [7., -3.] {
        let mut v = Variables::dense(1).unwrap();
        v.set_mass(&[1.]).unwrap();
        v.set_state(&[state]).unwrap();
        v.set_force(&[0.]).unwrap();
        scene.variables.push(v);
    }
    scene.rows.push(DescriptorRow {
        variables: [0, 1],
        jacobian: [vec![1.], vec![-1.]],
        bias: 1.,
        lambda: 5.,
        flags: ConstraintFlags::valid(),
    });
    let mut d = scene.finish();
    let before = d.unknowns();
    let solver = IterativeLsOptions {
        method: IterativeLsMethod::Bicgstab,
        ..Default::default()
    };
    assert_eq!(
        solver.solve_descriptor(&mut d),
        Err(LinearError::NumericalBreakdown)
    );
    assert_eq!(d.unknowns(), before);
    let control = IterativeLsOptions {
        method: IterativeLsMethod::Gmres,
        ..solver
    };
    assert!(control.solve_descriptor(&mut d).unwrap().converged);
    for (actual, expected) in d.unknowns().iter().zip([-0.5, 0.5, 0.5]) {
        assert!((actual - expected).abs() < 1e-13);
    }
}
