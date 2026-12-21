//! Portable LU replay of Chrono_core sparse systems, without MUMPS or MKL.
use chrono_rs::linear::{DirectSolver, LinearError};

#[test]
fn diagonal_and_consecutive_wheel_steps() {
    let mut snapshots = 0;
    let mut locked = None;
    let mut coordinates = Vec::new();
    for line in include_str!("direct-diagnostics.csv").lines() {
        let mut data = line.split(',').map(|s| s.parse::<f64>().unwrap());
        let mut next = || data.next().unwrap();
        let (id, n, count, nulls) = (
            next() as usize,
            next() as usize,
            next() as usize,
            next() as usize,
        );
        assert_eq!(id, snapshots);
        snapshots += 1;
        let pivots: Vec<_> = (0..nulls).map(|_| next() as usize).collect();
        let (pattern, values): (Vec<_>, Vec<_>) = (0..count)
            .map(|_| ([next() as usize, next() as usize], next()))
            .unzip();
        let rhs: Vec<_> = (0..n).map(|_| next()).collect();
        let fresh = || DirectSolver::analyze(n, &pattern, n * n).unwrap();
        if id % 2 == 0 {
            coordinates.clone_from(&pattern);
            locked = Some(fresh());
        }
        assert_eq!(coordinates, pattern);
        let solver = locked.as_mut().unwrap();
        let report = solver.factor(&values, 0.).unwrap();
        assert_eq!(report.null_pivots, pivots);
        if id == 1 {
            assert_eq!(pivots, [2]);
            assert_eq!(report.stored_entries, 0);
            assert!(solver.solve(&rhs, false).is_err());
        } else {
            let s = solver.solve(&rhs, false).unwrap();
            let mut other = fresh();
            assert_eq!(other.factor(&values, 0.).unwrap(), report);
            assert_eq!(other.solve(&rhs, false).unwrap(), s);
            for x in s.x {
                let expected = next();
                assert!((x - expected).abs() < 1e-11 * expected.abs().max(1.));
            }
            assert!((s.residual_inf - next()).abs() < 1e-11);
            assert!((s.backward_error - next()).abs() < 1e-14);
        }
        assert_eq!(data.next(), None);
    }
    assert_eq!(snapshots, 4);
}

#[test]
fn transpose_batch_errors_and_invalidations() {
    // A = [0 2; 4 1]. A row exchange is required. Assemble the 2 twice.
    let mut solver = DirectSolver::analyze(2, &[[0, 1], [1, 0], [1, 1], [0, 1]], 4).unwrap();
    let rhs = [4., 6.];
    assert!(solver.solve(&rhs, false).is_err());
    assert!(solver.errors(&rhs, &rhs, false).is_err());
    assert_eq!(
        solver.factor(&[1., 4., 1., 1.], 0.).unwrap().stored_entries,
        3
    );
    assert_eq!(solver.solve(&rhs, false).unwrap().x, [1., 2.]);
    let batch = solver.solve_many(&[4., 5., -4., -5.], true).unwrap();
    assert_eq!(batch[0].x, [2., 1.]);
    assert_eq!(batch[1].x, [-2., -1.]);
    assert_eq!(
        solver.errors(&[1., 1.], &[4., 5.], true).unwrap(),
        (2., 2. / 9.)
    );
    assert_eq!(
        solver.errors(&[1., 1.], &rhs, false).unwrap(),
        (2., 2. / 11.)
    );
    assert_eq!(solver.errors(&[0.; 2], &[0.; 2], true).unwrap(), (0., 0.));
    assert!(solver.factor(&[1.; 3], 0.).is_err());
    assert!(solver.factor(&[1.; 4], -1.).is_err());
    assert_eq!(solver.solve(&rhs, false).unwrap().x, [1., 2.]);
    assert_eq!(
        solver
            .factor(&[1., 1e-10, 1., -1.], 1e-9)
            .unwrap()
            .null_pivots,
        [0]
    );
    assert!(solver.solve(&rhs, false).is_err());
    assert_eq!(solver.factor(&[0.; 4], 0.).unwrap().null_pivots, [0, 1]);
    solver.factor(&[1., 4., 1., 1.], 0.).unwrap();
    assert_eq!(solver.solve(&rhs, false).unwrap().x, [1., 2.]);
    let mut small = DirectSolver::analyze(2, &[[0, 0], [1, 1], [1, 0]], 2).unwrap();
    small.factor(&[1., 1., 0.], 0.).unwrap();
    assert_eq!(small.factor(&[1.; 3], 0.), Err(LinearError::StorageLimit));
    assert!(small.solve(&rhs, false).is_err());
}

#[test]
fn nulls_after_elimination_and_scaled_denominator() {
    let mut solver =
        DirectSolver::analyze(4, &[[0, 0], [0, 1], [1, 0], [1, 1], [2, 3]], 12).unwrap();
    let report = solver.factor(&[1., 2., 2., 4., 3.], 0.).unwrap();
    assert_eq!(report.null_pivots, [1, 2]);
    let mut large = DirectSolver::analyze(1, &[[0, 0]], 1).unwrap();
    large.factor(&[f64::MAX], 0.).unwrap();
    assert_eq!(
        large.errors(&[1.], &[f64::MAX / 2.], false).unwrap().1,
        1. / 3.
    );
}

#[test]
fn overflowing_row_norm_preserves_solutions_and_errors() {
    let mut solver = DirectSolver::analyze(2, &[[0, 0], [0, 1], [1, 1]], 3).unwrap();
    let m = f64::MAX;
    solver.factor(&[m; 3], 0.).unwrap();
    for transpose in [false, true] {
        let x = if transpose { [0., 1.] } else { [1., 0.] };
        let rhs = x.map(|v| v * m);
        let result = solver.solve(&rhs, transpose).unwrap();
        assert_eq!(result.x, x);
        assert_eq!(result.residual_inf, 0.);
        assert_eq!(result.backward_error, 0.);
        let (residual, error) = solver.errors(&x, &[0., 0.], transpose).unwrap();
        assert_eq!((residual, error), (m, 0.5));
        let small = x.map(|v| v * f64::MIN_POSITIVE);
        let (_, error) = solver.errors(&small, &[0., 0.], transpose).unwrap();
        assert_eq!(error, 0.5);
    }
}

#[test]
fn compare_mumps_null_pivots_and_backward_errors() {
    let mut solver = DirectSolver::analyze(3, &[[0, 0], [1, 1], [2, 2]], 9).unwrap();
    let rhs = [2., 1., 3.];
    for (i, line) in include_str!("mumps-engine.csv").lines().enumerate() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(r.len(), 11);
        assert_eq!([r[3], r[4]], [0., i as f64]);
        let report = solver.factor(&r[..3], 0.).unwrap();
        if i == 0 {
            assert!(report.null_pivots.is_empty());
            let result = solver.solve(&rhs, false).unwrap();
            assert_eq!(result.x, &r[6..9]);
        } else {
            assert_eq!(report.null_pivots, [r[5] as usize]);
            assert!(solver.solve(&rhs, false).is_err());
        }
        // MUMPS fixes the null pivot for its inconsistent final RHS.
        // Evaluate the supplied iterate without accepting it as a solution.
        let (residual, error) = solver.errors(&r[6..9], &rhs, false).unwrap();
        assert_eq!(residual, r[9]);
        assert!((error - r[10]).abs() < 1e-15);
    }
}
