//! ChSolverPardisoMKL::SetupCurrent/SolveCurrent from pardiso-direct.sh.
//! Reuse the two earlier numeric captures to avoid duplicating sparse entries.
use chrono_rs::linear::{DirectSolver, LinearError};

fn parse(line: &str) -> Vec<f64> {
    line.split(',').map(|s| s.parse().unwrap()).collect()
}

#[test]
fn locked_and_fresh_factors_match_original_chrono_adapter() {
    let ordered: Vec<_> = include_str!("mumps-ordered.csv")
        .lines()
        .map(parse)
        .collect();
    let wheel: Vec<_> = include_str!("direct-diagnostics.csv")
        .lines()
        .map(parse)
        .collect();
    let mut locked = None;
    let mut retained = (Vec::new(), Vec::new());
    let mut rows = 0;
    for line in include_str!("pardiso-direct.csv").lines() {
        let row = parse(line);
        let (case, phase, n) = (row[0] as usize, row[1] as usize, row[3] as usize);
        let transpose = row[2] == 1.;
        assert_eq!(case, rows / 4);
        assert_eq!(phase, (rows / 2) % 2);
        assert_eq!(transpose, rows % 2 == 1);
        assert_eq!(n, if case == 2 { 21 } else { 6 });
        assert_eq!(row.len(), 10 + 4 * n);
        rows += 1;
        let (data, start, count) = if case == 2 {
            let data = &wheel[2 + phase];
            (data, 4, data[2] as usize)
        } else {
            let data = &ordered[4 * case + 2 * phase];
            (data, 21, data[4] as usize)
        };
        let end = start + count * 3;
        let (writes, values): (Vec<_>, Vec<_>) = data[start..end]
            .as_chunks::<3>()
            .0
            .iter()
            .map(|&[r, c, v]| ([r as usize, c as usize], v))
            .unzip();
        let order: Vec<_> = row[6..6 + n].iter().map(|&v| v as usize).collect();
        let rhs = &row[6 + n..6 + 2 * n];
        assert_eq!(rhs, &data[end..end + n]);
        let analyze =
            || DirectSolver::analyze_ordered(n, &writes, n * n, case == 1, Some(&order)).unwrap();
        if phase == 0 && !transpose {
            retained = (writes.clone(), order.clone());
            locked = Some(analyze());
        }
        assert_eq!(retained.0, writes);
        assert_eq!(retained.1, order);
        let locked = locked.as_mut().unwrap();
        if !transpose {
            assert!(locked.factor(&values, 0.).unwrap().null_pivots.is_empty());
        }
        let mut fresh = analyze();
        fresh.factor(&values, 0.).unwrap();
        let plain = locked.solve(rhs, transpose).unwrap();
        let (actual, accepted) = locked.solve_refined(rhs, transpose, 2, 0.).unwrap();
        assert_eq!(
            fresh.solve_refined(rhs, transpose, 2, 0.).unwrap().0,
            actual
        );
        assert!(actual.residual_inf <= plain.residual_inf);
        assert!(actual.backward_error <= plain.backward_error);
        assert!(accepted <= 2);
        // MKL counts attempted refinements. Portable LU counts improvements.
        for kind in 0..2 {
            assert!((0.0..=2.).contains(&row[4 + kind]));
            let at = 6 + 2 * n + kind * (n + 2);
            for (&x, &expected) in actual.x.iter().zip(&row[at..at + n]) {
                assert!((x - expected).abs() < 1e-12, "row {rows} {x} vs {expected}");
            }
            assert!((actual.residual_inf - row[at + n]).abs() < 1e-12);
            assert!((actual.backward_error - row[at + n + 1]).abs() < 1e-14);
        }
    }
    assert_eq!(rows, 12);
}

#[test]
fn refinement_respects_budget_tolerance_and_stale_factors() {
    let mut a = DirectSolver::analyze(2, &[[0, 0], [0, 1], [1, 0], [1, 1]], 4).unwrap();
    let b = [3., 4.];
    a.factor(&[24., 2., 1., 5.], 0.).unwrap();
    let initial = a.solve(&b, false).unwrap();
    let (result, count) = a.solve_refined(&b, false, 2, 0.).unwrap();
    assert!(result.residual_inf < initial.residual_inf);
    assert_eq!(count, 1);
    assert_eq!(result.residual_inf, 0.);
    assert_eq!(a.solve_refined(&b, false, 0, 0.).unwrap().0, initial);
    assert_eq!(
        a.solve_refined(&b, false, 2, initial.backward_error)
            .unwrap(),
        (initial, 0)
    );
    for (limit, tol) in [(101, 0.), (1, -1.), (1, f64::NAN)] {
        assert_eq!(
            a.solve_refined(&b, false, limit, tol),
            Err(LinearError::InvalidInput)
        );
    }
    assert_eq!(a.solve_refined(&b, false, 100, 0.).unwrap().0, result);
    a.factor(&[0.; 4], 0.).unwrap();
    assert!(a.solve_refined(&b, false, 1, 0.).is_err());
}
