//! Shared layout of the ChSolverPJacobi and ChSolverPSOR reference traces.
use chrono_rs::solver::{Constraint, JacobiSolution, ProjectedSweep};

pub fn cases<const SEQUENTIAL: bool>(
    csv: &str,
    count: usize,
    width: usize,
) -> impl Iterator<Item = (ProjectedSweep<SEQUENTIAL>, Vec<f64>)> + '_ {
    assert_eq!(csv.lines().count(), count);
    csv.lines().map(move |line| {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), width);
        let solver = ProjectedSweep {
            max_iterations: row[0] as usize,
            omega: row[1],
            sharpness: row[2],
            warm_start: row[3] == 1.,
            tolerance: row[4],
        };
        (solver, row)
    })
}

pub fn compare(row: &[f64], offset: usize, result: &JacobiSolution, constraints: &[Constraint]) {
    let expected = &row[offset..];
    assert_eq!(
        expected.len(),
        3 + result.velocity.len() + constraints.len()
    );
    assert_eq!(result.iterations as f64, expected[0], "{row:?}");
    assert_eq!(result.converged, expected[1] < row[4], "{row:?}");
    let actual = [result.max_violation, result.max_delta]
        .into_iter()
        .chain(result.velocity.iter().copied())
        .chain(constraints.iter().map(|c| c.lambda));
    for (i, (value, target)) in actual.zip(&expected[1..]).enumerate() {
        assert!(
            (value - target).abs() < 1e-13,
            "field {} of {row:?}, {value} vs {target}",
            offset + i + 1
        );
    }
}
