//! Bilateral rigid constraints for ChIterativeSolverLS. Eliminate body velocities first:
//! the full saddle-point matrix can cause immediate BiCGSTAB breakdown even on a single rod.
use crate::{
    linear::{inverse_diagonal, IterativeLsMethod, IterativeLsOptions},
    physics::StepFailure,
    solver::Constraint,
};

pub(super) fn solve(
    method: IterativeLsMethod,
    inv: &[f64],
    free: &[f64],
    rows: &mut [Constraint],
) -> Result<Vec<f64>, StepFailure> {
    let product =
        |row: &Constraint, v: &[f64]| row.jacobian().iter().map(|&(k, j)| j * v[k]).sum::<f64>();
    let mut rhs = Vec::with_capacity(rows.len());
    let mut diagonal = Vec::with_capacity(rows.len());
    for row in rows.iter() {
        rhs.push(-row.bias - product(row, free));
        let d = row
            .jacobian()
            .iter()
            .fold(row.compliance, |d, &(k, j)| d + j * inv[k] * j);
        if !d.is_finite() || d <= 0. {
            return Err(StepFailure::NoSolution);
        }
        diagonal.push(d);
    }
    // Apply M^-1 J^T directly from sparse rows. Fixed bodies have zero inverse mass.
    let increment = |v: &mut [f64], impulses: &[f64]| {
        for (row, &impulse) in rows.iter().zip(impulses) {
            for &(k, j) in row.jacobian() {
                v[k] += inv[k] * j * impulse;
            }
        }
    };
    let mut velocity = vec![0.; free.len()];
    // (J M^-1 J^T + C) lambda = -bias - J v_free
    let mut apply = |x: &[f64], y: &mut [f64]| {
        velocity.fill(0.);
        increment(&mut velocity, x);
        for ((out, row), &impulse) in y.iter_mut().zip(rows.iter()).zip(x) {
            *out = product(row, &velocity) + row.compliance * impulse;
        }
        Ok(())
    };
    let options = IterativeLsOptions {
        method,
        tolerance: Some(1e-12),
        ..Default::default()
    };
    let inv_diag = inverse_diagonal(&diagonal, options.precondition);
    let (impulses, report) = options
        .solve_operator(&mut apply, &rhs, &inv_diag, None)
        .map_err(|_| StepFailure::NoSolution)?;
    if !report.converged {
        return Err(StepFailure::NoSolution);
    }
    velocity.copy_from_slice(free);
    increment(&mut velocity, &impulses);
    for (row, impulse) in rows.iter_mut().zip(impulses) {
        row.lambda = impulse;
    }
    Ok(velocity)
}
