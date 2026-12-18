//! Active-set correction after a projected solve stalls on a small shaft assembly.
//! Rows already at an impulse bound stay there. The remaining multipliers
//! enforce equality, including the compliance term on the Schur diagonal.
use super::{initialize, Constraint};
use crate::dense::{Cholesky, MAX_DOF};

/// Attempt one active-set solve, leaving every impulse untouched on failure.
/// Only independent scalar bounds are supported, never Coulomb triples.
pub(crate) fn refine(
    inverse: &[f64],
    free: &[f64],
    constraints: &mut [Constraint],
    tolerance: f64,
) -> Option<Vec<f64>> {
    if constraints.len() > MAX_DOF || !tolerance.is_finite() || tolerance < 0. {
        return None;
    }
    let initial = initialize(inverse, free, constraints, true).ok()?;
    let mut unknown = Vec::new();
    let mut impulse = Vec::with_capacity(constraints.len());
    for (i, (c, &(diagonal, lambda))) in constraints.iter().zip(&initial.rows).enumerate() {
        if lambda != c.lower && lambda != c.upper {
            unknown.push((i, diagonal.sqrt()));
        }
        impulse.push(lambda);
    }
    let n = unknown.len();
    if n != 0 {
        // Scale to a unit diagonal before factoring. Bodies and shafts
        // can have very different inertias, especially across reductions.
        let mut matrix = vec![0.; n * n];
        let mut rhs = Vec::with_capacity(n);
        let mut delta = vec![0.; free.len()];
        for (i, &(id, scale)) in unknown.iter().enumerate() {
            let c = &constraints[id];
            rhs.push(-c.residual(&initial.velocity, impulse[id]).ok()? / scale);
            matrix[i * n + i] = 1.;
            c.increment(&mut delta, inverse, 1. / scale).ok()?;
            for (j, &(other, weight)) in unknown[..i].iter().enumerate() {
                let dot: f64 = constraints[other]
                    .jacobian
                    .iter()
                    .map(|&(k, x)| x * delta[k])
                    .sum();
                matrix[i * n + j] = dot / weight;
                matrix[j * n + i] = dot / weight;
            }
            for &(k, _) in &c.jacobian {
                delta[k] = 0.;
            }
        }
        let values = correction(&matrix, &rhs)?;
        for (&(id, scale), value) in unknown.iter().zip(values) {
            let c = &constraints[id];
            let lambda = impulse[id] + value / scale;
            if !lambda.is_finite() || lambda < c.lower || lambda > c.upper {
                return None;
            }
            impulse[id] = lambda;
        }
    }
    let mut velocity = free.to_vec();
    for (c, &lambda) in constraints.iter().zip(&impulse) {
        c.increment(&mut velocity, inverse, lambda).ok()?;
    }
    // A wrong guess about a sticking clutch must fail even when every
    // free row is satisfied. Check all projected residuals in original units.
    for ((c, &(diagonal, _)), &lambda) in constraints.iter().zip(&initial.rows).zip(&impulse) {
        let residual = c.residual(&velocity, lambda).ok()?;
        if c.violation(residual, diagonal, lambda) > tolerance {
            return None;
        }
    }
    for (c, lambda) in constraints.iter_mut().zip(impulse) {
        c.lambda = lambda;
    }
    Some(velocity)
}

fn correction(matrix: &[f64], rhs: &[f64]) -> Option<Vec<f64>> {
    let n = rhs.len();
    if let Ok(factor) = Cholesky::new(matrix) {
        // Reject tiny pivots that could yield large cancelling reactions.
        if (0..n).all(|i| factor.lower()[i * n + i].powi(2) > n as f64 * f64::EPSILON) {
            return factor.solve(rhs).ok();
        }
    }

    // Differential locks become redundant when all hubs are locked.
    // MINRES can solve a consistent singular system without requiring
    // unique reactions. The caller still checks every original row.
    let entries = matrix
        .iter()
        .enumerate()
        .filter_map(|(i, &x)| (x != 0.).then_some((i / n, i % n, x)));
    crate::linear::CsrMatrix::from_triplets(n, entries)
        .ok()?
        .solve_minres(rhs, 1e-9, n * 2)
        .ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scaled_rows_compliance_and_prescribed_impulses() {
        let mut rows = [
            Constraint::bounded(vec![(0, 1.)], 0., -2., -2.),
            Constraint::bilateral(vec![(0, 1.), (1, -1.)], 0.),
            Constraint::bilateral(vec![(1, 1e-4)], -1e-4),
        ];
        rows[1].lambda = 0.4;
        rows[2].lambda = 7.;
        rows[2].compliance = 1e-8;
        let v = refine(&[1., 0.5], &[6., 0.], &mut rows, 1e-12).unwrap();
        // v0 = 4 + lambda1, 2*v1 = -lambda1 + 1e-4*lambda2,
        // v0 = v1 and v1 + 1e-4*lambda2 = 1.
        for speed in v {
            assert!((speed - 1.25).abs() < 1e-12);
        }
        assert_eq!(rows[0].lambda, -2.);
        assert!((rows[2].lambda + 2500.).abs() < 1e-9);
    }

    #[test]
    fn duplicate_constraints_must_be_consistent() {
        let c = Constraint::bilateral(vec![(1, 1.), (0, -1.)], 0.);
        let mut rows = [c.clone(), c];
        let v = refine(&[1., 1.], &[2., 0.], &mut rows, 1e-10).unwrap();
        assert!(v.iter().all(|x| (*x - 1.).abs() < 1e-10));
        assert!(rows.iter().all(|r| (r.lambda - 0.5).abs() < 1e-10));
        rows[1].bias = 1.;
        let previous = rows.clone().map(|c| c.lambda);
        assert!(refine(&[1., 1.], &[2., 0.], &mut rows, 1e-10).is_none());
        assert_eq!(rows.map(|c| c.lambda), previous);
    }

    #[test]
    fn incorrect_active_set_or_exceeded_bounds_leave_impulses_intact() {
        let mut row = Constraint::bounded(vec![(0, 1.)], 0., -1., 1.);
        row.lambda = 1.;
        let mut rows = [row.clone()];
        assert!(refine(&[1.], &[3.], &mut rows, 1e-10).is_none());
        assert_eq!(rows[0].lambda, 1.);
        rows[0].lambda = 0.5;
        assert!(refine(&[1.], &[3.], &mut rows, 1e-10).is_none());
        assert_eq!(rows[0].lambda, 0.5);
        row.lambda = 0.;
        let mut redundant = [row.clone(), row];
        assert!(refine(&[1.], &[3.], &mut redundant, 1e-10).is_none());
        assert!(redundant.iter().all(|c| c.lambda == 0.));
    }
}
