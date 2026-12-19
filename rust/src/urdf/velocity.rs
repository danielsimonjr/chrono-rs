//! Joint velocities with dry friction and independent box bounds.
use super::Result;

/// Minimize ½ vᵀMv − rhsᵀv + Σ frictionᵢ |vᵢ| over the velocity bounds.
/// The caller checks positive definiteness of the reduced mass matrix.
pub(super) fn solve(
    matrix: &[f64],
    rhs: &[f64],
    friction: &[f64],
    bounds: &[(f64, f64)],
    initial: &[f64],
) -> Result<Vec<f64>> {
    let n = rhs.len();
    if n.checked_mul(n) != Some(matrix.len())
        || friction.len() != n
        || bounds.len() != n
        || initial.len() != n
        || !matrix
            .iter()
            .chain(rhs)
            .chain(initial)
            .all(|v| v.is_finite())
        || friction.iter().any(|&f| !f.is_finite() || f < 0.)
        || bounds.iter().any(|&(lo, hi)| {
            lo.is_nan() || hi.is_nan() || lo > hi || lo == f64::INFINITY || hi == f64::NEG_INFINITY
        })
        || (0..n).any(|i| matrix[i * n + i] <= 0.)
    {
        return Err("invalid joint velocity system".into());
    }
    let mut velocity: Vec<_> = initial
        .iter()
        .zip(bounds)
        .map(|(&v, &(lo, hi))| v.clamp(lo, hi))
        .collect();

    // With all other coordinates fixed, the exact minimizer is a scalar
    // soft threshold followed by projection onto the feasible interval.
    let minimize = |i: usize, v: &[f64]| -> Result<f64> {
        let row = &matrix[i * n..(i + 1) * n];
        let mut load = rhs[i];
        for (j, &m) in row.iter().enumerate() {
            if j != i {
                load -= m * v[j];
            }
        }
        if !load.is_finite() {
            return Err("joint velocity residual overflow".into());
        }
        let drive = (load.abs() - friction[i]).max(0.).copysign(load);
        let (lo, hi) = bounds[i];
        let next = (drive / row[i]).clamp(lo, hi);
        if !next.is_finite() {
            return Err("joint velocity overflow".into());
        }
        Ok(next)
    };

    const MAX_SWEEPS: usize = 10_000;
    const TOLERANCE: f64 = 1e-12;
    for _ in 0..MAX_SWEEPS {
        for i in 0..n {
            velocity[i] = minimize(i, &velocity)?;
        }
        // A later update can undo an earlier one. Evaluate the projected,
        // diagonal-scaled residual at the same final iterate for every row.
        // Scale per coordinate so a fast joint cannot mask a slow one.
        let mut converged = true;
        for (i, &v) in velocity.iter().enumerate() {
            let next = minimize(i, &velocity)?;
            let scale = 1.0_f64.max(v.abs()).max(next.abs());
            if (next - v).abs() > TOLERANCE * scale {
                converged = false;
                break;
            }
        }
        if converged {
            return Ok(velocity);
        }
    }
    Err("joint velocity solver failed to converge".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    const FREE: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);

    #[test]
    fn friction_sticks_at_threshold_and_subtracts_sliding_impulse() {
        for (load, target) in [
            (-5., -1.5),
            (-2., 0.),
            (0., 0.),
            (1., 0.),
            (2., 0.),
            (6., 2.),
        ] {
            assert_eq!(
                solve(&[2.], &[load], &[2.], &[FREE], &[10.]).unwrap(),
                [target]
            );
        }
    }

    #[test]
    fn coupled_rows_converge_after_clamping_and_sticking() {
        // At v = (1, -2, 0), rhs - Mv = (3, -1, -0.5). Row 1 is at
        // its upper bound, row 2 slides, row 3 sticks within its threshold.
        let matrix = [4., 1., 0., 1., 3., 1., 0., 1., 2.];
        let bounds = [(0., 1.), FREE, FREE];
        for initial in [[0.; 3], [-10., 3., 5.]] {
            let v = solve(&matrix, &[5., -6., -2.5], &[1., 1., 1.], &bounds, &initial).unwrap();
            assert_eq!(v[0], 1.);
            assert!((v[1] + 2.).abs() < 1e-11);
            assert_eq!(v[2], 0.);
        }
    }

    #[test]
    fn coupled_free_solution_is_invariant_to_matrix_scale() {
        for scale in [1e-18, 1., 1e18] {
            let matrix = [2., 1., 1., 2.].map(|m| m * scale);
            let v = solve(&matrix, &[0., 3. * scale], &[0.; 2], &[FREE; 2], &[0.; 2]).unwrap();
            assert!((v[0] + 1.).abs() < 1e-11 && (v[1] - 2.).abs() < 1e-11);
        }
    }

    #[test]
    fn finite_and_one_sided_velocity_limits_override_unconstrained_solution() {
        let bound = |lo, hi| solve(&[1.], &[0.], &[1.], &[(lo, hi)], &[0.]).unwrap()[0];
        assert_eq!(bound(1., f64::INFINITY), 1.);
        assert_eq!(bound(f64::NEG_INFINITY, -1.), -1.);
        assert_eq!(bound(0.5, 0.5), 0.5);
        assert!(solve(&[], &[], &[], &[], &[]).unwrap().is_empty());
    }

    #[test]
    fn invalid_data_and_nonconvergence_return_errors() {
        let run = |bounds| solve(&[1.], &[0.], &[0.], &[bounds], &[0.]);
        assert!(run((2., 1.)).is_err());
        assert!(run((f64::NAN, 2.)).is_err());
        assert!(run((f64::INFINITY, f64::INFINITY)).is_err());
        assert!(solve(&[1.], &[0.], &[-1.], &[FREE], &[0.]).is_err());
        assert!(solve(&[1.], &[0.], &[0.], &[FREE], &[]).is_err());
        let matrix = [1., 0.999999, 0.999999, 1.];
        let failure = solve(&matrix, &[1., -1.], &[0.; 2], &[FREE; 2], &[0.; 2]).unwrap_err();
        assert!(failure.contains("converge"));
    }
}
