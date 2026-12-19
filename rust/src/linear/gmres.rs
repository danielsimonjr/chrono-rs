//! Restarted GMRES on A D⁻¹. Right preconditioning keeps the residual in
//! the original coordinates, even for highly disparate diagonal entries.
use super::{dot, norm, CsrMatrix, LinearError};
use LinearError::{NoConvergence, NumericalBreakdown};

/// Apply the existing Givens rotations to the newest Hessenberg column,
/// then eliminate its subdiagonal. Store only the upper triangular part.
fn rotate(
    column: &mut [f64],
    subdiagonal: f64,
    rotations: &mut Vec<(f64, f64)>,
    rhs: &mut Vec<f64>,
) -> Result<(), LinearError> {
    for (i, &(c, s)) in rotations.iter().enumerate() {
        let (x, y) = (column[i], column[i + 1]);
        column[i] = c * x + s * y;
        column[i + 1] = c * y - s * x;
    }
    let j = rotations.len();
    let pivot = column[j].hypot(subdiagonal);
    if !pivot.is_finite() || pivot == 0. {
        return Err(NumericalBreakdown);
    }
    let (c, s) = (column[j] / pivot, subdiagonal / pivot);
    rotations.push((c, s));
    column[j] = pivot;
    rhs.push(-s * rhs[j]);
    rhs[j] *= c;
    Ok(())
}

/// Solve R y = g in place by columns, then apply x ← x + D⁻¹ V y.
fn update(
    x: &mut [f64],
    inv_diag: &[f64],
    basis: &[Vec<f64>],
    triangular: &[Vec<f64>],
    rhs: &mut [f64],
    work: &mut [f64],
) -> Result<(), LinearError> {
    work.fill(0.);
    for (j, col) in triangular.iter().enumerate().rev() {
        let y = rhs[j] / col[j];
        for i in 0..j {
            rhs[i] -= col[i] * y;
        }
        for (p, v) in work.iter_mut().zip(&basis[j]) {
            *p += y * v;
        }
    }
    for i in 0..x.len() {
        x[i] += inv_diag[i] * work[i];
        if !x[i].is_finite() {
            return Err(NumericalBreakdown);
        }
    }
    Ok(())
}

pub(super) fn solve(
    a: &CsrMatrix,
    b: &[f64],
    mut x: Vec<f64>,
    inv_diag: &[f64],
    target: f64,
    max_iterations: usize,
    restart: usize,
) -> Result<(Vec<f64>, usize), LinearError> {
    let mut work = vec![0.; b.len()];
    let mut scaled = vec![0.; b.len()];
    // Grow storage only as the Krylov space grows, then reuse it across
    // restarts. A large restart limit need not force an upfront allocation.
    let mut basis: Vec<Vec<f64>> = Vec::new();
    let mut triangular: Vec<Vec<f64>> = Vec::new();
    let mut rhs = Vec::new();
    let mut rotations = Vec::new();
    let mut iterations = 0;
    loop {
        // Recompute at every restart, including an early restart triggered
        // by a small projected residual. Never accept the estimate alone.
        a.multiply(&x, &mut work);
        for (r, value) in work.iter_mut().zip(b) {
            *r = value - *r;
        }
        let beta = norm(&work);
        if !beta.is_finite() {
            return Err(NumericalBreakdown);
        }
        if beta <= target {
            return Ok((x, iterations));
        }
        if iterations == max_iterations {
            return Err(NoConvergence);
        }

        rhs.clear();
        rhs.push(beta);
        rotations.clear();
        let mut length = beta;
        let steps = restart.min(max_iterations - iterations);
        for j in 0..steps {
            if j == basis.len() {
                basis.push(vec![0.; b.len()]);
                triangular.push(vec![0.; j + 1]);
            }
            for i in 0..scaled.len() {
                basis[j][i] = work[i] / length;
                scaled[i] = basis[j][i] * inv_diag[i];
            }
            a.multiply(&scaled, &mut work);
            let before = norm(&work);
            if !before.is_finite() || before == 0. {
                return Err(NumericalBreakdown);
            }

            // Modified Gram-Schmidt with a second pass when cancellation
            // has removed a substantial fraction of the vector's norm.
            let col = &mut triangular[j];
            col.fill(0.);
            for _ in 0..2 {
                for (h, v) in col.iter_mut().zip(&basis) {
                    let projection = dot(v, &work);
                    *h += projection;
                    for (w, vi) in work.iter_mut().zip(v) {
                        *w -= projection * vi;
                    }
                }
                length = norm(&work);
                if length > 0.7 * before {
                    break;
                }
            }
            rotate(col, length, &mut rotations, &mut rhs)?;
            iterations += 1;
            // An invariant Krylov subspace can mean exact convergence.
            // Form the candidate before deciding whether to continue.
            if rhs[j + 1].abs() <= target || length <= f64::EPSILON * before {
                break;
            }
        }
        update(
            &mut x,
            inv_diag,
            &basis,
            &triangular[..rotations.len()],
            &mut rhs,
            &mut work,
        )?;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jacobi_solves_scaled_diagonal_in_one_iteration_from_nonzero_guess() {
        let a = CsrMatrix::from_triplets(3, [(0, 0, 0.125), (1, 1, -4.), (2, 2, 1024.)]).unwrap();
        let (x, iterations) = solve(
            &a,
            &[1., 2., 3.],
            vec![1., 1., 0.],
            &[8., -0.25, 1. / 1024.],
            1e-13,
            3,
            3,
        )
        .unwrap();
        assert_eq!(iterations, 1);
        for (xi, exact) in x.iter().zip([8., -0.5, 3. / 1024.]) {
            assert!((xi - exact).abs() < 1e-13);
        }
    }

    #[test]
    fn restarted_nonsymmetric_iteration_meets_true_residual_and_budget() {
        let a = CsrMatrix::from_triplets(
            4,
            [
                (0, 0, 4.),
                (0, 1, 1.),
                (1, 1, 3.),
                (1, 2, -1.),
                (2, 2, 2.),
                (2, 3, 0.5),
                (3, 0, 1.),
                (3, 3, 5.),
            ],
        )
        .unwrap();
        let b = [6., 3., 8., 21.];
        let run = |limit| {
            solve(
                &a,
                &b,
                vec![0.5; 4],
                &[0.25, 1. / 3., 0.5, 0.2],
                1e-11,
                limit,
                2,
            )
        };
        assert_eq!(run(3), Err(NoConvergence));
        let (x, iterations) = run(64).unwrap();
        assert!(iterations > 3 && iterations <= 64);
        let mut ax = [0.; 4];
        a.multiply(&x, &mut ax);
        assert!(norm(&std::array::from_fn::<_, 4, _>(|i| b[i] - ax[i])) <= 1e-11);
        assert_eq!(run(iterations - 1), Err(NoConvergence));
        assert_eq!(run(iterations).unwrap().1, iterations);
    }

    #[test]
    fn projected_zero_does_not_override_true_residual() {
        // No representable solution gives an exact floating-point product.
        let a = CsrMatrix::from_triplets(1, [(0, 0, 49.)]).unwrap();
        assert_eq!(
            solve(&a, &[1.], vec![0.], &[1.], 1e-20, 1, 1),
            Err(NoConvergence)
        );
    }

    #[test]
    fn zero_pivot_can_rotate_but_zero_operator_breaks_down() {
        let rotation = CsrMatrix::from_triplets(2, [(0, 1, -1.), (1, 0, 1.)]).unwrap();
        let zero = CsrMatrix::from_triplets(2, []).unwrap();
        let run = |matrix| solve(matrix, &[1., 0.], vec![0.; 2], &[1.; 2], 1e-13, 2, 2);
        assert_eq!(run(&rotation), Ok((vec![0., -1.], 2)));
        assert_eq!(run(&zero), Err(NumericalBreakdown));
    }
}
