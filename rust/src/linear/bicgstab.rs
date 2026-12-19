//! Right-preconditioned BiCGSTAB. The iterate is always in the original
//! coordinates, so convergence is tested against b - A x.
use super::{dot, norm, CsrMatrix, LinearError};
use LinearError::{NoConvergence, NumericalBreakdown};

fn residual(a: &CsrMatrix, b: &[f64], x: &[f64], r: &mut [f64]) -> Result<f64, LinearError> {
    a.multiply(x, r);
    for (ri, bi) in r.iter_mut().zip(b) {
        *ri = bi - *ri;
    }
    let size = norm(r);
    if !size.is_finite() || x.iter().any(|v| !v.is_finite()) {
        return Err(NumericalBreakdown);
    }
    Ok(size)
}

pub(super) fn solve(
    a: &CsrMatrix,
    b: &[f64],
    mut x: Vec<f64>,
    inv_diag: &[f64],
    target: f64,
    max_iterations: usize,
) -> Result<(Vec<f64>, usize), LinearError> {
    let n = b.len();
    let mut r = vec![0.; n];
    let mut size = residual(a, b, &x, &mut r)?;
    if size <= target {
        return Ok((x, 0));
    }
    let mut shadow = vec![0.; n];
    let mut p = vec![0.; n];
    let mut v = vec![0.; n];
    let mut y = vec![0.; n];
    let mut t = vec![0.; n];
    let mut previous = None;
    for iteration in 1..=max_iterations {
        let mut rho = dot(&shadow, &r);
        // Loss of biorthogonality with the shadow residual makes the
        // recurrence singular. Restart from the current residual instead.
        if rho.abs() <= f64::EPSILON * size {
            previous = None;
        }
        if let Some((last_rho, alpha, omega)) = previous {
            let beta: f64 = (rho / last_rho) * (alpha / omega);
            if !beta.is_finite() {
                return Err(NumericalBreakdown);
            }
            for i in 0..n {
                p[i] = r[i] + beta * (p[i] - omega * v[i]);
            }
        } else {
            // Scaling the shadow to unit norm avoids squaring a tiny
            // initial residual in rho.
            for i in 0..n {
                shadow[i] = r[i] / size;
            }
            rho = dot(&shadow, &r);
            p.copy_from_slice(&r);
        }
        for i in 0..n {
            y[i] = inv_diag[i] * p[i];
        }
        a.multiply(&y, &mut v);
        let alpha = rho / dot(&shadow, &v);
        if !alpha.is_finite() || alpha == 0. {
            return Err(NumericalBreakdown);
        }
        for i in 0..n {
            x[i] += alpha * y[i];
            r[i] -= alpha * v[i];
        }
        size = norm(&r);
        if !size.is_finite() {
            return Err(NumericalBreakdown);
        }
        if size > target {
            // Minimal residual correction. Use the unit direction t/||t||
            // to avoid overflow or underflow in the usual dot(t,t).
            for i in 0..n {
                y[i] = inv_diag[i] * r[i];
            }
            a.multiply(&y, &mut t);
            let length = norm(&t);
            if !length.is_finite() || length == 0. {
                return Err(NumericalBreakdown);
            }
            for ti in &mut t {
                *ti /= length;
            }
            let projection = dot(&t, &r);
            let omega = projection / length;
            if !omega.is_finite() || omega == 0. {
                return Err(NumericalBreakdown);
            }
            for i in 0..n {
                x[i] += omega * y[i];
                r[i] -= projection * t[i];
            }
            size = norm(&r);
            if !size.is_finite() {
                return Err(NumericalBreakdown);
            }
            previous = Some((rho, alpha, omega));
        }
        // Check both the intermediate BiCG solution and the stabilized
        // solution. Restart if roundoff made the recursive residual optimistic.
        if size <= target || iteration == max_iterations {
            size = residual(a, b, &x, &mut r)?;
            if size <= target {
                return Ok((x, iteration));
            }
            previous = None;
        }
    }
    Err(NoConvergence)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diagonal_right_preconditioner_solves_in_one_bicg_step() {
        let a = CsrMatrix::from_triplets(3, [(0, 0, 0.125), (1, 1, -4.), (2, 2, 1024.)]).unwrap();
        let (x, k) = solve(
            &a,
            &[0.5, 1., -1.],
            vec![2., 0., 0.],
            &[8., -0.25, 1. / 1024.],
            1e-14,
            1,
        )
        .unwrap();
        assert_eq!(k, 1);
        assert_eq!(x, [4., -0.25, -1. / 1024.]);
    }

    #[test]
    fn nonsymmetric_warm_start_and_iteration_limit() {
        let a = CsrMatrix::from_triplets(
            3,
            [
                (0, 0, 4.),
                (0, 1, -2.),
                (1, 1, 3.),
                (1, 2, 1.),
                (2, 0, 2.),
                (2, 2, 5.),
            ],
        )
        .unwrap();
        let b = [0., 0.5, -1.3];
        let inv = [0.25, 1. / 3., 0.2];
        let x0 = vec![0.05, 0.3, 0.];
        assert_eq!(
            solve(&a, &b, x0.clone(), &inv, 1e-12, 1),
            Err(NoConvergence)
        );
        let (x, k) = solve(&a, &b, x0, &inv, 1e-12, 10).unwrap();
        assert!((2..=10).contains(&k));
        let mut ax = [0.; 3];
        a.multiply(&x, &mut ax);
        assert!(norm(&[ax[0], ax[1] - 0.5, ax[2] + 1.3]) <= 1e-12);
        let (_, k) = solve(&a, &b, x, &inv, 1e-12, 1).unwrap();
        assert_eq!(k, 0);
    }

    #[test]
    fn stabilization_does_not_square_extreme_matrix_scales() {
        for scale in [1e-200, 1e200] {
            let a = CsrMatrix::from_triplets(2, [(0, 0, 2. * scale), (0, 1, scale), (1, 1, scale)])
                .unwrap();
            let (x, _) = solve(&a, &[1., 0.5], vec![0.; 2], &[1.; 2], 1e-12, 6).unwrap();
            assert!((x[0] * scale - 0.25).abs() < 1e-12);
            assert!((x[1] * scale - 0.5).abs() < 1e-12);
        }
    }

    #[test]
    fn singular_search_direction_is_a_breakdown() {
        let a = CsrMatrix::from_triplets(2, [(0, 0, 1.)]).unwrap();
        assert_eq!(
            solve(&a, &[0., 1.], vec![0.; 2], &[1.; 2], 1e-10, 3),
            Err(NumericalBreakdown)
        );
    }

    #[test]
    fn a_small_recursive_residual_does_not_imply_convergence() {
        // Multiplying either adjacent float around 1/237 by 237 misses 1.
        let a = CsrMatrix::from_triplets(1, [(0, 0, 237.)]).unwrap();
        assert_eq!(
            solve(&a, &[1.], vec![0.], &[1.], 1e-25, 1),
            Err(NoConvergence)
        );
    }
}
