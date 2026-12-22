//! Polar decomposition `M = Q S` of a general 3 x 3 matrix, following
//! `chrono::fea::ChPolarDecomposition` and the `PolarDecomposition` class it
//! wraps (Shoemake, Graphics Gems IV, as adapted in VEGA).
//!
//! The iteration is Higham's scaled Newton method on the transpose of `M`:
//! each step averages the iterate with the inverse of its transpose, both
//! scaled by `gamma = sqrt(sqrt(|adj|_1 |adj|_inf / (|M|_1 |M|_inf)) / |det|)`.
//! It stops when the one-norm of the change is not larger than `tolerance`
//! times the one-norm of the new iterate. Matrices are dimensionless and
//! row-major. `det(Q)` has the sign of `det(M)`, so a reflection gives an
//! orthogonal `Q` with determinant -1.

/// Row-major 3 x 3 matrix.
pub type Matrix3 = [[f64; 3]; 3];

/// Tolerance that `ChPolarDecomposition::Compute` passes to the iteration,
/// whatever its own `tolerance` argument is.
pub const COMPILED_TOLERANCE: f64 = 1e-6;

/// Iteration limit. The C++ loop has none; scaled Newton converges in fewer
/// than twenty steps for every finite non-singular matrix.
pub const MAX_ITERATIONS: usize = 100;

/// Result of [`polar_decomposition`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Polar {
    /// Orthogonal factor.
    pub q: Matrix3,
    /// Symmetric factor `Q^T M`, symmetrized.
    pub s: Matrix3,
    /// Determinant of the last iterate before its update, as Chrono returns
    /// it. Its sign is the sign of `det(M)`; its magnitude is near one only
    /// once the iteration has converged.
    pub det: f64,
}

/// Options of [`polar_decomposition`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options {
    /// Relative stopping tolerance, positive.
    pub tolerance: f64,
    /// Reproduce the compiled `ChPolarDecomposition::Compute`: it ignores
    /// `tolerance` and always iterates to [`COMPILED_TOLERANCE`]
    /// (ChPolarDecomposition.h:104), and for a singular iterate it prints a
    /// warning and returns `Q = M`, `S = sym(M^T M)` with `det = 0`
    /// (ChPolarDecomposition.cpp:61). Without the option a singular matrix
    /// is rejected.
    pub compiled_quirks: bool,
}

impl Default for Options {
    /// The default tolerance of `ChPolarDecomposition::Compute`.
    fn default() -> Self {
        Self {
            tolerance: COMPILED_TOLERANCE,
            compiled_quirks: false,
        }
    }
}

fn one_norm(a: &[f64; 9]) -> f64 {
    (0..3).fold(0.0, |norm, i| {
        let sum = a[i].abs() + a[i + 3].abs() + a[i + 6].abs();
        if sum > norm {
            sum
        } else {
            norm
        }
    })
}

fn inf_norm(a: &[f64; 9]) -> f64 {
    (0..3).fold(0.0, |norm, i| {
        let sum = a[3 * i].abs() + a[3 * i + 1].abs() + a[3 * i + 2].abs();
        if sum > norm {
            sum
        } else {
            norm
        }
    })
}

fn cross(a: &[f64], b: &[f64]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// `ChPolarDecomposition::Compute`: factor `m` as `Q S`. Returns `None` for
/// a non-finite entry, a tolerance that is not positive and finite, a
/// singular matrix (unless `compiled_quirks`) or no convergence within
/// [`MAX_ITERATIONS`].
pub fn polar_decomposition(m: &Matrix3, options: Options) -> Option<Polar> {
    let tolerance = if options.compiled_quirks {
        COMPILED_TOLERANCE
    } else {
        options.tolerance
    };
    if !(tolerance.is_finite() && tolerance > 0.0) || !m.iter().flatten().all(|x| x.is_finite()) {
        return None;
    }
    let flat: [f64; 9] = std::array::from_fn(|k| m[k / 3][k % 3]);
    // Mk = M^T
    let mut mk: [f64; 9] = std::array::from_fn(|k| flat[3 * (k % 3) + k / 3]);
    let mut m_one = one_norm(&mk);
    let mut m_inf = inf_norm(&mk);
    let mut det;
    let mut iterations = 0;
    loop {
        let mut adj = [0.0; 9];
        adj[0..3].copy_from_slice(&cross(&mk[3..6], &mk[6..9]));
        adj[3..6].copy_from_slice(&cross(&mk[6..9], &mk[0..3]));
        adj[6..9].copy_from_slice(&cross(&mk[0..3], &mk[3..6]));
        det = mk[0] * adj[0] + mk[1] * adj[1] + mk[2] * adj[2];
        if det == 0.0 {
            if options.compiled_quirks {
                break;
            }
            return None;
        }
        let gamma = ((one_norm(&adj) * inf_norm(&adj) / (m_one * m_inf)).sqrt() / det.abs()).sqrt();
        let g1 = gamma * 0.5;
        let g2 = 0.5 / (gamma * det);
        let mut change = [0.0; 9];
        for i in 0..9 {
            change[i] = mk[i];
            mk[i] = g1 * mk[i] + g2 * adj[i];
            change[i] -= mk[i];
        }
        let e_one = one_norm(&change);
        m_one = one_norm(&mk);
        m_inf = inf_norm(&mk);
        iterations += 1;
        let threshold = m_one * tolerance;
        if e_one <= threshold || e_one.is_nan() || threshold.is_nan() {
            break;
        }
        if iterations >= MAX_ITERATIONS {
            return None;
        }
    }
    let q: Matrix3 = std::array::from_fn(|i| std::array::from_fn(|j| mk[3 * j + i]));
    let mut s = [[0.0; 3]; 3];
    for (i, row) in s.iter_mut().enumerate() {
        for (j, value) in row.iter_mut().enumerate() {
            for k in 0..3 {
                *value += mk[3 * i + k] * flat[3 * k + j];
            }
        }
    }
    for i in 0..3 {
        for j in i..3 {
            let mean = 0.5 * (s[i][j] + s[j][i]);
            s[i][j] = mean;
            s[j][i] = mean;
        }
    }
    let result = Polar { q, s, det };
    (result
        .q
        .iter()
        .chain(&result.s)
        .flatten()
        .all(|x| x.is_finite())
        && det.is_finite())
    .then_some(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn product(a: &Matrix3, b: &Matrix3) -> Matrix3 {
        std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
    }

    #[test]
    fn rotation_times_stretch_is_recovered() {
        let (c, s) = (0.3f64.cos(), 0.3f64.sin());
        let r = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
        let u = [[2.0, 0.1, 0.0], [0.1, 1.0, 0.2], [0.0, 0.2, 0.5]];
        let m = product(&r, &u);
        let tight = Options {
            tolerance: 1e-14,
            ..Options::default()
        };
        let p = polar_decomposition(&m, tight).unwrap();
        for i in 0..3 {
            for j in 0..3 {
                assert!((p.q[i][j] - r[i][j]).abs() < 1e-14);
                assert!((p.s[i][j] - u[i][j]).abs() < 1e-14);
            }
        }
        assert!((p.det - 1.0).abs() < 1e-12);
    }

    #[test]
    fn symmetric_factor_is_exactly_symmetric() {
        // Each Newton iterate X makes X^T M symmetric in exact arithmetic, so
        // Q^T M differs from its transpose only by rounding; Chrono averages
        // S with its transpose to remove it.
        let mut rounded = 0;
        for k in 0..20 {
            let x = f64::from(k);
            let m = [
                [1.0 + 0.1 * x, 2.0, 0.5 - 0.03 * x],
                [-0.3, 1.5 + 0.7 * x.sin(), 0.2],
                [0.4 * x.cos(), -0.7, 2.0 + 0.01 * x * x],
            ];
            let p = polar_decomposition(&m, Options::default()).unwrap();
            let qtm: Matrix3 = std::array::from_fn(|i| {
                std::array::from_fn(|j| (0..3).map(|k| p.q[k][i] * m[k][j]).sum())
            });
            for i in 0..3 {
                for j in 0..3 {
                    assert_eq!(p.s[i][j], p.s[j][i]);
                    // Same products in the same order as Chrono.
                    assert_eq!(p.s[i][j], 0.5 * (qtm[i][j] + qtm[j][i]));
                    rounded += usize::from(qtm[i][j] != qtm[j][i]);
                }
            }
        }
        // The averaging matters: some products are not symmetric as rounded.
        assert!(rounded > 0);
    }

    #[test]
    fn reflection_keeps_negative_determinant() {
        let m = [[-2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 3.0]];
        let p = polar_decomposition(&m, Options::default()).unwrap();
        assert_eq!(p.q, [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        assert_eq!(p.s, [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 3.0]]);
        assert!(p.det < 0.0);
    }

    #[test]
    fn rejects_singular_non_finite_and_bad_tolerance() {
        let singular = [[1.0, 2.0, 3.0], [2.0, 4.0, 6.0], [0.0, 1.0, 0.0]];
        assert!(polar_decomposition(&singular, Options::default()).is_none());
        let mut bad = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for tolerance in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let o = Options {
                tolerance,
                compiled_quirks: false,
            };
            assert!(polar_decomposition(&bad, o).is_none());
        }
        bad[1][2] = f64::NAN;
        assert!(polar_decomposition(&bad, Options::default()).is_none());
    }

    #[test]
    fn compiled_quirks_return_the_input_for_a_singular_matrix() {
        let m = [[1.0, 2.0, 3.0], [2.0, 4.0, 6.0], [0.0, 1.0, 0.0]];
        let quirks = Options {
            tolerance: 1.0,
            compiled_quirks: true,
        };
        let p = polar_decomposition(&m, quirks).unwrap();
        assert_eq!(p.q, m);
        assert_eq!(p.det, 0.0);
        let mtm: Matrix3 = std::array::from_fn(|i| {
            std::array::from_fn(|j| (0..3).map(|k| m[k][i] * m[k][j]).sum())
        });
        assert_eq!(p.s, mtm);
    }
}
