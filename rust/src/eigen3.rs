// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Real symmetric eigensystems for spatial inertia and stress tensors.

/// Equivalent to ChMatrix33::SelfAdjointEigenSolve. Returns ascending
/// eigenvalues and right-handed orthonormal eigenvectors in the **columns** of a row-major
/// matrix. Signs and bases within repeated eigenspaces are arbitrary.
///
/// Uses the lower triangle after checking symmetry to 1e-12 times the largest
/// absolute entry. Returns None for invalid input or numerical breakdown.
pub fn symmetric_eigen(matrix: [[f64; 3]; 3]) -> Option<([f64; 3], [[f64; 3]; 3])> {
    let mut a = matrix;
    let mut axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let mut scale = 0_f64;
    for &x in matrix.iter().flatten() {
        if !x.is_finite() {
            return None;
        }
        scale = scale.max(x.abs());
    }
    let pairs = [(0, 1, 2), (0, 2, 1), (1, 2, 0)];
    for (p, q, _) in pairs {
        if (a[p][q] - a[q][p]).abs() > 1e-12 * scale {
            return None;
        }
        a[p][q] = a[q][p];
    }
    // Raise subnormal entries together when possible to avoid losing the
    // rotation updates to gradual underflow. The multiplier is exact.
    let boost = if scale < 1e-260 { 2_f64.powi(512) } else { 1. };
    if boost != 1. {
        a = a.map(|row| row.map(|x| x * boost));
    }
    // Cyclic Jacobi rotations annihilate the off-diagonal elements. With
    // three coordinates only one further entry per row needs rotating.
    for _ in 0..24 {
        let mut done = true;
        for (p, q, k) in pairs {
            let off = a[p][q];
            if off.abs() <= f64::EPSILON * f64::EPSILON * a[p][p].abs().max(a[q][q].abs()) {
                continue;
            }
            // An entry that cannot change either diagonal value is dropped: rotating it among
            // nearly equal diagonals would only move it to another off-diagonal position forever.
            let g = 100. * off.abs();
            if a[p][p].abs() + g == a[p][p].abs() && a[q][q].abs() + g == a[q][q].abs() {
                a[p][q] = 0.;
                a[q][p] = 0.;
                continue;
            }
            done = false;
            let gap = a[q][q] - a[p][p];
            // Scale only this pivot, preserving tiny independent blocks.
            // For opposite large diagonals halve before subtracting.
            let (d, b) = if gap.is_finite() {
                let norm = gap.abs().max(off.abs());
                (0.5 * (gap / norm), off / norm)
            } else {
                let half = 0.5 * a[q][q] - 0.5 * a[p][p];
                let norm = half.abs().max(off.abs());
                (half / norm, off / norm)
            };
            let t = b / (d + crate::math::hypot(d, b).copysign(d));
            let c = 1. / (1. + t * t).sqrt();
            let s = t * c;
            a[p][p] -= t * off;
            a[q][q] += t * off;
            a[p][q] = 0.;
            a[q][p] = 0.;
            for row in &mut axes {
                let (x, y) = (row[p], row[q]);
                row[p] = c * x - s * y;
                row[q] = s * x + c * y;
            }
            let (x, y) = (a[k][p], a[k][q]);
            a[k][p] = c * x - s * y;
            a[k][q] = s * x + c * y;
            a[p][k] = a[k][p];
            a[q][k] = a[k][q];
        }
        if done {
            // Sort by moments. Negate one column after each swap to preserve handedness.
            let mut moments = [a[0][0], a[1][1], a[2][2]].map(|x| x / boost);
            for (i, j) in [(0, 1), (1, 2), (0, 1)] {
                if moments[i] > moments[j] {
                    moments.swap(i, j);
                    for row in &mut axes {
                        row.swap(i, j);
                        row[i] = -row[i];
                    }
                }
            }
            return moments
                .into_iter()
                .all(f64::is_finite)
                .then_some((moments, axes));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::symmetric_eigen;

    #[test]
    fn nearly_equal_diagonals_with_sub_ulp_coupling_converge() {
        // Off-diagonal entries below the spacing of the diagonal values used to circulate without end.
        let b = [
            [1.0, 3.851859888774472e-34, -2.7755575615628914e-17],
            [3.851859888774472e-34, 1.0, -2.7755575615628914e-17],
            [-2.7755575615628914e-17, -2.7755575615628914e-17, 1.0],
        ];
        let (values, axes) = symmetric_eigen(b).expect("converges");
        assert!(values.iter().all(|v| (v - 1.).abs() < 1e-15));
        for i in 0..3 {
            for j in 0..3 {
                let dot: f64 = (0..3).map(|k| axes[k][i] * axes[k][j]).sum();
                assert!((dot - f64::from(i == j)).abs() < 1e-14);
            }
        }
    }
}
