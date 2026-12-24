//! Dense undamped vibration modes for small systems, including free-free
//! rigid modes as in Chrono's ChCmsAssembly. Eliminate prescribed degrees
//! of freedom before assembly. No damping or constraint multipliers.

use crate::{
    dense::{validate, Cholesky},
    linear::LinearError,
};
use std::f64::consts::TAU;

#[derive(Debug, Clone, PartialEq)]
pub struct Mode {
    /// Natural frequency in Hz.
    pub frequency: f64,
    /// Displacements in input order, normalized so that φᵀ M φ = 1.
    pub shape: Vec<f64>,
}

// Solve from the left and right to form A = L⁻¹ K L⁻ᵀ without inverting L.
fn transform(k: &[f64], l: &[f64], n: usize) -> Result<Vec<f64>, LinearError> {
    let mut a = k.to_vec();
    for i in 0..n {
        for j in 0..n {
            let mut v = a[i * n + j];
            for p in 0..i {
                v -= l[i * n + p] * a[p * n + j];
            }
            a[i * n + j] = v / l[i * n + i];
        }
    }
    for row in a.chunks_exact_mut(n) {
        for i in 0..n {
            let mut v = row[i];
            for p in 0..i {
                v -= l[i * n + p] * row[p];
            }
            row[i] = v / l[i * n + i];
            if !row[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
    }
    for i in 0..n {
        for j in 0..i {
            let avg = 0.5 * a[i * n + j] + 0.5 * a[j * n + i];
            a[i * n + j] = avg;
            a[j * n + i] = avg;
        }
    }
    Ok(a)
}

/// Eigenvectors of the symmetric row-major `n × n` matrix `a` as rows, and the
/// indices of its eigenvalues in ascending order (a stable sort, NaN last). The
/// sweeps leave the eigenvalue `i` in `a[i * n + i]`.
pub(crate) fn ascending_eigen(
    a: &mut [f64],
    n: usize,
) -> Result<(Vec<f64>, Vec<usize>), LinearError> {
    let vectors = diagonalize(a, n)?;
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&i, &j| a[i * n + i].total_cmp(&a[j * n + j]));
    Ok((vectors, order))
}

// Cyclic symmetric Jacobi sweeps. Store eigenvectors as rows for contiguous
// access when rotating a pair or back-substituting an individual mode.
fn diagonalize(a: &mut [f64], n: usize) -> Result<Vec<f64>, LinearError> {
    let mut vectors = vec![0.0; a.len()];
    for i in 0..n {
        vectors[i * n + i] = 1.0;
    }
    for _ in 0..64 {
        let mut changed = false;
        for p in 0..n {
            for q in p + 1..n {
                let off = a[p * n + q];
                let app = a[p * n + p];
                let aqq = a[q * n + q];
                if off.abs() <= f64::EPSILON * app.abs().sqrt() * aqq.abs().sqrt() {
                    continue;
                }
                changed = true;
                // Use the smaller rotation, avoiding cancellation for close eigenvalues.
                let delta = 0.5 * (aqq - app);
                let t = off / (delta + crate::math::hypot(delta, off).copysign(delta));
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;
                a[p * n + p] = app - t * off;
                a[q * n + q] = aqq + t * off;
                a[p * n + q] = 0.0;
                a[q * n + p] = 0.0;
                for j in 0..n {
                    let x = vectors[p * n + j];
                    let y = vectors[q * n + j];
                    vectors[p * n + j] = c * x - s * y;
                    vectors[q * n + j] = s * x + c * y;
                    if j == p || j == q {
                        continue;
                    }
                    let x = a[p * n + j];
                    let y = a[q * n + j];
                    a[p * n + j] = c * x - s * y;
                    a[q * n + j] = s * x + c * y;
                    a[j * n + p] = a[p * n + j];
                    a[j * n + q] = a[q * n + j];
                }
            }
        }
        if !changed {
            return Ok(vectors);
        }
    }
    Err(LinearError::NoConvergence)
}

/// Return the lowest `count` modes of K φ = ω² M φ in ascending frequency.
/// Inputs are full symmetric row-major matrices with dimension 1 through
/// 256. K must be positive semidefinite and M positive definite. Rigid
/// modes have zero frequency and count toward the requested total.
pub fn modes(stiffness: &[f64], mass: &[f64], count: usize) -> Result<Vec<Mode>, LinearError> {
    let n = validate(stiffness)?;
    if stiffness.len() != mass.len() || count == 0 || count > n {
        return Err(LinearError::InvalidInput);
    }
    let factor = Cholesky::new(mass)?;
    let l = factor.lower();
    let mut a = transform(stiffness, l, n)?;
    let scale = a.iter().map(|v| v.abs()).fold(0.0, f64::max);
    if scale > 0.0 {
        for v in &mut a {
            *v /= scale;
        }
    }
    let (vectors, order) = ascending_eigen(&mut a, n)?;
    let mut output = Vec::with_capacity(count);
    let zero_tolerance = 32.0 * f64::EPSILON * n as f64;
    for i in order {
        // Inspect every near-zero candidate before truncating so that a
        // rounded-up rigid mode cannot sort after a very soft elastic mode.
        if output.len() >= count && a[i * n + i] > zero_tolerance {
            break;
        }
        let mut shape = vectors[i * n..(i + 1) * n].to_vec();
        // Since the Jacobi vectors are orthogonal, solving Lᵀ φ = v
        // produces mutually mass-orthogonal unit modal vectors.
        let norm = shape.iter().map(|v| v * v).sum::<f64>().sqrt();
        for j in (0..n).rev() {
            let mut value = shape[j] / norm;
            for p in j + 1..n {
                value -= l[p * n + j] * shape[p];
            }
            shape[j] = value / l[j * n + j];
            if !shape[j].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        // Bound cancellation in the modal strain energy. A purely global
        // cutoff would erase weak springs next to much stiffer ones.
        let mut lambda = a[i * n + i];
        if lambda.abs() <= zero_tolerance && scale > 0.0 {
            let mut energy_bound = 0.0;
            for (j, row) in stiffness.chunks_exact(n).enumerate() {
                for (k, &value) in row.iter().enumerate() {
                    energy_bound += (shape[j] * value * shape[k]).abs();
                }
            }
            if lambda.abs() * scale <= zero_tolerance * energy_bound {
                lambda = 0.0;
            }
        }
        if lambda < 0.0 {
            return Err(LinearError::NotPositiveDefinite);
        }
        output.push(Mode {
            frequency: lambda.sqrt() * scale.sqrt() / TAU,
            shape,
        });
    }
    output.sort_by(|a, b| a.frequency.total_cmp(&b.frequency));
    output.truncate(count);
    Ok(output)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bilinear(x: &[f64], matrix: &[f64], y: &[f64]) -> f64 {
        x.iter()
            .zip(matrix.chunks_exact(y.len()))
            .map(|(xi, row)| xi * row.iter().zip(y).map(|(a, b)| a * b).sum::<f64>())
            .sum()
    }

    #[test]
    fn consistent_mass_modes_are_orthonormal_and_satisfy_eigenproblem() {
        let k = [6.0, -2.0, 0.0, -2.0, 5.0, -3.0, 0.0, -3.0, 3.0];
        let m = [4.0, 1.0, 0.0, 1.0, 4.0, 1.0, 0.0, 1.0, 2.0];
        let all = modes(&k, &m, 3).unwrap();
        assert_eq!(modes(&k, &m, 2).unwrap(), all[..2]);
        assert!(all
            .windows(2)
            .all(|pair| pair[0].frequency < pair[1].frequency));
        for (i, mode) in all.iter().enumerate() {
            for (j, other) in all.iter().enumerate() {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!((bilinear(&mode.shape, &m, &other.shape) - expected).abs() < 1e-12);
                let mut basis = [0.0; 3];
                basis[j] = 1.0;
                let residual = bilinear(&basis, &k, &mode.shape)
                    - (TAU * mode.frequency).powi(2) * bilinear(&basis, &m, &mode.shape);
                assert!(residual.abs() < 1e-12);
            }
        }
    }

    #[test]
    fn free_spring_has_one_rigid_mode_and_one_axial_mode() {
        let modes = modes(&[6.0, -6.0, -6.0, 6.0], &[2.0, 0.0, 0.0, 3.0], 2).unwrap();
        assert_eq!(modes[0].frequency, 0.0);
        assert!((modes[0].shape[0] - modes[0].shape[1]).abs() < 1e-12);
        assert!((modes[1].frequency - 5.0_f64.sqrt() / TAU).abs() < 1e-12);
    }

    #[test]
    fn distinct_stiffness_scales_retain_the_soft_mode() {
        let modes = modes(&[1e-20, 0.0, 0.0, 1.0], &[1.0, 0.0, 0.0, 1.0], 1).unwrap();
        assert!((modes[0].frequency * TAU - 1e-10).abs() < 1e-22);
    }

    #[test]
    fn uniform_free_chain_matches_analytic_spectrum() {
        let n = 16;
        let mut k = vec![0.0; n * n];
        let mut m = k.clone();
        for i in 0..n {
            m[i * n + i] = 1.0;
            if i > 0 {
                k[i * n + i] += 1.0;
                k[(i - 1) * n + i - 1] += 1.0;
                k[i * n + i - 1] = -1.0;
                k[(i - 1) * n + i] = -1.0;
            }
        }
        let all = modes(&k, &m, n).unwrap();
        for (i, mode) in all.iter().enumerate() {
            let omega = 2.0 * (std::f64::consts::PI * i as f64 / (2 * n) as f64).sin();
            assert!((mode.frequency * TAU - omega).abs() < 1e-12);
        }
    }

    #[test]
    fn rejects_invalid_dimensions_indefinite_and_nonsymmetric_inputs() {
        assert_eq!(
            modes(&[1.0], &[0.0], 1),
            Err(LinearError::NotPositiveDefinite)
        );
        assert_eq!(
            modes(&[-1.0], &[1.0], 1),
            Err(LinearError::NotPositiveDefinite)
        );
        assert_eq!(modes(&[1.0], &[1.0], 2), Err(LinearError::InvalidInput));
        assert_eq!(
            modes(&[1.0, 1.0], &[1.0, 1.0], 1),
            Err(LinearError::InvalidInput)
        );
        assert_eq!(
            modes(&[f64::NAN], &[1.0], 1),
            Err(LinearError::InvalidInput)
        );
        assert_eq!(
            modes(&[1.0, 1.0, 0.0, 1.0], &[1.0, 0.0, 0.0, 1.0], 1),
            Err(LinearError::NotSymmetric)
        );
    }
}
