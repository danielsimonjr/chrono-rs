//! Harmonic response using a reusable sparse complex factorization.
use crate::linear::{ComplexLu, LinearError};
use std::f64::consts::TAU;

/// Factor `K − ω² M + i ω (alpha M + beta K)` at a frequency in Hz.
/// Use [ComplexLu::solve] for each complex load at this frequency.
///
/// Both matrices use zero-based triplets. Repeated coordinates add together.
/// Supply both triangles for symmetric matrices. General square matrices are
/// accepted without testing symmetry or positive definiteness. The entry
/// budget counts real nonzeros during LU factorization, including fill-in.
pub fn factor_sparse(
    size: usize,
    stiffness: &[(usize, usize, f64)],
    mass: &[(usize, usize, f64)],
    frequency: f64,
    alpha: f64,
    beta: f64,
    max_entries: usize,
) -> Result<ComplexLu, LinearError> {
    if size == 0
        || [frequency, alpha, beta]
            .iter()
            .any(|&v| !v.is_finite() || v < 0.)
    {
        return Err(LinearError::InvalidInput);
    }
    let omega = TAU * frequency;
    let inertia = omega * omega;
    if !inertia.is_finite() {
        return Err(LinearError::NumericalBreakdown);
    }
    // Feed both contributions directly into sparse assembly. In particular
    // the structural and mass matrices need not have matching sparsity.
    let loss = |factor: f64, value: f64| {
        if omega == 0. {
            0.
        } else {
            omega * (factor * value)
        }
    };
    let k = stiffness.iter().map(|&(i, j, v)| (i, j, v, loss(beta, v)));
    let m = mass
        .iter()
        .map(|&(i, j, v)| (i, j, -inertia * v, loss(alpha, v)));
    ComplexLu::from_triplets_with_limit(size, k.chain(m), max_entries)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nonsymmetric_dynamic_stiffness_and_complex_load() {
        // At omega = 2 the dynamic stiffness has rows
        // [2 + 4i, 1 + 0.5i] and [0, 3 + 3i].
        let lu = factor_sparse(
            2,
            &[(0, 0, 2.), (0, 1, 1.), (1, 1, 5.), (0, 0, 4.)],
            &[(0, 0, 1.), (1, 1, 0.5)],
            2. / TAU,
            0.5,
            0.25,
            16,
        )
        .unwrap();
        let (real, imaginary) = lu.solve(&[7.5, 3.], &[4., 9.]).unwrap();
        for (value, expected) in [real[0], real[1], imaginary[0], imaginary[1]]
            .into_iter()
            .zip([1., 2., -1., 1.])
        {
            assert!((value - expected).abs() < 1e-13);
        }
    }

    #[test]
    fn repeated_loads_match_dense_harmonic_solution() {
        let k = [(0, 0, 8.), (0, 1, -2.), (1, 0, -2.), (1, 1, 6.)];
        let m = [(0, 0, 1.), (1, 1, 2.)];
        let lu = factor_sparse(2, &k, &m, 0.4, 0.07, 0.03, 16).unwrap();
        for load in [[1., 0.], [-3., 4.]] {
            let reference = crate::harmonic::solve(
                &[8., -2., -2., 6.],
                &[1., 0., 0., 2.],
                &load,
                0.4,
                0.07,
                0.03,
            )
            .unwrap();
            let (real, imaginary) = lu.solve(&load, &[0.; 2]).unwrap();
            for i in 0..2 {
                assert!((real[i] - reference.real[i]).abs() < 1e-12);
                assert!((imaginary[i] - reference.imaginary[i]).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn static_sparse_system_exceeds_dense_size_and_respects_budget() {
        let n = 512;
        let k: Vec<_> = (0..n).map(|i| (i, i, 4.)).collect();
        let lu = factor_sparse(n, &k, &[], 0., 0., f64::MAX, 2 * n).unwrap();
        let (real, imaginary) = lu.solve(&vec![2.; n], &vec![0.; n]).unwrap();
        assert_eq!(real, vec![0.5; n]);
        assert_eq!(imaginary, vec![0.; n]);
        assert!(matches!(
            factor_sparse(n, &k, &[], 0., 0., 0., 2 * n - 1),
            Err(LinearError::StorageLimit)
        ));
    }

    #[test]
    fn invalid_inputs_and_undamped_resonance_are_rejected() {
        let unit = [(0, 0, 1.)];
        for (hz, alpha, beta) in [(-1., 0., 0.), (0., f64::NAN, 0.), (0., 0., -0.1)] {
            assert!(matches!(
                factor_sparse(1, &unit, &unit, hz, alpha, beta, 4),
                Err(LinearError::InvalidInput)
            ));
        }
        assert!(factor_sparse(1, &unit, &[(1, 0, 1.)], 0., 0., 0., 4).is_err());
        assert!(factor_sparse(1, &unit, &unit, f64::MAX, 0., 0., 4).is_err());
        assert!(matches!(
            factor_sparse(1, &unit, &unit, 1. / TAU, 0., 0., 4),
            Err(LinearError::NumericalBreakdown)
        ));
    }
}
