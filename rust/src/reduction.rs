//! Linear modal superposition, using the dynamic-mode projection in
//! `src/chrono_modal/ChCmsAssembly.cpp`. All coordinates are represented by
//! retained vibration modes. No boundary or static correction modes are added.

use crate::{
    dense::{self, Cholesky},
    linear::LinearError,
    modal::Mode,
};
use std::f64::consts::TAU;

/// Reusable basis for mass-normalized modes of an undamped linear system.
/// Modal coordinates retain the order of the supplied modes.
#[derive(Clone, Debug)]
pub struct Reduction {
    // Store a row per mode for both projections: Φᵀ and ΦᵀM.
    basis: Vec<Vec<f64>>,
    weighted: Vec<Vec<f64>>,
    stiffness: Vec<f64>,
}

/// The dot product of two slices, or a numerical breakdown when it is not finite. Shared with [crate::cms].
pub(crate) fn dot(a: &[f64], b: &[f64]) -> Result<f64, LinearError> {
    let value: f64 = a.iter().zip(b).map(|(x, y)| x * y).sum();
    value
        .is_finite()
        .then_some(value)
        .ok_or(LinearError::NumericalBreakdown)
}

impl Reduction {
    /// Construct from a nonempty subset of eigenmodes and a symmetric,
    /// positive definite, row-major mass matrix. Each entry of ΦᵀMΦ must
    /// agree with the identity to within 1e-8. Frequencies are in Hz.
    pub fn new(modes: &[Mode], mass: &[f64]) -> Result<Self, LinearError> {
        let n = dense::validate(mass)?;
        if modes.is_empty()
            || modes.len() > n
            || modes.iter().any(|mode| {
                mode.shape.len() != n
                    || !mode.frequency.is_finite()
                    || mode.frequency < 0.
                    || !mode.shape.iter().all(|x| x.is_finite())
            })
        {
            return Err(LinearError::InvalidInput);
        }
        Cholesky::new(mass)?;

        let mut weighted = Vec::with_capacity(modes.len());
        let mut stiffness = Vec::with_capacity(modes.len());
        for (i, mode) in modes.iter().enumerate() {
            let lambda = (TAU * mode.frequency).powi(2);
            if !lambda.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            let mut row = vec![0.; n];
            for (phi, mass_row) in mode.shape.iter().zip(mass.chunks_exact(n)) {
                for (entry, value) in row.iter_mut().zip(mass_row) {
                    *entry += phi * value;
                }
            }
            for (j, other) in modes.iter().enumerate() {
                let target = if i == j { 1. } else { 0. };
                if (dot(&row, &other.shape)? - target).abs() > 1e-8 {
                    return Err(LinearError::InvalidInput);
                }
            }
            weighted.push(row);
            stiffness.push(lambda);
        }
        let basis = modes.iter().map(|m| m.shape.clone()).collect();
        Ok(Self {
            basis,
            weighted,
            stiffness,
        })
    }

    fn project(rows: &[Vec<f64>], full: &[f64]) -> Result<Vec<f64>, LinearError> {
        if full.len() != rows[0].len() || !full.iter().all(|x| x.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        rows.iter().map(|row| dot(row, full)).collect()
    }

    /// Project displacements, velocities or accelerations as q = ΦᵀM x.
    /// Expanding a truncated state gives its mass-orthogonal approximation.
    pub fn project_state(&self, full: &[f64]) -> Result<Vec<f64>, LinearError> {
        Self::project(&self.weighted, full)
    }

    /// Project physical forces as f = ΦᵀF, preserving virtual work.
    pub fn project_load(&self, full: &[f64]) -> Result<Vec<f64>, LinearError> {
        Self::project(&self.basis, full)
    }

    /// Reconstruct full coordinates as x = Φ q.
    pub fn expand(&self, reduced: &[f64]) -> Result<Vec<f64>, LinearError> {
        if reduced.len() != self.basis.len() || !reduced.iter().all(|x| x.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let mut full = vec![0.; self.basis[0].len()];
        for (mode, q) in self.basis.iter().zip(reduced) {
            for (x, phi) in full.iter_mut().zip(mode) {
                *x += phi * q;
            }
        }
        if !full.iter().all(|x| x.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(full)
    }

    /// Dense row-major (stiffness, mass) of the retained modes. For a
    /// mass-orthonormal eigenbasis these are diag((2πf)²) and the identity.
    pub fn matrices(&self) -> (Vec<f64>, Vec<f64>) {
        let n = self.basis.len();
        let mut k = vec![0.; n * n];
        let mut m = vec![0.; n * n];
        for (i, &lambda) in self.stiffness.iter().enumerate() {
            k[i * n + i] = lambda;
            m[i * n + i] = 1.;
        }
        (k, m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // M = [[2,1],[1,2]], K = [[2,-2],[-2,2]].
    const MASS: [f64; 4] = [2., 1., 1., 2.];
    fn modes() -> [Mode; 2] {
        let a = 1. / 6_f64.sqrt();
        let b = 1. / 2_f64.sqrt();
        [
            Mode {
                frequency: 0.,
                shape: vec![a, a],
            },
            Mode {
                frequency: 2. / TAU,
                shape: vec![b, -b],
            },
        ]
    }

    fn near(x: f64, y: f64) {
        assert!((x - y).abs() < 1e-12, "{x} versus {y}");
    }

    #[test]
    fn full_basis_preserves_dynamics() {
        let eigenvectors = crate::modal::modes(&[2., -2., -2., 2.], &MASS, 2).unwrap();
        let model = Reduction::new(&eigenvectors, &MASS).unwrap();
        let x = [3., -1.];
        let q = model.project_state(&x).unwrap();
        let recovered = model.expand(&q).unwrap();
        near(recovered[0], x[0]);
        near(recovered[1], x[1]);
        let (k, m) = model.matrices();
        assert_eq!(m, [1., 0., 0., 1.]);
        near(k[0], 0.);
        assert_eq!(&k[1..3], &[0., 0.]);
        near(k[3], 4.);
        let f = model.project_load(&[8., -8.]).unwrap();
        near(f[0], 0.);
        near(f[1], k[3] * q[1]);
    }

    #[test]
    fn truncated_basis_preserves_virtual_work() {
        let model = Reduction::new(&modes()[..1], &MASS).unwrap();
        let q = model.project_state(&[3., -1.]).unwrap();
        let x = model.expand(&q).unwrap();
        near(x[0], 1.);
        near(x[1], 1.);
        let load = [5., 2.];
        let f = model.project_load(&load).unwrap();
        near(q[0], 6_f64.sqrt());
        near(f[0], 7. / 6_f64.sqrt());
        near(q[0] * f[0], dot(&x, &load).unwrap());
    }

    #[test]
    fn invalid_basis_or_mass() {
        let mut basis = modes();
        assert!(Reduction::new(&[], &MASS).is_err());
        assert!(matches!(
            Reduction::new(&basis, &[1., 0., 0., -1.]),
            Err(LinearError::NotPositiveDefinite)
        ));
        assert!(matches!(
            Reduction::new(&basis, &[1., 0., 1., 1.]),
            Err(LinearError::NotSymmetric)
        ));
        basis[1].shape = basis[0].shape.clone();
        assert!(Reduction::new(&basis, &MASS).is_err());
        basis[0].shape[0] *= 2.;
        assert!(Reduction::new(&basis[..1], &MASS).is_err());
        basis[0].shape.pop();
        assert!(Reduction::new(&basis[..1], &MASS).is_err());
        basis[1].frequency = f64::NAN;
        assert!(Reduction::new(&basis[1..], &MASS).is_err());
    }

    #[test]
    fn rejects_invalid_state_load_or_coordinates() {
        let model = Reduction::new(&modes()[..1], &MASS).unwrap();
        assert!(model.project_state(&[0.]).is_err());
        assert!(model.project_load(&[0., f64::NAN]).is_err());
        assert!(model.expand(&[0., 0.]).is_err());
        assert!(model.expand(&[f64::INFINITY]).is_err());
    }
}
