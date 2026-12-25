//! Component mode synthesis (Chrono::Modal, `ChCmsAssembly` and `ChCmsDamping`).
//!
//! [CmsAssembly] reduces an assembly with a floating frame of reference, as `ChCmsAssembly` does.
//! [Component] is the same fixed-interface Craig–Bampton reduction for small linear components of
//! scalar coordinates without rotations: its static and dynamic subspaces come from the kernel of
//! [CmsAssembly] (`reduction::interface_modes`), with mass-normalized interior modes. Eliminate
//! internal constraints first. [Component::from_modes] is the modal superposition of given modes,
//! the dynamic-only basis without boundary coordinates.

mod damping;
mod items;
pub(crate) mod matrix;
mod reduction;
mod system;

pub use damping::{CmsDamping, CmsQuirks};
pub use items::archive::MAX_ITEMS_ARCHIVE_BYTES;
pub use items::{
    CmsBlock, CmsItem, CmsItems, CmsNode, CmsRow, ItemCounts, ItemError, ItemId, ItemKind,
    ListSizes, MassCenterFrame, NodeRef, MAX_BLOCKS, MAX_BLOCK_ENTRIES, MAX_NODES, MAX_ROWS,
};
pub use matrix::Mat;
pub use reduction::archive::MAX_REDUCED_MODEL_BYTES;
pub use reduction::{
    CmsAssembly, CmsError, CmsSettings, FloatingFrame, FullModel, LocalDeformations, ModalSolver,
    Modes, ReductionType, TangentMatrices,
};
pub use system::CmsSystem;

use crate::{
    dense::{self, Cholesky},
    linear::LinearError,
    modal::{self, Mode},
};
use reduction::{interface_modes, normalize_modes};
use std::f64::consts::TAU;

/// The first coordinates are physical boundary displacements in caller
/// order. Remaining coordinates multiply fixed-interface interior modes.
#[derive(Clone, Debug)]
pub struct Component {
    boundary: Vec<usize>,
    // One full-space column of the transformation T per reduced coordinate.
    basis: Vec<Vec<f64>>,
    weighted_modes: Vec<Vec<f64>>,
    frequencies: Vec<f64>,
    stiffness: Vec<f64>,
    mass: Vec<f64>,
}

/// The dot product of two slices, or a numerical breakdown when it is not finite.
fn dot(a: &[f64], b: &[f64]) -> Result<f64, LinearError> {
    let value: f64 = a.iter().zip(b).map(|(x, y)| x * y).sum();
    value
        .is_finite()
        .then_some(value)
        .ok_or(LinearError::NumericalBreakdown)
}

// Form Tᵀ A T and retain the mass-weighted mode shapes for state projection.
fn reduce(
    matrix: &[f64],
    basis: &[Vec<f64>],
    mut weighted: Option<&mut Vec<Vec<f64>>>,
    boundary_count: usize,
) -> Result<Vec<f64>, LinearError> {
    let size = basis.len();
    let mut reduced = vec![0.0; size * size];
    for (j, column) in basis.iter().enumerate() {
        let product = matrix
            .chunks_exact(column.len())
            .map(|row| dot(row, column))
            .collect::<Result<Vec<_>, _>>()?;
        for i in 0..=j {
            let entry = dot(&basis[i], &product)?;
            reduced[i * size + j] = entry;
            reduced[j * size + i] = entry;
        }
        if j >= boundary_count {
            if let Some(modes) = &mut weighted {
                modes.push(product);
            }
        }
    }
    Ok(reduced)
}

impl Component {
    /// Assemble from full symmetric stiffness and positive definite mass
    /// matrices, row-major, with at most 256 degrees of freedom. Boundary
    /// indices must be unique. Fixing the boundary must remove all interior
    /// mechanisms. Use retain = 0 for static (Guyan) condensation.
    ///
    /// The static shapes are `-K_II⁻¹ K_IB` and the modal shapes the mode-acceleration shapes
    /// `-K_II⁻¹ M_II v` of the lowest interior modes `v`, as in `ChCmsAssembly`, scaled to unit
    /// modal mass with the sign of `v`.
    pub fn new(
        k: &[f64],
        m: &[f64],
        boundary: &[usize],
        retain: usize,
    ) -> Result<Self, LinearError> {
        let n = dense::validate(k)?;
        if k.len() != m.len()
            || boundary.is_empty()
            || boundary.len() > n
            || retain > n - boundary.len()
        {
            return Err(LinearError::InvalidInput);
        }
        let mut marked = vec![false; n];
        for &b in boundary {
            if b >= n || marked[b] {
                return Err(LinearError::InvalidInput);
            }
            marked[b] = true;
        }
        Cholesky::new(m)?;
        let interior: Vec<_> = (0..n).filter(|&i| !marked[i]).collect();
        let pick = |matrix: &[f64], rows: &[usize], cols: &[usize]| {
            let data: Vec<f64> = rows
                .iter()
                .flat_map(|&i| cols.iter().map(move |&j| matrix[i * n + j]))
                .collect();
            Mat::from_rows(rows.len(), cols.len(), &data).ok_or(LinearError::InvalidInput)
        };
        let kii = pick(k, &interior, &interior)?;
        let factor = if interior.is_empty() {
            None
        } else {
            Some(Cholesky::new(kii.data())?)
        };
        let solve = |rhs: &[f64]| match &factor {
            Some(factor) => factor.solve(rhs),
            None => Ok(Vec::new()),
        };
        let ni = interior.len();
        let mut basis = Vec::with_capacity(boundary.len() + retain);
        // One static shape per boundary displacement, from a single factorization.
        let (psi_s, _) = interface_modes(&pick(k, &interior, boundary)?, ni, solve)?;
        for (c, &b) in boundary.iter().enumerate() {
            let mut column = vec![0.0; n];
            column[b] = 1.0;
            for (r, &i) in interior.iter().enumerate() {
                column[i] = psi_s.get(r, c);
            }
            basis.push(column);
        }
        let mut frequencies = Vec::with_capacity(retain);
        if retain > 0 {
            let mii = pick(m, &interior, &interior)?;
            let modes = modal::modes(kii.data(), mii.data(), retain)?;
            let mut shapes = Mat::zeros(ni, retain);
            for (j, mode) in modes.iter().enumerate() {
                shapes.set_col(j, &mode.shape);
                frequencies.push(mode.frequency);
            }
            let (mut psi_d, mut none) = interface_modes(&mii.mul(&shapes), ni, solve)?;
            normalize_modes(&mut psi_d, &mut none, &mii, |d| -1. / d.sqrt());
            for j in 0..retain {
                let mut column = vec![0.0; n];
                for (r, &i) in interior.iter().enumerate() {
                    column[i] = psi_d.get(r, j);
                }
                if !column.iter().all(|x| x.is_finite()) {
                    return Err(LinearError::NumericalBreakdown);
                }
                basis.push(column);
            }
        }
        let mut weighted_modes = Vec::with_capacity(retain);
        let stiffness = reduce(k, &basis, None, boundary.len())?;
        let mass = reduce(m, &basis, Some(&mut weighted_modes), boundary.len())?;
        Ok(Self {
            boundary: boundary.to_vec(),
            basis,
            weighted_modes,
            frequencies,
            stiffness,
            mass,
        })
    }

    /// Modal superposition of a nonempty subset of eigenmodes, without boundary coordinates: the
    /// basis `Φ` of all items of a model, with a symmetric, positive definite, row-major mass
    /// matrix. Each entry of `ΦᵀMΦ` must agree with the identity to within 1e-8. Frequencies are
    /// in Hz. Coordinates keep the order of the modes; the reduced matrices are `diag((2πf)²)` and
    /// the identity.
    pub fn from_modes(modes: &[Mode], mass: &[f64]) -> Result<Self, LinearError> {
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
        let basis: Vec<Vec<f64>> = modes.iter().map(|mode| mode.shape.clone()).collect();
        let mut weighted_modes = Vec::with_capacity(modes.len());
        let gram = reduce(mass, &basis, Some(&mut weighted_modes), 0)?;
        let size = modes.len();
        let mut stiffness = vec![0.; size * size];
        let mut identity = vec![0.; size * size];
        for (i, mode) in modes.iter().enumerate() {
            let lambda = (TAU * mode.frequency).powi(2);
            if !lambda.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            stiffness[i * size + i] = lambda;
            identity[i * size + i] = 1.;
        }
        if gram
            .iter()
            .zip(&identity)
            .any(|(g, target)| (g - target).abs() > 1e-8)
        {
            return Err(LinearError::InvalidInput);
        }
        Ok(Self {
            boundary: Vec::new(),
            basis,
            weighted_modes,
            frequencies: modes.iter().map(|mode| mode.frequency).collect(),
            stiffness,
            mass: identity,
        })
    }

    /// Reduced stiffness and mass, row-major, including modal mass coupling.
    pub fn matrices(&self) -> (Vec<f64>, Vec<f64>) {
        (self.stiffness.clone(), self.mass.clone())
    }

    /// Frequencies in Hz of the retained modes: the fixed-interface modes or the given modes.
    pub fn frequencies(&self) -> &[f64] {
        &self.frequencies
    }

    /// Reconstruct physical coordinates in the original matrix order.
    pub fn expand(&self, reduced: &[f64]) -> Result<Vec<f64>, LinearError> {
        if reduced.len() != self.basis.len() || !reduced.iter().all(|x| x.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let mut full = vec![0.0; self.basis[0].len()];
        for (column, q) in self.basis.iter().zip(reduced) {
            for (x, t) in full.iter_mut().zip(column) {
                *x += t * q;
            }
        }
        if !full.iter().all(|x| x.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(full)
    }

    fn validate_full(&self, full: &[f64]) -> Result<(), LinearError> {
        if full.len() != self.basis[0].len() || !full.iter().all(|x| x.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        Ok(())
    }

    /// Physical nodal loads map to generalized forces through Tᵀ.
    pub fn project_load(&self, full: &[f64]) -> Result<Vec<f64>, LinearError> {
        self.validate_full(full)?;
        self.basis.iter().map(|column| dot(column, full)).collect()
    }

    /// Keep boundary values exact. Project only the deviation from the
    /// corresponding static deformation onto the mass-orthogonal modes.
    pub fn project_state(&self, full: &[f64]) -> Result<Vec<f64>, LinearError> {
        self.validate_full(full)?;
        let mut reduced: Vec<_> = self.boundary.iter().map(|&b| full[b]).collect();
        if !self.weighted_modes.is_empty() {
            let mut residual = full.to_vec();
            for (column, value) in self.basis.iter().zip(&reduced) {
                for (x, t) in residual.iter_mut().zip(column) {
                    *x -= t * value;
                }
            }
            for mode in &self.weighted_modes {
                reduced.push(dot(mode, &residual)?);
            }
        }
        Ok(reduced)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Free chain of three masses, with springs of stiffness 2 and 6.
    const K: [f64; 9] = [2., -2., 0., -2., 8., -6., 0., -6., 6.];
    const M: [f64; 9] = [2., 0., 0., 0., 4., 0., 0., 0., 3.];

    fn close(a: &[f64], b: &[f64]) {
        assert_eq!(a.len(), b.len());
        for (x, y) in a.iter().zip(b) {
            assert!((x - y).abs() < 1e-11, "{x} versus {y}");
        }
    }

    #[test]
    fn guyan_matches_series_spring_and_respects_boundary_order() {
        let model = Component::new(&K, &M, &[2, 0], 0).unwrap();
        assert!(model.frequencies().is_empty());
        close(&model.expand(&[4., 0.]).unwrap(), &[0., 3., 4.]);
        close(&model.project_load(&[0., 4., 0.]).unwrap(), &[3., 1.]);
        assert_eq!(model.project_state(&[1., 99., 2.]).unwrap(), [2., 1.]);
        let (k, m) = model.matrices();
        close(&k, &[1.5, -1.5, -1.5, 1.5]);
        close(&m, &[5.25, 0.75, 0.75, 2.25]);
    }

    #[test]
    fn complete_basis_preserves_spectrum_motion_and_virtual_work() {
        let model = Component::new(&K, &M, &[2, 0], 1).unwrap();
        close(model.frequencies(), &[2.0_f64.sqrt() / TAU]);
        let x = [1., 3., -2.];
        let f = [4., 7., -5.];
        let q = model.project_state(&x).unwrap();
        assert_eq!(&q[..2], &[-2., 1.]);
        close(&model.expand(&q).unwrap(), &x);
        let load = model.project_load(&f).unwrap();
        close(&[dot(&load, &q).unwrap()], &[dot(&f, &x).unwrap()]);
        let (k, m) = model.matrices();
        assert!(m[2].abs() > 0.0);
        close(&[k[2], k[5], k[8], m[8]], &[0., 0., 2., 1.]);
        for (original, reduced) in modal::modes(&K, &M, 3)
            .unwrap()
            .iter()
            .zip(modal::modes(&k, &m, 3).unwrap())
        {
            close(&[original.frequency], &[reduced.frequency]);
        }
    }

    #[test]
    fn truncated_state_projection_preserves_boundary_and_retained_motion() {
        let m = [2., 0.5, 0., 0.5, 4., 0.5, 0., 0.5, 3.];
        let model = Component::new(&K, &m, &[1], 1).unwrap();
        let q = [1.5, -3.0];
        close(
            &model.project_state(&model.expand(&q).unwrap()).unwrap(),
            &q,
        );
        let approx = model
            .expand(&model.project_state(&[2., 3., 4.]).unwrap())
            .unwrap();
        assert_eq!(approx[1], 3.0);
    }

    #[test]
    fn all_boundary_is_a_permutation() {
        let model = Component::new(&K, &M, &[1, 2, 0], 0).unwrap();
        assert_eq!(model.expand(&[1., 2., 3.]).unwrap(), [3., 1., 2.]);
        assert_eq!(model.project_load(&[3., 1., 2.]).unwrap(), [1., 2., 3.]);
        assert_eq!(model.matrices().0, [8., -6., -2., -6., 6., 0., -2., 0., 2.]);
        assert!(model.expand(&[0.]).is_err());
        assert!(model.project_state(&[1., 2., f64::INFINITY]).is_err());
        assert!(model.project_load(&[]).is_err());
    }

    // Modal superposition: M = [[2,1],[1,2]], K = [[2,-2],[-2,2]].
    const MASS2: [f64; 4] = [2., 1., 1., 2.];
    fn modes2() -> [Mode; 2] {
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

    #[test]
    fn full_modal_basis_preserves_dynamics() {
        let eigenvectors = modal::modes(&[2., -2., -2., 2.], &MASS2, 2).unwrap();
        let model = Component::from_modes(&eigenvectors, &MASS2).unwrap();
        let x = [3., -1.];
        let q = model.project_state(&x).unwrap();
        close(&model.expand(&q).unwrap(), &x);
        let (k, m) = model.matrices();
        assert_eq!(m, [1., 0., 0., 1.]);
        assert_eq!(&k[1..3], &[0., 0.]);
        close(&[k[0], k[3]], &[0., 4.]);
        let f = model.project_load(&[8., -8.]).unwrap();
        close(&f, &[0., k[3] * q[1]]);
    }

    #[test]
    fn truncated_modal_basis_preserves_virtual_work() {
        let model = Component::from_modes(&modes2()[..1], &MASS2).unwrap();
        let q = model.project_state(&[3., -1.]).unwrap();
        let x = model.expand(&q).unwrap();
        close(&x, &[1., 1.]);
        let load = [5., 2.];
        let f = model.project_load(&load).unwrap();
        close(&[q[0], f[0]], &[6_f64.sqrt(), 7. / 6_f64.sqrt()]);
        close(&[q[0] * f[0]], &[dot(&x, &load).unwrap()]);
        assert_eq!(model.frequencies(), [0.]);
    }

    #[test]
    fn rejects_invalid_modal_basis_or_mass() {
        let mut basis = modes2();
        assert!(Component::from_modes(&[], &MASS2).is_err());
        assert!(matches!(
            Component::from_modes(&basis, &[1., 0., 0., -1.]),
            Err(LinearError::NotPositiveDefinite)
        ));
        assert!(matches!(
            Component::from_modes(&basis, &[1., 0., 1., 1.]),
            Err(LinearError::NotSymmetric)
        ));
        basis[1].shape = basis[0].shape.clone();
        assert!(Component::from_modes(&basis, &MASS2).is_err());
        basis[0].shape[0] *= 2.;
        assert!(Component::from_modes(&basis[..1], &MASS2).is_err());
        basis[0].shape.pop();
        assert!(Component::from_modes(&basis[..1], &MASS2).is_err());
        basis[1].frequency = f64::NAN;
        assert!(Component::from_modes(&basis[1..], &MASS2).is_err());
        let model = Component::from_modes(&modes2()[..1], &MASS2).unwrap();
        assert!(model.project_state(&[0.]).is_err());
        assert!(model.project_load(&[0., f64::NAN]).is_err());
        assert!(model.expand(&[0., 0.]).is_err());
        assert!(model.expand(&[f64::INFINITY]).is_err());
    }

    #[test]
    fn rejects_bad_partitions_mass_and_interior_mechanisms() {
        for boundary in [&[][..], &[1, 1], &[3]] {
            assert!(Component::new(&K, &M, boundary, 0).is_err());
        }
        assert!(Component::new(&K, &M, &[0, 1], 2).is_err());
        assert!(Component::new(&K, &[0.; 9], &[0], 0).is_err());
        assert!(Component::new(&[0.; 9], &M, &[0], 0).is_err());
    }
}
