//! Damping models of reduced assemblies (Chrono `ChCmsDamping` and its children in
//! ChCmsDamping.h). Each builds the reduced damping matrix `R^` from the reduced mass and stiffness
//! matrices `M^`, `K^` and the reduction matrix `Psi`, whose first rows are those of the boundary
//! coordinates. Units: alpha 1/s, beta s, damping factors dimensionless.
use super::matrix::Mat;
use std::f64::consts::TAU;

/// How the damping matrix of the reduced assembly is built.
#[derive(Clone, Debug, PartialEq)]
pub enum CmsDamping {
    /// No damping (`ChCmsDampingNone`).
    None,
    /// `R^ = alpha M^ + beta K^` (`ChCmsDampingRayleigh`).
    Rayleigh { alpha: f64, beta: f64 },
    /// Damping factors `z_i` of the modes: `Rmm = diag(2 z_i w_i)`, zero elsewhere
    /// (`ChCmsDampingFactorRmm`). An empty list disables modal damping. Short lists repeat the
    /// last ratio for dynamic modes. Extra factors are ignored.
    FactorRmm { factors: Vec<f64> },
    /// The modal block of `FactorRmm` and `Rbb = alpha Mbb + beta Kbb` for the boundary
    /// (`ChCmsDampingFactorRayleigh`).
    FactorRayleigh {
        factors: Vec<f64>,
        alpha: f64,
        beta: f64,
    },
    /// `R^ = Psiᵀ R Psi` for a damping matrix `R` of the full assembly, row-major, of the size of
    /// its velocity coordinates (`ChCmsDampingReductionR`). Translations use the initial floating
    /// frame and angular velocities each item's local frame. A changing static mode updates the
    /// corresponding row and column of the projected matrix.
    ReductionR { full: Vec<f64> },
    /// A given matrix of the reduced coordinates, row-major (`ChCmsDampingCustom`).
    Custom { reduced: Vec<f64> },
}

/// Options for the defects of compiled Chrono in the damping models and the floating frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CmsQuirks {
    /// Reject the inputs on which Chrono at 47d2a9b0d1 read past its vectors: an empty list of damping factors
    /// (ChCmsDamping.cpp reads the factor at index -1) and the factors with a static correction
    /// mode (the frequencies have one entry less than the factors), and the reduction of a full
    /// damping matrix with internal constraints (ChCmsDamping.h multiplies it with all rows of
    /// `Psi`, the multipliers included). Without it, the missing factor and the static correction
    /// mode get zero damping, and the reduction uses the rows of the velocity coordinates.
    /// Keep projected damping fixed when the static mode changes, as in that revision.
    /// Keep also Chrono's Jacobian of the floating frame iteration and accept its last iterate
    /// without convergence (see [crate::cms::CmsAssembly::update]).
    pub compiled_quirks: bool,
}

impl CmsDamping {
    /// Reduced damping matrix for `boundary` boundary coordinates and the reduced matrices of
    /// `rows = boundary + modal` coordinates. `frequencies` (Hz) are those of the modes;
    /// `velocity_rows` is the number of rows of `psi` for the velocity coordinates (the others hold
    /// the multipliers of internal constraints). None for a wrong size or a rejected quirk.
    pub(super) fn reduced(
        &self,
        boundary: usize,
        (m, k): (&Mat, &Mat),
        psi: &Mat,
        velocity_rows: usize,
        frequencies: &[f64],
        quirks: CmsQuirks,
    ) -> Option<Mat> {
        let n = m.rows();
        let modal = n - boundary;
        let factors_block = |factors: &[f64]| -> Option<Mat> {
            if quirks.compiled_quirks && (factors.is_empty() || frequencies.len() != modal) {
                return None;
            }
            let mut r = Mat::zeros(n, n);
            for (i, &f) in frequencies.iter().take(modal).enumerate() {
                let z = match factors.get(i) {
                    Some(&z) => z,
                    None => factors.last().copied().unwrap_or(0.),
                };
                r.set(boundary + i, boundary + i, 2. * (TAU * f * z));
            }
            Some(r)
        };
        let finite = |v: &[f64]| v.iter().all(|x| x.is_finite());
        let r = match self {
            Self::None => Mat::zeros(n, n),
            Self::Rayleigh { alpha, beta } => {
                if !(alpha.is_finite() && beta.is_finite()) {
                    return None;
                }
                m.scale(*alpha).add(&k.scale(*beta))
            }
            Self::FactorRmm { factors } => {
                if !finite(factors) {
                    return None;
                }
                factors_block(factors)?
            }
            Self::FactorRayleigh {
                factors,
                alpha,
                beta,
            } => {
                if !(finite(factors) && alpha.is_finite() && beta.is_finite()) {
                    return None;
                }
                let mut r = factors_block(factors)?;
                let rbb = m
                    .block(0, 0, boundary, boundary)
                    .scale(*alpha)
                    .add(&k.block(0, 0, boundary, boundary).scale(*beta));
                r.set_block(0, 0, &rbb);
                r
            }
            Self::ReductionR { full } => {
                if quirks.compiled_quirks && psi.rows() != velocity_rows {
                    return None;
                }
                let full = Mat::from_rows(velocity_rows, velocity_rows, full)?;
                let p = psi.block(0, 0, velocity_rows, psi.cols());
                p.tr_mul(&full.mul(&p))
            }
            Self::Custom { reduced } => Mat::from_rows(n, n, reduced)?,
        };
        Some(r)
    }
}
