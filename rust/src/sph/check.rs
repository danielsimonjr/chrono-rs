//! `ChFsiFluidSystemSPH::CheckSPHParameters` and `SetContainerDim`: the settings that no SPH run
//! accepts, the warnings about settings that harm it, and the computational domain of a container
//! without limits of its own. The C++ prints the warnings and throws the error; here they are
//! returned.

use super::boundary::Problem;
use super::crm::{Rheology, Viscosity};
use super::shifting::Method;
use super::Kernel;
use crate::cxx_text::stream;
use crate::math::Vec3;

/// The parameters of `ChFsiParamsSPH` that [Checked::check] reads, by default as `InitParams` sets
/// them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Checked {
    pub problem: Problem,
    /// `integration_scheme` is `IMPLICIT_SPH`.
    pub implicit: bool,
    pub non_newtonian: bool,
    pub viscosity: Viscosity,
    /// Laminar viscosity (Pa s).
    pub mu0: f64,
    pub rheology: Rheology,
    /// `mcc_M`, `mcc_kappa`, `mcc_lambda` and `mcc_v_lambda`.
    pub mcc: [f64; 4],
    /// `cMin` and `cMax` (m).
    pub domain: (Vec3, Vec3),
    /// Kernel length (m) and its ratio to the initial spacing.
    pub h: f64,
    pub d0_multiplier: f64,
    pub kernel: Kernel,
    pub num_bce_layers: u32,
    /// None is `ShiftingMethod::NONE`.
    pub shifting_method: Option<Method>,
    /// `shifting_xsph_eps`, `shifting_ppst_push` and `shifting_ppst_pull`.
    pub shifting: [f64; 3],
}

impl Default for Checked {
    fn default() -> Self {
        Self {
            problem: Problem::Crm,
            implicit: false,
            non_newtonian: false,
            viscosity: Viscosity::ArtificialUnilateral,
            mu0: 1e-3,
            rheology: Rheology::MuOfI,
            mcc: [0.; 4],
            domain: (Vec3::ZERO, Vec3::ZERO),
            h: 1.2 * 0.01,
            d0_multiplier: 1.2,
            kernel: Kernel::CubicSpline,
            num_bce_layers: 3,
            shifting_method: Some(Method::Xsph),
            shifting: [0.5, 3., 1.],
        }
    }
}

/// `SetContainerDim` with `Initialize`: the corners of the computational domain (m) of a fluid container
/// of the size `container_dim` (m) when `SetComputationalDomain` gave none, twice the container and ten
/// kernel lengths `h` (m) to each side of the origin. None for a negative or non-finite size, or a kernel
/// length that is not positive.
pub fn container_domain(container_dim: Vec3, h: f64) -> Option<(Vec3, Vec3)> {
    let d = container_dim;
    let ok = d.is_finite() && d.x >= 0. && d.y >= 0. && d.z >= 0. && h.is_finite() && h > 0.;
    let max = d * 2. + Vec3::splat(10. * h);
    (ok && max.is_finite()).then_some((-max, max))
}

impl Checked {
    /// `CheckSPHParameters`: the text of each warning in order, or the message of the exception.
    pub fn check(&self) -> Result<Vec<String>, String> {
        let mut warnings: Vec<String> = Vec::new();
        match self.problem {
            Problem::Crm => self.granular(&mut warnings)?,
            Problem::Cfd if self.viscosity == Viscosity::ArtificialBilateral => {
                return Err("Viscosity type ARTIFICIAL_BILATERAL not supported for CFD.".into())
            }
            Problem::Cfd => {}
        }
        // Initialize has stored the extents of the domain in boxDims, so the "default values" are twice
        // the domain and ten kernel lengths to each side of the origin: this finds a domain far from it.
        let (min, max) = self.domain;
        let limit = (max - min) * 4. + Vec3::splat(20. * self.h);
        if min.x < -limit.x
            || min.y < -limit.y
            || min.z < -limit.z
            || max.x > limit.x
            || max.y > limit.y
            || max.z > limit.z
        {
            warnings.push(
                "User-defined cMin or cMax is much larger than the default values. \
                 This may slow down the simulation."
                    .into(),
            );
        }
        if self.d0_multiplier < 1. {
            warnings.push(
                "Kernel interaction length multiplier is less than 1. This may lead to numerical \
                 instability due to poor particle approximation."
                    .into(),
            );
        }
        if self.kernel == Kernel::CubicSpline && self.d0_multiplier > 1.5 {
            warnings.push(
                "Kernel interaction radius multiplier is greater than 1.5 and the cubic spline kernel is \
                 used. This may lead to pairing instability. See Pg 10. of Ha H.Bui et al. Smoothed particle \
                 hydrodynamics (SPH) and its applications in geomechanics : From solid fracture to granular \
                 behavior and multiphase flows in porous media. You might want to switch to the Wendland kernel."
                    .into(),
            );
        }
        if self.num_bce_layers < 3 {
            warnings.push(
                "Number of BCE layers is less than 3. This may cause insufficient kernel support at the \
                 boundaries and lead to leakage of particles"
                    .into(),
            );
        }
        let [xsph, push, pull] = self.shifting;
        let (own_xsph, own_ppst) = (xsph != 0.5, push != 3. || pull != 1.);
        let unused = match self.shifting_method {
            None if own_xsph || own_ppst => Some("NONE, but"),
            Some(Method::Xsph) if own_ppst => Some("XSPH, but PPST"),
            Some(Method::Ppst) if own_xsph => Some("PPST, but XSPH"),
            _ => None,
        };
        if let Some(text) = unused {
            warnings.push(format!(
                "Shifting method is {text} shifting parameters have been modified. These changes will not \
                 take effect."
            ));
        }
        Ok(warnings)
    }

    fn granular(&self, warnings: &mut Vec<String>) -> Result<(), String> {
        if self.implicit {
            return Err("ISPH not supported for granular CRM problems.".into());
        }
        if self.non_newtonian {
            return Err("Non-Newtonian viscosity model is not supported for granular CRM.".into());
        }
        match self.viscosity {
            Viscosity::Laminar => {
                return Err("Viscosity type LAMINAR not supported for CRM granular.".into())
            }
            Viscosity::ArtificialUnilateral => warnings.push(
                "Viscosity type ARTIFICIAL_UNILATERAL may be less stable for CRM granular. Consider \
                 using ARTIFICIAL_BILATERAL or ensure the step size is small enough."
                    .into(),
            ),
            Viscosity::ArtificialBilateral => {}
        }
        if self.mu0 > 0.001 {
            warnings.push(format!(
                "The Laminar viscosity parameter has been set to {} but the viscosity model is not \
                 laminar. This parameter will have no influence on simulation.",
                stream(self.mu0)
            ));
        }
        if self.rheology != Rheology::Mcc {
            return Ok(());
        }
        let [m, kappa, lambda, v_lambda] = self.mcc;
        let names = ["mcc_M", "mcc_kappa", "mcc_lambda", "mcc_v_lambda"];
        if let Some((name, _)) = names.iter().zip(self.mcc).find(|(_, x)| !x.is_finite()) {
            return Err(format!("MCC parameter {name} is not a finite number."));
        }
        if kappa <= 0. {
            return Err(format!(
                "MCC parameter mcc_kappa (swelling index) must be positive, but is {}. The elastic bulk \
                 modulus is computed as K = v p / mcc_kappa.",
                stream(kappa)
            ));
        }
        if lambda <= kappa {
            return Err(format!(
                "MCC requires mcc_lambda (compression index) > mcc_kappa (swelling index), but mcc_lambda = \
                 {} and mcc_kappa = {}. The hardening law divides by (mcc_lambda - mcc_kappa). If these two \
                 look swapped, they probably are: lambda is the normal-consolidation-line slope and is the \
                 larger of the two.",
                stream(lambda),
                stream(kappa)
            ));
        }
        if m <= 0. {
            return Err(format!(
                "MCC parameter mcc_M (critical state line slope) must be positive, but is {}.",
                stream(m)
            ));
        }
        if v_lambda <= 0. {
            return Err(format!(
                "MCC parameter mcc_v_lambda (specific volume at the reference pressure) must be positive, \
                 but is {}.",
                stream(v_lambda)
            ));
        }
        // The hardening update divides by the gap, so a narrow one makes the return mapping ill-conditioned.
        let gap = lambda - kappa;
        if gap < f64::max(1e-6, 1e-3 * lambda) {
            warnings.push(format!(
                "MCC parameters mcc_lambda = {} and mcc_kappa = {} differ by only {}. The hardening law \
                 divides by that difference, so the plastic modulus will be very large and the return \
                 mapping poorly conditioned.This is accepted as given, but confirm it is what was intended.",
                stream(lambda),
                stream(kappa),
                stream(gap)
            ));
        }
        Ok(())
    }
}
