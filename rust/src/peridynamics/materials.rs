//! Constructor values, moduli and scalar functions of the
//! Chrono::Peridynamics materials, and the limits of the linear elastic one.
use super::*;

/// The values of the ChMatterPeriBB and ChMatterPeriBBimplicit constructors:
/// bulk modulus 100 Pa, damping 0.001 s and no breaking (stretch 1e30), with
/// 1000 kg/m³ as the C++ sets mass per node.
impl Default for Material {
    fn default() -> Self {
        Self {
            young: 150.,
            density: 1000.,
            damping: 0.001,
            max_stretch: 1e30,
        }
    }
}

impl Material {
    /// Young's modulus 3K/2 of the bulk modulus `k_bulk` (Pa) at Poisson's
    /// ratio 1/4, the inverse of SetYoungModulus.
    pub fn from_bulk(bulk: f64, density: f64) -> Result<Self, Error> {
        let material = Self {
            young: 1.5 * bulk,
            density,
            ..Self::default()
        };
        if density.is_finite() && density > 0. && valid_brittle(&material) {
            Ok(material)
        } else {
            Err(Error::InvalidInput)
        }
    }

    /// Bulk modulus in Pa (`k_bulk`).
    pub fn bulk(&self) -> f64 {
        2. / 3. * self.young
    }
}

/// The values of the ChMatterPeriSprings constructor.
impl Default for Springs {
    fn default() -> Self {
        Self {
            density: 1000.,
            stiffness: 100.,
            damping: 10.,
            max_stretch: None,
        }
    }
}

impl Springs {
    /// The values of the ChMatterPeriSpringsBreakable constructor.
    pub fn breakable() -> Self {
        Self {
            max_stretch: Some(0.08),
            ..Self::default()
        }
    }
}

/// The values of the ChMatterPeriLiquid constructor.
impl Default for Liquid {
    fn default() -> Self {
        Self {
            density: 1000.,
            viscosity: 0.01,
            pressure_stiffness: 100.,
            compiled_quirks: false,
        }
    }
}

/// The values of the ChMatterPeriLinearElastic constructor: bulk and shear
/// moduli of 100 Pa.
impl Default for LinearElastic {
    fn default() -> Self {
        Self {
            young: 225.,
            density: 1000.,
            poisson: 0.125,
        }
    }
}

impl LinearElastic {
    /// The law of the bulk modulus `k_bulk` and the shear modulus `G` (Pa).
    pub fn from_moduli(bulk: f64, shear: f64, density: f64) -> Result<Self, Error> {
        if !(bulk > 0. && shear > 0.) {
            return Err(Error::InvalidInput);
        }
        // Ratios keep moduli near the ends of the f64 range finite.
        let ratio = shear / bulk;
        let law = Self {
            young: 9. * shear / (3. + ratio),
            density,
            poisson: (3. - 2. * ratio) / (2. * (3. + ratio)),
        };
        law.moduli()?;
        Ok(law)
    }
}

/// The part of the volume of a neighbor at `distance` that lies within
/// `horizon`, for a node that stands for an edge `volume_size` (all in m):
/// 1 below `horizon - volume_size`, then linear to 0 at the horizon
/// (ChMatterPeriBB::VolumeCorrection and
/// ChMatterPeriBBimplicit::VolumeCorrection). No material applies it, as
/// every C++ call is commented out. Rejected for a negative distance or a
/// horizon or size that is not positive.
pub fn volume_correction(distance: f64, horizon: f64, volume_size: f64) -> Result<f64, Error> {
    if ![distance, horizon, volume_size]
        .iter()
        .all(|x| x.is_finite())
        || distance < 0.
        || horizon <= 0.
        || volume_size <= 0.
    {
        return Err(Error::InvalidInput);
    }
    let start = horizon - volume_size;
    Ok(if distance < start {
        1.
    } else if distance < horizon {
        1. - (distance - start) / volume_size
    } else {
        0.
    })
}

/// Influence of a neighbor at reference length `rest` (m):
/// horizon / rest within the horizon, 0 beyond
/// (ChMatterPeriLinearElastic::InfluenceFunction). Rejected for a length or
/// horizon that is not positive.
pub fn influence(rest: f64, horizon: f64) -> Result<f64, Error> {
    let value = horizon / rest;
    if !(rest > 0. && horizon > 0. && horizon.is_finite() && value.is_finite()) {
        return Err(Error::InvalidInput);
    }
    Ok(if rest > horizon { 0. } else { value })
}

/// Bond breaking and damping of a linear elastic part
/// ([System::set_linear_limits]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinearLimits {
    /// `r_bulk` in Pa s/m: a bond whose ends separate at v (m/s) carries the
    /// further force density 9 r_bulk v / (π horizon⁴) in N/m⁶.
    pub bulk_damping: f64,
    /// A bond stretched beyond this fraction of its rest length transmits
    /// its force once more and is then broken.
    pub max_stretch: f64,
    /// ChMatterPeriLinearElastic as compiled: it never reads `max_stretch`,
    /// and its damping is commented out (ChMatterPeriLinearElastic.cpp:157),
    /// so bonds neither break nor dissipate.
    pub compiled_quirks: bool,
}

/// The values of the ChMatterPeriLinearElastic constructor.
impl Default for LinearLimits {
    fn default() -> Self {
        Self {
            bulk_damping: 0.,
            max_stretch: 1e30,
            compiled_quirks: false,
        }
    }
}

impl System {
    /// Damping and stretch limit of the linear elastic part `part` (0 for a
    /// system of one law), which act from the current state on. Rejected,
    /// with the system unchanged, for another kind of part or a value that
    /// is not finite and nonnegative.
    pub fn set_linear_limits(&mut self, part: usize, limits: LinearLimits) -> Result<(), Error> {
        if self.matter_kind(part) != Some(MatterKind::Linear)
            || ![limits.bulk_damping, limits.max_stretch]
                .iter()
                .all(|x| x.is_finite() && *x >= 0.)
        {
            return Err(Error::InvalidInput);
        }
        let mut all = self.linear_limits.clone();
        all.resize(self.parts().len().max(1), LinearLimits::default());
        all[part] = limits;
        std::mem::swap(&mut self.linear_limits, &mut all);
        match forces::evaluate(self) {
            Ok(response) => {
                self.response = response;
                Ok(())
            }
            Err(error) => {
                self.linear_limits = all;
                Err(error)
            }
        }
    }

    /// The limits of the linear elastic part `part`.
    pub fn linear_limits(&self, part: usize) -> Option<LinearLimits> {
        (self.matter_kind(part) == Some(MatterKind::Linear))
            .then(|| self.linear_limits.get(part).copied().unwrap_or_default())
    }
}
