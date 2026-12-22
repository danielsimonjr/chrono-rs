//! Small-strain von Mises and Drucker–Prager plasticity for isotropic materials, and in [`hencky`] the
//! principal-space return mappings of the Hencky strain formulation of `ChElementHexaANCF_3813_9`.
//!
//! Supply total strain (or increments for the von Mises increment methods)
//! in xx, yy, zz, xy, yz, xz order. Shear strains
//! are engineering values, twice the off-diagonal tensor entries. Stress
//! components use Pa. The material has no hardening or fracture criterion.

use crate::tetra::Error;
use return_map::{equivalent_stress, project};

mod drucker;
pub use drucker::DruckerPrager;
pub mod hencky;
mod return_map;
mod tangent;

struct Projection {
    elastic: [f64; 6],
    flow: [f64; 6],
    scale: f64,
    equivalent: f64,
}

/// Material response and history after one return mapping.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    pub strain: [f64; 6],
    pub elastic: [f64; 6],
    pub plastic: [f64; 6],
    pub stress: [f64; 6],
    pub equivalent_stress: f64,
    pub yield_stress: f64,
    /// Recoverable strain energy per unit volume in J/m³.
    pub elastic_energy: f64,
    /// Cumulative plastic work per unit volume in J/m³.
    pub dissipated: f64,
    /// Derivative of the updated stress with respect to the supplied total
    /// strain, holding the previous history fixed. Rows index stress.
    pub tangent: [[f64; 6]; 6],
}

/// A single material point. Clone to branch from the same loading history.
#[derive(Clone, Debug, PartialEq)]
pub struct VonMises {
    lambda: f64,
    mu: f64,
    elastic_yield: f64,
    state: State,
}

impl VonMises {
    /// Construct an unloaded material from Young's modulus in Pa, Poisson's
    /// ratio and a positive equivalent strain limit. The corresponding
    /// von Mises yield stress is twice the shear modulus times this limit.
    pub fn new(young: f64, poisson: f64, elastic_yield: f64) -> Result<Self, Error> {
        if [young, elastic_yield]
            .into_iter()
            .any(|x| !x.is_finite() || x <= 0.)
            || !(poisson > -1. && poisson < 0.5)
        {
            return Err(Error::InvalidMaterial);
        }
        let mu = young / (2. * (1. + poisson));
        let lambda = 2. * mu * poisson / (1. - 2. * poisson);
        Self::from_lame(lambda, mu, elastic_yield)
    }

    pub(crate) fn from_lame(lambda: f64, mu: f64, elastic_yield: f64) -> Result<Self, Error> {
        let yield_stress = 2. * mu * elastic_yield;
        if mu <= 0.
            || !yield_stress.is_finite()
            || yield_stress <= 0.
            || !(lambda + 2. * mu).is_finite()
        {
            return Err(Error::InvalidMaterial);
        }
        let mut model = Self {
            lambda,
            mu,
            elastic_yield,
            state: State {
                yield_stress,
                ..State::default()
            },
        };
        model.reset();
        Ok(model)
    }

    /// Clear the strain history and restore the virgin elastic tangent.
    pub fn reset(&mut self) {
        let mut tangent = [[0.; 6]; 6];
        for (i, row) in tangent.iter_mut().enumerate() {
            if i < 3 {
                row[..3].fill(self.lambda);
                row[i] += 2. * self.mu;
            } else {
                row[i] = self.mu;
            }
        }
        self.state = State {
            yield_stress: self.state.yield_stress,
            tangent,
            ..State::default()
        };
    }

    pub fn state(&self) -> &State {
        &self.state
    }

    /// Evaluate a candidate endpoint without committing its plastic flow.
    pub fn trial(&self, strain: [f64; 6]) -> Result<State, Error> {
        let trial = std::array::from_fn(|i| strain[i] - self.state.plastic[i]);
        self.response(strain, trial)
    }

    /// Preview an engineering strain increment from the committed state.
    /// Like `ChContinuumPlasticVonMises::ComputeReturnMapping`, this adds the
    /// increment directly to the last elastic strain. This retains small
    /// elastic reversals even when the accumulated total rounds to the same
    /// value. The returned strain and plastic work are still cumulative.
    pub fn trial_increment(&self, increment: [f64; 6]) -> Result<State, Error> {
        let strain = std::array::from_fn(|i| self.state.strain[i] + increment[i]);
        let trial = std::array::from_fn(|i| self.state.elastic[i] + increment[i]);
        self.response(strain, trial)
    }

    /// Commit an engineering strain increment. Failed trials leave history unchanged.
    pub fn update_increment(&mut self, increment: [f64; 6]) -> Result<State, Error> {
        self.state = self.trial_increment(increment)?;
        Ok(self.state)
    }

    fn response(&self, strain: [f64; 6], trial: [f64; 6]) -> Result<State, Error> {
        if !strain.iter().all(|v| v.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        let projection = project(self, trial)?;
        let elastic = projection.elastic;
        let plastic: [f64; 6] = std::array::from_fn(|i| self.state.plastic[i] + projection.flow[i]);
        let pressure = self.lambda * (elastic[0] + elastic[1] + elastic[2]);
        let stress = std::array::from_fn(|i| {
            if i < 3 {
                pressure + 2. * self.mu * elastic[i]
            } else {
                self.mu * elastic[i]
            }
        });
        let equivalent_stress = equivalent_stress(stress);
        let yield_stress = self.state.yield_stress;
        let elastic_energy = stress
            .iter()
            .zip(elastic)
            .map(|(s, e)| 0.5 * s * e)
            .sum::<f64>();
        // Stress and plastic flow are coaxial after radial return. Using
        // their deviatoric magnitudes avoids hydrostatic cancellation.
        let increment = (projection.equivalent - self.elastic_yield).max(0.);
        let dissipated = self.state.dissipated + (2. / 3. * yield_stress) * increment;
        if !plastic
            .iter()
            .chain(&stress)
            .chain(&elastic)
            .all(|v| v.is_finite())
            || !equivalent_stress.is_finite()
            || !elastic_energy.is_finite()
            || !dissipated.is_finite()
        {
            return Err(Error::NumericalFailure);
        }
        let tangent = tangent::stiffness(self, trial, &projection)?;
        Ok(State {
            strain,
            elastic,
            plastic,
            stress,
            equivalent_stress,
            yield_stress,
            elastic_energy,
            dissipated,
            tangent,
        })
    }

    /// Commit a successful trial. Failed updates leave the state unchanged.
    pub fn update(&mut self, strain: [f64; 6]) -> Result<State, Error> {
        self.state = self.trial(strain)?;
        Ok(self.state)
    }
}

/// Yield parameters for a solid. Its elastic moduli come from the element.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum YieldLaw {
    /// Equivalent yield strain.
    VonMises(f64),
    /// Shear intercept in Pa and dimensionless pressure and flow coefficients.
    DruckerPrager {
        intercept: f64,
        alpha: f64,
        dilatancy: f64,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum MaterialPoint {
    VonMises(VonMises),
    DruckerPrager(DruckerPrager),
}

impl From<VonMises> for MaterialPoint {
    fn from(point: VonMises) -> Self {
        Self::VonMises(point)
    }
}

impl From<DruckerPrager> for MaterialPoint {
    fn from(point: DruckerPrager) -> Self {
        Self::DruckerPrager(point)
    }
}

impl MaterialPoint {
    pub(crate) fn reset(&mut self) {
        match self {
            Self::VonMises(point) => point.reset(),
            Self::DruckerPrager(point) => point.reset(),
        }
    }
    pub(crate) fn from_lame(lambda: f64, mu: f64, law: YieldLaw) -> Result<Self, Error> {
        match law {
            YieldLaw::VonMises(limit) => VonMises::from_lame(lambda, mu, limit).map(Self::from),
            YieldLaw::DruckerPrager {
                intercept,
                alpha,
                dilatancy,
            } => {
                DruckerPrager::from_moduli(lambda + (2. / 3.) * mu, mu, intercept, alpha, dilatancy)
                    .map(Self::from)
            }
        }
    }

    pub(crate) fn state(&self) -> &State {
        match self {
            Self::VonMises(point) => point.state(),
            Self::DruckerPrager(point) => point.state(),
        }
    }

    pub(crate) fn trial(&self, strain: [f64; 6]) -> Result<State, Error> {
        match self {
            Self::VonMises(point) => point.trial(strain),
            Self::DruckerPrager(point) => point.trial(strain),
        }
    }

    pub(crate) fn update(&mut self, strain: [f64; 6]) -> Result<State, Error> {
        match self {
            Self::VonMises(point) => point.update(strain),
            Self::DruckerPrager(point) => point.update(strain),
        }
    }
}
