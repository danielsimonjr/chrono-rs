//! Pressure-dependent perfect plasticity with a linear flow potential.
//! Uses the sign and cone conventions of ChContinuumDruckerPrager.
use super::{equivalent_stress, State};
use crate::tetra::Error;

mod project;
mod tangent;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Branch {
    Elastic,
    Face,
    Apex,
}

#[derive(Clone, Copy, Debug)]
struct Return {
    stress: [f64; 6],
    flow: [f64; 6],
    mean: f64,
    dev: [f64; 6],
    radius: f64,
    scale: f64,
    branch: Branch,
}

/// A pressure-sensitive material point with tensile stress positive.
/// The yield function is `sqrt(J2) + alpha I1 − intercept`. The flow
/// potential replaces alpha with dilatancy. The cone face uses a closed-form
/// backward Euler return. Beyond the tip a tensile cutoff projects to the apex.
#[derive(Clone, Debug, PartialEq)]
pub struct DruckerPrager {
    bulk: f64,
    mu: f64,
    intercept: f64,
    alpha: f64,
    dilatancy: f64,
    state: State,
}

impl DruckerPrager {
    /// Young's modulus and the zero-pressure shear intercept are in Pa.
    /// Require 0 ≤ dilatancy ≤ alpha and a nonnegative intercept.
    pub fn new(
        young: f64,
        poisson: f64,
        intercept: f64,
        alpha: f64,
        dilatancy: f64,
    ) -> Result<Self, Error> {
        if !(young > 0. && poisson > -1. && poisson < 0.5) {
            return Err(Error::InvalidMaterial);
        }
        let bulk = young / (3. * (1. - 2. * poisson));
        let mu = young / (2. * (1. + poisson));
        Self::from_moduli(bulk, mu, intercept, alpha, dilatancy)
    }

    pub(super) fn from_moduli(
        bulk: f64,
        mu: f64,
        intercept: f64,
        alpha: f64,
        dilatancy: f64,
    ) -> Result<Self, Error> {
        if [intercept, alpha, dilatancy]
            .iter()
            .any(|&x| !x.is_finite() || x < 0.)
            || dilatancy > alpha
            || (alpha == 0. && intercept == 0.)
        {
            return Err(Error::InvalidMaterial);
        }
        if bulk <= 0.
            || mu <= 0.
            || !(bulk + 4. / 3. * mu).is_finite()
            || !(mu + 9. * bulk * alpha * dilatancy).is_finite()
            || !(3_f64.sqrt() * intercept).is_finite()
        {
            return Err(Error::InvalidMaterial);
        }
        let mut model = Self {
            bulk,
            mu,
            intercept,
            alpha,
            dilatancy,
            state: State::default(),
        };
        model.reset();
        Ok(model)
    }

    /// Convert cohesion in Pa and friction angle phi in radians using
    /// ChContinuumDruckerPrager::SetFromMohrCoulomb. Dilatancy is the
    /// dimensionless flow coefficient, not an angle.
    pub fn from_mohr_coulomb(
        young: f64,
        poisson: f64,
        cohesion: f64,
        phi: f64,
        inner: bool,
        dilatancy: f64,
    ) -> Result<Self, Error> {
        if !(0.0..std::f64::consts::FRAC_PI_2).contains(&phi) || cohesion < 0. {
            return Err(Error::InvalidMaterial);
        }
        let (s, c) = phi.sin_cos();
        let denom = 3_f64.sqrt() * if inner { 3. - s } else { 3. + s };
        Self::new(
            young,
            poisson,
            cohesion * (6. * c / denom),
            2. * s / denom,
            dilatancy,
        )
    }

    /// Restore the stress-free state and elastic tangent.
    pub fn reset(&mut self) {
        let mut tangent = [[0.; 6]; 6];
        for (i, row) in tangent.iter_mut().enumerate() {
            if i < 3 {
                row[..3].fill(self.bulk - 2. / 3. * self.mu);
                row[i] = self.bulk + 4. / 3. * self.mu;
            } else {
                row[i] = self.mu;
            }
        }
        self.state = State {
            yield_stress: 3_f64.sqrt() * self.intercept,
            tangent,
            ..State::default()
        };
    }

    pub fn state(&self) -> &State {
        &self.state
    }

    /// Mean normal stress in Pa, negative in compression.
    pub fn mean_stress(&self, state: &State) -> f64 {
        state.stress[..3].iter().map(|s| s / 3.).sum()
    }

    /// Deviatoric stress measure sqrt(J2) in Pa.
    pub fn radius(&self, state: &State) -> f64 {
        state.equivalent_stress / 3_f64.sqrt()
    }

    /// Signed yield function in Pa. Negative values are inside the cone.
    pub fn yield_function(&self, state: &State) -> f64 {
        self.radius(state) + self.alpha * (3. * self.mean_stress(state)) - self.intercept
    }

    /// Evaluate total engineering strain without changing the accepted history.
    pub fn trial(&self, strain: [f64; 6]) -> Result<State, Error> {
        let trial = std::array::from_fn(|i| strain[i] - self.state.plastic[i]);
        if !trial.iter().all(|x| x.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        let p = project::project(self, trial)?;
        let tangent = tangent::stiffness(self, &p)?;
        let stress = p.stress;
        // Avoid cancellation of trial strain and plastic flow far past yield.
        let elastic = if p.branch == Branch::Elastic {
            trial
        } else {
            std::array::from_fn(|i| {
                if i < 3 {
                    (p.mean / self.bulk) / 3. + 0.5 * (p.dev[i] * p.scale / self.mu)
                } else {
                    stress[i] / self.mu
                }
            })
        };
        let plastic = std::array::from_fn(|i| self.state.plastic[i] + p.flow[i]);
        let work = |increment: [f64; 6]| {
            stress
                .iter()
                .zip(increment)
                .map(|(s, e)| s * e)
                .sum::<f64>()
        };
        let elastic_energy = 0.5 * work(elastic);
        let dissipation = work(p.flow);
        let dissipated = self.state.dissipated + dissipation.max(0.);
        let mut state = State {
            strain,
            elastic,
            plastic,
            stress,
            equivalent_stress: equivalent_stress(stress),
            yield_stress: 0.,
            elastic_energy,
            dissipated,
            tangent,
        };
        state.yield_stress =
            3_f64.sqrt() * (self.intercept - self.alpha * (3. * self.mean_stress(&state))).max(0.);
        if !elastic
            .iter()
            .chain(&plastic)
            .chain(&stress)
            .all(|x| x.is_finite())
            || ![
                elastic_energy,
                dissipation,
                dissipated,
                state.equivalent_stress,
                state.yield_stress,
                self.yield_function(&state),
            ]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err(Error::NumericalFailure);
        }
        Ok(state)
    }

    /// Commit a successful update. Invalid inputs leave the prior state intact.
    pub fn update(&mut self, strain: [f64; 6]) -> Result<State, Error> {
        self.state = self.trial(strain)?;
        Ok(self.state)
    }
}
