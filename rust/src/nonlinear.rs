//! Nonlinear HHT dynamics for scalar masses joined by cubic springs and dashpots.
//!
//! Each free coordinate has a constant positive mass. Forces are evaluated at
//! both endpoints of each step. The nonlinear solve uses the exact tangent at
//! each Newton iterate, following the acceleration formulation of Chrono's
//! `ChTimestepperHHT` with eliminated ground coordinates.
use crate::{dense::MAX_DOF, linear::LinearError};

mod newton;
mod spring;
pub use spring::Spring;

/// Integration and nonlinear convergence settings.
#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Numerical damping parameter in [-1/3, 0]. Zero gives average acceleration.
    pub hht_alpha: f64,
    /// Maximum acceptable absolute force imbalance per coordinate in newtons.
    pub tolerance: f64,
    /// Maximum Newton corrections per step.
    pub max_iterations: usize,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            hht_alpha: 0.,
            tolerance: 1e-10,
            max_iterations: 20,
        }
    }
}

/// Latest accepted endpoint. All vectors are in mass order.
#[derive(Clone, Debug, PartialEq)]
pub struct State {
    pub time: f64,
    pub displacement: Vec<f64>,
    pub velocity: Vec<f64>,
    /// HHT algorithmic acceleration.
    pub acceleration: Vec<f64>,
    /// Newton corrections used for the last accepted step.
    pub iterations: usize,
    /// Infinity norm of the weighted equilibrium residual in newtons.
    pub residual: f64,
    // Unweighted endpoint force, including the applied load.
    force: Vec<f64>,
    load: Vec<f64>,
}

/// A one-dimensional network of at most 256 masses.
#[derive(Clone, Debug)]
pub struct Network {
    masses: Vec<f64>,
    springs: Vec<Spring>,
    options: Options,
    state: State,
}

impl Network {
    /// Start at rest with zero applied force. Coordinates measure displacement
    /// from the unloaded configuration, so all spring extensions initially vanish.
    pub fn new(
        masses: Vec<f64>,
        springs: Vec<Spring>,
        options: Options,
    ) -> Result<Self, LinearError> {
        let n = masses.len();
        if !(1..=MAX_DOF).contains(&n)
            || masses.iter().any(|m| !m.is_finite() || *m <= 0.)
            || !(-1. / 3. ..=0.).contains(&options.hht_alpha)
            || !options.tolerance.is_finite()
            || options.tolerance <= 0.
            || options.max_iterations == 0
        {
            return Err(LinearError::InvalidInput);
        }
        for spring in &springs {
            spring.validate(n)?;
        }
        let state = State {
            time: 0.,
            displacement: vec![0.; n],
            velocity: vec![0.; n],
            acceleration: vec![0.; n],
            force: vec![0.; n],
            load: vec![0.; n],
            iterations: 0,
            residual: 0.,
        };
        Ok(Self {
            masses,
            springs,
            options,
            state,
        })
    }

    /// Read the last successfully initialized or advanced state.
    pub fn state(&self) -> &State {
        &self.state
    }

    fn check(&self, values: &[f64]) -> Result<(), LinearError> {
        if values.len() != self.masses.len() || !values.iter().all(|v| v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        Ok(())
    }

    /// Reset time and compute initial acceleration from the instantaneous net force.
    /// Failed initialization preserves the prior state and force history.
    pub fn initialize(
        &mut self,
        displacement: &[f64],
        velocity: &[f64],
        load: &[f64],
    ) -> Result<(), LinearError> {
        self.check(displacement)?;
        self.check(velocity)?;
        self.check(load)?;
        let (force, _) = self.evaluate(displacement, velocity, load, 0., 0.)?;
        let acceleration: Vec<_> = force.iter().zip(&self.masses).map(|(f, m)| f / m).collect();
        if !acceleration.iter().all(|a| a.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        self.state = State {
            time: 0.,
            displacement: displacement.to_vec(),
            velocity: velocity.to_vec(),
            acceleration,
            force,
            load: load.to_vec(),
            iterations: 0,
            residual: 0.,
        };
        Ok(())
    }

    /// Advance by dt seconds under the supplied end-of-step forces.
    /// On [LinearError::NoConvergence] the caller can retry with a shorter
    /// interval and a load evaluated at the revised endpoint.
    pub fn step(&mut self, dt: f64, load: &[f64]) -> Result<(), LinearError> {
        self.step_ramp(dt, load, 0).map(|_| ())
    }

    /// Attempt the full interval, bisecting on Newton nonconvergence only.
    /// Interpolate the applied force linearly from the last accepted load.
    /// Allow up to eight halvings per branch. Return the number of accepted
    /// substeps. The entire interval commits atomically, and diagnostics
    /// describe the final substep. This controls convergence, not time error.
    pub fn step_ramp(
        &mut self,
        dt: f64,
        load: &[f64],
        max_halvings: usize,
    ) -> Result<usize, LinearError> {
        if !dt.is_finite() || dt <= 0. || max_halvings > 8 {
            return Err(LinearError::InvalidInput);
        }
        self.check(load)?;
        let (next, count) = self.interval(&self.state, dt, load, max_halvings)?;
        self.state = next;
        Ok(count)
    }

    fn interval(
        &self,
        start: &State,
        dt: f64,
        load: &[f64],
        depth: usize,
    ) -> Result<(State, usize), LinearError> {
        match newton::advance(self, start, load, dt) {
            Ok(next) => Ok((next, 1)),
            Err(LinearError::NoConvergence) if depth > 0 => {
                let midpoint: Vec<_> = start
                    .load
                    .iter()
                    .zip(load)
                    .map(|(a, b)| 0.5 * a + 0.5 * b)
                    .collect();
                let (mid, left) = self.interval(start, dt / 2., &midpoint, depth - 1)?;
                let (end, right) = self.interval(&mid, dt / 2., load, depth - 1)?;
                Ok((end, left + right))
            }
            Err(error) => Err(error),
        }
    }
}
