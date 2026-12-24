//! ChSystemNSC linearized Euler for shaft-only systems with VI solvers.
use super::{checkpoint::Train, Error, Shaft, StepDriver};
use crate::solver::{ChronoPsor, Constraint, PJacobi, SolveError};

/// Ordered projected sweeps on the assembled drivetrain. Unlike the
/// default train solver, reaching the iteration cap commits the last sweep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShaftSweep {
    Psor(ChronoPsor),
    PJacobi(PJacobi),
}

/// One active ChVariablesShaft block. Its index in `ShaftStep::variables`
/// is its offset in the shaft-only position and velocity vectors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftVariable {
    pub shaft: usize,
    /// Lumped inertia and incoming (speed-limited) state.
    pub inertia: f64,
    pub angle: f64,
    pub speed: f64,
    /// M v + dt F before constraint reactions, in N m s. Includes
    /// engine, converter and other explicit loads in the train.
    pub rhs: f64,
    /// Implicit Euler integrates this rate before limiting the exposed speed.
    pub solved_speed: f64,
}

impl ShaftVariable {
    /// ChLoadable scalar state increment from the incoming angle.
    pub fn increment(&self, delta: f64) -> Option<f64> {
        let angle = self.angle + delta;
        angle.is_finite().then_some(angle)
    }
}

/// The active descriptor and convergence diagnostics of one accepted step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ShaftStep {
    pub variables: Vec<ShaftVariable>,
    pub iterations: usize,
    pub max_violation: f64,
    pub max_delta: f64,
    pub converged: bool,
}

impl ShaftStep {
    /// Offset and associated variable, or None for a disabled or absent shaft.
    pub fn variable(&self, shaft: usize) -> Option<(usize, &ShaftVariable)> {
        let i = self
            .variables
            .binary_search_by_key(&shaft, |v| v.shaft)
            .ok()?;
        Some((i, &self.variables[i]))
    }
}

impl Train {
    /// Advance all shaft rows together, in link order. The previous link
    /// reactions supply warm impulses scaled by the incoming timestep.
    /// Keep the link order stable between warm starts. Automatic gearbox
    /// rows and the direct linear clutch model use a different history.
    pub fn step_sweep(&mut self, dt: f64, solver: ShaftSweep) -> Result<ShaftStep, Error> {
        if !self.transmissions.is_empty() {
            return Err(Error::InvalidTransmission(0));
        }
        let warm = match solver {
            ShaftSweep::Psor(s) => s.warm_start,
            ShaftSweep::PJacobi(s) => s.warm_start,
        };
        let mut sweep = Sweep {
            solver,
            previous: if warm {
                self.reactions.clone()
            } else {
                Vec::new()
            },
            output: ShaftStep::default(),
        };
        self.step_dispatch(dt, Some(StepDriver::Sweep(&mut sweep)))?;
        Ok(sweep.output)
    }
}

pub(super) struct Sweep {
    solver: ShaftSweep,
    previous: Vec<f64>,
    output: ShaftStep,
}

pub(crate) fn seed_rows(
    rows: &mut [Constraint],
    active: &[(usize, f64)],
    previous: &[f64],
    dt: f64,
) {
    for (row, &(id, scale)) in rows.iter_mut().zip(active) {
        row.lambda = previous.get(id).copied().unwrap_or_default() * dt * scale;
    }
}

impl Sweep {
    pub(super) fn solve(
        &mut self,
        shafts: &[Shaft],
        inverse: &[f64],
        rhs: &[f64],
        rows: &mut [Constraint],
        active: &[(usize, f64)],
        dt: f64,
    ) -> Result<Vec<f64>, Error> {
        // The shared row assembler uses shaft IDs. Keep disabled slots
        // at zero inverse inertia and return compact offsets only for
        // active variables, as ChSystemDescriptor does.
        let free: Vec<_> = rhs.iter().zip(inverse).map(|(f, m)| f * m).collect();
        seed_rows(rows, active, &self.previous, dt);
        let result = match self.solver {
            ShaftSweep::Psor(s) => s.solve(inverse, &free, rows),
            ShaftSweep::PJacobi(s) => s.solve(inverse, &free, rows),
        }
        .map_err(Error::Solve)?;
        if !result.velocity.iter().all(|v| v.is_finite()) {
            return Err(Error::Solve(SolveError::NumericalOverflow));
        }
        self.output = ShaftStep {
            iterations: result.iterations,
            max_violation: result.max_violation,
            max_delta: result.max_delta,
            converged: result.converged,
            variables: shafts
                .iter()
                .enumerate()
                .filter(|(_, s)| !s.fixed)
                .map(|(id, s)| ShaftVariable {
                    shaft: id,
                    inertia: s.inertia,
                    angle: s.angle,
                    speed: s.speed,
                    rhs: rhs[id],
                    solved_speed: result.velocity[id],
                })
                .collect(),
        };
        Ok(result.velocity)
    }
}
