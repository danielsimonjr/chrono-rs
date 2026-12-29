//! Projected sweeps following ChSolverPJacobi.cpp and ChSolverPSOR.cpp (Project Chrono,
//! Alessandro Tasora and Radu Serban, BSD-3-Clause).
use super::{finite, prepare_rows, Constraint, InitialState, SolveError};

/// Simultaneous projected Jacobi updates. Every row sees the same
/// velocity throughout a sweep.
pub type PJacobi = ProjectedSweep<false>;

/// Sequential projected successive over-relaxation following ChSolverPSOR.
/// Each scalar or contact triple updates velocity before the next block.
pub type ChronoPsor = ProjectedSweep<true>;

/// Shared settings for [PJacobi] and [ChronoPsor] with diagonal inverse mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProjectedSweep<const SEQUENTIAL: bool> {
    pub max_iterations: usize,
    /// Stop after a sweep when its incoming violation is strictly below this
    /// threshold. Zero requests a fixed number of sweeps.
    pub tolerance: f64,
    /// Relaxation in (0, 2). Strong coupling can require a small value.
    pub omega: f64,
    /// Weight of the projected multiplier in (0, 1].
    pub sharpness: f64,
    /// Apply the incoming multipliers to the free velocity once before
    /// iterating. Both solvers then apply changes in the multipliers.
    pub warm_start: bool,
}

impl<const SEQUENTIAL: bool> Default for ProjectedSweep<SEQUENTIAL> {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            tolerance: 0.,
            omega: if SEQUENTIAL { 1. } else { 0.2 },
            sharpness: 1.,
            warm_start: false,
        }
    }
}

impl PJacobi {
    /// Pre-#596 scalar archive replay. Keep the initial reactions for the
    /// row equations but skip their velocity impulse before the first sweep.
    pub(crate) fn solve_legacy_archive(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
    ) -> Result<JacobiSolution, SolveError> {
        if !self.valid() {
            return Err(SolveError::InvalidSettings);
        }
        let n = constraints.len();
        let state = prepare_rows(inverse_mass, free_velocity, constraints, self.warm_start, n)?;
        let sweep = Self {
            warm_start: false,
            ..*self
        };
        sweep.sweep(inverse_mass, constraints, n, &[], state, None)
    }
}

/// Chrono's last-sweep diagnostics and resulting velocity.
#[derive(Debug)]
pub struct JacobiSolution {
    pub velocity: Vec<f64>,
    pub iterations: usize,
    /// Maximum incoming row violation during the final sweep.
    pub max_violation: f64,
    /// Largest absolute change in a multiplier during the final update.
    pub max_delta: f64,
    /// Whether the stopping test succeeded. A fixed sweep count leaves this false.
    pub converged: bool,
}

/// Projected Jacobi and PSOR histories padded to max_iterations entries.
/// Unlike APGD, both solvers record the final converged sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepHistory {
    /// Maximum violation measured during each sweep.
    pub violation: Vec<f64>,
    /// Maximum absolute multiplier change during each sweep.
    pub delta_lambda: Vec<f64>,
}

fn violation(row: &Constraint, lambda: f64, residual: f64) -> f64 {
    if row.unilateral {
        // ChConstraint::Violation ignores separation for unilateral rows.
        (-residual).max(0.)
    } else if lambda - 1e-4 < row.lower || lambda + 1e-4 > row.upper {
        // ChConstraintTwoGenericBoxed suppresses violations near either bound.
        0.
    } else {
        residual.abs()
    }
}

impl<const SEQUENTIAL: bool> ProjectedSweep<SEQUENTIAL> {
    /// String representation of ChSolver::Type for the selected sweep.
    pub const fn solver_type(&self) -> &'static str {
        if SEQUENTIAL {
            "PSOR"
        } else {
            "PJACOBI"
        }
    }

    // An empty sweep has zero violation. The stopping test is strict.
    pub(crate) fn empty_iterations(&self) -> usize {
        if self.tolerance > 0. {
            1
        } else {
            self.max_iterations
        }
    }

    pub(crate) fn valid(&self) -> bool {
        self.max_iterations > 0
            && self.tolerance.is_finite()
            && self.tolerance >= 0.
            && 0. < self.omega
            && self.omega < 2.
            && 0. < self.sharpness
            && self.sharpness <= 1.
    }

    /// Solve bilateral, unilateral and boxed scalar rows.
    /// Failure leaves all multipliers intact.
    pub fn solve(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
    ) -> Result<JacobiSolution, SolveError> {
        self.solve_contacts(
            inverse_mass,
            free_velocity,
            constraints,
            constraints.len(),
            &[],
        )
    }

    /// Solve scalar rows followed by sliding contact triples. Each friction
    /// coefficient corresponds to a normal and two bilateral tangent rows.
    /// Use a unilateral normal or a lower bound of minus the cohesive impulse.
    /// Chrono measures contact violation only along the closing normal.
    pub fn solve_contacts(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[f64],
    ) -> Result<JacobiSolution, SolveError> {
        // Check the scalar API's row count before allocating triples or
        // inspecting contact bounds, preserving its layout error ordering.
        if constraints.len().checked_sub(joint_rows) != Some(3 * friction.len())
            || friction.iter().any(|mu| !mu.is_finite() || *mu < 0.)
        {
            return Err(SolveError::InvalidSettings);
        }
        let coefficients: Vec<_> = friction.iter().map(|&mu| [mu, 0., 0.]).collect();
        self.solve_resistance(
            inverse_mass,
            free_velocity,
            constraints,
            joint_rows,
            &coefficients,
        )
    }

    /// Solve contacts with [sliding, rolling, spinning] coefficients.
    /// Append spin, roll U and roll V after the force triple whenever either
    /// resistance is positive. As in Chrono, projecting these angular rows can
    /// change the stored normal after its velocity increment has been recorded.
    pub fn solve_resistance(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<JacobiSolution, SolveError> {
        self.solve_impl(
            inverse_mass,
            free_velocity,
            constraints,
            joint_rows,
            friction,
            None,
        )
    }

    /// As [Self::solve_resistance], with both ChIterativeSolverVI histories
    /// enabled. Recording is limited to 100,000 entries per vector.
    pub fn solve_recorded(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<(JacobiSolution, SweepHistory), SolveError> {
        let mut history = self.new_history()?;
        let result = self.solve_impl(
            inverse_mass,
            free_velocity,
            constraints,
            joint_rows,
            friction,
            Some(&mut history),
        )?;
        Ok((result, history))
    }

    pub(super) fn new_history(&self) -> Result<SweepHistory, SolveError> {
        if !self.valid() || self.max_iterations > 100_000 {
            return Err(SolveError::InvalidSettings);
        }
        Ok(SweepHistory {
            violation: vec![0.; self.max_iterations],
            delta_lambda: vec![0.; self.max_iterations],
        })
    }

    fn solve_impl(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
        history: Option<&mut SweepHistory>,
    ) -> Result<JacobiSolution, SolveError> {
        super::cone::validate_layout(constraints, joint_rows, friction)?;
        if !self.valid() {
            return Err(SolveError::InvalidSettings);
        }
        let state = prepare_rows(
            inverse_mass,
            free_velocity,
            constraints,
            self.warm_start,
            joint_rows,
        )?;
        self.sweep(
            inverse_mass,
            constraints,
            joint_rows,
            friction,
            state,
            history,
        )
    }

    pub(super) fn sweep(
        &self,
        inverse_mass: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
        state: InitialState,
        mut history: Option<&mut SweepHistory>,
    ) -> Result<JacobiSolution, SolveError> {
        let InitialState {
            mut velocity,
            mut rows,
        } = state;
        if rows.is_empty() {
            return Ok(JacobiSolution {
                velocity,
                iterations: self.empty_iterations(),
                max_violation: 0.,
                max_delta: 0.,
                converged: self.tolerance > 0.,
            });
        }
        super::average_contact_diagonals(&mut rows, joint_rows)?;
        if self.warm_start {
            // Chrono applies the original guesses before the first projection.
            for (row, &(_, lambda)) in constraints.iter().zip(&rows) {
                row.increment(&mut velocity, inverse_mass, lambda)?;
            }
        }
        // Jacobi defers all velocity changes to the end of the sweep.
        // PSOR needs only a single block of trial multipliers at a time.
        let mut pending = if SEQUENTIAL {
            Vec::new()
        } else {
            vec![0.; rows.len()]
        };
        let mut iterations = 0;
        let mut max_violation = 0.0_f64;
        let mut max_delta = 0.0_f64;
        while iterations < self.max_iterations {
            max_violation = 0.;
            max_delta = 0.;
            let mut trial = |i: usize, (diagonal, lambda): (f64, f64), velocity: &[f64]| {
                let row = &constraints[i];
                let residual = row.residual(velocity, lambda)?;
                if i < joint_rows {
                    max_violation = max_violation.max(violation(row, lambda, residual));
                } else if (i - joint_rows).is_multiple_of(3) {
                    max_violation = max_violation.max(-residual);
                }
                finite(lambda - (self.omega / diagonal) * residual)
            };
            let mut record = |i: usize, projected: f64, lambda: &mut f64, velocity: &mut [f64]| {
                let next = finite(self.sharpness * projected + (1. - self.sharpness) * *lambda)?;
                let delta = finite(next - *lambda)?;
                max_delta = max_delta.max(delta.abs());
                *lambda = next;
                if SEQUENTIAL {
                    constraints[i].increment(velocity, inverse_mass, delta)
                } else {
                    pending[i] = delta;
                    Ok(())
                }
            };
            for i in 0..joint_rows {
                let value = constraints[i].project(trial(i, rows[i], &velocity)?);
                record(i, value, &mut rows[i].1, &mut velocity)?;
            }
            let mut start = joint_rows;
            for &[slide, roll, spin] in friction {
                // The three components of a cone always see the same velocity.
                // Project the angular block after applying the force block in
                // PSOR. A revised normal cannot change a recorded increment.
                let normal = start;
                let blocks = if roll > 0. || spin > 0. { 2 } else { 1 };
                for block in 0..blocks {
                    let mut values = [0.; 3];
                    for (j, value) in values.iter_mut().enumerate() {
                        *value = trial(start + j, rows[start + j], &velocity)?;
                    }
                    if block == 0 {
                        super::cone::slide(&mut values, slide, -constraints[start].lower)?;
                    } else {
                        super::cone::resistance(&mut rows[normal].1, &mut values, roll, spin)?;
                    }
                    for (j, value) in values.into_iter().enumerate() {
                        record(start + j, value, &mut rows[start + j].1, &mut velocity)?;
                    }
                    start += 3;
                }
            }
            if !SEQUENTIAL {
                for (row, &delta) in constraints.iter().zip(&pending) {
                    row.increment(&mut velocity, inverse_mass, delta)?;
                }
            }
            if let Some(h) = &mut history {
                h.violation[iterations] = max_violation;
                h.delta_lambda[iterations] = max_delta;
            }
            iterations += 1;
            if max_violation < self.tolerance {
                break;
            }
        }
        for (row, (_, lambda)) in constraints.iter_mut().zip(rows) {
            row.lambda = lambda;
        }
        Ok(JacobiSolution {
            velocity,
            iterations,
            max_violation,
            max_delta,
            converged: max_violation < self.tolerance,
        })
    }
}
