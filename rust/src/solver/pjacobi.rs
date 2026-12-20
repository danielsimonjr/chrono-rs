//! Scalar projected Jacobi following ChSolverPJacobi.cpp (Project Chrono,
//! Alessandro Tasora and Radu Serban, BSD-3-Clause).
use super::{finite, prepare_rows, Constraint, InitialState, SolveError};

/// Simultaneous projected updates for scalar constraints with diagonal inverse mass.
#[derive(Clone, Copy, Debug)]
pub struct PJacobi {
    pub max_iterations: usize,
    /// Stop after a sweep when its incoming violation is strictly below this
    /// threshold. Zero requests a fixed number of sweeps.
    pub tolerance: f64,
    /// Relaxation in (0, 2). Strong coupling can require a small value.
    pub omega: f64,
    /// Weight of the projected multiplier in (0, 1].
    pub sharpness: f64,
    /// Retain the incoming multipliers. Chrono applies only subsequent changes
    /// to the supplied free velocity, including on the first sweep.
    pub warm_start: bool,
}

impl Default for PJacobi {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            tolerance: 0.,
            omega: 0.2,
            sharpness: 1.,
            warm_start: false,
        }
    }
}

/// Chrono's last-sweep diagnostics and resulting velocity.
#[derive(Debug)]
pub struct JacobiSolution {
    pub velocity: Vec<f64>,
    pub iterations: usize,
    /// Maximum violation measured before the final update.
    pub max_violation: f64,
    /// Largest absolute change in a multiplier during the final update.
    pub max_delta: f64,
    /// Whether the stopping test succeeded. A fixed sweep count leaves this false.
    pub converged: bool,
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

impl PJacobi {
    /// Solve bilateral, unilateral and boxed scalar rows. Every row sees the
    /// same velocity throughout a sweep. Failure leaves all multipliers intact.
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
        if self.max_iterations == 0
            || joint_rows > constraints.len()
            || constraints.len() - joint_rows != 3 * friction.len()
            || friction.iter().any(|mu| !mu.is_finite() || *mu < 0.)
            || !self.tolerance.is_finite()
            || self.tolerance < 0.
            || !(0. < self.omega && self.omega < 2.)
            || !(0. < self.sharpness && self.sharpness <= 1.)
        {
            return Err(SolveError::InvalidSettings);
        }
        let InitialState {
            mut velocity,
            mut rows,
        } = prepare_rows(
            inverse_mass,
            free_velocity,
            constraints,
            self.warm_start,
            joint_rows,
        )?;
        // Chrono averages the three Schur entries including compliance before
        // the first sweep. An individual tangent may have zero inverse mass.
        for (group, block) in rows[joint_rows..]
            .as_chunks_mut::<3>()
            .0
            .iter_mut()
            .enumerate()
        {
            let start = joint_rows + 3 * group;
            for (i, row) in constraints[start..start + 3].iter().enumerate() {
                let valid_lower = if i == 0 {
                    row.lower.is_finite() && row.lower <= 0.
                } else {
                    row.lower == f64::NEG_INFINITY
                };
                if !valid_lower || row.upper != f64::INFINITY {
                    return Err(SolveError::InvalidConstraint(start + i));
                }
            }
            let average = finite((block[0].0 + block[1].0 + block[2].0) * (1. / 3.))?;
            if average == 0. {
                return Err(SolveError::SingularConstraint(start));
            }
            for (diagonal, _) in block {
                *diagonal = average;
            }
        }
        let mut deltas = vec![0.; rows.len()];
        let mut iterations = 0;
        let mut max_violation = 0.0_f64;
        let mut max_delta = 0.0_f64;
        while !rows.is_empty() && iterations < self.max_iterations {
            max_violation = 0.;
            max_delta = 0.;
            // Reuse the delta buffer for the trial multipliers until all
            // projections are complete. Smoothing follows cone projection.
            for (i, row) in constraints.iter().enumerate() {
                let (diagonal, lambda) = rows[i];
                let residual = row.residual(&velocity, lambda)?;
                let trial = finite(lambda - (self.omega / diagonal) * residual)?;
                deltas[i] = if i < joint_rows {
                    max_violation = max_violation.max(violation(row, lambda, residual));
                    row.project(trial)
                } else {
                    if (i - joint_rows).is_multiple_of(3) {
                        max_violation = max_violation.max(-residual);
                    }
                    trial
                };
            }
            let triples = deltas[joint_rows..].as_chunks_mut::<3>().0;
            for (group, (triple, &mu)) in triples.iter_mut().zip(friction).enumerate() {
                super::cone::slide(triple, mu, -constraints[joint_rows + 3 * group].lower)?;
            }
            for ((row, (_, lambda)), &projected) in constraints.iter().zip(&mut rows).zip(&deltas) {
                let next = finite(self.sharpness * projected + (1. - self.sharpness) * *lambda)?;
                let delta = finite(next - *lambda)?;
                max_delta = max_delta.max(delta.abs());
                *lambda = next;
                row.increment(&mut velocity, inverse_mass, delta)?;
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
