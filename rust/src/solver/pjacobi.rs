//! Scalar projected Jacobi following ChSolverPJacobi.cpp (Project Chrono,
//! Alessandro Tasora and Radu Serban, BSD-3-Clause).
use super::{finite, prepare_rows, Constraint, InitialState, SolveError};

/// Simultaneous projected updates for scalar constraints with diagonal inverse mass.
#[derive(Clone, Copy, Debug, PartialEq)]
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
        super::cone::validate_layout(constraints, joint_rows, friction)?;
        if !self.valid() {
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
        if rows.is_empty() {
            return Ok(JacobiSolution {
                velocity,
                iterations: self.empty_iterations(),
                max_violation: 0.,
                max_delta: 0.,
                converged: self.tolerance > 0.,
            });
        }
        // Chrono averages the three Schur entries including compliance before
        // the first sweep. An individual tangent may have zero inverse mass.
        for (group, block) in rows[joint_rows..]
            .as_chunks_mut::<3>()
            .0
            .iter_mut()
            .enumerate()
        {
            let start = joint_rows + 3 * group;
            let average = finite((block[0].0 + block[1].0 + block[2].0) * (1. / 3.))?;
            if average == 0. {
                return Err(SolveError::SingularConstraint(start));
            }
            for (diagonal, _) in block {
                *diagonal = average;
            }
        }
        let mut trials = vec![0.; rows.len()];
        let mut iterations = 0;
        let mut max_violation = 0.0_f64;
        let mut max_delta = 0.0_f64;
        while iterations < self.max_iterations {
            max_violation = 0.;
            max_delta = 0.;
            // Evaluate all trials before updating any velocities.
            for (i, row) in constraints.iter().enumerate() {
                let (diagonal, lambda) = rows[i];
                let residual = row.residual(&velocity, lambda)?;
                let trial = finite(lambda - (self.omega / diagonal) * residual)?;
                trials[i] = if i < joint_rows {
                    max_violation = max_violation.max(violation(row, lambda, residual));
                    row.project(trial)
                } else {
                    if (i - joint_rows).is_multiple_of(3) {
                        max_violation = max_violation.max(-residual);
                    }
                    trial
                };
            }
            let mut record =
                |i: usize, projected: f64, lambda: &mut f64| -> Result<(), SolveError> {
                    let next =
                        finite(self.sharpness * projected + (1. - self.sharpness) * *lambda)?;
                    let delta = finite(next - *lambda)?;
                    max_delta = max_delta.max(delta.abs());
                    *lambda = next;
                    constraints[i].increment(&mut velocity, inverse_mass, delta)?;
                    Ok(())
                };
            for i in 0..joint_rows {
                record(i, trials[i], &mut rows[i].1)?;
            }
            let mut start = joint_rows;
            for &[slide, roll, spin] in friction {
                let block = trials[start..].first_chunk_mut().unwrap();
                super::cone::slide(block, slide, -constraints[start].lower)?;
                for (j, &trial) in block.iter().enumerate() {
                    record(start + j, trial, &mut rows[start + j].1)?;
                }
                if roll > 0. || spin > 0. {
                    // The force increment is already fixed. The adjusted normal
                    // survives into the next sweep and the reported load only.
                    let torque = trials[start + 3..].first_chunk_mut().unwrap();
                    super::cone::resistance(&mut rows[start].1, torque, roll, spin)?;
                    start += 3;
                    for (j, &trial) in torque.iter().enumerate() {
                        record(start + j, trial, &mut rows[start + j].1)?;
                    }
                }
                start += 3;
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
