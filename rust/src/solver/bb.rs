//! Adapted from ChSolverBB.cpp by Alessandro Tasora and Radu Serban
//! (Project Chrono, BSD-3-Clause).

use super::{finite, initialize, Constraint, InitialState, Solution, SolveError};

/// Projected Barzilai-Borwein iteration with alternating BB1/BB2 spectral
/// steps, nonmonotone Armijo search and best-iterate recovery.
#[derive(Clone, Copy, Debug)]
pub struct Bb {
    pub max_iterations: usize,
    /// Absolute maximum projected violation, measured as for [super::Psor].
    pub tolerance: f64,
    pub warm_start: bool,
    /// Scale each gradient entry by the inverse Schur diagonal.
    pub precondition: bool,
}

impl Default for Bb {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            tolerance: 1e-10,
            warm_start: false,
            precondition: true,
        }
    }
}

impl Bb {
    /// Minimize the dual quadratic over the constraint impulse bounds.
    /// Returns the best feasible iterate if the iteration budget is exhausted.
    /// On error the original constraint multipliers are preserved.
    pub fn solve(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
    ) -> Result<Solution, SolveError> {
        if self.max_iterations == 0 || !self.tolerance.is_finite() || self.tolerance < 0.0 {
            return Err(SolveError::InvalidSettings);
        }
        let InitialState { mut velocity, rows } =
            initialize(inverse_mass, free_velocity, constraints, self.warm_start)?;
        let (diagonal, mut lambda): (Vec<_>, Vec<_>) = rows.into_iter().unzip();
        let mut best = lambda.clone();
        let mut max_violation = f64::INFINITY;
        let mut iterations = 0;
        let mut gradient = vec![0.0; lambda.len()];
        let mut direction = vec![0.0; lambda.len()];
        let mut delta_v = vec![0.0; velocity.len()];
        let mut alpha = 1e-4;
        // Objective values relative to the initial point. The quadratic
        // along a direction is exact, so backtracking needs no extra matvec.
        let mut history = [0.0_f64; 10];
        let mut objective = 0.0;
        let metric = |i: usize| if self.precondition { diagonal[i] } else { 1.0 };
        loop {
            let mut violation = 0.0_f64;
            for (i, c) in constraints.iter().enumerate() {
                gradient[i] = c.residual(&velocity, lambda[i])?;
                violation = violation.max(c.violation(gradient[i], diagonal[i], lambda[i]));
            }
            if violation < max_violation {
                max_violation = violation;
                best.copy_from_slice(&lambda);
            }
            if max_violation <= self.tolerance || iterations == self.max_iterations {
                break;
            }

            // d = P(lambda - alpha D^-1 g) - lambda, delta_v = M^-1 J' d.
            delta_v.fill(0.0);
            let mut slope = 0.0;
            let mut d_metric_d = 0.0;
            for (i, c) in constraints.iter().enumerate() {
                let trial = finite(lambda[i] - alpha * gradient[i] / metric(i))?;
                let d = c.project(trial) - lambda[i];
                direction[i] = d;
                c.increment(&mut delta_v, inverse_mass, d)?;
                slope += d * gradient[i];
                d_metric_d += d * metric(i) * d;
            }
            // y = (J M^-1 J' + compliance) d. The line search factor
            // cancels in both spectral ratios, so use d and y unscaled.
            let mut curvature = 0.0;
            let mut y_inverse_metric_y = 0.0;
            for (i, c) in constraints.iter().enumerate() {
                let y = c.jacobian.iter().map(|&(j, k)| k * delta_v[j]).sum::<f64>()
                    + c.compliance * direction[i];
                curvature += direction[i] * y;
                y_inverse_metric_y += y * y / metric(i);
            }
            finite(slope)?;
            finite(curvature)?;
            let ceiling = history.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let mut step = 1.0;
            for _ in 0..3 {
                if objective + step * (slope + 0.5 * step * curvature)
                    <= ceiling + 1e-4 * step * slope
                    || curvature <= 0.0
                {
                    break;
                }
                step = (-slope / curvature).clamp(0.1 * step, 0.9 * step);
            }
            objective = finite(objective + step * (slope + 0.5 * step * curvature))?;
            history[iterations % history.len()] = objective;

            // Reconstruct the primal velocity at each trial to avoid
            // accumulating drift when an impulse lands exactly at a bound.
            velocity.copy_from_slice(free_velocity);
            for (i, c) in constraints.iter().enumerate() {
                lambda[i] = c.project(finite(lambda[i] + step * direction[i])?);
                c.increment(&mut velocity, inverse_mass, lambda[i])?;
            }
            alpha = if iterations % 2 == 0 {
                if curvature > 0.0 {
                    d_metric_d / curvature
                } else {
                    0.11
                }
            } else if curvature > 0.0 && y_inverse_metric_y > 0.0 {
                curvature / y_inverse_metric_y
            } else {
                0.12
            };
            alpha = finite(alpha)?.clamp(1e-13, 1e13);
            iterations += 1;
        }
        velocity.copy_from_slice(free_velocity);
        for (c, &impulse) in constraints.iter().zip(&best) {
            c.increment(&mut velocity, inverse_mass, impulse)?;
        }
        for (c, impulse) in constraints.iter_mut().zip(best) {
            c.lambda = impulse;
        }
        Ok(Solution {
            velocity,
            iterations,
            max_violation,
            converged: max_violation <= self.tolerance,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coupled_equalities_match_analytic_velocities_with_and_without_scaling() {
        for precondition in [true, false] {
            let mut rows = [
                Constraint::bilateral(vec![(0, 1.0), (1, -1.0)], 0.0),
                Constraint::bilateral(vec![(1, 1.0), (2, -1.0)], 0.0),
            ];
            let solver = Bb {
                precondition,
                ..Bb::default()
            };
            let result = solver
                .solve(&[1.0, 0.5, 1.0], &[4.0, 0.0, 0.0], &mut rows)
                .unwrap();
            assert!(result.converged);
            for speed in result.velocity {
                assert!((speed - 1.0).abs() < 1e-9);
            }
            assert!((rows[0].lambda + 3.0).abs() < 1e-9);
            assert!((rows[1].lambda + 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn warm_start_projects_bounds_and_compliant_contact() {
        let mut rows = [
            Constraint::bounded(vec![(0, 1.0)], 0.0, -2.0, 2.0),
            Constraint::unilateral(vec![(1, 1.0)], 0.0),
            Constraint::unilateral(vec![(2, 1.0)], 0.0),
        ];
        rows[0].lambda = 100.0;
        rows[1].compliance = 0.5;
        rows[2].lambda = -100.0;
        let solver = Bb {
            warm_start: true,
            ..Bb::default()
        };
        let solve = |rows: &mut [Constraint]| {
            solver
                .solve(&[1.0, 0.5, 1.0], &[10.0, -3.0, 1.0], rows)
                .unwrap()
        };
        let result = solve(&mut rows);
        assert!(result.converged);
        assert!((result.velocity[0] - 8.0).abs() < 1e-9);
        assert!((result.velocity[1] + 1.5).abs() < 1e-9);
        assert_eq!(rows[2].lambda, 0.0);
        assert_eq!(solve(&mut rows).iterations, 0);
    }

    #[test]
    fn backtracking_recovers_from_large_unscaled_gradient() {
        let mut rows = [Constraint::bilateral(vec![(0, 1.0)], 0.0)];
        let solver = Bb {
            max_iterations: 1,
            precondition: false,
            ..Bb::default()
        };
        let result = solver.solve(&[1e6], &[1.0], &mut rows).unwrap();
        assert!(result.converged);
        assert!(result.velocity[0].abs() < 1e-10);
        assert!((rows[0].lambda + 1e-6).abs() < 1e-14);
    }

    #[test]
    fn truncated_search_rolls_back_if_all_trials_are_worse() {
        let mut rows = [Constraint::bilateral(vec![(0, 1.0)], 0.0)];
        let solver = Bb {
            max_iterations: 1,
            precondition: false,
            ..Bb::default()
        };
        let result = solver.solve(&[1e10], &[1.0], &mut rows).unwrap();
        assert!(!result.converged);
        assert_eq!(result.max_violation, 1.0);
        assert_eq!(result.velocity, [1.0]);
        assert_eq!(rows[0].lambda, 0.0);
    }
}
