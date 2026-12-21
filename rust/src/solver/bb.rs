//! Adapted from ChSolverBB.cpp by Alessandro Tasora and Radu Serban
//! (Project Chrono, BSD-3-Clause).

use super::{
    dot, finite, initialize, rigid_product, Constraint, InitialState, Solution, SolveError,
};

/// Projected Barzilai-Borwein iteration with alternating BB1/BB2 spectral
/// steps, nonmonotone Armijo search and best-iterate recovery.
#[derive(Clone, Copy, Debug)]
pub struct Bb {
    pub max_iterations: usize,
    /// Absolute maximum projected violation for [Self::solve], or relative
    /// projected gradient tolerance for [Self::solve_contacts] with contacts.
    pub tolerance: f64,
    pub warm_start: bool,
    /// Scale by the inverse Schur diagonal, averaged in triples for
    /// [Self::solve_chrono_contacts]. Ignored by [Self::solve_contacts].
    pub precondition: bool,
}

/// Diagnostics for the best iterate selected by Chrono's contact solver.
#[derive(Clone, Debug)]
pub struct BbContactSolution {
    pub velocity: Vec<f64>,
    pub iterations: usize,
    /// Absolute projected gradient norm returned by `ChSolverBB::GetError`.
    pub residual: f64,
    /// Absolute norm divided by the larger of 1e-10 and the initial gradient norm.
    pub relative_residual: f64,
    pub converged: bool,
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
        let count = constraints.len();
        self.iterate(inverse_mass, free_velocity, constraints, count, None, false)
            .map(|(s, _)| s)
    }

    /// Solve joint rows followed by coupled friction cones.
    ///
    /// Each entry in `friction` gives [sliding, rolling, spinning] coefficients.
    /// After the first `joint_rows` constraints, supply a unilateral normal
    /// and two bilateral tangents per contact. If rolling or spinning is
    /// nonzero, append three bilateral torque rows in spin, roll, roll order.
    /// A normal lower bound of `-cohesion` allows tensile impulse. All contact
    /// upper bounds must be infinite. The solver disables preconditioning so
    /// that scaling the components separately cannot change the cone slope.
    ///
    /// With contacts, [Solution::max_violation] is the best projected gradient
    /// norm relative to the initial gradient norm (denominator at least 1e-10).
    /// Check [Solution::converged] even on success. The best impulses are
    /// returned in [Constraint::lambda]. Errors preserve all input impulses.
    ///
    /// ```
    /// use chrono_rs::solver::{Bb, Constraint};
    /// let mut rows = [
    ///     Constraint::unilateral(vec![(0, 1.)], 0.),
    ///     Constraint::bilateral(vec![(1, 1.)], 0.),
    ///     Constraint::bilateral(vec![(2, 1.)], 0.),
    /// ];
    /// let result = Bb::default().solve_contacts(
    ///     &[1.; 3], &[-1., 0.2, 0.], &mut rows, 0, &[[0.5, 0., 0.]],
    /// ).unwrap();
    /// assert!(result.converged);
    /// assert!((rows[0].lambda - 1.).abs() < 1e-9);
    /// assert!(result.velocity[1].abs() < 1e-9);
    /// ```
    pub fn solve_contacts(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<Solution, SolveError> {
        super::cone::validate_layout(constraints, joint_rows, friction)?;
        let solver = Self {
            precondition: false,
            ..*self
        };
        solver
            .iterate(
                inverse_mass,
                free_velocity,
                constraints,
                joint_rows,
                Some(friction),
                false,
            )
            .map(|(s, _)| s)
    }

    /// Chrono's sliding-contact BB with optional diagonal preconditioning.
    /// Supply one friction coefficient per normal, U, V row triple. Preserve
    /// all six Jacobian coefficients per rigid body for the C++ reduction order.
    /// The preconditioner averages each triple to preserve the friction cone.
    /// Unlike [Self::solve_contacts], this always takes at least one iteration
    /// and uses strict relative convergence. Zero tolerance spends the full budget.
    pub fn solve_chrono_contacts(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        friction: &[f64],
    ) -> Result<BbContactSolution, SolveError> {
        let contacts: Vec<_> = friction.iter().map(|&mu| [mu, 0., 0.]).collect();
        super::cone::validate_layout(constraints, 0, &contacts)?;
        let (s, residual) = self.iterate(
            inverse_mass,
            free_velocity,
            constraints,
            0,
            Some(&contacts),
            true,
        )?;
        Ok(BbContactSolution {
            velocity: s.velocity,
            iterations: s.iterations,
            residual,
            relative_residual: s.max_violation,
            converged: s.converged,
        })
    }

    fn iterate(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        contacts: Option<&[[f64; 3]]>,
        chrono: bool,
    ) -> Result<(Solution, f64), SolveError> {
        if self.max_iterations == 0 || !self.tolerance.is_finite() || self.tolerance < 0.0 {
            return Err(SolveError::InvalidSettings);
        }
        // ChSolverBB checks convergence after the first cold contact
        // iteration, even when free flight leaves the descriptor empty.
        // Joint-only problems keep the scalar convergence criterion.
        let friction = contacts.unwrap_or_default();
        let coupled = !friction.is_empty() || (contacts.is_some() && constraints.is_empty());
        let InitialState { mut velocity, rows } = if chrono {
            super::prepare_rows(inverse_mass, free_velocity, constraints, self.warm_start, 0)?
        } else {
            initialize(inverse_mass, free_velocity, constraints, self.warm_start)?
        };
        let (diagonal, mut lambda): (Vec<_>, Vec<_>) = rows.into_iter().unzip();
        let mut inverse_diagonal = Vec::new();
        if chrono && self.precondition {
            // ChConstraintTwoTuples adds compliance after both body products.
            for (group, rows) in constraints.as_chunks::<3>().0.iter().enumerate() {
                let d = rows.each_ref().map(|row| {
                    super::rigid_sum(row, |(i, j)| j * (inverse_mass[i] * j)) + row.compliance
                });
                let average = finite((d[0] + d[1] + d[2]) * (1. / 3.))?;
                if average == 0. {
                    return Err(SolveError::SingularConstraint(3 * group));
                }
                inverse_diagonal.extend([finite(1. / average)?; 3]);
            }
        }
        let converged = |error: f64| {
            if chrono {
                error < self.tolerance
            } else {
                error <= self.tolerance
            }
        };
        let project_contacts = |values: &mut [f64]| {
            if !friction.is_empty() {
                super::cone::project(&mut values[joint_rows..], friction, |offset| {
                    -constraints[joint_rows + offset].lower
                })?;
            }
            Ok::<_, SolveError>(())
        };
        if self.warm_start && !friction.is_empty() {
            // initialize projects scalar bounds. The cone must see the
            // original normal together with its tangent and torque guesses.
            for (x, c) in lambda.iter_mut().zip(constraints.iter()).skip(joint_rows) {
                *x = c.lambda;
            }
            project_contacts(&mut lambda)?;
            if chrono {
                velocity.fill(0.);
            } else {
                velocity.copy_from_slice(free_velocity);
            }
            for (c, &impulse) in constraints.iter().zip(&lambda) {
                c.increment(&mut velocity, inverse_mass, impulse)?;
            }
        }
        let mut best = lambda.clone();
        let mut max_violation = f64::INFINITY;
        let mut best_norm = f64::INFINITY;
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
        // Subtraction at a shifted cone tip is sensitive to rounding.
        let cohesive = constraints[joint_rows..]
            .iter()
            .any(|c| c.lower.is_finite() && c.lower < 0.);
        // ChSolverBB forms the free right-hand side separately from
        // N*lambda. Cancellation in J*v can change the best iterate.
        // Sliding and rolling contacts both use six DOFs per rigid body.
        // The extra torque rows have zero translational coefficients, but
        // still need the same per-body products and BB gradient differences.
        let split = coupled && joint_rows == 0;
        let difference_gradients = cohesive || split;
        let mut change = vec![
            0.;
            if difference_gradients {
                constraints.len()
            } else {
                0
            }
        ];
        let mut free_gradient = Vec::new();
        if split {
            for c in constraints.iter() {
                free_gradient.push(finite(rigid_product(c, free_velocity) + c.bias)?);
            }
        }
        let mut weighted = vec![0.; inverse_diagonal.len()];
        let mut initial_norm = 1.0;
        loop {
            let mut violation = 0.0_f64;
            if !difference_gradients || iterations == 0 {
                for (i, c) in constraints.iter().enumerate() {
                    gradient[i] = if chrono && self.warm_start {
                        finite(
                            (rigid_product(c, &velocity) + c.compliance * lambda[i])
                                + free_gradient[i],
                        )?
                    } else if split && !self.warm_start {
                        free_gradient[i]
                    } else {
                        c.residual(&velocity, lambda[i])?
                    };
                    if !coupled {
                        violation = violation.max(c.violation(gradient[i], diagonal[i], lambda[i]));
                    }
                }
            }
            if coupled {
                // ChSolverBB uses a short projected-gradient probe. The
                // ordered friction projections share a normal, so changing
                // this distance can change which iterate is retained.
                const GDIFF: f64 = 1e-6;
                if iterations == 0 {
                    initial_norm = finite(dot(&gradient, &gradient).sqrt())?.max(1e-10);
                }
                for (i, c) in constraints.iter().enumerate() {
                    let trial = finite(lambda[i] - GDIFF * gradient[i])?;
                    direction[i] = if i < joint_rows {
                        c.project(trial)
                    } else {
                        trial
                    };
                }
                project_contacts(&mut direction)?;
                for (p, x) in direction.iter_mut().zip(&lambda) {
                    *p = (*p - x) / GDIFF;
                }
                let squared = dot(&direction, &direction);
                violation = finite(squared.sqrt())?;
            }
            // ChSolverBB selects the rollback candidate before normalization.
            // Distinct projected norms can round to the same relative residual.
            if (!coupled || iterations > 0 || (self.warm_start && !chrono)) && violation < best_norm
            {
                best_norm = violation;
                max_violation = finite(best_norm / initial_norm)?;
                best.copy_from_slice(&lambda);
            }
            if converged(max_violation) || iterations == self.max_iterations {
                break;
            }

            // d = P(lambda - alpha D^-1 g) - lambda, delta_v = M^-1 J' d.
            delta_v.fill(0.0);
            let mut slope = 0.0;
            let mut d_metric_d = 0.0;
            for (i, c) in constraints.iter().enumerate() {
                let step = if chrono && self.precondition {
                    alpha * (gradient[i] * inverse_diagonal[i])
                } else {
                    alpha * gradient[i] / metric(i)
                };
                let trial = finite(lambda[i] - step)?;
                direction[i] = if i < joint_rows {
                    c.project(trial)
                } else {
                    trial
                };
            }
            project_contacts(&mut direction)?;
            for (i, c) in constraints.iter().enumerate() {
                let d = finite(direction[i] - lambda[i])?;
                direction[i] = d;
                c.increment(&mut delta_v, inverse_mass, d)?;
                slope += d * gradient[i];
                if !difference_gradients {
                    d_metric_d += d * metric(i) * d;
                }
            }
            // y = (J M^-1 J' + compliance) d. The line search factor
            // cancels in both spectral ratios, so use d and y unscaled.
            let mut curvature = 0.0;
            let mut y_inverse_metric_y = 0.0;
            for (i, c) in constraints.iter().enumerate() {
                let y = c.jacobian.iter().map(|&(j, k)| k * delta_v[j]).sum::<f64>()
                    + c.compliance * direction[i];
                curvature += direction[i] * y;
                if !difference_gradients {
                    y_inverse_metric_y += y * y / metric(i);
                }
            }
            finite(slope)?;
            finite(curvature)?;
            // Chrono's BB line search starts its comparison at 1e30.
            let floor = if coupled { 1e30 } else { f64::NEG_INFINITY };
            let ceiling = history.iter().copied().fold(floor, f64::max);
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
            if split {
                velocity.fill(0.);
            } else {
                velocity.copy_from_slice(free_velocity);
            }
            for (i, c) in constraints.iter().enumerate() {
                let trial = finite(lambda[i] + step * direction[i])?;
                if difference_gradients {
                    direction[i] = trial - lambda[i];
                }
                // Contact endpoints were already projected as a block.
                lambda[i] = if i < joint_rows {
                    c.project(trial)
                } else {
                    trial
                };
                c.increment(&mut velocity, inverse_mass, lambda[i])?;
            }
            if difference_gradients {
                // ChSolverBB differences the accepted iterates and their
                // gradients. Applying the Schur matrix to the direction
                // instead can choose a different branch at the cone tip.
                for (i, c) in constraints.iter().enumerate() {
                    let next = if split {
                        let schur = rigid_product(c, &velocity) + c.compliance * lambda[i];
                        finite(schur + free_gradient[i])?
                    } else {
                        c.residual(&velocity, lambda[i])?
                    };
                    let y = finite(next - gradient[i])?;
                    gradient[i] = next;
                    change[i] = y;
                }
                curvature = dot(&direction, &change);
                if chrono && self.precondition {
                    // BB1 uses the metric, BB2 its inverse.
                    if iterations % 2 == 0 {
                        for i in 0..direction.len() {
                            weighted[i] = direction[i] / inverse_diagonal[i];
                        }
                        d_metric_d = dot(&direction, &weighted);
                    } else {
                        for i in 0..change.len() {
                            weighted[i] = change[i] * inverse_diagonal[i];
                        }
                        y_inverse_metric_y = dot(&change, &weighted);
                    }
                } else {
                    d_metric_d = dot(&direction, &direction);
                    y_inverse_metric_y = dot(&change, &change);
                }
                finite(curvature)?;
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
        Ok((
            Solution {
                velocity,
                iterations,
                max_violation,
                converged: converged(max_violation),
            },
            best_norm,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cold_contact_solve_checks_convergence_after_one_free_flight_iteration() {
        let solver = Bb {
            warm_start: false,
            ..Bb::default()
        };
        let free = [1., -2., 3.];
        let result = solver
            .solve_contacts(&[1.; 3], &free, &mut [], 0, &[])
            .unwrap();
        assert_eq!(result.iterations, 1);
        assert!(result.converged);
        assert_eq!(result.max_violation, 0.);
        assert_eq!(result.velocity, free);
        assert_eq!(
            solver.solve(&[1.; 3], &free, &mut []).unwrap().iterations,
            0
        );
    }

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

    fn spin_contact() -> Vec<Constraint> {
        let mut rows = vec![Constraint::unilateral(vec![(0, 1.)], 0.)];
        rows.extend((1..6).map(|i| Constraint::bilateral(vec![(i, 1.)], 0.)));
        rows
    }

    #[test]
    fn rolling_blocks_keep_rigid_reductions_in_a_mixed_contact_solve() {
        // In the angular row, the two large terms cancel within the odd
        // lane, leaving -1 in the even lane. A sequential sum loses it.
        // Two six-DOF bodies each contribute one block to every contact row.
        let row = |axis: usize, normal: bool| {
            let mut jacobian = (0..12).map(|i| (i, 0.)).collect::<Vec<_>>();
            jacobian[axis].1 = 1.;
            jacobian[axis + 6].1 = -1.;
            if normal {
                Constraint::unilateral(jacobian, 0.)
            } else {
                Constraint::bilateral(jacobian, 0.)
            }
        };
        let mut rows = vec![row(0, true), row(1, false), row(2, false)];
        rows.extend((0..6).map(|i| row(i, i == 0)));
        rows[6].jacobian[4].1 = 1.;
        rows[6].jacobian[5].1 = 1.;
        // Only excite the spin row, not either rolling tangent.
        rows[7].jacobian[4].1 = 0.;
        rows[8].jacobian[5].1 = 0.;
        let mut free = [0.; 12];
        free[0] = -1.;
        free[3..6].copy_from_slice(&[2f64.powi(54), -1., -2f64.powi(54)]);
        let result = Bb {
            max_iterations: 1,
            ..Bb::default()
        }
        .solve_contacts(
            &[1.; 12],
            &free,
            &mut rows,
            0,
            &[[0.5, 0., 0.], [0.5, 0.25, 0.5]],
        )
        .unwrap();
        // The cold BB step starts at 1e-4. Clipping spin changes only the
        // second contact's normal. Rolling lies inside its cone.
        let projected = (1e-4 + 0.5 * 1e-4) / 1.25;
        assert_eq!(result.iterations, 1);
        assert_eq!(rows[0].lambda, 1e-4);
        assert_eq!(rows[3].lambda, projected);
        // The cone rescales the trial spin by projected torque over trial magnitude.
        assert_eq!(rows[6].lambda, (0.5 * projected / 1e-4) * 1e-4);
        assert_eq!([rows[7].lambda, rows[8].lambda], [0., 0.]);
    }

    #[test]
    fn sticking_and_saturated_spin_share_the_normal_impulse() {
        // Body mass 2 kg, I=0.2 kg m². In saturation S=-mu*N and
        // stationarity along the cone generator gives
        // (1/m + mu²/I) N = -v_n + mu*omega.
        let mu = 0.125;
        for (omega, normal, spin) in [
            (0.5, 2., -0.1),
            (2., 1.25 / 0.578125, -mu * 1.25 / 0.578125),
        ] {
            let mut rows = spin_contact();
            let result = Bb {
                max_iterations: 200,
                ..Bb::default()
            }
            .solve_contacts(
                &[0.5, 0.5, 0.5, 5., 5., 5.],
                &[-1., 0., 0., omega, 0., 0.],
                &mut rows,
                0,
                &[[0., 0., mu]],
            )
            .unwrap();
            assert!(result.converged, "{result:?}");
            assert!((rows[0].lambda - normal).abs() < 1e-9);
            assert!((rows[3].lambda - spin).abs() < 1e-9);
            assert!((result.velocity[0] - (-1. + 0.5 * normal)).abs() < 1e-9);
            assert!((result.velocity[3] - (omega + 5. * spin)).abs() < 1e-9);
        }
    }

    #[test]
    fn warm_start_projects_only_contacts_and_respects_joint_bounds() {
        let mut rows = vec![Constraint::bounded(vec![(0, 1.)], 0., -2., 2.)];
        rows.push(Constraint::unilateral(vec![(1, 1.)], 0.));
        rows.extend((2..4).map(|i| Constraint::bilateral(vec![(i, 1.)], 0.)));
        rows[0].lambda = -5.;
        rows[1].lambda = 1.;
        rows[2].lambda = -3.;
        // Projecting the warm guess (1,-3,0) at unit friction gives (2,-2,0).
        let result = Bb {
            warm_start: true,
            ..Bb::default()
        }
        .solve_contacts(&[1.; 4], &[3., -1., 3., 0.], &mut rows, 1, &[[1., 0., 0.]])
        .unwrap();
        assert_eq!(result.iterations, 0);
        assert_eq!(result.velocity, [1., 1., 1., 0.]);
    }

    #[test]
    fn invalid_contact_layout_and_nonfinite_trials_preserve_multipliers() {
        let mut rows = spin_contact();
        rows[2].lambda = 7.;
        for (joint_rows, mu) in [
            (7, [0.; 3]),
            (0, [0.; 3]),
            (0, [1., -1., 0.]),
            (0, [0., 0., f64::NAN]),
        ] {
            assert!(Bb::default()
                .solve_contacts(&[1.; 6], &[0.; 6], &mut rows, joint_rows, &[mu])
                .is_err());
        }
        rows[3].bias = f64::MAX;
        assert!(Bb::default()
            .solve_contacts(&[1.; 6], &[f64::MAX; 6], &mut rows, 0, &[[0., 0., 1.]])
            .is_err());
        assert_eq!(rows[2].lambda, 7.);
    }

    #[test]
    fn cohesion_in_contact_suffix_supports_tension_and_shear() {
        let mut rows = [
            Constraint::bilateral(vec![(0, 1.)], 0.),
            Constraint::bounded(vec![(1, 1.)], 0., -0.25, f64::INFINITY),
            Constraint::bilateral(vec![(2, 1.)], 0.),
            Constraint::bilateral(vec![(3, 1.)], 0.),
        ];
        // Unit inverse mass makes the full BB step a projection of -v.
        // The shifted normal is 0.125 and the tangent magnitude is 0.25.
        let solution = Bb::default()
            .solve_contacts(
                &[1.; 4],
                &[1., 0.125, -0.25, 0.],
                &mut rows,
                1,
                &[[0.5, 0., 0.]],
            )
            .unwrap();
        assert!((rows[1].lambda + 0.05).abs() < 1e-9, "{solution:?}");
        assert!((rows[2].lambda - 0.1).abs() < 1e-9);
        assert!(solution.velocity[0].abs() < 1e-9);
    }
}
