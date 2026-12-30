//! ChSolverBB::Solve from Alessandro Tasora and Radu Serban (Project Chrono,
//! BSD-3-Clause). The public scalar and resistance solvers in bb.rs also
//! support different convergence criteria and line searches.
use super::{Bb, BbContactSolution};
use crate::solver::{
    average_contact_diagonals, cone, dot, finite, prepare_rows, rigid_product, rigid_sum,
    Constraint, InitialState, SolveError,
};

/// ChSolverBB line search controls and ChIterativeSolverVI diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BbOptions {
    /// Maximum number of previous objectives used for comparison.
    pub armijo_window: usize,
    /// Maximum number of retries after a rejected full step (up to 256).
    pub armijo_backtrace: usize,
    pub record_violation: bool,
}

impl Default for BbOptions {
    fn default() -> Self {
        Self {
            armijo_window: 10,
            armijo_backtrace: 3,
            record_violation: false,
        }
    }
}

/// Padded to max_iterations. Only the first solution.iterations entries were run.
#[derive(Debug, Clone, PartialEq)]
pub struct BbHistory {
    /// Best projected norm so far divided by the initial gradient norm.
    pub violation: Vec<f64>,
    /// Infinity norm of the current change in impulses, before best-iterate rollback.
    pub delta_lambda: Vec<f64>,
}

impl Bb {
    /// Native ChSolverBB defaults. The general-purpose [Bb::default] uses
    /// a positive tolerance to enable early exit.
    pub fn chrono_default() -> Self {
        Self {
            tolerance: 0.,
            ..Self::default()
        }
    }

    pub const fn solver_type(&self) -> &'static str {
        "BARZILAIBORWEIN"
    }

    pub(crate) fn validate_settings(&self, options: BbOptions) -> Result<(), SolveError> {
        if self.max_iterations == 0
            || !self.tolerance.is_finite()
            || self.tolerance < 0.
            || (options.record_violation && self.max_iterations > 100_000)
            || options.armijo_window > i32::MAX as usize
            || options.armijo_backtrace > 256
        {
            return Err(SolveError::InvalidSettings);
        }
        Ok(())
    }

    /// Solve a Chrono descriptor with scalar constraints (locked, unilateral
    /// or boxed) followed by optional sliding friction triples. Use
    /// [Self::chrono_default] to reproduce C++ defaults. On success writes
    /// the best trial's impulses to the constraints. Errors preserve input impulses.
    pub fn solve_chrono(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        friction: &[f64],
        options: BbOptions,
    ) -> Result<(BbContactSolution, Option<BbHistory>), SolveError> {
        self.solve_ordered(
            inverse_mass,
            free_velocity,
            constraints,
            friction,
            options,
            false,
        )
    }

    /// Rigid SMC assemblies order the body links before the shaft ties,
    /// then the transmission. An open brake has no multiplier in C++.
    pub(crate) fn solve_rigid(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        body_columns: usize,
    ) -> Result<(BbContactSolution, Option<BbHistory>), SolveError> {
        let mut indices: Vec<usize> = (0..constraints.len())
            .filter(|&i| constraints[i].lower != 0. || constraints[i].upper != 0.)
            .collect();
        indices.sort_by_key(|&i| {
            constraints[i]
                .jacobian()
                .iter()
                .filter(|&&(j, _)| j >= body_columns)
                .count()
        });
        let mut ordered = indices
            .iter()
            .map(|&i| constraints[i].clone())
            .collect::<Vec<_>>();
        let result = self.solve_ordered(
            inverse_mass,
            free_velocity,
            &mut ordered,
            &[],
            BbOptions::default(),
            true,
        )?;
        for row in constraints.iter_mut() {
            row.lambda = 0.;
        }
        for (i, row) in indices.into_iter().zip(ordered) {
            constraints[i].lambda = row.lambda;
        }
        Ok(result)
    }

    fn solve_ordered(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
        friction: &[f64],
        options: BbOptions,
        rigid: bool,
    ) -> Result<(BbContactSolution, Option<BbHistory>), SolveError> {
        self.validate_settings(options)?;
        if friction.len() > constraints.len() / 3 {
            return Err(SolveError::InvalidSettings);
        }
        let count = constraints.len();
        let joints = count - 3 * friction.len();
        let cones: Vec<_> = friction.iter().map(|&mu| [mu, 0., 0.]).collect();
        cone::validate_layout(constraints, joints, &cones)?;
        let InitialState {
            mut velocity,
            mut rows,
        } = prepare_rows(
            inverse_mass,
            free_velocity,
            constraints,
            self.warm_start,
            joints,
        )?;
        if self.precondition {
            // ChConstraintTwoBodies forms each six-component dot product before
            // adding the body contributions and compliance. Match rigid_product
            // on scalar rigid rows as well as contact tuples. Sparse and custom
            // response rows retain the diagonal computed by prepare_rows.
            for (index, ((d, _), c)) in rows.iter_mut().zip(constraints.iter()).enumerate() {
                if index < joints && (!rigid || !rigid_diagonal(c)) {
                    continue;
                }
                *d = finite(rigid_sum(c, |(i, j)| j * (inverse_mass[i] * j)) + c.compliance)?;
            }
            average_contact_diagonals(&mut rows, joints)?;
        }
        let (mut diagonal, mut lambda): (Vec<_>, Vec<_>) = rows.into_iter().unzip();
        for d in &mut diagonal {
            *d = if self.precondition {
                finite(1. / *d)?
            } else {
                1.
            };
        }
        let project = |values: &mut [f64]| {
            for (x, c) in values[..joints].iter_mut().zip(constraints.iter()) {
                *x = c.project(*x);
            }
            cone::project(&mut values[joints..], &cones, |i| {
                -constraints[joints + i].lower
            })
        };
        project(&mut lambda)?;
        // The loads of the step are part of M^-1 f, before the first gradient.
        let mut free_velocity = free_velocity.to_vec();
        for (c, &l) in constraints.iter().zip(&lambda).filter(|(c, _)| c.load) {
            c.increment(&mut free_velocity, inverse_mass, l)?;
        }
        let mut free = Vec::with_capacity(count);
        for c in constraints.iter() {
            free.push(if c.load {
                0.
            } else {
                finite(rigid_product(c, &free_velocity) + c.bias)?
            });
        }
        // Form N*l and the free term separately, as in ChSystemDescriptor.
        let mut product = |x: &[f64], out: &mut [f64]| -> Result<(), SolveError> {
            velocity.fill(0.);
            for (c, &l) in constraints.iter().zip(x).filter(|(c, _)| !c.load) {
                c.increment(&mut velocity, inverse_mass, l)?;
            }
            for ((c, y), &l) in constraints.iter().zip(out).zip(x) {
                *y = if c.load {
                    0.
                } else {
                    finite(rigid_product(c, &velocity) + c.compliance * l)?
                };
            }
            Ok(())
        };
        let mut gradient = vec![0.; count];
        product(&lambda, &mut gradient)?;
        for (g, b) in gradient.iter_mut().zip(&free) {
            *g = finite(*g + b)?;
        }
        let initial = finite(dot(&gradient, &gradient).sqrt())?.max(1e-10);
        let mut history = options.record_violation.then(|| BbHistory {
            violation: vec![0.; self.max_iterations],
            delta_lambda: vec![0.; self.max_iterations],
        });
        let mut trial = vec![0.; count];
        let mut direction = vec![0.; count];
        let mut change = vec![0.; count];
        let mut weighted = vec![0.; count];
        let mut best = lambda.clone();
        let mut residual = 1e30;
        let mut alpha = 1e-4;
        let mut objectives = Vec::new();
        let mut iterations = 0;
        for iter in 0..self.max_iterations {
            let mut proposal = |scaled: bool| -> Result<f64, SolveError> {
                for i in 0..count {
                    let g = if scaled {
                        gradient[i] * diagonal[i]
                    } else {
                        gradient[i]
                    };
                    direction[i] = finite(lambda[i] - alpha * g)?;
                }
                project(&mut direction)?;
                for i in 0..count {
                    direction[i] = finite(direction[i] - lambda[i])?;
                }
                finite(dot(&direction, &gradient))
            };
            let mut slope = proposal(self.precondition)?;
            if slope > 1e-8 && self.precondition {
                slope = proposal(false)?;
            }
            let mut step = 1.;
            for retry in 0..=options.armijo_backtrace {
                for i in 0..count {
                    trial[i] = finite(lambda[i] + step * direction[i])?;
                }
                product(&trial, &mut change)?;
                for i in 0..count {
                    weighted[i] = 0.5 * change[i] + free[i];
                }
                let objective = finite(dot(&trial, &weighted))?;
                // Chrono appends even rejected objectives and indexes them by
                // iteration, not by trial. Only this prefix can ever be read.
                if objectives.len() < self.max_iterations {
                    objectives.push(objective);
                }
                // The original comparison starts at 10e29 and takes maxima.
                if objective <= 1e30 || retry == options.armijo_backtrace {
                    break;
                }
                let compare = &objectives[iter.saturating_sub(options.armijo_window)..iter];
                if compare
                    .iter()
                    .any(|&f| objective <= f + 1e-4 * step * slope)
                {
                    break;
                }
                let previous = if iter == 0 {
                    1e29
                } else {
                    objectives[iter - 1]
                };
                let candidate = -step * step * slope / (2. * (objective - previous - step * slope));
                step = (0.1 * step).max((0.9 * step).min(candidate));
            }

            let mut delta = 0_f64;
            for i in 0..count {
                direction[i] = finite(trial[i] - lambda[i])?;
                delta = delta.max(direction[i].abs());
                lambda[i] = trial[i];
                let next = finite(change[i] + free[i])?;
                change[i] = finite(next - gradient[i])?;
                gradient[i] = next;
                weighted[i] = if iter % 2 == 0 {
                    direction[i] / diagonal[i]
                } else {
                    change[i] * diagonal[i]
                };
            }
            let sy = finite(dot(&direction, &change))?;
            alpha = if iter % 2 == 0 {
                if sy > 0. {
                    finite(dot(&direction, &weighted))? / sy
                } else {
                    0.11
                }
            } else if sy > 0. {
                sy / finite(dot(&change, &weighted))?
            } else {
                0.12
            }
            .clamp(1e-13, 1e13);

            const GDIFF: f64 = 1e-6;
            for i in 0..count {
                trial[i] = finite(lambda[i] - GDIFF * gradient[i])?;
            }
            project(&mut trial)?;
            for i in 0..count {
                trial[i] = (lambda[i] - trial[i]) / GDIFF;
            }
            let norm = finite(dot(&trial, &trial).sqrt())?;
            if norm < residual {
                residual = norm;
                best.copy_from_slice(&lambda);
            }
            let relative = finite(residual / initial)?;
            if let Some(h) = &mut history {
                h.violation[iter] = relative;
                h.delta_lambda[iter] = delta;
            }
            iterations += 1;
            if relative < self.tolerance {
                break;
            }
        }
        velocity.copy_from_slice(&free_velocity);
        for (c, &l) in constraints.iter().zip(&best).filter(|(c, _)| !c.load) {
            c.increment(&mut velocity, inverse_mass, l)?;
        }
        for (c, l) in constraints.iter_mut().zip(best) {
            c.lambda = l;
        }
        let relative_residual = residual / initial;
        Ok((
            BbContactSolution {
                velocity,
                iterations,
                residual,
                relative_residual,
                converged: relative_residual < self.tolerance,
            },
            history,
        ))
    }
}

fn rigid_diagonal(c: &Constraint) -> bool {
    !c.load
        && c.response.is_none()
        && matches!(c.jacobian.len(), 6 | 12)
        && c.jacobian.as_chunks::<6>().0.iter().all(|block| {
            block[0].0.is_multiple_of(6)
                && block
                    .iter()
                    .enumerate()
                    .all(|(k, &(i, _))| i == block[0].0 + k)
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rigid_scalar_diagonal_uses_the_same_six_term_reduction_as_the_gradient() {
        let solver = Bb {
            max_iterations: 1,
            precondition: true,
            ..Bb::chrono_default()
        };
        let step = |mut c: Constraint| {
            solver
                .solve_rigid(&[1.; 12], &[0.; 12], std::slice::from_mut(&mut c), 12)
                .unwrap();
            c.lambda
        };
        let tiny = 2f64.powi(-27);
        let mut entries = vec![(0, 1.)];
        entries.extend((1..6).map(|i| (i, tiny)));
        let mut row = Constraint::bilateral(entries.clone(), 1.);
        let expected = -1.0e-4 * (1. / (1. + f64::EPSILON));
        assert_eq!(step(row.clone()), expected);
        row.set_response(vec![(0, 2.)], 2.);
        assert_eq!(step(row), -5.0e-5);
        entries.extend((6..12).map(|i| (i, 0.)));
        assert_eq!(step(Constraint::bilateral(entries.clone(), 1.)), expected);
        entries.swap(4, 6);
        assert_eq!(step(Constraint::bilateral(entries, 1.)), -1.0e-4);
    }

    /// ChLinkLockBrake adds the torque of a slipping brake to the forces and has no active constraint then.
    #[test]
    fn a_load_acts_as_a_force_and_leaves_the_iterations_of_the_other_rows() {
        let solver = Bb {
            max_iterations: 7,
            ..Bb::chrono_default()
        };
        let (inverse, free) = ([1., 0.3, 2.5, 0.7], [1., -2., 3., 0.4]);
        let rows = || {
            vec![
                Constraint::bilateral(vec![(0, 1.), (1, -0.4), (2, 0.3)], 0.1),
                Constraint::bilateral(vec![(1, 1.), (2, 2.), (3, -1.)], -0.2),
                Constraint::unilateral(vec![(0, 0.5), (3, 1.)], 0.),
            ]
        };
        let load = [(1, 2.), (3, -0.6)];
        for impulse in [0., 0.37] {
            let mut pushed = free;
            for (i, j) in load {
                pushed[i] += inverse[i] * j * impulse;
            }
            let mut alone = rows();
            let options = BbOptions::default();
            let (want, _) = solver
                .solve_chrono(&inverse, &pushed, &mut alone, &[], options)
                .unwrap();
            let mut with = rows();
            with.insert(1, Constraint::load(load.to_vec(), impulse));
            let (got, _) = solver
                .solve_chrono(&inverse, &free, &mut with, &[], options)
                .unwrap();
            assert_eq!(got.velocity, want.velocity);
            assert_eq!(got.iterations, want.iterations);
            assert_eq!(with.remove(1).lambda, impulse);
            for (a, b) in with.iter().zip(&alone) {
                assert_eq!(a.lambda, b.lambda);
            }
            // A row with equal bounds, such as an open clutch, stays a constraint of ChSolverBB.
            let mut bounded = rows();
            let clutch = Constraint::bounded(load.to_vec(), 0., impulse, impulse);
            bounded.insert(1, clutch);
            let (other, _) = solver
                .solve_chrono(&inverse, &free, &mut bounded, &[], options)
                .unwrap();
            assert_ne!(other.velocity, want.velocity);
        }
    }
}
