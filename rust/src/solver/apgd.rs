//! Sequential accelerated projected gradient descent adapted from
//! ChSolverAPGD.cpp (Alessandro Tasora and Radu Serban, Project Chrono,
//! BSD-3-Clause). Products use sparse rows without forming a dense matrix.
use super::{cone, dot, finite, prepare_rows, Constraint, SolveError};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Apgd {
    pub max_iterations: usize,
    /// Strict absolute tolerance on the best projected gradient norm.
    pub tolerance: f64,
    pub warm_start: bool,
}

impl Default for Apgd {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            tolerance: 0.,
            warm_start: false,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ApgdSolution {
    pub velocity: Vec<f64>,
    /// Chrono's zero-based index on early exit, or the exhausted budget.
    pub iterations: usize,
    /// Smallest projected gradient norm among the accepted trials.
    pub residual: f64,
    pub converged: bool,
}

// Empty descriptors and the historical algorithm retain this initial diagnostic.
const INITIAL_ERROR: f64 = 1e31;

/// ChSolverAPGD diagnostics on a fresh descriptor solve. Histories have
/// max_iterations entries, padded with zeros. Chrono exits before recording
/// the converged trial, so only indices below solution.iterations are valid.
#[derive(Clone, Debug, PartialEq)]
pub struct ApgdDiagnostics {
    /// ChSolverAPGD::GetError. For an empty descriptor, Solve returns zero
    /// before changing the initial 1e31 error.
    pub error: f64,
    /// Best projected gradient norm so far.
    pub violation: Vec<f64>,
    /// Infinity norm of the change in impulses before rollback.
    pub delta_lambda: Vec<f64>,
}

fn sparse_product(row: &Constraint, velocity: &[f64]) -> f64 {
    row.jacobian.iter().map(|&(i, j)| velocity[i] * j).sum()
}

fn norm(x: &[f64]) -> Result<f64, SolveError> {
    finite(dot(x, x).sqrt())
}

impl Apgd {
    /// Archive spelling of ChSolver::Type::APGD.
    pub const fn solver_type(&self) -> &'static str {
        "APGD"
    }

    pub(crate) fn valid(&self) -> bool {
        self.max_iterations > 0 && self.tolerance.is_finite() && self.tolerance >= 0.
    }

    /// Solve scalar rows and commit multipliers only on success.
    pub fn solve(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
    ) -> Result<ApgdSolution, SolveError> {
        self.solve_resistance(inv, free, rows, rows.len(), &[])
    }

    /// Scalar rows followed by sliding contact triples in normal, U, V order.
    pub fn solve_contacts(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        joint_rows: usize,
        friction: &[f64],
    ) -> Result<ApgdSolution, SolveError> {
        let coefficients: Vec<_> = friction.iter().map(|&mu| [mu, 0., 0.]).collect();
        self.solve_resistance(inv, free, rows, joint_rows, &coefficients)
    }

    /// Each [sliding, rolling, spinning] triple describes a contact.
    /// Angular resistance adds spin, roll U and roll V after the force rows.
    pub fn solve_resistance(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<ApgdSolution, SolveError> {
        self.iterate::<false>(
            inv,
            free,
            rows,
            (joint_rows, friction),
            sparse_product,
            None,
        )
    }

    /// As [Self::solve_resistance] with both Chrono VI histories enabled.
    /// At most 100,000 iterations can be recorded. As for an ordinary solve,
    /// errors leave all supplied multipliers unchanged.
    pub fn solve_recorded(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<(ApgdSolution, ApgdDiagnostics), SolveError> {
        if !self.valid() || self.max_iterations > 100_000 {
            return Err(SolveError::InvalidSettings);
        }
        let mut diagnostics = ApgdDiagnostics {
            error: INITIAL_ERROR,
            violation: vec![0.; self.max_iterations],
            delta_lambda: vec![0.; self.max_iterations],
        };
        let solution = self.iterate::<false>(
            inv,
            free,
            rows,
            (joint_rows, friction),
            sparse_product,
            Some(&mut diagnostics),
        )?;
        Ok((solution, diagnostics))
    }

    /// Replay the direct solver at 47d2a9b0d1 for archived contact benchmarks.
    /// Current solves should use [Self::solve_resistance].
    pub fn solve_archived(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<ApgdSolution, SolveError> {
        self.iterate::<true>(
            inv,
            free,
            rows,
            (joint_rows, friction),
            sparse_product,
            None,
        )
    }

    // The full-system APGD replays have separate historical trajectory fixtures.
    pub(crate) fn solve_rigid(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<ApgdSolution, SolveError> {
        self.iterate::<true>(
            inv,
            free,
            rows,
            (joint_rows, friction),
            super::rigid_product,
            None,
        )
    }

    fn iterate<const ARCHIVED: bool>(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        layout: (usize, &[[f64; 3]]),
        jacobian_product: impl Fn(&Constraint, &[f64]) -> f64,
        mut diagnostics: Option<&mut ApgdDiagnostics>,
    ) -> Result<ApgdSolution, SolveError> {
        if !self.valid() {
            return Err(SolveError::InvalidSettings);
        }
        let (joint_rows, friction) = layout;
        cone::validate_layout(rows, joint_rows, friction)?;
        let initial = prepare_rows(inv, free, rows, self.warm_start, joint_rows)?;
        let mut velocity = initial.velocity;
        let n = rows.len();
        if n == 0 {
            return Ok(ApgdSolution {
                velocity,
                iterations: 0,
                residual: 0.,
                converged: true,
            });
        }
        let project = |x: &mut [f64]| {
            for (value, row) in x[..joint_rows].iter_mut().zip(rows.iter()) {
                *value = row.project(finite(*value)?);
            }
            cone::project(&mut x[joint_rows..], friction, |i| {
                -rows[joint_rows + i].lower
            })
        };
        let mut product = |x: &[f64], out: &mut [f64]| {
            velocity.fill(0.);
            for (row, &lambda) in rows.iter().zip(x) {
                row.increment(&mut velocity, inv, lambda)?;
            }
            for ((r, &lambda), dest) in rows.iter().zip(x).zip(out) {
                let jv = jacobian_product(r, &velocity);
                *dest = finite(jv + r.compliance * lambda)?;
            }
            Ok::<_, SolveError>(())
        };
        let rhs: Vec<_> = rows
            .iter()
            .map(|r| finite(-(jacobian_product(r, free) + r.bias)))
            .collect::<Result<_, _>>()?;
        let mut current: Vec<_> = initial.rows.iter().map(|r| r.1).collect();
        if !ARCHIVED {
            project(&mut current)?;
        }
        let mut y = current.clone();
        let mut trial = vec![0.; n];
        let mut best = vec![1.; n];
        let mut gradient = vec![0.; n];
        let mut image = vec![0.; n];
        let mut delta: Vec<_> = current.iter().map(|x| x - 1.).collect();
        let mut work = vec![0.; n];
        product(&delta, &mut image)?;
        // Chrono estimates L from the displacement to the all-ones vector.
        // A coincident seed or null direction carries no scale information.
        let image_norm = norm(&image)?;
        let distance = norm(&delta)?;
        let mut scale = if image_norm > f64::MIN_POSITIVE && distance > f64::MIN_POSITIVE {
            image_norm / distance
        } else {
            0.
        };
        if !scale.is_normal() {
            scale = initial.rows.iter().map(|r| r.0).fold(0., f64::max);
        }
        if scale == 0. {
            return Err(SolveError::SingularConstraint(0));
        }
        let probe = 1. / (n as f64 * n as f64);
        let mut theta: f64 = 1.;
        let mut residual = INITIAL_ERROR;
        if !ARCHIVED {
            best.copy_from_slice(&current);
            product(&current, &mut image)?;
            for i in 0..n {
                work[i] = current[i] - probe * (image[i] - rhs[i]);
            }
            project(&mut work)?;
            for i in 0..n {
                work[i] = (current[i] - work[i]) / probe;
            }
            residual = norm(&work)?;
        }
        let mut iterations = 0;
        let mut zero_step = false;
        'iterations: while iterations < self.max_iterations
            && (ARCHIVED || residual >= self.tolerance)
        {
            product(&y, &mut gradient)?;
            if ARCHIVED {
                for i in 0..n {
                    work[i] = 0.5 * gradient[i] - rhs[i];
                }
                let base = finite(dot(&y, &work))?;
                let resolution = f64::EPSILON * y.iter().map(|x| x.abs()).fold(0., f64::max);
                let mut retry = false;
                loop {
                    if zero_step {
                        trial.copy_from_slice(&y);
                        project(&mut trial)?;
                        product(&trial, &mut image)?;
                        break;
                    }
                    let step = finite(1. / scale)?;
                    for i in 0..n {
                        // The original line search omits the RHS on retries.
                        let direction = if retry {
                            gradient[i]
                        } else {
                            gradient[i] - rhs[i]
                        };
                        trial[i] = y[i] - step * direction;
                    }
                    let stalled = trial
                        .iter()
                        .zip(&y)
                        .all(|(a, b)| (a - b).abs() <= resolution);
                    project(&mut trial)?;
                    product(&trial, &mut image)?;
                    for i in 0..n {
                        delta[i] = trial[i] - y[i];
                        work[i] = 0.5 * image[i] - rhs[i];
                    }
                    let objective = finite(dot(&trial, &work))?;
                    for i in 0..n {
                        work[i] = gradient[i] + 0.5 * scale * delta[i];
                    }
                    if objective < finite(base + dot(&delta, &work))? {
                        break;
                    }
                    // Retries use a different direction from the first trial.
                    // When even a retry stalls at machine precision, Chrono
                    // can double L to infinity. Take the limiting zero step
                    // explicitly and retain the projection and acceleration.
                    if retry && stalled {
                        zero_step = true;
                        continue;
                    }
                    scale = finite(2. * scale)?;
                    retry = true;
                }
            } else {
                // For f(y) = y'Ny/2 - y'r the quadratic upper bound is
                // d'Nd <= L d'd. Every retry uses the same gradient Ny-r.
                for i in 0..n {
                    gradient[i] = finite(gradient[i] - rhs[i])?;
                }
                let mut accepted = false;
                for _ in 0..64 {
                    for i in 0..n {
                        trial[i] = y[i] - gradient[i] / scale;
                    }
                    if trial.iter().all(|v| v.is_finite()) {
                        project(&mut trial)?;
                        for i in 0..n {
                            delta[i] = trial[i] - y[i];
                        }
                        if delta.iter().all(|&v| v == 0.) {
                            accepted = true;
                            break;
                        }
                        product(&delta, &mut image)?;
                        let curvature = finite(dot(&delta, &image))?;
                        let bound = finite(scale * dot(&delta, &delta))?;
                        if curvature <= bound {
                            accepted = true;
                            break;
                        }
                    }
                    scale = finite(2. * scale)?;
                }
                if !accepted {
                    break 'iterations;
                }
                product(&trial, &mut image)?;
            }
            for i in 0..n {
                work[i] = trial[i] - probe * (image[i] - rhs[i]);
            }
            project(&mut work)?;
            for i in 0..n {
                work[i] = (trial[i] - work[i]) / probe;
                delta[i] = trial[i] - current[i];
            }
            let error = norm(&work)?;
            if error < residual {
                residual = error;
                best.copy_from_slice(&trial);
            }
            if residual < self.tolerance {
                break;
            }
            if finite(dot(&gradient, &delta))? > 0. {
                theta = 1.;
                y.copy_from_slice(&trial);
            } else {
                let next = (-theta * theta + theta * (theta * theta + 4.).sqrt()) / 2.;
                let beta = theta * (1. - theta) / (theta * theta + next);
                for i in 0..n {
                    y[i] = finite(trial[i] + beta * delta[i])?;
                }
                theta = next;
            }
            scale = (scale * 0.9).max(f64::MIN_POSITIVE);
            if let Some(d) = &mut diagnostics {
                d.violation[iterations] = residual;
                d.delta_lambda[iterations] = delta.iter().fold(0_f64, |m, x| m.max(x.abs()));
            }
            std::mem::swap(&mut current, &mut trial);
            iterations += 1;
        }
        if let Some(d) = diagnostics {
            d.error = residual;
        }
        velocity.copy_from_slice(free);
        for (row, &lambda) in rows.iter().zip(&best) {
            row.increment(&mut velocity, inv, lambda)?;
        }
        for (row, lambda) in rows.iter_mut().zip(best) {
            row.lambda = lambda;
        }
        Ok(ApgdSolution {
            velocity,
            iterations,
            residual,
            converged: residual < self.tolerance,
        })
    }
}
