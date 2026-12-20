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

fn norm(x: &[f64]) -> Result<f64, SolveError> {
    finite(dot(x, x).sqrt())
}

impl Apgd {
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
        self.iterate(inv, free, rows, joint_rows, friction, |row, velocity| {
            row.jacobian.iter().map(|&(i, j)| velocity[i] * j).sum()
        })
    }

    pub(crate) fn solve_rigid(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<ApgdSolution, SolveError> {
        self.iterate(inv, free, rows, joint_rows, friction, super::rigid_product)
    }

    fn iterate(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
        jacobian_product: impl Fn(&Constraint, &[f64]) -> f64,
    ) -> Result<ApgdSolution, SolveError> {
        if !self.valid() {
            return Err(SolveError::InvalidSettings);
        }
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
        let mut y = current.clone();
        let mut trial = vec![0.; n];
        let mut best = vec![0.; n];
        let mut gradient = vec![0.; n];
        let mut image = vec![0.; n];
        let mut delta: Vec<_> = current.iter().map(|x| x - 1.).collect();
        let mut work = vec![0.; n];
        product(&delta, &mut image)?;
        // Chrono estimates L from the displacement to the all-ones vector.
        // A coincident seed or null direction carries no scale information.
        let image_norm = norm(&image)?;
        let mut scale = if image_norm == 0. {
            initial.rows.iter().map(|r| r.0).fold(0., f64::max)
        } else {
            finite(image_norm / norm(&delta)?)?
        };
        if scale == 0. {
            return Err(SolveError::SingularConstraint(0));
        }
        let probe = 1. / (n as f64 * n as f64);
        let mut theta: f64 = 1.;
        let mut residual = f64::INFINITY;
        let mut iterations = 0;
        let mut zero_step = false;
        while iterations < self.max_iterations {
            product(&y, &mut gradient)?;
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
            scale *= 0.9;
            std::mem::swap(&mut current, &mut trial);
            iterations += 1;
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
