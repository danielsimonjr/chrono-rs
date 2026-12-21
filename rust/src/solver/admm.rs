//! BASIC and NESTEROV iterations from ChSolverADMM.cpp (Alessandro Tasora,
//! Project Chrono, BSD-3-Clause). Eliminate diagonal mass analytically and
//! factor the regularized constraint Schur matrix instead of the full KKT matrix.
use super::{cone, finite, prepare_rows, Constraint, SolveError};
use crate::dense::{Cholesky, MAX_DOF};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Admm {
    pub max_iterations: usize,
    pub primal_tolerance: f64,
    pub dual_tolerance: f64,
    pub rho: f64,
    pub sigma: f64,
    /// BALANCED_FAST with the Chrono defaults. False holds rho fixed.
    pub adaptive: bool,
}

impl Default for Admm {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            primal_tolerance: 1e-6,
            dual_tolerance: 1e-6,
            rho: 0.1,
            sigma: 1e-6,
            adaptive: true,
        }
    }
}

#[derive(Clone, Debug)]
pub struct AdmmSolution {
    pub velocity: Vec<f64>,
    /// Number of completed KKT solves, including the converged trial.
    pub iterations: usize,
    /// Infinity norm of the difference between projected and KKT impulses.
    pub primal: f64,
    /// Infinity norm of the impulse change times rho. This uses projected
    /// impulses in BASIC and pre-extrapolation KKT impulses in NESTEROV.
    pub dual: f64,
    pub converged: bool,
}

fn inf(v: &[f64]) -> f64 {
    v.iter().fold(0_f64, |m, a| m.max(a.abs()))
}

fn factor(matrix: &[f64], penalty: &[f64], sigma: f64) -> Result<Cholesky, SolveError> {
    let n = penalty.len();
    let mut a = matrix.to_vec();
    for i in 0..n {
        a[i * n + i] += penalty[i] + sigma;
    }
    Cholesky::new(&a).map_err(|_| SolveError::NumericalOverflow)
}

// ChSolverADMM::_SolveFast uses the initial penalty (even when rho
// adapts) to measure progress, and restarts when it stops decreasing.
struct Momentum {
    alpha: f64,
    previous: f64,
}

impl Momentum {
    fn weight(&mut self, rho: f64, dl: &[f64], dy: &[f64]) -> Result<f64, SolveError> {
        const ETA: f64 = 0.9999;
        let norm = |x: &[f64]| {
            let squared = super::dot(x, x);
            if squared.is_normal() {
                squared.sqrt()
            } else {
                x.iter().fold(0_f64, |m, &v| m.hypot(v))
            }
        };
        let current = finite(norm(dy) / rho + rho * norm(dl))?;
        if current < ETA * self.previous {
            let next = (1. + (1. + 4. * self.alpha * self.alpha).sqrt()) * 0.5;
            let weight = (self.alpha - 1.) / next;
            self.alpha = next;
            self.previous = current;
            Ok(weight)
        } else {
            self.alpha = 1.;
            self.previous = finite(current / ETA)?;
            Ok(0.)
        }
    }
}

/// Per-solve ADMM choices. The default matches [Admm::solve_contacts].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdmmOptions<'a> {
    /// Use NESTEROV acceleration instead of BASIC.
    pub nesterov: bool,
    /// Use Chrono's diagonal Schur scaling, averaged per contact triple.
    pub precondition: bool,
    /// Penalty for all leading lock rows, independent of contact adaptation.
    pub rho_bilaterals: f64,
    /// Previous descriptor velocity. If present, seed the impulses from the
    /// supplied rows. Keep DOF and row order consistent between calls.
    pub warm_velocity: Option<&'a [f64]>,
}

impl Default for AdmmOptions<'_> {
    fn default() -> Self {
        Self {
            nesterov: false,
            precondition: false,
            rho_bilaterals: Admm::DEFAULT_RHO_BILATERALS,
            warm_velocity: None,
        }
    }
}

impl Admm {
    /// Chrono's default lock penalty, independent of contact step adjustment.
    pub const DEFAULT_RHO_BILATERALS: f64 = 1e-9;

    /// Leading bilateral rows followed by one normal/U/V triple per friction
    /// coefficient (256 rows total). Each row contributes its own diagonal
    /// compliance. As in Chrono, even an exhausted solve returns the KKT
    /// impulses in rows, which may still violate the cone. On errors the
    /// caller's multipliers are unchanged.
    pub fn solve_contacts(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_mixed(inv, free, rows, friction, Self::DEFAULT_RHO_BILATERALS)
    }

    /// Chrono NESTEROV with the same data layout as [Self::solve_contacts].
    /// Projection precedes the KKT solve. On exhaustion the returned impulses
    /// and velocities include the final extrapolation. Residuals measure the
    /// last solver trial before extrapolation.
    pub fn solve_nesterov_contacts(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_nesterov_mixed(inv, free, rows, friction, Self::DEFAULT_RHO_BILATERALS)
    }

    /// BASIC with a custom positive lock penalty. All rows before the
    /// trailing contact triples must be unbounded. A small lock penalty
    /// reduces the dual norm even on the first solve, as in ChSolverADMM.
    pub fn solve_mixed(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        rho_bilaterals: f64,
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_options(
            inv,
            free,
            rows,
            friction,
            AdmmOptions {
                rho_bilaterals,
                ..Default::default()
            },
        )
    }

    /// NESTEROV with the layout and lock penalty of [Self::solve_mixed].
    pub fn solve_nesterov_mixed(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        rho_bilaterals: f64,
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_options(
            inv,
            free,
            rows,
            friction,
            AdmmOptions {
                rho_bilaterals,
                nesterov: true,
                ..Default::default()
            },
        )
    }

    /// Repeat a BASIC solve with the previous solver velocity and the
    /// impulses in `rows`. The new free velocity is independent of the
    /// previous solution. The caller must preserve DOF and row order.
    pub fn solve_warm(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        rho_bilaterals: f64,
        previous: &[f64],
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_options(
            inv,
            free,
            rows,
            friction,
            AdmmOptions {
                rho_bilaterals,
                warm_velocity: Some(previous),
                ..Default::default()
            },
        )
    }

    /// Repeat a NESTEROV solve with the inputs of [Self::solve_warm].
    /// Momentum and adaptive contact penalties restart on each call.
    pub fn solve_nesterov_warm(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        rho_bilaterals: f64,
        previous: &[f64],
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_options(
            inv,
            free,
            rows,
            friction,
            AdmmOptions {
                rho_bilaterals,
                nesterov: true,
                warm_velocity: Some(previous),
                ..Default::default()
            },
        )
    }

    /// Solve with an optional diagonal preconditioner. Use the layout of
    /// [Self::solve_contacts]. Velocities, multipliers and both termination
    /// tolerances are always in the original coordinates.
    pub fn solve_with_options(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        options: AdmmOptions<'_>,
    ) -> Result<AdmmSolution, SolveError> {
        let AdmmOptions {
            rho_bilaterals,
            nesterov: fast,
            warm_velocity: warm,
            precondition,
        } = options;
        if warm.is_some_and(|v| v.len() != free.len() || !v.iter().all(|x| x.is_finite())) {
            return Err(SolveError::InvalidState);
        }
        let n = rows.len();
        if n > MAX_DOF
            || friction.len() > n / 3
            || !rho_bilaterals.is_finite()
            || rho_bilaterals <= 0.
            || self.max_iterations == 0
            || self.rho <= 0.
            || [
                self.primal_tolerance,
                self.dual_tolerance,
                self.rho,
                self.sigma,
            ]
            .iter()
            .any(|v| !v.is_finite() || *v < 0.)
        {
            return Err(SolveError::InvalidSettings);
        }
        let joints = n - 3 * friction.len();
        for (i, c) in rows[..joints].iter().enumerate() {
            if c.lower != f64::NEG_INFINITY || c.upper != f64::INFINITY {
                return Err(SolveError::InvalidConstraint(i));
            }
        }
        let mu: Vec<_> = friction.iter().map(|&v| [v, 0., 0.]).collect();
        cone::validate_layout(rows, joints, &mu)?;
        let state = prepare_rows(inv, free, rows, false, joints)?;
        let mut velocity = state.velocity;
        let mut s = AdmmSolution {
            velocity: Vec::new(),
            iterations: 0,
            primal: 0.,
            dual: 0.,
            converged: n == 0,
        };
        if n == 0 {
            s.velocity = velocity;
            return Ok(s);
        }

        // ChSolverADMM scales the KKT system by diag(I, S) on both
        // sides, before adding sigma and rho. A common scale per contact
        // keeps the sliding cone circular.
        let scale = if precondition {
            let mut diagonals = state.rows;
            super::average_contact_diagonals(&mut diagonals, joints)?;
            diagonals.into_iter().map(|(d, _)| d.sqrt()).collect()
        } else {
            vec![1.; n]
        };

        // Build S (J M^-1 J^T + CFM) S using a single scratch velocity.
        let mut scratch = vec![0.; inv.len()];
        let mut matrix = vec![0.; n * n];
        let mut load = Vec::with_capacity(n);
        for (i, c) in rows.iter().enumerate() {
            load.push(finite(-c.residual(free, 0.)? * scale[i])?);
            c.increment(&mut scratch, inv, 1.)?;
            for (j, d) in rows[..=i].iter().enumerate() {
                let v: f64 = d.jacobian.iter().map(|&(k, x)| x * scratch[k]).sum();
                let entry = if i == j { v + c.compliance } else { v };
                let scaled = finite(scale[i] * entry * scale[j])?;
                matrix[i * n + j] = scaled;
                matrix[j * n + i] = scaled;
            }
            for &(k, _) in &c.jacobian {
                scratch[k] = 0.;
            }
        }
        let mut rho = self.rho;
        let mut penalty = vec![rho; n];
        penalty[..joints].fill(rho_bilaterals);
        let mut system = factor(&matrix, &penalty, self.sigma)?;
        let mut z = vec![0.; n];
        let mut y = vec![0.; n];
        let mut rhs = vec![0.; n];
        let mut lambda = vec![0.; n];
        if let Some(previous) = warm {
            // ChSolverADMM seeds z with unprojected impulses. Rebuild the
            // dual using the *previous* velocity and the current Jacobian,
            // bias and compliance. Chrono stores E = -diag(compliance).
            for (i, row) in rows.iter().enumerate() {
                lambda[i] = finite(row.lambda / scale[i])?;
                z[i] = lambda[i];
                y[i] = finite(-row.residual(previous, row.lambda)? * scale[i])?;
            }
        }
        let mut dl = vec![0.; n];
        let mut dy = vec![0.; n];
        let mut momentum = Momentum {
            alpha: 1.,
            previous: 1e10,
        };
        let project = |out: &mut [f64], l: &[f64], y: &[f64], penalty: &[f64]| {
            for i in 0..n {
                out[i] = finite(l[i] + y[i] / penalty[i])?;
            }
            cone::project(&mut out[joints..], &mu, |i| -rows[joints + i].lower)
        };
        for iter in 0..self.max_iterations {
            if fast {
                project(&mut z, &lambda, &y, &penalty)?;
            }
            for i in 0..n {
                rhs[i] = load[i] + (penalty[i] + self.sigma) * z[i] - y[i];
            }
            let trial = system
                .solve(&rhs)
                .map_err(|_| SolveError::NumericalOverflow)?;
            if !fast {
                project(&mut rhs, &trial, &y, &penalty)?;
                // Keep old z in rhs for the BASIC dual residual.
                std::mem::swap(&mut rhs, &mut z);
            }
            s.iterations = iter + 1;
            s.primal = 0.;
            s.dual = 0.;
            // BALANCED_FAST uses the internal residuals. Convergence and
            // reported norms use the original impulse and dual coordinates.
            let mut primal_pre = 0_f64;
            let mut dual_pre = 0_f64;
            for i in 0..n {
                let diff = finite(trial[i] - z[i])?;
                let old = y[i];
                y[i] = finite(old + penalty[i] * diff)?;
                let change = if fast {
                    dy[i] = y[i] - old;
                    dl[i] = trial[i] - lambda[i];
                    dl[i]
                } else {
                    z[i] - rhs[i]
                };
                let dual = finite(penalty[i] * change)?.abs();
                primal_pre = primal_pre.max(diff.abs());
                dual_pre = dual_pre.max(dual);
                s.primal = s.primal.max(finite(diff.abs() * scale[i])?);
                s.dual = s.dual.max(finite(dual / scale[i])?);
            }
            lambda = trial;
            if s.primal < self.primal_tolerance && s.dual < self.dual_tolerance {
                s.converged = true;
                break;
            }
            if fast && iter > 1 {
                let weight = momentum.weight(self.rho, &dl, &dy)?;
                for i in 0..n {
                    lambda[i] = finite(lambda[i] + weight * dl[i])?;
                    y[i] = finite(y[i] + weight * dy[i])?;
                }
            }
            if self.adaptive && joints < n && iter % 5 == 0 && iter + 1 < self.max_iterations {
                // There is no imbalance to correct at equilibrium. In a
                // fixed-iteration run repeated shrinking would underflow rho.
                if primal_pre == 0. && dual_pre == 0. {
                    continue;
                }
                let primal = finite(primal_pre / (inf(&lambda).max(inf(&z)) + 1e-10))?;
                // Overflow of the normalized dual residual (e.g. y=0)
                // makes this ratio zero and selects the lower scale bound.
                let dual = dual_pre / (inf(&y) + 1e-10);
                let scale = (primal / (dual + 1e-10)).sqrt().clamp(1. / 50., 50.);
                if !(1. / 1.5..=1.5).contains(&scale) {
                    rho = finite(rho * scale)?;
                    if rho == 0. {
                        return Err(SolveError::NumericalOverflow);
                    }
                    penalty[joints..].fill(rho);
                    system = factor(&matrix, &penalty, self.sigma)?;
                }
            }
        }
        // Velocity is affine in lambda. Reconstruct it once using the
        // extrapolated impulses instead of storing every velocity iterate.
        for ((row, impulse), factor) in rows.iter().zip(&mut lambda).zip(scale) {
            *impulse = finite(*impulse * factor)?;
            row.increment(&mut velocity, inv, *impulse)?;
        }
        for (row, impulse) in rows.iter_mut().zip(lambda) {
            row.lambda = impulse;
        }
        s.velocity = velocity;
        Ok(s)
    }
}

#[cfg(test)]
mod tests {
    use super::Momentum;

    #[test]
    fn acceleration_restarts_on_stalled_progress() {
        let mut m = Momentum {
            alpha: 1.,
            previous: 1e10,
        };
        // At rho=2, the progress measure is 2 |dl| + |dy| / 2.
        assert_eq!(m.weight(2., &[3.], &[0.]).unwrap(), 0.);
        assert!(m.weight(2., &[1.], &[0.]).unwrap() > 0.);
        assert_eq!(m.weight(2., &[0.], &[4.]).unwrap(), 0.);
        assert_eq!(m.alpha, 1.);
        assert_eq!(m.weight(2., &[0.], &[2.]).unwrap(), 0.);
        assert!(m.weight(2., &[0.], &[1.]).unwrap() > 0.);
    }
}
