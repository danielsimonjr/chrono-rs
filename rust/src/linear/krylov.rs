//! General sparse Krylov solves with a guaranteed true residual. The
//! iterations are those of ChIterativeSolverLS ([super::IterativeLsOptions]);
//! this wrapper scales the right-hand side and checks ||b - A x|| / ||b||.
use super::{norm, CsrMatrix, IterativeLsMethod, IterativeLsOptions, LinearError};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KrylovMethod {
    /// Restart after this many Arnoldi steps. A larger basis uses more memory.
    Gmres { restart: usize },
    /// Stabilized biconjugate gradient with fixed-size vector workspace.
    Bicgstab,
}

#[derive(Clone, Copy, Debug)]
pub struct KrylovOptions {
    pub method: KrylovMethod,
    /// Upper bound on the relative Euclidean residual.
    pub tolerance: f64,
    /// `SetAbsRes` of SphLinearSolver (`abs_res`): the solve also stops once the absolute
    /// residual `||b - A x||` is at most this (units of `b`); 0, the default, disables the test.
    /// The relative test is the one of [Self::tolerance], so a solve meets either bound
    /// (`nrmr < rel_res * nrmr0 || nrmr < abs_res`, SphLinearSolverBiCGStab.cpp:297).
    pub absolute_tolerance: f64,
    /// Total iteration budget, including all restart cycles.
    pub max_iterations: usize,
    /// Apply the diagonal (Jacobi) preconditioner of ChIterativeSolverLS:
    /// on the left for GMRES, on the right for BiCGSTAB.
    pub precondition: bool,
}

impl Default for KrylovOptions {
    fn default() -> Self {
        Self {
            method: KrylovMethod::Gmres { restart: 30 },
            tolerance: 1e-10,
            absolute_tolerance: 0.,
            max_iterations: 1000,
            precondition: true,
        }
    }
}

#[derive(Clone, Debug)]
pub struct KrylovSolution {
    pub x: Vec<f64>,
    pub iterations: usize,
    /// Recomputed from the returned vector in the original system.
    pub relative_residual: f64,
    /// The absolute residual `||b - A x||` of the returned vector, the value that
    /// `LinearSolver::GetResidual` of Chrono::FSI reports (SphLinearSolver.h:67); the
    /// relative residual is this over `||b||`.
    pub residual: f64,
}

impl KrylovSolution {
    /// The line that the solvers of Chrono::FSI print for an iteration with `SetVerbose(true)`
    /// (SphLinearSolverBiCGStab.cpp:347, SphLinearSolverGMRES.cpp:233), here for the returned state.
    pub fn verbose_line(&self) -> String {
        let residual = crate::cxx_text::scientific_point(self.residual, 4);
        format!("Iterations={}\t ||b-A*x||={residual}\n", self.iterations)
    }
}

impl CsrMatrix {
    /// Solve a real square system, optionally starting from an initial guess.
    /// A zero right-hand side returns the zero solution. Both methods check
    /// the true residual before returning and may fail on singular matrices.
    pub fn solve_krylov(
        &self,
        rhs: &[f64],
        initial: Option<&[f64]>,
        options: KrylovOptions,
    ) -> Result<KrylovSolution, LinearError> {
        let KrylovOptions {
            method,
            tolerance,
            absolute_tolerance,
            max_iterations,
            precondition,
        } = options;
        self.validate_input(rhs, tolerance, max_iterations)?;
        if !(absolute_tolerance.is_finite() && absolute_tolerance >= 0.) {
            return Err(LinearError::InvalidInput);
        }
        let n = rhs.len();
        if n == 0
            || matches!(method, KrylovMethod::Gmres { restart: 0 })
            || initial.is_some_and(|x| x.len() != n || x.iter().any(|v| !v.is_finite()))
        {
            return Err(LinearError::InvalidInput);
        }
        let scale = rhs.iter().map(|v| v.abs()).fold(0., f64::max);
        if scale == 0. {
            return Ok(KrylovSolution {
                x: vec![0.; n],
                iterations: 0,
                relative_residual: 0.,
                residual: 0.,
            });
        }
        let b: Vec<_> = rhs.iter().map(|v| v / scale).collect();
        let b_norm = norm(&b);
        // ||b|| of the unscaled right-hand side: the absolute residual is the relative one times it.
        let rhs_norm = b_norm * scale;
        // Either bound ends the solve: the absolute one is a relative one over ||b||.
        let tolerance = tolerance.max(absolute_tolerance / rhs_norm);
        let residual = |x: &[f64]| {
            let mut r = vec![0.; n];
            self.multiply(x, &mut r);
            for (value, &load) in r.iter_mut().zip(rhs) {
                *value = (load - *value) / scale;
            }
            norm(&r) / b_norm
        };
        let mut x = initial.map_or_else(|| vec![0.; n], <[f64]>::to_vec);
        let error = if initial.is_some() { residual(&x) } else { 1. };
        if error <= tolerance {
            return Ok(KrylovSolution {
                x,
                iterations: 0,
                relative_residual: error,
                residual: error * rhs_norm,
            });
        }
        // Iterate on (c A) z = b with c = 1 / max |a_ij|, so that norms of
        // extreme operators neither overflow nor underflow: x = scale c z.
        let largest = self.values.iter().fold(0_f64, |m, v| m.max(v.abs()));
        let c = if largest > 0. { largest.recip() } else { 1. };
        let factor = scale * c;
        for value in &mut x {
            *value /= factor;
            if !value.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        // As in Chrono, leave small or missing diagonal entries unscaled.
        let diagonal: Vec<_> = (0..n).map(|i| c * self.entry(i, i)).collect();
        let inv_diag = super::inverse_diagonal(&diagonal, precondition);
        let (method, restart) = match method {
            // Eigen stops at the budget before a longer cycle would restart.
            KrylovMethod::Gmres { restart } => {
                (IterativeLsMethod::Gmres, restart.min(n).min(max_iterations))
            }
            KrylovMethod::Bicgstab => (IterativeLsMethod::Bicgstab, 30),
        };
        let mut apply = |x: &[f64], y: &mut [f64]| -> Result<(), LinearError> {
            self.multiply(x, y);
            for value in y.iter_mut() {
                *value *= c;
            }
            Ok(())
        };
        // Eigen stops on its own estimate: GMRES on the preconditioned
        // residual relative to the initial one, BiCGSTAB on a recursive
        // residual. Restart from the current iterate until the true residual
        // meets the tolerance or the budget is spent.
        let mut z = x;
        let mut iterations = 0;
        let mut relative_residual = error;
        loop {
            let solver = IterativeLsOptions {
                method,
                max_iterations: Some(max_iterations - iterations),
                // GMRES: the target relative to the current residual.
                tolerance: Some(match method {
                    // A target below the smallest normal double stays positive.
                    IterativeLsMethod::Gmres => {
                        (tolerance / relative_residual).max(f64::MIN_POSITIVE)
                    }
                    _ => tolerance,
                }),
                precondition,
                warm_start: true,
                restart,
                compiled_quirks: false,
            };
            let (next, report) = solver.solve_operator(&mut apply, &b, &inv_diag, Some(&z))?;
            iterations += report.iterations.min(max_iterations - iterations);
            let x: Vec<_> = next.iter().map(|v| v * factor).collect();
            if x.iter().any(|v| !v.is_finite()) {
                return Err(LinearError::NumericalBreakdown);
            }
            relative_residual = residual(&x);
            if !relative_residual.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            if relative_residual <= tolerance {
                return Ok(KrylovSolution {
                    x,
                    iterations,
                    relative_residual,
                    residual: relative_residual * rhs_norm,
                });
            }
            if report.iterations == 0 || iterations >= max_iterations {
                return Err(LinearError::NoConvergence);
            }
            z = next;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tridiagonal(n: usize, diagonal: impl Fn(usize) -> f64) -> CsrMatrix {
        let mut t = vec![];
        for i in 0..n {
            t.push((i, i, diagonal(i)));
            if i + 1 < n {
                t.push((i, i + 1, 0.3));
                t.push((i + 1, i, -0.2));
            }
        }
        CsrMatrix::from_triplets(n, t).unwrap()
    }

    #[test]
    fn true_residual_restarts_after_a_bad_guess_or_a_disparate_diagonal() {
        // A guess of 1e6 makes the initial residual 1e5 times the load, and a
        // diagonal from 1 to 1e8 makes the left-preconditioned GMRES residual
        // far smaller than the true one. Eigen stops on its estimate in both;
        // the wrapper restarts until ||b - A x|| / ||b|| <= 1e-10.
        let n = 40;
        let b: Vec<_> = (0..n).map(|i| 1. + (i % 7) as f64).collect();
        let guess = vec![1e6; n];
        // Unpreconditioned GMRES(5) stagnates on the disparate diagonal.
        // The base solvers took 13 to 24 iterations after the bad guess.
        let cases = [
            (
                tridiagonal(n, |i| 4. + (i % 3) as f64),
                Some(&guess[..]),
                5,
                30,
            ),
            (
                tridiagonal(n, |i| 10_f64.powi((i % 9) as i32)),
                None,
                30,
                1000,
            ),
        ];
        for (a, initial, restart, limit) in &cases {
            let (restart, limit) = (*restart, *limit);
            for method in [KrylovMethod::Gmres { restart }, KrylovMethod::Bicgstab] {
                for precondition in [false, true] {
                    let options = KrylovOptions {
                        method,
                        precondition,
                        ..Default::default()
                    };
                    let r = a.solve_krylov(&b, *initial, options);
                    let r = r.unwrap_or_else(|e| panic!("{method:?} {precondition} {e:?}"));
                    assert!(
                        r.relative_residual <= 1e-10 && r.iterations <= limit,
                        "{r:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_target_below_the_smallest_double_is_no_convergence() {
        // tolerance / residual underflows to 0 for GMRES after the 1e6 guess.
        let n = 40;
        let a = tridiagonal(n, |i| 4. + (i % 3) as f64);
        let b = vec![1.; n];
        let options = KrylovOptions {
            method: KrylovMethod::Gmres { restart: 5 },
            tolerance: 1e-320,
            max_iterations: 50,
            precondition: true,
            ..Default::default()
        };
        let guess = vec![1e6; n];
        assert_eq!(
            a.solve_krylov(&b, Some(&guess), options)
                .map(|s| s.iterations),
            Err(LinearError::NoConvergence)
        );
    }
}
