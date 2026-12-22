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
    /// Total iteration budget, including all restart cycles.
    pub max_iterations: usize,
    /// Apply right diagonal (Jacobi) preconditioning.
    pub precondition: bool,
}

impl Default for KrylovOptions {
    fn default() -> Self {
        Self {
            method: KrylovMethod::Gmres { restart: 30 },
            tolerance: 1e-10,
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
            max_iterations,
            precondition,
        } = options;
        self.validate_input(rhs, tolerance, max_iterations)?;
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
            });
        }
        let b: Vec<_> = rhs.iter().map(|v| v / scale).collect();
        let b_norm = norm(&b);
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
        let solver = IterativeLsOptions {
            method,
            max_iterations: Some(max_iterations),
            tolerance: Some(tolerance),
            precondition,
            warm_start: true,
            restart,
            compiled_quirks: false,
        };
        let mut apply = |x: &[f64], y: &mut [f64]| -> Result<(), LinearError> {
            self.multiply(x, y);
            for value in y.iter_mut() {
                *value *= c;
            }
            Ok(())
        };
        let (mut x, report) = solver.solve_operator(&mut apply, &b, &inv_diag, Some(&x))?;
        let iterations = report.iterations;
        for value in &mut x {
            *value *= factor;
            if !value.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        let relative_residual = residual(&x);
        if !relative_residual.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        if relative_residual > tolerance {
            return Err(LinearError::NoConvergence);
        }
        Ok(KrylovSolution {
            x,
            iterations,
            relative_residual,
        })
    }
}
