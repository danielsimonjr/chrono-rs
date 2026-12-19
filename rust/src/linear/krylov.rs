//! General sparse iterative solvers corresponding to ChIterativeSolverLS.cpp.
use super::{bicgstab, gmres, norm, CsrMatrix, LinearError};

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
        for value in &mut x {
            *value /= scale;
            if !value.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        // As in Chrono, leave small or missing diagonal entries unscaled.
        let mut inv_diag = vec![1.; n];
        if precondition {
            for (i, value) in inv_diag.iter_mut().enumerate() {
                let d = self.entry(i, i);
                if d.abs() > 1e-9 {
                    *value = d.recip();
                }
            }
        }
        let target = tolerance * b_norm;
        let (mut x, iterations) = match method {
            KrylovMethod::Gmres { restart } => gmres::solve(
                self,
                &b,
                x,
                &inv_diag,
                target,
                max_iterations,
                restart.min(n).min(max_iterations),
            )?,
            KrylovMethod::Bicgstab => {
                bicgstab::solve(self, &b, x, &inv_diag, target, max_iterations)?
            }
        };
        for value in &mut x {
            *value *= scale;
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
