//! ChIterativeSolverLS and its subclasses ChSolverGMRES, ChSolverBiCGSTAB and
//! ChSolverMINRES (src/chrono/solver/ChIterativeSolverLS.h).
//!
//! Chrono wraps the Eigen 3.4 solvers `Eigen::GMRES`, `Eigen::BiCGSTAB` and
//! the unsupported `Eigen::MINRES` with a matrix-free ChSystemDescriptor
//! product and ChDiagonalPreconditioner. The iterations below follow those
//! Eigen routines step by step, so iterates, iteration counts and error
//! estimates replay the compiled classes. The unknowns are `[q; -lambda]`.
use super::{dot, LinearError};
use crate::descriptor::SystemDescriptor;
use crate::utils_validation::eigen_dot;
use LinearError::{InvalidInput, NumericalBreakdown};

/// Largest iteration budget that a caller can set. The default, twice the
/// dimension, is not limited.
pub const ITERATIVE_LS_MAX_ITERATIONS: usize = 100_000;
/// Largest number of stored GMRES Hessenberg entries, dimension × (restart + 1).
/// BiCGSTAB and MINRES keep a fixed number of vectors and ignore it.
/// 4 Mi doubles keep one solve below 32 MiB.
pub const ITERATIVE_LS_MAX_BASIS: usize = 1 << 22;
/// Smallest bound on [IterativeLsReport::residual] for a converged solve,
/// sqrt(machine epsilon) = 2^-26: the measured residual of an accurate
/// iterate sits a few units above the default tolerance of epsilon.
pub const ITERATIVE_LS_RESIDUAL_FLOOR: f64 = 1.490_116_119_384_765_6e-8;

/// The Krylov method of a ChIterativeSolverLS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IterativeLsMethod {
    /// ChSolverGMRES: left-preconditioned GMRES with Householder Arnoldi.
    Gmres,
    /// ChSolverBiCGSTAB: preconditioned BiCGSTAB with one counter reset.
    Bicgstab,
    /// ChSolverMINRES: preconditioned MINRES. The diagonal preconditioner
    /// must be positive definite (see [IterativeLsOptions::compiled_quirks]).
    Minres,
}

/// Settings of ChIterativeSolver as used by ChIterativeSolverLS.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IterativeLsOptions {
    pub method: IterativeLsMethod,
    /// ChIterativeSolver::SetMaxIterations. `None` keeps Chrono's -1, which
    /// Eigen reads as twice the problem dimension.
    pub max_iterations: Option<usize>,
    /// ChIterativeSolver::SetTolerance, relative to the right-hand side
    /// (GMRES: to the initial preconditioned residual). `None` keeps -1,
    /// which Eigen reads as the machine epsilon.
    pub tolerance: Option<f64>,
    /// EnableDiagonalPreconditioner, default true. Diagonal entries with
    /// |d| ≤ 1e-9 use a unit factor.
    pub precondition: bool,
    /// EnableWarmStart, default false. Starts from the current `[q; -lambda]`.
    pub warm_start: bool,
    /// Eigen::GMRES restart length. Chrono keeps Eigen's default of 30.
    pub restart: usize,
    /// Report the historical non-finite Eigen result on breakdown. Eigen's
    /// MINRES needs a positive definite preconditioner, but the diagonal of
    /// compliant rows is negative, and BiCGSTAB divides by zero when r0 is
    /// orthogonal to A p. Both ports and C++ reject the non-finite
    /// result by default. With this flag the report carries the NaN error and
    /// `converged == false`. The descriptor keeps its state in both cases.
    /// The flag also gives the C++ meaning of [IterativeLsReport::converged].
    pub compiled_quirks: bool,
}

impl Default for IterativeLsOptions {
    fn default() -> Self {
        Self {
            method: IterativeLsMethod::Gmres,
            max_iterations: None,
            tolerance: None,
            precondition: true,
            warm_start: false,
            restart: 30,
            compiled_quirks: false,
        }
    }
}

/// GetIterations, GetError, the Success that Solve returns (see `converged`)
/// and the residual of the returned iterate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IterativeLsReport {
    pub iterations: usize,
    /// Eigen's recurrence estimate, as GetError returns it.
    pub error: f64,
    /// Eigen reports Success (the error is at most the tolerance) and the
    /// measured `residual` is at most the tolerance or
    /// [ITERATIVE_LS_RESIDUAL_FLOOR], whichever is larger. ChIterativeSolverLS
    /// documents the tolerance as a bound on |Ax - b| / |b|, but on a singular
    /// system C++ GMRES reports Success for a residual of 1e14. With
    /// [IterativeLsOptions::compiled_quirks], Eigen's Success alone.
    pub converged: bool,
    /// The same quantity measured on the returned iterate: the
    /// preconditioned residual relative to the initial one for GMRES and
    /// ||b - A x|| / ||b|| for BiCGSTAB and MINRES. On a singular system
    /// (redundant constraints) it can be far above `error`: C++ GMRES then
    /// reports error 0 and success. NaN for a non-finite iterate.
    pub residual: f64,
}

/// Matrix-vector product `y = A x`.
pub type Operator<'a> = dyn FnMut(&[f64], &mut [f64]) -> Result<(), LinearError> + 'a;

/// Eigen's norm, sqrt of the squared norm. [super::norm] uses `hypot`,
/// which rounds differently.
fn norm(a: &[f64]) -> f64 {
    dot(a, a).sqrt()
}

/// ChDiagonalPreconditioner set up as in ChIterativeSolverLS::Setup.
pub fn inverse_diagonal(diagonal: &[f64], precondition: bool) -> Vec<f64> {
    diagonal
        .iter()
        .map(|&d| {
            if precondition && d.abs() > 1e-9 {
                1. / d
            } else {
                1.
            }
        })
        .collect()
}

impl IterativeLsOptions {
    fn checked(&self, n: usize) -> Result<(usize, f64), LinearError> {
        // A budget that the caller sets is limited; the default follows n.
        let iterations = match self.max_iterations {
            None => n.checked_mul(2).ok_or(InvalidInput)?,
            Some(i) if i == 0 || i > ITERATIVE_LS_MAX_ITERATIONS => return Err(InvalidInput),
            Some(i) => i,
        };
        let tolerance = match self.tolerance {
            None => f64::EPSILON,
            Some(t) if t.is_finite() && t > 0. => t,
            Some(_) => return Err(InvalidInput),
        };
        // Only GMRES stores a basis; the other methods keep a few vectors.
        let basis = n.checked_mul(self.restart.checked_add(1).ok_or(InvalidInput)?);
        let gmres = self.method == IterativeLsMethod::Gmres;
        if n == 0
            || self.restart == 0
            || (gmres && basis.is_none_or(|b| b > ITERATIVE_LS_MAX_BASIS))
        {
            return Err(InvalidInput);
        }
        Ok((iterations, tolerance))
    }

    /// Solve `A x = rhs` with the operator `apply`, the inverse diagonal
    /// of [inverse_diagonal] and an optional initial guess (warm start).
    /// Returns the solution and report. Rejected input leaves `guess` as is.
    pub fn solve_operator(
        &self,
        apply: &mut Operator<'_>,
        rhs: &[f64],
        inv_diag: &[f64],
        guess: Option<&[f64]>,
    ) -> Result<(Vec<f64>, IterativeLsReport), LinearError> {
        let n = rhs.len();
        let (max_iterations, tolerance) = self.checked(n)?;
        if inv_diag.len() != n
            || guess.is_some_and(|g| g.len() != n)
            || [rhs, inv_diag, guess.unwrap_or(&[])]
                .iter()
                .any(|v| v.iter().any(|x| !x.is_finite()))
        {
            return Err(InvalidInput);
        }
        let mut x = guess.map_or_else(|| vec![0.; n], <[f64]>::to_vec);
        let mut problem = Problem {
            apply,
            rhs,
            inv_diag,
            max_iterations,
            tolerance,
        };
        let (iterations, error) = match self.method {
            IterativeLsMethod::Gmres => problem.gmres(&mut x, self.restart, guess.is_some())?,
            IterativeLsMethod::Bicgstab => problem.bicgstab(&mut x)?,
            IterativeLsMethod::Minres => problem.minres(&mut x)?,
        };
        let finite = error.is_finite() && x.iter().all(|v| v.is_finite());
        if !finite && !self.compiled_quirks {
            return Err(NumericalBreakdown);
        }
        let residual = if !finite {
            f64::NAN
        } else if rhs.iter().all(|&b| b == 0.) {
            0.
        } else {
            problem.true_error(self.method, &x, guess)?
        };
        Ok((
            x,
            IterativeLsReport {
                iterations,
                error,
                converged: error <= tolerance
                    && (self.compiled_quirks
                        || residual <= tolerance.max(ITERATIVE_LS_RESIDUAL_FLOOR)),
                residual,
            },
        ))
    }

    /// ChIterativeSolverLS::Setup followed by Solve: build the diagonal
    /// preconditioner and the right-hand side `[f; -b]`, solve with the
    /// matrix-free product, and scatter the unknowns `[q; -lambda]`.
    /// A rejected or non-finite solve leaves the descriptor unchanged.
    pub fn solve_descriptor(
        &self,
        d: &mut SystemDescriptor,
    ) -> Result<IterativeLsReport, LinearError> {
        let inv_diag = inverse_diagonal(&d.diagonal()?, self.precondition);
        let rhs = d.rhs(1.)?;
        let guess = self.warm_start.then(|| d.unknowns());
        let descriptor = &*d;
        let mut apply = |x: &[f64], y: &mut [f64]| -> Result<(), LinearError> {
            // Match Eigen inside the iteration. Never scatter a non-finite result.
            if x.iter().all(|v| v.is_finite()) {
                y.copy_from_slice(&descriptor.product(x)?);
            } else {
                y.fill(f64::NAN);
            }
            Ok(())
        };
        let (x, report) = self.solve_operator(&mut apply, &rhs, &inv_diag, guess.as_deref())?;
        if x.iter().all(|v| v.is_finite()) {
            d.set_unknowns(&x, 1.)?;
        }
        Ok(report)
    }
}

struct Problem<'a, 'b> {
    apply: &'a mut Operator<'b>,
    rhs: &'a [f64],
    inv_diag: &'a [f64],
    max_iterations: usize,
    tolerance: f64,
}

type HouseholderDot = fn(&[f64], &[f64]) -> f64;

/// Eigen MatrixBase::makeHouseholder for a real vector: returns tau and
/// beta and writes the essential part.
fn make_householder(product: HouseholderDot, v: &[f64], essential: &mut [f64]) -> (f64, f64) {
    let c0 = v[0];
    let tail = &v[1..];
    let tail_sq = product(tail, tail);
    if tail_sq <= f64::MIN_POSITIVE {
        essential.fill(0.);
        (0., c0)
    } else {
        let mut beta = (c0 * c0 + tail_sq).sqrt();
        if c0 >= 0. {
            beta = -beta;
        }
        for (e, t) in essential.iter_mut().zip(tail) {
            *e = t / (c0 - beta);
        }
        ((beta - c0) / beta, beta)
    }
}

/// Eigen MatrixBase::applyHouseholderOnTheLeft on a column segment.
fn apply_householder(product: HouseholderDot, v: &mut [f64], essential: &[f64], tau: f64) {
    if v.len() == 1 {
        v[0] *= 1. - tau;
    } else if tau != 0. {
        let (head, bottom) = v.split_at_mut(1);
        let tmp = product(essential, bottom) + head[0];
        head[0] -= tau * tmp;
        for (b, e) in bottom.iter_mut().zip(essential) {
            *b -= tau * e * tmp;
        }
    }
}

/// Eigen JacobiRotation::makeGivens for real scalars, returning (c, s).
fn make_givens(p: f64, q: f64) -> (f64, f64) {
    if q == 0. {
        (if p < 0. { -1. } else { 1. }, 0.)
    } else if p == 0. {
        (0., if q < 0. { 1. } else { -1. })
    } else if p.abs() > q.abs() {
        let t = q / p;
        let mut u = (1. + t * t).sqrt();
        if p < 0. {
            u = -u;
        }
        let c = 1. / u;
        (c, -t * c)
    } else {
        let t = p / q;
        let mut u = (1. + t * t).sqrt();
        if q < 0. {
            u = -u;
        }
        let s = -1. / u;
        (-t * s, s)
    }
}

/// applyOnTheLeft(i, i + 1, G.adjoint()) on a vector.
fn rotate(v: &mut [f64], i: usize, (c, s): (f64, f64)) {
    if c == 1. && s == 0. {
        return;
    }
    let (x, y) = (v[i], v[i + 1]);
    v[i] = c * x + -s * y;
    v[i + 1] = s * x + c * y;
}

impl Problem<'_, '_> {
    fn precondition(&self, x: &[f64], y: &mut [f64]) {
        for ((y, x), d) in y.iter_mut().zip(x).zip(self.inv_diag) {
            *y = d * x;
        }
    }

    fn residual(&mut self, x: &[f64], r: &mut [f64]) -> Result<(), LinearError> {
        (self.apply)(x, r)?;
        for (r, b) in r.iter_mut().zip(self.rhs) {
            *r = b - *r;
        }
        Ok(())
    }

    /// [IterativeLsReport::residual] of the returned iterate.
    fn true_error(
        &mut self,
        method: IterativeLsMethod,
        x: &[f64],
        guess: Option<&[f64]>,
    ) -> Result<f64, LinearError> {
        let n = x.len();
        let mut r = vec![0.; n];
        let mut p = vec![0.; n];
        self.residual(x, &mut r)?;
        if method != IterativeLsMethod::Gmres {
            return Ok(norm(&r) / norm(self.rhs));
        }
        self.precondition(&r, &mut p);
        let top = norm(&p);
        match guess {
            Some(g) => self.residual(g, &mut r)?,
            None => r.copy_from_slice(self.rhs),
        }
        self.precondition(&r, &mut p);
        let bottom = norm(&p);
        Ok(if bottom == 0. { 0. } else { top / bottom })
    }

    /// Eigen::internal::gmres. A zero right-hand side keeps the iteration
    /// count at its maximum, as Eigen does not reset it on that branch.
    fn gmres(
        &mut self,
        x: &mut [f64],
        restart: usize,
        warm: bool,
    ) -> Result<(usize, f64), LinearError> {
        // The next warm guess carries rounding from the previous Arnoldi basis.
        // Match Eigen's dynamic vector reduction for solveWithGuess. Keep the
        // cold reduction order, which also affects Newton stopping decisions.
        let product: HouseholderDot = if warm { eigen_dot } else { dot };
        let m = x.len();
        if norm(self.rhs) <= f64::MIN_POSITIVE {
            x.fill(0.);
            return Ok((self.max_iterations, 0.));
        }
        let mut p0 = vec![0.; m];
        let mut r0 = vec![0.; m];
        self.residual(x, &mut p0)?;
        self.precondition(&p0, &mut r0);
        let r0_norm = norm(&r0);
        if r0_norm == 0. {
            return Ok((0, 0.));
        }
        // Eigen stops at k == m, so a cycle never passes the dimension: a
        // longer restart gives the same iterates. Size the workspace by both.
        let restart = restart.min(m);
        let cols = restart + 1;
        // Column-major Hessenberg and Householder storage, m × (restart + 1).
        let mut h = vec![0.; m * cols];
        let mut w = vec![0.; cols];
        let mut tau = vec![0.; cols];
        let mut givens = vec![(1., 0.); restart];
        let mut v = vec![0.; m];
        let mut t = vec![0.; m];
        let mut x_new = vec![0.; m];
        let start = |r0: &[f64], h: &mut [f64], tau: &mut [f64], w: &mut [f64]| {
            let (t0, beta) = make_householder(product, r0, &mut h[1..m]);
            tau[0] = t0;
            w[0] = beta;
        };
        start(&r0, &mut h, &mut tau, &mut w);
        let mut iters = 0;
        let mut k = 1;
        while k <= restart {
            iters += 1;
            v.fill(0.);
            v[k - 1] = 1.;
            for i in (0..k).rev() {
                apply_householder(product, &mut v[i..], &h[i * m + i + 1..(i + 1) * m], tau[i]);
            }
            (self.apply)(&v, &mut t)?;
            self.precondition(&t, &mut v);
            for i in 0..k {
                apply_householder(product, &mut v[i..], &h[i * m + i + 1..(i + 1) * m], tau[i]);
            }
            if k < m && norm(&v[k..]) != 0. {
                let (tk, _) =
                    make_householder(product, &v[k..], &mut h[k * m + k + 1..(k + 1) * m]);
                tau[k] = tk;
                apply_householder(product, &mut v[k..], &h[k * m + k + 1..(k + 1) * m], tau[k]);
            }
            for (i, &g) in givens.iter().enumerate().take(k - 1) {
                rotate(&mut v, i, g);
            }
            if k < m && v[k] != 0. {
                let g = make_givens(v[k - 1], v[k]);
                givens[k - 1] = g;
                rotate(&mut v, k - 1, g);
                rotate(&mut w, k - 1, g);
            }
            h[(k - 1) * m..(k - 1) * m + k].copy_from_slice(&v[..k]);
            let error = w[k].abs() / r0_norm;
            let stop = k == m || error < self.tolerance || iters == self.max_iterations;
            if stop || k == restart {
                // Back substitution with the upper triangle of H.
                let mut y = w[..k].to_vec();
                for i in (0..k).rev() {
                    y[i] /= h[i * m + i];
                    let yi = y[i];
                    for (j, value) in y.iter_mut().enumerate().take(i) {
                        *value -= yi * h[i * m + j];
                    }
                }
                x_new.fill(0.);
                for i in (0..k).rev() {
                    x_new[i] += y[i];
                    apply_householder(
                        product,
                        &mut x_new[i..],
                        &h[i * m + i + 1..(i + 1) * m],
                        tau[i],
                    );
                }
                for (x, d) in x.iter_mut().zip(&x_new) {
                    *x += d;
                }
                if stop {
                    return Ok((iters, error));
                }
                k = 0;
                self.residual(x, &mut p0)?;
                self.precondition(&p0, &mut r0);
                h.fill(0.);
                w.fill(0.);
                tau.fill(0.);
                start(&r0, &mut h, &mut tau, &mut w);
            }
            k += 1;
        }
        // Eigen returns NumericalIssue here; the loop above always stops first.
        Err(NumericalBreakdown)
    }

    /// Eigen::internal::bicgstab. When rho vanishes, r0 is reset to the
    /// residual while p, v, alpha and w are kept, and the counter restarts
    /// once. A zero right-hand side keeps the iteration count at its maximum
    /// and the error at the tolerance, as in Eigen.
    fn bicgstab(&mut self, x: &mut [f64]) -> Result<(usize, f64), LinearError> {
        let n = x.len();
        let mut r = vec![0.; n];
        self.residual(x, &mut r)?;
        let mut r0 = r.clone();
        let mut r0_sqnorm = dot(&r0, &r0);
        let rhs_sqnorm = dot(self.rhs, self.rhs);
        if rhs_sqnorm == 0. {
            x.fill(0.);
            return Ok((self.max_iterations, self.tolerance));
        }
        let (mut rho, mut alpha, mut w) = (1_f64, 1_f64, 1_f64);
        let mut v = vec![0.; n];
        let mut p = vec![0.; n];
        let mut y = vec![0.; n];
        let mut z = vec![0.; n];
        let mut s = vec![0.; n];
        let mut t = vec![0.; n];
        let tol2 = self.tolerance * self.tolerance * rhs_sqnorm;
        let eps2 = f64::EPSILON * f64::EPSILON;
        let mut i = 0;
        let mut restarts = 0;
        while dot(&r, &r) > tol2 && i < self.max_iterations {
            let rho_old = rho;
            rho = dot(&r0, &r);
            if rho.abs() < eps2 * r0_sqnorm {
                self.residual(x, &mut r)?;
                r0.copy_from_slice(&r);
                r0_sqnorm = dot(&r, &r);
                rho = r0_sqnorm;
                if restarts == 0 {
                    i = 0;
                }
                restarts += 1;
            }
            let beta = (rho / rho_old) * (alpha / w);
            for ((p, r), v) in p.iter_mut().zip(&r).zip(&v) {
                *p = r + beta * (*p - w * v);
            }
            self.precondition(&p, &mut y);
            (self.apply)(&y, &mut v)?;
            alpha = rho / dot(&r0, &v);
            for ((s, r), v) in s.iter_mut().zip(&r).zip(&v) {
                *s = r - alpha * v;
            }
            self.precondition(&s, &mut z);
            (self.apply)(&z, &mut t)?;
            let tmp = dot(&t, &t);
            w = if tmp > 0. { dot(&t, &s) / tmp } else { 0. };
            for ((x, y), z) in x.iter_mut().zip(&y).zip(&z) {
                *x += alpha * y + w * z;
            }
            for ((r, s), t) in r.iter_mut().zip(&s).zip(&t) {
                *r = s - w * t;
            }
            // A breakdown makes r non-finite, which ends the loop as in C++.
            i += 1;
        }
        Ok((i, (dot(&r, &r) / rhs_sqnorm).sqrt()))
    }

    /// Eigen::internal::minres. On convergence the count excludes the last
    /// iteration, as Eigen breaks before its increment.
    fn minres(&mut self, x: &mut [f64]) -> Result<(usize, f64), LinearError> {
        let n = x.len();
        let rhs_norm2 = dot(self.rhs, self.rhs);
        if rhs_norm2 == 0. {
            x.fill(0.);
            return Ok((0, 0.));
        }
        let threshold2 = self.tolerance * self.tolerance * rhs_norm2;
        let mut v_old = vec![0.; n];
        let mut v = vec![0.; n];
        let mut v_new = vec![0.; n];
        self.residual(x, &mut v_new)?;
        let mut residual_norm2 = dot(&v_new, &v_new);
        let mut w = vec![0.; n];
        let mut w_new = vec![0.; n];
        self.precondition(&v_new, &mut w_new);
        let mut beta_new = dot(&v_new, &w_new).sqrt();
        let beta_one = beta_new;
        let (mut c, mut c_old, mut s, mut s_old) = (1_f64, 1_f64, 0_f64, 0_f64);
        let mut p_oold;
        let mut p_old = vec![0.; n];
        let mut p = vec![0.; n];
        let mut eta = 1_f64;
        let mut aw = vec![0.; n];
        let mut iters = 0;
        while iters < self.max_iterations {
            let beta = beta_new;
            v_old.copy_from_slice(&v);
            for (a, b) in v_new.iter_mut().zip(w_new.iter_mut()) {
                *a /= beta_new;
                *b /= beta_new;
            }
            v.copy_from_slice(&v_new);
            w.copy_from_slice(&w_new);
            (self.apply)(&w, &mut aw)?;
            for ((vn, a), vo) in v_new.iter_mut().zip(&aw).zip(&v_old) {
                *vn = a - beta * vo;
            }
            let alpha = dot(&v_new, &w);
            for (vn, v) in v_new.iter_mut().zip(&v) {
                *vn -= alpha * v;
            }
            self.precondition(&v_new, &mut w_new);
            beta_new = dot(&v_new, &w_new).sqrt();
            let r2 = s * alpha + c * c_old * beta;
            let r3 = s_old * beta;
            let r1_hat = c * alpha - c_old * s * beta;
            let r1 = (r1_hat * r1_hat + beta_new * beta_new).sqrt();
            c_old = c;
            s_old = s;
            c = r1_hat / r1;
            s = beta_new / r1;
            p_oold = std::mem::replace(&mut p_old, p.clone());
            for ((p, w), (po, poo)) in p.iter_mut().zip(&w).zip(p_old.iter().zip(&p_oold)) {
                *p = (w - r2 * po - r3 * poo) / r1;
            }
            let step = beta_one * c * eta;
            for (x, p) in x.iter_mut().zip(&p) {
                *x += step * p;
            }
            residual_norm2 *= s * s;
            if residual_norm2 < threshold2 {
                break;
            }
            eta *= -s;
            iters += 1;
            if !residual_norm2.is_finite() {
                // A negative preconditioner gives NaN from here on in C++ too.
                iters = self.max_iterations;
            }
        }
        Ok((iters, (residual_norm2 / rhs_norm2).sqrt()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn householder_and_givens_follow_eigen_signs() {
        let mut e = [0.; 2];
        let (tau, beta) = make_householder(dot, &[3., 4., 0.], &mut e);
        assert_eq!(beta, -5.);
        assert!((tau - 1.6).abs() < 1e-15 && (e[0] - 0.5).abs() < 1e-15);
        let mut v = [3., 4., 0.];
        apply_householder(dot, &mut v, &e, tau);
        assert!((v[0] + 5.).abs() < 1e-14 && v[1].abs() < 1e-14);
        assert_eq!(make_givens(-2., 0.), (-1., 0.));
        assert_eq!(make_givens(0., -2.), (0., 1.));
        let (c, s) = make_givens(3., 4.);
        let mut v = [3., 4.];
        rotate(&mut v, 0, (c, s));
        assert!(v[1].abs() < 1e-15 && (v[0].abs() - 5.).abs() < 1e-14);
    }

    #[test]
    fn eigen_sign_conventions_at_zero_and_negative_pivots() {
        // makeHouseholder: c0 = 0 counts as nonnegative, so beta = -|v|.
        let mut e = [0.; 2];
        assert_eq!(make_householder(dot, &[0., 3., 4.], &mut e), (1., -5.));
        assert_eq!(e, [0.6, 0.8]);
        // makeGivens with p < 0 and |p| > |q|: u = -sqrt(1 + t^2), so c < 0.
        let (c, s) = make_givens(-4., 3.);
        assert!(
            (c + 0.8).abs() < 1e-15 && (s + 0.6).abs() < 1e-15,
            "{c} {s}"
        );
    }

    #[test]
    fn bicgstab_zero_t_and_warm_gmres_residual() {
        // A = [[1, 1], [0, 0]], b = (1, 1): t = A s vanishes in the first
        // step, so Eigen sets w = 0 and x = alpha y = (1, 1).
        let mut singular = |x: &[f64], y: &mut [f64]| -> Result<(), LinearError> {
            y.copy_from_slice(&[x[0] + x[1], 0.]);
            Ok(())
        };
        let bicgstab = IterativeLsOptions {
            method: IterativeLsMethod::Bicgstab,
            max_iterations: Some(1),
            ..Default::default()
        };
        let (x, r) = bicgstab
            .solve_operator(&mut singular, &[1., 1.], &[1., 1.], None)
            .unwrap();
        assert_eq!((x, r.iterations, r.converged), (vec![1., 1.], 1, false));
        // Warm GMRES: the residual is |D (b - A x)| / |D (b - A g)|.
        let a = [[4., 1., 0.], [-1., 3., 1.], [0., 2., 5.]];
        let mut apply = |x: &[f64], y: &mut [f64]| -> Result<(), LinearError> {
            for (y, row) in y.iter_mut().zip(&a) {
                *y = dot(row, x);
            }
            Ok(())
        };
        let (b, d, g) = ([6., 8., 19.], [0.25, 1. / 3., 0.2], [2., -1., 0.5]);
        let one = IterativeLsOptions {
            max_iterations: Some(1),
            ..Default::default()
        };
        let (x, r) = one.solve_operator(&mut apply, &b, &d, Some(&g)).unwrap();
        let measure = |x: &[f64]| -> f64 {
            let r: Vec<_> = (0..3).map(|i| d[i] * (b[i] - dot(&a[i], x))).collect();
            norm(&r)
        };
        let expected = measure(&x) / measure(&g);
        assert!(
            (r.residual - expected).abs() <= 1e-15 * expected,
            "{r:?} {expected}"
        );
        assert!((r.error - expected).abs() <= 1e-12, "{r:?} {expected}");
    }

    #[test]
    fn restart_beyond_the_dimension_changes_nothing() {
        // A nonsymmetric 3 × 3 operator: GMRES stops at k == 3 in each case.
        let a = [[4., 1., 0.], [-1., 3., 1.], [0., 2., 5.]];
        let mut apply = |x: &[f64], y: &mut [f64]| -> Result<(), LinearError> {
            for (y, row) in y.iter_mut().zip(&a) {
                *y = dot(row, x);
            }
            Ok(())
        };
        let b = [6., 8., 19.];
        let d = [0.25, 1. / 3., 0.2];
        let solve = |restart| IterativeLsOptions {
            restart,
            ..Default::default()
        };
        let three = solve(3).solve_operator(&mut apply, &b, &d, None).unwrap();
        // The basis check admits 3 × (restart + 1) <= 4 Mi; the workspace
        // follows the dimension, not the restart length.
        let long = solve(ITERATIVE_LS_MAX_BASIS / 3 - 1);
        assert_eq!(
            long.solve_operator(&mut apply, &b, &d, None).unwrap(),
            three
        );
    }

    #[test]
    fn options_reject_without_solving() {
        let mut apply = |x: &[f64], y: &mut [f64]| -> Result<(), LinearError> {
            y.copy_from_slice(x);
            Ok(())
        };
        let ok = IterativeLsOptions::default();
        for bad in [
            IterativeLsOptions {
                max_iterations: Some(0),
                ..ok
            },
            IterativeLsOptions {
                max_iterations: Some(ITERATIVE_LS_MAX_ITERATIONS + 1),
                ..ok
            },
            IterativeLsOptions {
                tolerance: Some(-1.),
                ..ok
            },
            IterativeLsOptions { restart: 0, ..ok },
        ] {
            assert_eq!(
                bad.solve_operator(&mut apply, &[1.], &[1.], None),
                Err(InvalidInput)
            );
        }
        assert_eq!(
            ok.solve_operator(&mut apply, &[1., f64::NAN], &[1., 1.], None),
            Err(InvalidInput)
        );
        let (x, r) = ok.solve_operator(&mut apply, &[2.], &[1.], None).unwrap();
        assert_eq!((x, r.iterations, r.converged), (vec![2.], 1, true));
        // The basis limit applies to GMRES only: n (restart + 1) <= 4 Mi.
        let n = ITERATIVE_LS_MAX_BASIS / 31 + 1;
        let (b, d) = (vec![1.; n], vec![1.; n]);
        assert_eq!(
            ok.solve_operator(&mut apply, &b, &d, None),
            Err(InvalidInput)
        );
        let short = IterativeLsOptions { restart: 30, ..ok };
        let largest = ITERATIVE_LS_MAX_BASIS / 31;
        assert!(short
            .solve_operator(&mut apply, &b[..largest], &d[..largest], None)
            .is_ok());
        for method in [IterativeLsMethod::Bicgstab, IterativeLsMethod::Minres] {
            let (x, r) = IterativeLsOptions { method, ..ok }
                .solve_operator(&mut apply, &b, &d, None)
                .unwrap();
            assert!(r.converged && x.iter().all(|&v| (v - 1.).abs() < 1e-12));
        }
    }
}
