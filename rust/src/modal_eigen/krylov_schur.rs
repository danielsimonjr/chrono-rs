//! Krylov-Schur eigenvalue iteration (Chrono `ChKrylovSchurEig`, after Stewart, 2001)
//! and the shift-and-invert operators of modal problems with constraints.
use super::{
    complex::{dotc, norm, C64},
    dense::{complex_schur, move_eigenvalue_up, orthonormalize, CMat},
    uniform_signed, ModalError, SparseMatrix,
};
use crate::distribution::Random;
use crate::linear::ComplexLu;

/// Product `y = A x` with an operator whose largest eigenvalues the iteration finds.
pub trait Operator {
    fn apply(&mut self, x: &[C64]) -> Result<Vec<C64>, ModalError>;
}

/// Linear system `[Σ cᵢ Aᵢ, sCqᵀ; sCq, -1e-14 s] [u; μ/s] = [f; 0]` with complex
/// coefficients `cᵢ`, factorized once (`ChKrylovSchurEig::ConstrainedSystem`).
/// The constraint factor `s` is the mean magnitude of the diagonal.
pub struct ConstrainedSystem {
    n: usize,
    scale: f64,
    lu: ComplexLu,
}

impl ConstrainedSystem {
    pub fn new(terms: &[(C64, &SparseMatrix)], cq: &SparseMatrix) -> Result<Self, ModalError> {
        let n = cq.cols();
        let m = cq.rows();
        let mut entries: Vec<(usize, usize, f64, f64)> = Vec::new();
        let mut diagonal = vec![C64::ZERO; n];
        for (coefficient, matrix) in terms {
            for (i, j, v) in matrix.entries() {
                let value = *coefficient * C64::real(v);
                entries.push((i, j, value.re, value.im));
                if i == j {
                    diagonal[i] += value;
                }
            }
        }
        let size = if n > 0 {
            diagonal.iter().map(|z| z.abs()).sum::<f64>() / n as f64
        } else {
            0.
        };
        let scale = if size > 0. { size } else { 1. };
        for (i, j, v) in cq.entries() {
            entries.push((n + i, j, scale * v, 0.));
            entries.push((j, n + i, scale * v, 0.));
        }
        for i in 0..m {
            entries.push((n + i, n + i, -1e-14 * scale, 0.));
        }
        let lu = ComplexLu::from_triplets(n + m, entries).map_err(|_| ModalError::Factorization)?;
        Ok(Self { n, scale, lu })
    }

    /// Solution `[u; μ/s]` for the right-hand side `[f; 0]`.
    pub fn solve(&self, f: &[C64]) -> Result<Vec<C64>, ModalError> {
        let size = self.lu.size();
        if f.len() != self.n {
            return Err(ModalError::InvalidInput);
        }
        let mut re = vec![0.; size];
        let mut im = vec![0.; size];
        for (i, z) in f.iter().enumerate() {
            re[i] = z.re;
            im[i] = z.im;
        }
        let (xr, xi) = self
            .lu
            .solve(&re, &im)
            .map_err(|_| ModalError::Factorization)?;
        Ok(xr
            .into_iter()
            .zip(xi)
            .map(|(a, b)| C64::new(a, b))
            .collect())
    }

    /// Positions of a solution.
    pub fn positions(&self, x: &[C64]) -> Vec<C64> {
        x[..self.n].to_vec()
    }

    /// Lagrange multipliers of a solution.
    pub fn multipliers(&self, x: &[C64]) -> Vec<C64> {
        x[self.n..].iter().map(|z| z.scale(self.scale)).collect()
    }
}

fn add_scaled(a: &SparseMatrix, x: &[C64], factor: C64) -> Vec<C64> {
    a.multiply_complex(x)
        .into_iter()
        .map(|z| z * factor)
        .collect()
}

/// `x -> -(K + σ M)⁻¹ M x` on the positions of a system with constraints, whose
/// eigenvalues are `1 / (λ - σ)` for the modes `(K + λ M) u + Cqᵀ μ = 0`
/// (`ConstrainedShiftInvertOperator`).
pub struct ConstrainedShiftInvertOperator {
    mass: SparseMatrix,
    sigma: C64,
    system: ConstrainedSystem,
}

impl ConstrainedShiftInvertOperator {
    pub fn new(
        mass: &SparseMatrix,
        stiffness: &SparseMatrix,
        cq: &SparseMatrix,
        sigma: C64,
    ) -> Result<Self, ModalError> {
        let system = ConstrainedSystem::new(&[(sigma, mass), (C64::ONE, stiffness)], cq)?;
        Ok(Self {
            mass: mass.clone(),
            sigma,
            system,
        })
    }

    /// Multipliers of the mode `(lambda, u)`.
    pub fn multipliers(&self, lambda: C64, u: &[C64]) -> Result<Vec<C64>, ModalError> {
        let f = add_scaled(&self.mass, u, self.sigma - lambda);
        let x = self.system.solve(&f)?;
        Ok(self.system.multipliers(&x))
    }
}

impl Operator for ConstrainedShiftInvertOperator {
    fn apply(&mut self, x: &[C64]) -> Result<Vec<C64>, ModalError> {
        let f = add_scaled(&self.mass, x, C64::real(-1.));
        let y = self.system.solve(&f)?;
        Ok(self.system.positions(&y))
    }
}

/// Operator of the quadratic problem `(λ² M + λ R + K) u + Cqᵀ μ = 0` on the states
/// `[u; λ u / g]` (`QuadraticShiftInvertOperator`).
pub struct QuadraticShiftInvertOperator {
    mass: SparseMatrix,
    damping: SparseMatrix,
    sigma: C64,
    g: f64,
    system: ConstrainedSystem,
}

impl QuadraticShiftInvertOperator {
    pub fn new(
        mass: &SparseMatrix,
        damping: &SparseMatrix,
        stiffness: &SparseMatrix,
        cq: &SparseMatrix,
        sigma: C64,
        g: f64,
    ) -> Result<Self, ModalError> {
        let system = ConstrainedSystem::new(
            &[
                (sigma * sigma, mass),
                (sigma, damping),
                (C64::ONE, stiffness),
            ],
            cq,
        )?;
        Ok(Self {
            mass: mass.clone(),
            damping: damping.clone(),
            sigma,
            g,
            system,
        })
    }

    /// Multipliers of the mode `(lambda, u)`.
    pub fn multipliers(&self, lambda: C64, u: &[C64]) -> Result<Vec<C64>, ModalError> {
        let a = add_scaled(&self.mass, u, self.sigma * self.sigma - lambda * lambda);
        let b = add_scaled(&self.damping, u, self.sigma - lambda);
        let f: Vec<C64> = a.into_iter().zip(b).map(|(x, y)| x + y).collect();
        let x = self.system.solve(&f)?;
        Ok(self.system.multipliers(&x))
    }
}

impl Operator for QuadraticShiftInvertOperator {
    fn apply(&mut self, x: &[C64]) -> Result<Vec<C64>, ModalError> {
        let n = self.mass.rows();
        if x.len() != 2 * n {
            return Err(ModalError::InvalidInput);
        }
        let (a, b) = x.split_at(n);
        let inner: Vec<C64> = a
            .iter()
            .zip(b)
            .map(|(a, b)| b.scale(self.g) + self.sigma * *a)
            .collect();
        let ma = self.mass.multiply_complex(&inner);
        let ra = self.damping.multiply_complex(a);
        let f: Vec<C64> = ma.into_iter().zip(ra).map(|(m, r)| -(m + r)).collect();
        let sol = self.system.solve(&f)?;
        let u = self.system.positions(&sol);
        let mut y = u.clone();
        y.extend(
            a.iter()
                .zip(&u)
                .map(|(a, u)| (*a + self.sigma * *u) / self.g),
        );
        Ok(y)
    }
}

// Vectors and eigenvalues below this fraction of the norm of the operator are roundoff.
const ROUNDOFF: f64 = 1e-14;
// Number of iterations without a further converged eigenvalue after which a search ends.
const MAX_STALLED_ITERATIONS: usize = 40;

type Column = Vec<C64>;

/// Krylov-Schur decomposition `A Q_k = Q_k S_k + q_{k+1} bᴴ` with a triangular `S_k`.
/// Converged Ritz pairs are locked and come first. `h` holds `S_k` over the row `bᴴ`.
struct Decomposition<'a> {
    op: &'a mut dyn Operator,
    size: usize,
    tolerance: f64,
    q: Vec<Column>,
    h: Vec<Column>,
    order: usize,
    num_locked: usize,
    norm: f64,
    invariant: bool,
}

impl<'a> Decomposition<'a> {
    fn new(op: &'a mut dyn Operator, size: usize, max_order: usize, tolerance: f64) -> Self {
        let mut d = Self {
            op,
            size,
            tolerance,
            q: Vec::new(),
            h: Vec::new(),
            order: 0,
            num_locked: 0,
            norm: 0.,
            invariant: true,
        };
        d.reserve(max_order);
        d
    }

    fn reserve(&mut self, order: usize) {
        if self.h.len() < order {
            self.q.resize(order + 1, vec![C64::ZERO; self.size]);
            self.h.resize(order, Vec::new());
            for column in &mut self.h {
                column.resize(order + 1, C64::ZERO);
            }
        }
    }

    fn hget(&self, i: usize, j: usize) -> C64 {
        self.h[j][i]
    }

    fn apply(&mut self, x: &[C64]) -> Result<Column, ModalError> {
        let y = self.op.apply(x)?;
        let magnitude = norm(&y);
        if !magnitude.is_finite() {
            return Err(ModalError::NoConvergence);
        }
        self.norm = self.norm.max(magnitude);
        Ok(y)
    }

    /// Lock an invariant subspace spanned by the columns of `s` before anything else.
    fn lock_subspace(&mut self, s: &[Column]) -> Result<(), ModalError> {
        let k = s.len();
        let mut q = orthonormalize(s);
        let mut smallest_error = f64::INFINITY;
        for _ in 0..4 {
            let aq: Vec<Column> = q.iter().map(|c| self.apply(c)).collect::<Result<_, _>>()?;
            let mut hk = CMat::zeros(k, k);
            let mut error = 0.;
            for (j, aj) in aq.iter().enumerate() {
                let mut residual = aj.clone();
                for (i, qi) in q.iter().enumerate() {
                    let c = dotc(qi, aj);
                    hk.set(i, j, c);
                    for (r, x) in residual.iter_mut().zip(qi) {
                        *r -= c * *x;
                    }
                }
                error += residual.iter().map(|z| z.norm_sqr()).sum::<f64>();
            }
            let error = error.sqrt();
            if error >= smallest_error || error.is_nan() {
                break;
            }
            smallest_error = error;
            let (u, t) = complex_schur(&hk)?;
            for j in 0..k {
                let mut col = vec![C64::ZERO; self.size];
                for (i, qi) in q.iter().enumerate() {
                    let c = u.get(i, j);
                    for (target, x) in col.iter_mut().zip(qi) {
                        *target += c * *x;
                    }
                }
                self.q[j] = col;
                for (i, value) in self.h[j].iter_mut().enumerate().take(j + 1) {
                    *value = t.get(i, j);
                }
            }
            let smallest_diagonal = (0..k)
                .map(|i| self.hget(i, i).abs())
                .fold(f64::INFINITY, f64::min);
            if error <= 0.01 * self.tolerance * smallest_diagonal {
                break;
            }
            q = orthonormalize(&aq);
        }
        self.num_locked = k;
        self.order = k;
        Ok(())
    }

    // Orthogonalize v against the first k basis vectors, two passes; return the components.
    fn orthogonalize(&self, v: &mut [C64], k: usize) -> Column {
        let mut total = vec![C64::ZERO; k];
        for _ in 0..2 {
            for (j, t) in total.iter_mut().enumerate() {
                let c = dotc(&self.q[j], v);
                *t += c;
                for (x, qx) in v.iter_mut().zip(&self.q[j]) {
                    *x -= c * *qx;
                }
            }
        }
        total
    }

    /// Start a new Krylov subspace orthogonal to the locked vectors. False if only roundoff remains.
    fn start(&mut self, v0: &[C64]) -> Result<bool, ModalError> {
        let mut v = v0.to_vec();
        self.order = self.num_locked;
        self.orthogonalize(&mut v, self.num_locked);
        let mut nrm = norm(&v);
        for _ in 0..2 {
            if !(nrm > 0.) {
                return Ok(false);
            }
            let scaled: Vec<C64> = v.iter().map(|z| *z / nrm).collect();
            v = self.apply(&scaled)?;
            self.orthogonalize(&mut v, self.num_locked);
            nrm = norm(&v);
            if !(nrm > ROUNDOFF * self.norm) {
                return Ok(false);
            }
        }
        self.q[self.num_locked] = v.iter().map(|z| *z / nrm).collect();
        for column in &mut self.h {
            column[self.num_locked] = C64::ZERO;
        }
        self.invariant = false;
        Ok(true)
    }

    fn expand(&mut self, order: usize) -> Result<(), ModalError> {
        for k in self.order..order {
            let qk = self.q[k].clone();
            let mut v = self.apply(&qk)?;
            self.h[k].fill(C64::ZERO);
            let coefficients = self.orthogonalize(&mut v, k + 1);
            self.h[k][..=k].copy_from_slice(&coefficients);
            let nrm = norm(&v);
            self.order = k + 1;
            for column in &mut self.h {
                column[k + 1] = C64::ZERO;
            }
            if !(nrm > ROUNDOFF * self.norm) || k + 1 == self.size {
                self.invariant = true;
                self.q[k + 1] = vec![C64::ZERO; self.size];
                return Ok(());
            }
            self.h[k][k + 1] = C64::real(nrm);
            self.q[k + 1] = v.iter().map(|z| *z / nrm).collect();
        }
        Ok(())
    }

    /// One iteration towards `num_eigs` locked eigenvalues.
    fn iterate(
        &mut self,
        num_eigs: usize,
        num_extra: usize,
        subspace_size: usize,
    ) -> Result<(), ModalError> {
        self.reserve(subspace_size);
        self.expand(subspace_size)?;
        let p = self.num_locked;
        let na = self.order - p;
        let mut active = CMat::zeros(na, na);
        for i in 0..na {
            for j in 0..na {
                active.set(i, j, self.hget(p + i, p + j));
            }
        }
        let (mut u, mut t) = complex_schur(&active)?;
        for i in 1..na {
            for j in 0..i {
                t.set(i, j, C64::ZERO);
            }
        }
        let num_kept = if self.invariant {
            na
        } else {
            na.min((num_eigs + num_extra).saturating_sub(p))
        };
        for j in 0..num_kept {
            let mut largest = j;
            for k in j + 1..na {
                if t.get(k, k).abs() > t.get(largest, largest).abs() {
                    largest = k;
                }
            }
            move_eigenvalue_up(&mut u, &mut t, largest, j);
        }
        for i in 0..na {
            for j in 0..na {
                self.h[p + j][p + i] = t.get(i, j);
            }
        }
        // Coupling block of the locked part times U, and the active basis times U.
        for i in 0..p {
            let row: Vec<C64> = (0..na).map(|j| self.h[p + j][i]).collect();
            for j in 0..na {
                self.h[p + j][i] = (0..na).fold(C64::ZERO, |s, l| s + row[l] * u.get(l, j));
            }
        }
        let old: Vec<Column> = self.q[p..p + na].to_vec();
        for j in 0..na {
            let mut col = vec![C64::ZERO; self.size];
            for (l, ql) in old.iter().enumerate() {
                let c = u.get(l, j);
                for (target, x) in col.iter_mut().zip(ql) {
                    *target += c * *x;
                }
            }
            self.q[p + j] = col;
        }
        let spike = self.hget(self.order, self.order - 1);
        let b: Vec<C64> = (0..na).map(|j| spike * u.get(na - 1, j)).collect();
        let k = p + num_kept;
        self.q[k] = self.q[self.order].clone();
        for column in &mut self.h {
            column[k] = C64::ZERO;
        }
        for (j, value) in b.iter().take(num_kept).enumerate() {
            self.h[p + j][k] = *value;
        }
        self.order = k;
        let epsilon = 2e-16;
        let mut frobenius = 0.;
        for j in 0..k {
            for i in 0..=k {
                frobenius += self.hget(i, j).norm_sqr();
            }
        }
        let smallest = epsilon * frobenius.sqrt();
        if self.invariant {
            self.num_locked = k;
        }
        while self.num_locked < num_eigs.min(k)
            && self.hget(k, self.num_locked).abs()
                <= smallest.max(self.tolerance * self.hget(self.num_locked, self.num_locked).abs())
        {
            self.num_locked += 1;
        }
        Ok(())
    }

    fn unconverged_magnitude(&self) -> f64 {
        if self.order == self.num_locked {
            return f64::INFINITY;
        }
        self.hget(self.num_locked, self.num_locked).abs()
            + self.hget(self.order, self.num_locked).abs()
    }

    fn eigenvalue(&self, i: usize) -> C64 {
        self.hget(i, i)
    }

    /// Eigenvector of the i-th locked eigenvalue by back substitution in the triangular
    /// Rayleigh quotient. A copy of a repeated eigenvalue is decoupled from the others.
    fn eigenvector(&self, i: usize) -> Column {
        let lambda = self.hget(i, i);
        let copy_tol = 10. * self.tolerance * lambda.abs();
        let mut y = vec![C64::ZERO; i + 1];
        y[i] = C64::ONE;
        for j in (0..i).rev() {
            let coupling = (j + 1..=i).fold(C64::ZERO, |s, t| s + self.hget(j, t) * y[t]);
            let mut difference = self.hget(j, j) - lambda;
            if difference.abs() <= copy_tol && coupling.abs() <= copy_tol {
                continue;
            }
            if difference.abs() < ROUNDOFF * self.norm {
                difference = C64::real(ROUNDOFF * self.norm);
            }
            y[j] = -coupling / difference;
            if y[j].abs() > 1e100 {
                let scale = y[j].abs();
                for z in &mut y {
                    *z = *z / scale;
                }
            }
        }
        let mut v = vec![C64::ZERO; self.size];
        for (j, yj) in y.iter().enumerate() {
            for (target, x) in v.iter_mut().zip(&self.q[j]) {
                *target += *yj * *x;
            }
        }
        let nrm = norm(&v);
        v.into_iter().map(|z| z / nrm).collect()
    }
}

/// Result of a Krylov-Schur search: eigenvalues of the operator by decreasing magnitude.
#[derive(Clone, Debug)]
pub struct KrylovSchurResult {
    /// False if the iteration did not converge.
    pub converged: bool,
    pub eigenvalues: Vec<C64>,
    pub eigenvectors: Vec<Vec<C64>>,
}

/// Iteration settings and statistics (`ChKrylovSchurEig`).
#[derive(Clone, Debug)]
pub struct KrylovSchur {
    pub max_iterations: usize,
    pub tolerance: f64,
    /// Orthonormal invariant subspace of the operator that the iteration leaves out.
    pub invariant_subspace: Vec<Vec<C64>>,
    num_iterations: usize,
    num_missed: usize,
    complete_magnitude: f64,
}

impl Default for KrylovSchur {
    fn default() -> Self {
        Self {
            max_iterations: 500,
            tolerance: 1e-6,
            invariant_subspace: Vec::new(),
            num_iterations: 0,
            num_missed: 0,
            complete_magnitude: f64::INFINITY,
        }
    }
}

#[derive(PartialEq, Eq, Clone, Copy)]
enum SearchResult {
    Converged,
    NotConverged,
    NoMore,
}

pub(super) fn random_vector(generator: &mut Random, size: usize) -> Column {
    (0..size)
        .map(|_| {
            let re = uniform_signed(generator);
            let im = uniform_signed(generator);
            C64::new(re, im)
        })
        .collect()
}

impl KrylovSchur {
    /// Iterations (restarts) used by the last call.
    pub fn num_iterations(&self) -> usize {
        self.num_iterations
    }

    /// Eigenvalues that the first search missed in the last call: copies of repeated ones.
    pub fn num_missed(&self) -> usize {
        self.num_missed
    }

    /// Magnitude above which the last call found all eigenvalues.
    pub fn complete_magnitude(&self) -> f64 {
        self.complete_magnitude
    }

    /// Find the `num_eigs` eigenvalues of largest magnitude.
    pub fn solve(
        &mut self,
        op: &mut dyn Operator,
        v0: &[C64],
        num_eigs: usize,
        subspace_size: usize,
    ) -> Result<KrylovSchurResult, ModalError> {
        let wanted = move |found: &[C64]| {
            if found.len() < num_eigs {
                0.
            } else {
                found[num_eigs - 1].abs()
            }
        };
        let mut result = self.solve_wanted(op, v0, num_eigs, subspace_size, &wanted)?;
        if result.eigenvalues.len() > num_eigs {
            result.eigenvalues.truncate(num_eigs);
            result.eigenvectors.truncate(num_eigs);
        }
        result.converged = result.converged && result.eigenvalues.len() == num_eigs;
        Ok(result)
    }

    /// Find the eigenvalues of largest magnitude down to the magnitude returned by `wanted`
    /// for the eigenvalues found so far.
    pub fn solve_wanted(
        &mut self,
        op: &mut dyn Operator,
        v0: &[C64],
        num_eigs: usize,
        subspace_size: usize,
        wanted: &dyn Fn(&[C64]) -> f64,
    ) -> Result<KrylovSchurResult, ModalError> {
        let size = v0.len();
        let num_left_out = self.invariant_subspace.len();
        if num_left_out > size {
            return Err(ModalError::InvalidInput);
        }
        let num_free = size - num_left_out;
        if num_eigs < 1
            || num_eigs > subspace_size
            || subspace_size > num_free
            || (num_eigs == subspace_size && subspace_size < num_free)
        {
            return Err(ModalError::InvalidInput);
        }
        let mut generator = Random::new(5489);
        let mut d = Decomposition::new(op, size, num_left_out + subspace_size, self.tolerance);
        if num_left_out > 0 {
            d.lock_subspace(&self.invariant_subspace)?;
        }
        self.num_iterations = 0;
        self.num_missed = 0;
        let max_iterations = self.max_iterations;
        let mut iterations = 0usize;
        let mut search =
            |d: &mut Decomposition, generator: &mut Random, num_locked: usize, max_order: usize| {
                let num_extra = (3 * (max_order - num_locked)) / 10;
                let mut num_stalled = 0;
                while d.num_locked < num_locked {
                    if iterations >= max_iterations || num_stalled >= MAX_STALLED_ITERATIONS {
                        return Ok(SearchResult::NotConverged);
                    }
                    if d.invariant && !d.start(&random_vector(generator, size))? {
                        return Ok(SearchResult::NoMore);
                    }
                    let before = d.num_locked;
                    d.iterate(num_locked, num_extra, max_order)?;
                    iterations += 1;
                    num_stalled = if d.num_locked > before {
                        0
                    } else {
                        num_stalled + 1
                    };
                }
                Ok::<SearchResult, ModalError>(SearchResult::Converged)
            };
        let update_found = |d: &Decomposition| {
            let mut order: Vec<usize> = (num_left_out..d.num_locked).collect();
            order.sort_by(|&a, &b| d.eigenvalue(b).abs().total_cmp(&d.eigenvalue(a).abs()));
            let found: Vec<C64> = order.iter().map(|&i| d.eigenvalue(i)).collect();
            (order, found)
        };
        let mut result = SearchResult::NoMore;
        if d.start(v0)? {
            result = search(
                &mut d,
                &mut generator,
                num_left_out + num_eigs,
                num_left_out + subspace_size,
            )?;
        }
        let (mut order, mut found) = update_found(&d);
        while result == SearchResult::Converged
            && found.last().is_some_and(|l| l.abs() > wanted(&found))
        {
            let num_locked = d.num_locked;
            if num_locked == size {
                break;
            }
            let max_order = (num_locked + (num_eigs / 2).max(30))
                .max(d.order + 10)
                .min(size);
            result = search(
                &mut d,
                &mut generator,
                (num_locked + (num_eigs / 4).max(4)).min(max_order),
                max_order,
            )?;
            (order, found) = update_found(&d);
        }
        let unconverged = if result == SearchResult::NotConverged {
            d.unconverged_magnitude()
        } else {
            0.
        };
        // Look for eigenvalues that were missed, copies of repeated ones.
        self.complete_magnitude = 0.;
        let mut num_missed_total = 0;
        while result != SearchResult::NoMore {
            self.complete_magnitude = wanted(&found).max(unconverged);
            let num_locked = d.num_locked;
            if num_locked == size || !d.start(&random_vector(&mut generator, size))? {
                break;
            }
            let check = search(
                &mut d,
                &mut generator,
                num_locked + 1,
                (num_locked + 20).min(size),
            )?;
            if check == SearchResult::NotConverged {
                if d.order > num_locked
                    && d.unconverged_magnitude() > (1. + 1e-6) * self.complete_magnitude
                {
                    self.complete_magnitude = d.unconverged_magnitude();
                    result = SearchResult::NotConverged;
                }
                break;
            }
            let mut num_missed = 0;
            for i in num_locked..d.num_locked {
                if d.eigenvalue(i).abs() > (1. + 1e-6) * self.complete_magnitude {
                    num_missed += 1;
                }
            }
            (order, found) = update_found(&d);
            if num_missed == 0 {
                break;
            }
            num_missed_total += num_missed;
        }
        self.num_missed = num_missed_total;
        self.num_iterations = iterations;
        let eigenvectors = order.iter().map(|&i| d.eigenvector(i)).collect();
        Ok(KrylovSchurResult {
            converged: result != SearchResult::NotConverged,
            eigenvalues: found,
            eigenvectors,
        })
    }
}
