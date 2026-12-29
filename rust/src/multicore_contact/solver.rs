// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The iterations of Chrono::Multicore (ChSolverMulticore.cpp and the
//! ChSolverMulticoreAPGD, APGDREF, BB, SPGQP, Jacobi, GS, CG and MINRES
//! sources) on one rigid-contact Schur problem N = D^T M^-1 D + E, with the
//! product of `ChSchurProduct` and the projection of
//! `ChConstraintRigidRigid::Project`. Impulses use the packed multicore
//! layout of [`super`]: N normals, then N (u, v) pairs, then N torque triples.
//!
//! Dense sums follow the order of Eigen 3.4 with two-lane SSE2 packets
//! (`redux_impl` with linear vectorized traversal), and sparse sums follow
//! the storage order, so that every branch on a scalar takes the compiled
//! side. Bilateral rows follow the contact rows (`num_unilaterals` onward):
//! no projection acts on them, the sub-block products add their block last,
//! and [`SchurProblem::stabilize`] runs the MINRES stabilization of
//! `PerformStabilization` on `ChSchurProductBilateral`. The state that the
//! measures and the solver object keep between solves (step lengths,
//! `lambda_max` and the vector of the power iteration) is a
//! [`SolverMemory`]; `cache_step_length`, `use_power_iteration`,
//! `update_rhs` and `compute_N` act through [`SchurProblem::solve_with`].
//! The rows of a 3-DOF particle container follow the bilateral rows
//! ([`NodeRows`]); Jacobi and Gauss-Seidel refuse them.

use super::settings::{SolverMeasures, SolverSettings, SolverType};
use super::{cone, project_one, Contact, Mode};
use crate::utils_validation::{eigen_dot as dot, eigen_sum};

/// Largest number of contacts that [`SchurProblem::new`] accepts (the
/// contact limit of the sphere step).
pub const MAX_CONTACTS: usize = 65_536;
/// Largest number of velocity unknowns: six per body and three per
/// particle.
pub const MAX_DOF: usize = 6 * super::constraints::MAX_BODIES + 3 * super::particles::MAX_PARTICLES;
/// Largest number of rows of a 3-DOF container.
pub const MAX_NODE_ROWS: usize = 1 << 18;
/// Largest number of stored entries of each input matrix.
pub const MAX_ENTRIES: usize = 1 << 20;
/// Largest work of one Jacobi or Gauss-Seidel solve: the iteration count
/// times the multiply-adds of one pass over the rows of N (see
/// [`SchurProblem::row_work`]). About 4.3e9, a few seconds of native time.
pub const MAX_ROW_WORK: u64 = 1 << 32;
/// Largest iteration count of one solve.
pub const MAX_ITERATIONS: usize = 10_000;

// Row-major sparse matrix in Eigen storage order.
#[derive(Clone, Debug)]
pub(super) struct Csr {
    start: Vec<usize>,
    col: Vec<usize>,
    val: Vec<f64>,
}

impl Csr {
    // Entries sorted by row, then strictly by column, as Eigen stores them.
    fn new(rows: usize, cols: usize, entries: &[(usize, usize, f64)]) -> Option<Self> {
        if entries.len() > MAX_ENTRIES {
            return None;
        }
        let mut start = vec![0; rows + 1];
        let mut last = None;
        for &(r, c, v) in entries {
            if r >= rows || c >= cols || !v.is_finite() || last.is_some_and(|p| p >= (r, c)) {
                return None;
            }
            last = Some((r, c));
            start[r + 1] += 1;
        }
        for r in 0..rows {
            start[r + 1] += start[r];
        }
        Some(Self {
            start,
            col: entries.iter().map(|e| e.1).collect(),
            val: entries.iter().map(|e| e.2).collect(),
        })
    }

    // The rows of `rows`, each ascending by column, with every column below
    // `cols`: `None` for a value that is not finite or too many entries.
    pub(super) fn from_rows<'a>(
        cols: usize,
        rows: impl Iterator<Item = &'a [(usize, f64)]> + Clone,
    ) -> Option<Self> {
        let count = rows.clone().try_fold(0usize, |n, r| {
            let n = n.checked_add(r.len())?;
            let sorted = r.windows(2).all(|w| w[0].0 < w[1].0);
            let valid = r.iter().all(|e| e.0 < cols && e.1.is_finite());
            (n <= MAX_ENTRIES && sorted && valid).then_some(n)
        })?;
        let mut out = Self {
            start: vec![0],
            col: Vec::with_capacity(count),
            val: Vec::with_capacity(count),
        };
        for r in rows {
            out.col.extend(r.iter().map(|e| e.0));
            out.val.extend(r.iter().map(|e| e.1));
            out.start.push(out.col.len());
        }
        Some(out)
    }

    // The transposed matrix, `cols` rows; each row keeps ascending columns.
    fn transposed(&self, cols: usize) -> Self {
        let mut start = vec![0; cols + 1];
        for &c in &self.col {
            start[c + 1] += 1;
        }
        for c in 0..cols {
            start[c + 1] += start[c];
        }
        let mut next = start.clone();
        let mut col = vec![0; self.col.len()];
        let mut val = vec![0.; self.val.len()];
        for r in 0..self.start.len() - 1 {
            for (c, v) in self.row(r) {
                col[next[c]] = r;
                val[next[c]] = v;
                next[c] += 1;
            }
        }
        Self { start, col, val }
    }

    // `M^-1 D` for this `D^T` and the rows of `m_inv`: the conservative
    // sparse product of Eigen (each value sums its terms in the order of the
    // row of M^-1; `full`) or the scaled copy of D (a diagonal M^-1).
    // `None` for a value that is not finite or too many entries.
    pub(super) fn m_inv_d(&self, m_inv: &[Vec<(usize, f64)>], full: bool) -> Option<Self> {
        let d = self.transposed(m_inv.len());
        let total = self.start.len() - 1;
        let mut out = Self {
            start: vec![0],
            col: Vec::with_capacity(d.col.len()),
            val: Vec::with_capacity(d.col.len()),
        };
        let mut values = vec![0.; total];
        let mut mark = vec![usize::MAX; total];
        let mut cols = Vec::new();
        for (i, row) in m_inv.iter().enumerate() {
            cols.clear();
            for &(k, y) in row {
                for (j, x) in d.row(k) {
                    if !full || mark[j] != i {
                        mark[j] = i;
                        values[j] = x * y;
                        cols.push(j);
                    } else {
                        values[j] += x * y;
                    }
                }
            }
            cols.sort_unstable();
            if out.col.len() + cols.len() > MAX_ENTRIES
                || cols.iter().any(|&j| !values[j].is_finite())
            {
                return None;
            }
            out.col.extend_from_slice(&cols);
            out.val.extend(cols.iter().map(|&j| values[j]));
            out.start.push(out.col.len());
        }
        Some(out)
    }

    fn entries(&self) -> Vec<(usize, usize, f64)> {
        (0..self.start.len() - 1)
            .flat_map(|r| self.row(r).map(move |(c, v)| (r, c, v)))
            .collect()
    }

    fn row(&self, r: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        let span = self.start[r]..self.start[r + 1];
        self.col[span.clone()]
            .iter()
            .copied()
            .zip(self.val[span].iter().copied())
    }

    // Sequential sparse row times dense vector, starting from zero.
    fn dot_row(&self, r: usize, x: &[f64]) -> f64 {
        let mut sum = 0.;
        for (c, v) in self.row(r) {
            sum += v * x[c];
        }
        sum
    }
}

/// Sum of `f(0..n)` in the order of Eigen's vectorized reduction
/// ([`eigen_sum`]).
fn redux(n: usize, f: impl Fn(usize) -> f64) -> f64 {
    eigen_sum(&(0..n).map(f).collect::<Vec<_>>())
}

fn norm(a: &[f64]) -> f64 {
    dot(a, a).sqrt()
}

// std::min and std::max of C++, which return the first argument unless
// the second compares strictly smaller (larger).
fn cmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
fn cmax(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// The operator of one solve: the Schur product and the projection at a
/// fixed stage (`local_solver_mode`). APGD and its relatives use only this.
pub trait Operator {
    /// Number of unknowns.
    fn size(&self) -> usize;
    /// `out = N x` with the stage restriction of `ChSchurProduct`.
    fn product(&mut self, x: &[f64], out: &mut [f64]);
    /// Project onto the admissible set in place.
    fn project(&mut self, x: &mut [f64]);
    /// Whether the operator can run `kind` with `settings`: the stored N of
    /// `compute_N` and the `UpdateR` of APGD with `update_rhs` need the
    /// entries of the problem, which an operator alone does not give.
    fn supports(&self, kind: SolverType, settings: &SolverSettings) -> bool {
        !settings.compute_n && !(settings.update_rhs && kind == SolverType::Apgd)
    }
    /// `UpdateR` of APGD: the right-hand side `r` for the iterate `gamma`.
    /// False when the operator cannot update it.
    fn update_rhs(&mut self, _gamma: &[f64], _r: &mut [f64]) -> bool {
        false
    }
}

/// What `measures.solver` and the solver object keep between solves: the
/// step length that APGD (L), BB and SPGQP (α) leave at the end of every
/// solve in the slot of `solver_mode` (`normal_apgd_step_length`,
/// `sliding_apgd_step_length`, `spinning_apgd_step_length`), read back by
/// `cache_step_length`, and the largest eigenvalue estimate `lambda_max`
/// with the vector (`eigen_vec`) of `LargestEigenValue`. The slot is that
/// of `solver_mode` for every stage of a step, as compiled: the NORMAL and
/// SLIDING stages of a SLIDING step share `sliding_apgd_step_length`.
#[derive(Clone, Debug, PartialEq)]
pub struct SolverMemory {
    /// NORMAL, SLIDING and SPINNING slots, 1 at first.
    pub step_lengths: [f64; 3],
    /// 0 at first.
    pub lambda_max: f64,
    eigen_vector: Vec<f64>,
}

impl Default for SolverMemory {
    fn default() -> Self {
        Self {
            step_lengths: [1.; 3],
            lambda_max: 0.,
            eigen_vector: Vec::new(),
        }
    }
}

impl SolverMemory {
    /// Start the next power iteration from ones, as a new solver object
    /// does. (The flag that marks the vector as set is global in C++,
    /// ChSolverMulticore.cpp:52, so a second solver object reads an
    /// uninitialized vector; the documented start is used instead.)
    pub fn reset_power_vector(&mut self) {
        self.eigen_vector.clear();
    }

    /// The vector of the power iteration (empty before the first).
    pub fn power_vector(&self) -> &[f64] {
        &self.eigen_vector
    }
}

fn slot(mode: Mode) -> usize {
    match mode {
        Mode::Normal => 0,
        Mode::Sliding => 1,
        Mode::Spinning => 2,
    }
}

/// What `UpdateR` reads besides the problem: `R_full`, whose normal part is
/// `-b_n - D_n^T M_invk`, and `M_invk`. The sliding friction comes from the
/// contacts of the problem.
#[derive(Clone, Copy, Debug)]
pub struct RhsUpdate<'a> {
    pub r_full: &'a [f64],
    pub m_invk: &'a [f64],
}

/// `ChSolverMulticore::LargestEigenValue`: power iteration with the stage
/// product from the kept vector, warm started with the last estimate, for
/// at most `max_power_iteration` products, until two estimates differ by
/// less than `power_iter_tolerance`. 1 for a zero product. The vector
/// starts from ones on first use and whenever the size changes (Eigen's
/// `resize` there leaves it uninitialized, ChSolverMulticore.cpp:55).
fn largest_eigenvalue(
    op: &mut impl Operator,
    temp: &mut [f64],
    memory: &mut SolverMemory,
    s: &SolverSettings,
) -> f64 {
    let size = op.size();
    if memory.eigen_vector.len() != size {
        memory.eigen_vector = vec![1.; size];
    }
    let ev = &mut memory.eigen_vector;
    let mut lambda = memory.lambda_max;
    if lambda != 0. {
        op.product(ev, temp);
        let scale = 1. / lambda;
        for (e, &t) in ev.iter_mut().zip(temp.iter()) {
            *e = scale * t;
        }
    }
    let mut lambda_old = 0.;
    for _ in 0..s.max_power_iteration.max(0) {
        op.product(ev, temp);
        lambda = norm(temp);
        if lambda == 0. {
            return 1.;
        }
        if (lambda_old - lambda).abs() < s.power_iter_tolerance {
            break;
        }
        let scale = 1. / lambda;
        for (e, &t) in ev.iter_mut().zip(temp.iter()) {
            *e = scale * t;
        }
        lambda_old = lambda;
    }
    lambda
}

/// The rows of a 3-DOF container after the bilateral rows, as
/// `ChParticleContainer::Project` reads them: one rigid-particle contact
/// per entry of `boundary` (composed friction and cohesion) with two
/// tangent rows each when `boundary_friction`, then `pairs`
/// particle-particle contacts with the container's friction and cohesion
/// (two tangent rows each when the friction is not zero), then `free` rows
/// without projection (the density and viscous rows of
/// `ChFluidContainer`). `particles` is the particle count that `SetR`
/// reads.
///
/// With `compiled_quirks` false a stage below `solver_mode` keeps these
/// rows in its product and right-hand side; with true it gives the
/// compiled result: `ChSchurProduct` leaves them out of a sub-stage
/// product (their output is zero, ChSchurProduct.cpp:81) and `SetR`
/// keeps `3 nfc + particles` rows from their start, whatever their number
/// (ChIterativeSolverMulticoreNSC.cpp:327-330); a stage that would read
/// past the rows is refused.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NodeRows {
    pub boundary: Vec<[f64; 2]>,
    pub boundary_friction: bool,
    pub pairs: usize,
    pub pair_friction: f64,
    pub pair_cohesion: f64,
    /// Rows after the pairs that no projection acts on (the density and
    /// viscous rows of a fluid).
    pub free: usize,
    pub particles: usize,
    pub compiled_quirks: bool,
}

impl NodeRows {
    fn boundary_rows(&self) -> usize {
        self.boundary.len() * if self.boundary_friction { 3 } else { 1 }
    }

    /// Number of rows.
    pub fn rows(&self) -> usize {
        self.boundary_rows() + self.pairs * if self.pair_friction != 0. { 3 } else { 1 } + self.free
    }

    fn valid(&self) -> bool {
        let ok = |v: f64| v.is_finite() && v >= 0. && (v * v).is_finite();
        self.boundary.iter().flatten().all(|&v| ok(v))
            && ok(self.pair_friction)
            && ok(self.pair_cohesion)
    }

    // ProjectRigidParticleBoundary, then the pair projection of
    // ChParticleContainer::Project, on the rows from `start`.
    fn project(&self, start: usize, x: &mut [f64]) {
        let nfc = self.boundary.len();
        let clamp = |g: f64, coh: f64| {
            let g = g + coh;
            if g < 0. {
                0.
            } else {
                g - coh
            }
        };
        for (i, &[mu, coh]) in self.boundary.iter().enumerate() {
            let n = start + i;
            if !self.boundary_friction {
                x[n] = clamp(x[n], coh);
                continue;
            }
            let t = start + nfc + 2 * i;
            if mu == 0. {
                x[n] = clamp(x[n], coh);
                x[t] = 0.;
                x[t + 1] = 0.;
                continue;
            }
            let g = x[n] + coh;
            let mut out = g;
            let mut tangent = [x[t], x[t + 1]];
            cone(g, &mut out, &mut tangent, mu);
            x[n] = out - coh;
            x[t] = tangent[0];
            x[t + 1] = tangent[1];
        }
        let first = start + self.boundary_rows();
        let (mu, coh) = (self.pair_friction, self.pair_cohesion);
        for i in 0..self.pairs {
            let n = first + i;
            if mu == 0. {
                x[n] = clamp(x[n], coh);
                continue;
            }
            let t = first + self.pairs + 2 * i;
            let g = x[n] + coh;
            let mut out = g;
            let mut tangent = [x[t], x[t + 1]];
            cone(g, &mut out, &mut tangent, mu);
            x[n] = out - coh;
            x[t] = tangent[0];
            x[t + 1] = tangent[1];
        }
    }
}

/// The rigid contact problem that `ChIterativeSolverMulticoreNSC` builds:
/// `D^T` and `M^-1 D` (Eigen row-major storage), the compliance diagonal
/// `E` and the friction and cohesion of each contact. Impulses in N·s,
/// velocities in m/s and rad/s.
#[derive(Clone, Debug)]
pub struct SchurProblem {
    mode: Mode,
    contacts: Vec<Contact>,
    // Bilateral rows after the contact rows.
    bilaterals: usize,
    // 3-DOF rows after the bilateral rows.
    nodes: NodeRows,
    d_t: Csr,
    m_inv_d: Csr,
    e: Vec<f64>,
}

impl SchurProblem {
    /// `mode` is `solver_mode`, the layout. Each contact gives sliding,
    /// rolling and spinning friction and the cohesion impulse. Entries are
    /// `(row, column, value)` in storage order: `D^T` has one row per
    /// constraint and one column per unknown velocity, `M^-1 D` the
    /// transpose shape. Returns `None` on any size, order or sign error.
    pub fn new(
        mode: Mode,
        contacts: &[[f64; 4]],
        dof: usize,
        d_t: &[(usize, usize, f64)],
        m_inv_d: &[(usize, usize, f64)],
        e: &[f64],
    ) -> Option<Self> {
        Self::with_bilaterals(mode, contacts, 0, dof, d_t, m_inv_d, e)
    }

    /// [`Self::new`] with `bilaterals` rows after the rows of the contacts,
    /// in `D^T`, `M^-1 D` and `E`.
    pub fn with_bilaterals(
        mode: Mode,
        contacts: &[[f64; 4]],
        bilaterals: usize,
        dof: usize,
        d_t: &[(usize, usize, f64)],
        m_inv_d: &[(usize, usize, f64)],
        e: &[f64],
    ) -> Option<Self> {
        let nodes = NodeRows::default();
        Self::with_nodes(mode, contacts, bilaterals, nodes, dof, d_t, m_inv_d, e)
    }

    /// [`Self::with_bilaterals`] with the rows of a 3-DOF container after
    /// the bilateral rows.
    #[allow(clippy::too_many_arguments)]
    pub fn with_nodes(
        mode: Mode,
        contacts: &[[f64; 4]],
        bilaterals: usize,
        nodes: NodeRows,
        dof: usize,
        d_t: &[(usize, usize, f64)],
        m_inv_d: &[(usize, usize, f64)],
        e: &[f64],
    ) -> Option<Self> {
        if contacts.len() > MAX_CONTACTS
            || dof > MAX_DOF
            || bilaterals > super::constraints::MAX_BILATERALS
            || nodes.rows() > MAX_NODE_ROWS
        {
            return None;
        }
        let rows = mode.width() * contacts.len() + bilaterals + nodes.rows();
        let d_t = Csr::new(rows, dof, d_t)?;
        let m_inv_d = Csr::new(dof, rows, m_inv_d)?;
        Self::from_csr(mode, contacts, bilaterals, nodes, d_t, m_inv_d, e.to_vec())
    }

    // [`Self::with_nodes`] with the matrices as stored.
    pub(super) fn from_csr(
        mode: Mode,
        contacts: &[[f64; 4]],
        bilaterals: usize,
        nodes: NodeRows,
        d_t: Csr,
        m_inv_d: Csr,
        e: Vec<f64>,
    ) -> Option<Self> {
        if contacts.len() > MAX_CONTACTS
            || m_inv_d.start.len() - 1 > MAX_DOF
            || bilaterals > super::constraints::MAX_BILATERALS
            || nodes.rows() > MAX_NODE_ROWS
            || !nodes.valid()
        {
            return None;
        }
        let rows = mode.width() * contacts.len() + bilaterals + nodes.rows();
        if e.len() != rows || d_t.start.len() - 1 != rows || !e.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut list = Vec::with_capacity(contacts.len());
        for &[slide, roll, spin, cohesion] in contacts {
            let friction = [slide, roll, spin];
            if !(cohesion.is_finite() && cohesion >= 0.)
                || friction
                    .iter()
                    .any(|&mu| !(mu.is_finite() && mu >= 0. && (mu * mu).is_finite()))
            {
                return None;
            }
            list.push(Contact {
                cohesion,
                friction,
                ..Contact::default()
            });
        }
        Some(Self {
            mode,
            contacts: list,
            bilaterals,
            nodes,
            d_t,
            m_inv_d,
            e,
        })
    }

    /// Number of constraint rows.
    pub fn size(&self) -> usize {
        self.e.len()
    }

    /// Entries of D^T as (row, column, value) in storage order.
    pub fn d_t(&self) -> Vec<(usize, usize, f64)> {
        self.d_t.entries()
    }

    /// Entries of M^-1 D as (row, column, value) in storage order.
    pub fn m_inv_d(&self) -> Vec<(usize, usize, f64)> {
        self.m_inv_d.entries()
    }

    // D.middleCols(rows) times x.segment(rows), one sum per velocity column
    // over the rows in ascending order.
    pub(super) fn transposed_product(&self, rows: std::ops::Range<usize>, x: &[f64]) -> Vec<f64> {
        let mut sums = vec![0.; self.m_inv_d.start.len() - 1];
        for k in rows {
            for (d, v) in self.d_t.row(k) {
                sums[d] += v * x[k];
            }
        }
        sums
    }

    // Number of contacts.
    pub(super) fn contact_count(&self) -> usize {
        self.contacts.len()
    }

    // D^T v over `rows`.
    pub(super) fn row_products(&self, rows: std::ops::Range<usize>, v: &[f64]) -> Vec<f64> {
        rows.map(|i| self.d_t.dot_row(i, v)).collect()
    }

    /// The compliance diagonal E.
    pub fn compliance(&self) -> &[f64] {
        &self.e
    }

    /// Number of bilateral rows.
    pub fn bilaterals(&self) -> usize {
        self.bilaterals
    }

    /// Number of contact rows (`num_unilaterals`), where the bilateral rows
    /// start.
    pub fn unilaterals(&self) -> usize {
        self.size() - self.bilaterals - self.nodes.rows()
    }

    /// The rows of the 3-DOF container.
    pub fn nodes(&self) -> &NodeRows {
        &self.nodes
    }

    // The rows of the 3-DOF container in the vector.
    fn node_range(&self) -> std::ops::Range<usize> {
        self.unilaterals() + self.bilaterals..self.size()
    }

    /// `ChIterativeSolverMulticoreNSC::SetR`: rows of the stage and the
    /// bilateral rows keep the full right-hand side, the others are zero.
    pub fn stage_rhs(&self, stage: Mode, r_full: &[f64]) -> Option<Vec<f64>> {
        if r_full.len() != self.size() || stage.width() > self.mode.width() {
            return None;
        }
        let keep = stage.width() * self.contacts.len();
        let bilateral = self.unilaterals()..self.unilaterals() + self.bilaterals;
        let mut nodes = self.node_range();
        if self.nodes.compiled_quirks && stage != self.mode {
            let end = nodes.start + 3 * self.nodes.boundary.len() + self.nodes.particles;
            if self.nodes.rows() > 0 && end > self.size() {
                return None;
            }
            nodes.end = end.min(nodes.end);
        }
        Some(
            r_full
                .iter()
                .enumerate()
                .map(|(i, &v)| {
                    if i < keep || bilateral.contains(&i) || nodes.contains(&i) {
                        v
                    } else {
                        0.
                    }
                })
                .collect(),
        )
    }

    /// `R_full = -b - D^T M_invk` of `ChIterativeSolverMulticoreNSC::RunTimeStep`.
    pub fn rhs(&self, b: &[f64], m_invk: &[f64]) -> Option<Vec<f64>> {
        let dof = self.m_inv_d.start.len() - 1;
        if b.len() != self.size() || m_invk.len() != dof {
            return None;
        }
        let out: Vec<f64> = (0..self.size())
            .map(|i| -b[i] - self.d_t.dot_row(i, m_invk))
            .collect();
        out.iter().all(|v| v.is_finite()).then_some(out)
    }

    /// `v = M_invk + M^-1 D γ` of `ChIterativeSolverMulticoreNSC::ComputeImpulses`.
    pub fn velocity(&self, m_invk: &[f64], gamma: &[f64]) -> Option<Vec<f64>> {
        let dof = self.m_inv_d.start.len() - 1;
        if gamma.len() != self.size() || m_invk.len() != dof {
            return None;
        }
        let out: Vec<f64> = (0..dof)
            .map(|j| m_invk[j] + self.m_inv_d.dot_row(j, gamma))
            .collect();
        out.iter().all(|v| v.is_finite()).then_some(out)
    }

    /// `ChSchurProduct::operator()` at the given stage.
    pub fn product(&self, stage: Mode, x: &[f64], tmp: &mut [f64], out: &mut [f64]) {
        let nc = self.contacts.len();
        out.fill(0.);
        if stage == self.mode {
            for (j, t) in tmp.iter_mut().enumerate() {
                *t = self.m_inv_d.dot_row(j, x);
            }
            for (i, o) in out.iter_mut().enumerate() {
                *o = self.d_t.dot_row(i, tmp) + self.e[i] * x[i];
            }
            return;
        }
        // Sub-block products: one partial sum per block of the stage, added
        // in turn, then the bilateral block.
        let edges = [0, nc, 3 * nc, 6 * nc];
        let used = match stage {
            Mode::Normal => 1,
            Mode::Sliding => 2,
            Mode::Spinning => 3,
        };
        let bilateral = self.unilaterals()..self.unilaterals() + self.bilaterals;
        let nodes = if self.nodes.compiled_quirks {
            0..0
        } else {
            self.node_range()
        };
        let mut blocks: Vec<_> = (0..used).map(|b| edges[b]..edges[b + 1]).collect();
        for block in [&bilateral, &nodes] {
            if !block.is_empty() {
                blocks.push(block.clone());
            }
        }
        for (j, t) in tmp.iter_mut().enumerate() {
            *t = 0.;
            for block in &blocks {
                let mut sum = 0.;
                for (c, v) in self.m_inv_d.row(j) {
                    if block.contains(&c) {
                        sum += v * x[c];
                    }
                }
                *t += sum;
            }
        }
        for i in (0..edges[used]).chain(bilateral).chain(nodes) {
            out[i] = self.d_t.dot_row(i, tmp) + self.e[i] * x[i];
        }
    }

    // ChConstraintRigidRigid::Project_Single for contact i.
    fn project_single(&self, stage: Mode, i: usize, x: &mut [f64]) {
        let nc = self.contacts.len();
        let mut row = [x[i], 0., 0., 0., 0., 0.];
        if stage != Mode::Normal {
            row[1..3].copy_from_slice(&x[nc + 2 * i..][..2]);
        }
        if stage == Mode::Spinning {
            row[3..].copy_from_slice(&x[3 * nc + 3 * i..][..3]);
        }
        project_one(self.contacts[i], stage, &mut row);
        x[i] = row[0];
        // func_Project_normal clears the friction rows of the layout.
        if self.mode != Mode::Normal {
            x[nc + 2 * i..][..2].copy_from_slice(&row[1..3]);
        }
        if self.mode == Mode::Spinning && stage != Mode::Sliding {
            x[3 * nc + 3 * i..][..3].copy_from_slice(&row[3..]);
        }
    }

    /// `ChConstraintRigidRigid::Project` at the given stage.
    pub fn project(&self, stage: Mode, x: &mut [f64]) {
        for i in 0..self.contacts.len() {
            self.project_single(stage, i, x);
        }
        if self.nodes.rows() > 0 {
            self.nodes.project(self.node_range().start, x);
        }
    }

    /// Multiply-adds of one pass over the rows of N = D^T M^-1 D formed one
    /// at a time: for each row i, the sum over the entries (i, k) of D^T of
    /// the entry count of row k of M^-1 D, plus one scan of the row.
    /// `None` on overflow.
    pub fn row_work(&self) -> Option<u64> {
        let mut work = 0u64;
        for i in 0..self.size() {
            for (k, _) in self.d_t.row(i) {
                let count = self.m_inv_d.start[k + 1] - self.m_inv_d.start[k];
                work = work.checked_add(count as u64)?;
            }
            work = work.checked_add(self.size() as u64)?;
        }
        Some(work)
    }

    // ChSolverMulticore::ComputeInverseDiagonal for the rigid and bilateral
    // rows.
    fn inverse_diagonal(&self, stage: Mode) -> Vec<f64> {
        let nc = self.contacts.len();
        let diag = |i: usize| self.schur_diagonal(i) + self.e[i];
        let mut d = vec![0.; self.size()];
        for i in 0..nc {
            if stage == Mode::Normal {
                d[i] = 1. / diag(i);
                continue;
            }
            let t = nc + 2 * i;
            d[i] = 3. / (diag(i) + diag(t) + diag(t + 1));
            d[t] = d[i];
            d[t + 1] = d[i];
            if stage == Mode::Spinning {
                let s = 3 * nc + 3 * i;
                d[s] = 3. / (diag(s) + diag(s + 1) + diag(s + 2));
                d[s + 1] = d[s];
                d[s + 2] = d[s];
            }
        }
        let first = self.unilaterals();
        for (i, v) in d.iter_mut().enumerate().skip(first) {
            *v = 1. / diag(i);
        }
        d
    }

    // Entry (i, i) of D^T M^-1 D, accumulated in the order of the product
    // of [`SchurRows`]; zero if the entry is not stored.
    fn schur_diagonal(&self, i: usize) -> f64 {
        let mut value = None;
        for (k, y) in self.d_t.row(i) {
            for (j, x) in self.m_inv_d.row(k) {
                if j == i {
                    value = Some(value.map_or(x * y, |v: f64| v + x * y));
                }
            }
        }
        value.unwrap_or(0.)
    }

    /// Run one `ChSolverMulticore*::Solve` at `stage` from `gamma` with the
    /// right-hand side `r` (already restricted by [`Self::stage_rhs`]).
    /// On success `gamma` holds the result. On invalid input or a
    /// non-finite result `gamma` keeps its value and `None` is returned.
    pub fn solve(
        &self,
        kind: SolverType,
        stage: Mode,
        max_iter: usize,
        r: &[f64],
        gamma: &mut [f64],
        settings: &SolverSettings,
    ) -> Option<Outcome> {
        let mut memory = SolverMemory::default();
        self.solve_with(kind, stage, max_iter, r, gamma, settings, &mut memory, None)
    }

    /// [`Self::solve`] with the state kept between solves and the inputs of
    /// `UpdateR`. APGD, BB and SPGQP write their last step length into the
    /// slot of `solver_mode`; `cache_step_length` starts from it and
    /// `use_power_iteration` from `LargestEigenValue` (L = λ for APGD,
    /// α = 1.95 / λ for BB and SPGQP). `update_rhs` lets APGD rebuild the
    /// normal part of `r` after every iteration that does not stop
    /// (`UpdateR`): `R_full` plus μ |D_t^T v| with v = M_invk + M^-1 D γ
    /// when `solver_mode` is not NORMAL (`Build_s`); without `update` such a
    /// solve is refused. `compute_N` uses the product of the stored N
    /// (`Nschur x + E x`) at the stage of `solver_mode`; the sub-block
    /// stages stay matrix-free, and Jacobi and Gauss-Seidel are unchanged.
    /// The row work bound of Jacobi and Gauss-Seidel applies to a stored-N
    /// solve, per iteration. `memory` changes only on success; it keeps a
    /// NaN step length as the measures do. A power
    /// iteration needs `max_power_iteration` in `0..=MAX_ITERATIONS` and a
    /// finite `power_iter_tolerance`.
    #[allow(clippy::too_many_arguments)]
    pub fn solve_with(
        &self,
        kind: SolverType,
        stage: Mode,
        max_iter: usize,
        r: &[f64],
        gamma: &mut [f64],
        settings: &SolverSettings,
        memory: &mut SolverMemory,
        update: Option<RhsUpdate>,
    ) -> Option<Outcome> {
        let n = self.size();
        let dof = self.m_inv_d.start.len() - 1;
        if let Some(u) = update {
            if u.r_full.len() != n || u.m_invk.len() != dof {
                return None;
            }
        }
        let stored = settings.compute_n && stage == self.mode;
        if !power_valid(settings)
            || stage.width() > self.mode.width()
            || max_iter > MAX_ITERATIONS
            || r.len() != n
            || gamma.len() != n
            || !r.iter().chain(gamma.iter()).all(|v| v.is_finite())
        {
            return None;
        }
        let iterative = matches!(kind, SolverType::Jacobi | SolverType::GaussSeidel);
        if (stored || iterative) && self.row_work()?.checked_mul(max_iter as u64)? > MAX_ROW_WORK {
            return None;
        }
        // The 3-DOF rows of Jacobi and Gauss-Seidel are not part of the port.
        if iterative && self.nodes.rows() > 0 {
            return None;
        }
        let mut x = gamma.to_vec();
        let mut kept = memory.clone();
        let outcome = match kind {
            SolverType::Jacobi => self.jacobi(stage, max_iter, r, &mut x, settings)?,
            SolverType::GaussSeidel => self.gauss_seidel(stage, max_iter, r, &mut x, settings)?,
            _ => {
                let mut op = Staged {
                    problem: self,
                    stage,
                    tmp: vec![0.; dof],
                    stored: stored.then(|| SchurRows::new(self)),
                    update,
                };
                run_with(kind, &mut op, max_iter, r, &mut x, settings, &mut kept)?
            }
        };
        // A step length can be NaN (SPGQP divides 0 by 0 once its step
        // vanishes); the compiled measures keep it, and a later stage of
        // the same step usually overwrites it.
        if !x.iter().all(|v| v.is_finite()) {
            return None;
        }
        gamma.copy_from_slice(&x);
        *memory = kept;
        Some(outcome)
    }

    /// `ChIterativeSolverMulticore::PerformStabilization`: `max_iter`
    /// MINRES iterations (the `bilateral_solver` of
    /// ChIterativeSolverMulticore.cpp:50) on the bilateral rows alone, with
    /// the stored product NschurB = D_b^T M^-1 D_b of
    /// `ChSchurProductBilateral` (no E, no projection), from the bilateral
    /// part of `gamma` and `R_full`. Nothing runs (an empty outcome) without
    /// bilateral rows or iterations. On success the bilateral part of
    /// `gamma` holds the result; on invalid input or a non-finite result
    /// `gamma` keeps its value and `None` is returned. The row work bound
    /// of Jacobi and Gauss-Seidel applies.
    pub fn stabilize(
        &self,
        max_iter: usize,
        r_full: &[f64],
        gamma: &mut [f64],
        settings: &SolverSettings,
    ) -> Option<Outcome> {
        let (first, nb) = (self.unilaterals(), self.bilaterals);
        if r_full.len() != self.size()
            || gamma.len() != self.size()
            || max_iter > MAX_ITERATIONS
            || !r_full.iter().chain(gamma.iter()).all(|v| v.is_finite())
        {
            return None;
        }
        if max_iter == 0 || nb == 0 {
            return Some(Outcome::default());
        }
        if self.row_work()?.checked_mul(max_iter as u64)? > MAX_ROW_WORK {
            return None;
        }
        let mut op = BilateralBlock {
            rows: SchurRows::block(self, first, nb),
        };
        // Match gamma.segment(num_unilaterals, num_bilaterals). Particle
        // rows follow the bilateral block and belong to the main solve.
        let block = first..first + nb;
        let mut x = gamma[block.clone()].to_vec();
        let out = minres(&mut op, max_iter, &r_full[block.clone()], &mut x, settings);
        if !x.iter().all(|v| v.is_finite()) {
            return None;
        }
        gamma[block].copy_from_slice(&x);
        Some(out)
    }

    fn jacobi(
        &self,
        stage: Mode,
        max_iter: usize,
        r: &[f64],
        gamma: &mut [f64],
        s: &SolverSettings,
    ) -> Option<Outcome> {
        let size = self.size();
        let mut out = Outcome::default();
        if size == 0 {
            return Some(out);
        }
        let mut n = SchurRows::new(self);
        let d = self.inverse_diagonal(stage);
        // SchurProduct of the objective and the residual: the stored N with
        // compute_N at the stage of solver_mode.
        let mut op = Staged {
            problem: self,
            stage,
            tmp: vec![0.; self.m_inv_d.start.len() - 1],
            stored: (s.compute_n && stage == self.mode).then(|| SchurRows::new(self)),
            update: None,
        };
        let mut ml_old = gamma.to_vec();
        let mut ml = vec![0.; size];
        let mut temp = vec![0.; size];
        let gdiff = 1. / (size as f64).powi(2);
        let mut current = 0;
        while current < max_iter {
            let omega = 0.2;
            for i in 0..size {
                let step = n.dot(i, &ml_old) + self.e[i] * ml_old[i] - r[i];
                ml[i] = ml_old[i] - omega * (d[i] * step);
            }
            self.project(stage, &mut ml);
            gamma.copy_from_slice(&ml);
            ml_old.copy_from_slice(&ml);
            op.product(gamma, &mut temp);
            out.objective = redux(size, |i| gamma[i] * (0.5 * temp[i] - r[i]));
            out.residual = projected_residual(&mut op, gamma, &mut temp, r, gdiff);
            if out.end_iteration(out.residual, out.objective, s) {
                break;
            }
            current += 1;
        }
        out.iterations = current;
        Some(out)
    }

    fn gauss_seidel(
        &self,
        stage: Mode,
        max_iter: usize,
        r: &[f64],
        gamma: &mut [f64],
        s: &SolverSettings,
    ) -> Option<Outcome> {
        let size = self.size();
        let nc = self.contacts.len();
        let mut out = Outcome::default();
        if size == 0 {
            return Some(out);
        }
        let mut ml = gamma.to_vec();
        self.project(stage, &mut ml);
        let mut n = SchurRows::new(self);
        let d = self.inverse_diagonal(stage);
        // SchurProduct of the objective and the residual: the stored N with
        // compute_N at the stage of solver_mode.
        let mut op = Staged {
            problem: self,
            stage,
            tmp: vec![0.; self.m_inv_d.start.len() - 1],
            stored: (s.compute_n && stage == self.mode).then(|| SchurRows::new(self)),
            update: None,
        };
        let mut ml_old = vec![0.; size];
        let omega = 0.2;
        let mut update = |ml: &mut [f64], i: usize| {
            let step = n.dot(i, ml) + self.e[i] * ml[i] - r[i];
            ml[i] -= omega * d[i] * step;
        };
        let mut current = 0;
        while current < max_iter {
            for i in 0..nc {
                update(&mut ml, i);
                if stage != Mode::Normal {
                    update(&mut ml, nc + 2 * i);
                    update(&mut ml, nc + 2 * i + 1);
                }
                if stage == Mode::Spinning {
                    for k in 0..3 {
                        update(&mut ml, 3 * nc + 3 * i + k);
                    }
                }
                self.project_single(stage, i, &mut ml);
            }
            for i in self.unilaterals()..size {
                update(&mut ml, i);
            }
            gamma.copy_from_slice(&ml);
            let gdiff = 1. / (size as f64).powi(2);
            op.product(gamma, &mut ml_old);
            out.objective = redux(size, |i| ml[i] * (0.5 * ml_old[i] - r[i]));
            out.residual = projected_residual(&mut op, gamma, &mut ml_old, r, gdiff);
            if out.end_iteration(out.residual, out.objective, s) {
                break;
            }
            current += 1;
        }
        out.iterations = current;
        Some(out)
    }
}

// The operator of a SchurProblem at one stage.
/// Rows of N = D^T M^-1 D for Jacobi and Gauss-Seidel without a stored N.
/// Row i is accumulated as Eigen's conservative sparse product forms it:
/// entry (i, j) sums `M^-1 D[k, j] * D^T[i, k]` over the entries of row i
/// of D^T in storage order, the first term assigned, and the row is then
/// applied in ascending column order from zero, as the product of the
/// stored N with a dense vector does. O(n) workspace.
struct SchurRows<'a> {
    problem: &'a SchurProblem,
    // First column of the block of N and its width: all of N, or the
    // bilateral block of `ChSchurProductBilateral` (NschurB = D_b^T M^-1 D_b).
    first: usize,
    stamp: Vec<usize>,
    values: Vec<f64>,
    columns: Vec<usize>,
    current: usize,
}

impl<'a> SchurRows<'a> {
    fn new(problem: &'a SchurProblem) -> Self {
        Self::block(problem, 0, problem.size())
    }

    // The columns first..first + width of N; x of `dot` is indexed from
    // `first`.
    fn block(problem: &'a SchurProblem, first: usize, width: usize) -> Self {
        Self {
            problem,
            first,
            stamp: vec![usize::MAX; width],
            values: vec![0.; width],
            columns: Vec::new(),
            current: 0,
        }
    }

    // Row i of the block of N times x.
    fn dot(&mut self, i: usize, x: &[f64]) -> f64 {
        let p = self.problem;
        // A fresh stamp for each call marks the columns of this row only.
        self.current += 1;
        if self.current == usize::MAX {
            self.stamp.fill(usize::MAX);
            self.current = 0;
        }
        let now = self.current;
        self.columns.clear();
        let (first, width) = (self.first, self.values.len());
        for (k, y) in p.d_t.row(i) {
            for (j, v) in p.m_inv_d.row(k) {
                let Some(j) = j.checked_sub(first).filter(|&j| j < width) else {
                    continue;
                };
                if self.stamp[j] != now {
                    self.stamp[j] = now;
                    self.values[j] = v * y;
                    self.columns.push(j);
                } else {
                    self.values[j] += v * y;
                }
            }
        }
        let n = self.values.len();
        let count = self.columns.len();
        // Sort a sparse row; scan the marks of a dense one in index order.
        let mut sum = 0.;
        if count.saturating_mul(count.max(2).ilog2() as usize) < n {
            self.columns.sort_unstable();
            for &j in &self.columns {
                sum += self.values[j] * x[j];
            }
        } else {
            for (j, &mark) in self.stamp.iter().enumerate() {
                if mark == now {
                    sum += self.values[j] * x[j];
                }
            }
        }
        sum
    }
}

// ChSchurProductBilateral with ChProjectNone: the stored NschurB times x.
struct BilateralBlock<'a> {
    rows: SchurRows<'a>,
}

impl Operator for BilateralBlock<'_> {
    fn size(&self) -> usize {
        self.rows.problem.bilaterals
    }
    fn product(&mut self, x: &[f64], out: &mut [f64]) {
        let first = self.rows.first;
        for (i, o) in out.iter_mut().enumerate() {
            *o = self.rows.dot(first + i, x);
        }
    }
    fn project(&mut self, _: &mut [f64]) {}
}

struct Staged<'a> {
    problem: &'a SchurProblem,
    stage: Mode,
    tmp: Vec<f64>,
    // The rows of the stored N (`compute_N` at the stage of `solver_mode`).
    stored: Option<SchurRows<'a>>,
    update: Option<RhsUpdate<'a>>,
}

impl Operator for Staged<'_> {
    fn size(&self) -> usize {
        self.problem.size()
    }
    fn product(&mut self, x: &[f64], out: &mut [f64]) {
        let Some(rows) = &mut self.stored else {
            self.problem.product(self.stage, x, &mut self.tmp, out);
            return;
        };
        // output = Nschur * x; output += E .* x.
        let e = &self.problem.e;
        for (i, o) in out.iter_mut().enumerate() {
            *o = rows.dot(i, x) + e[i] * x[i];
        }
    }
    fn project(&mut self, x: &mut [f64]) {
        self.problem.project(self.stage, x);
    }
    fn supports(&self, kind: SolverType, settings: &SolverSettings) -> bool {
        self.update.is_some() || !(settings.update_rhs && kind == SolverType::Apgd)
    }
    // ChSolverMulticoreAPGD::UpdateR with ChConstraintRigidRigid::Build_s.
    fn update_rhs(&mut self, gamma: &[f64], r: &mut [f64]) -> bool {
        let (Some(u), p) = (self.update, self.problem) else {
            return false;
        };
        let nc = p.contacts.len();
        let mut s = vec![0.; nc];
        if p.mode != Mode::Normal {
            let Some(v) = p.velocity(u.m_invk, gamma) else {
                return false;
            };
            for (i, si) in s.iter_mut().enumerate() {
                let s_v = p.d_t.dot_row(nc + 2 * i, &v);
                let s_w = p.d_t.dot_row(nc + 2 * i + 1, &v);
                *si = (s_v * s_v + s_w * s_w).sqrt() * p.contacts[i].friction[0];
            }
        }
        for (i, si) in s.iter().enumerate() {
            r[i] = u.r_full[i] + si;
        }
        true
    }
}

/// What a solve reports, with the `solver_measures` it writes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Outcome {
    /// The value `Solve` returns: the index of the iteration that met the
    /// tolerance, or the limit. ChSolverMulticoreCG returns its member
    /// `current_iteration`, which it never sets (0 for a fresh solver).
    pub iterations: usize,
    /// Iterations actually run (the length of the histories, or the count
    /// of CG updates).
    pub performed: usize,
    /// `measures.solver.residual` (left at zero by CG).
    pub residual: f64,
    /// `measures.solver.objective_value` (left at zero by CG and MINRES).
    pub objective: f64,
    /// `maxd_hist`: the residual after each iteration.
    pub maxd_hist: Vec<f64>,
    /// `maxdeltalambda_hist`: the objective (zero for MINRES).
    pub maxdeltalambda_hist: Vec<f64>,
}

impl Outcome {
    // AtIterationEnd and the common exit test. True to stop.
    fn end_iteration(&mut self, maxd: f64, value: f64, s: &SolverSettings) -> bool {
        self.maxd_hist.push(maxd);
        self.maxdeltalambda_hist.push(value);
        self.performed += 1;
        if s.test_objective {
            self.objective <= s.tolerance_objective
        } else {
            self.residual < s.tol_speed
        }
    }

    /// Copy the result into the measures, as the C++ solvers leave them.
    pub fn store(&self, measures: &mut SolverMeasures) {
        measures.residual = self.residual;
        measures.objective_value = self.objective;
        measures.maxd_hist.clone_from(&self.maxd_hist);
        measures
            .maxdeltalambda_hist
            .clone_from(&self.maxdeltalambda_hist);
    }
}

// (1/g) (γ - Π(γ - g (Nγ - r))) with Nγ in `n_gamma`, which it overwrites.
fn projected_residual(
    op: &mut impl Operator,
    gamma: &[f64],
    n_gamma: &mut [f64],
    r: &[f64],
    gdiff: f64,
) -> f64 {
    for ((t, &g), &b) in n_gamma.iter_mut().zip(gamma).zip(r) {
        *t = g - gdiff * (*t - b);
    }
    op.project(n_gamma);
    for (t, &g) in n_gamma.iter_mut().zip(gamma) {
        *t = (1. / gdiff) * (g - *t);
    }
    norm(n_gamma)
}

/// Run one of the operator-only iterations (all but Jacobi and Gauss-Seidel,
/// which need the entries of N) on `gamma` in place.
/// [`run_with`] from a fresh [`SolverMemory`].
pub fn run(
    kind: SolverType,
    op: &mut impl Operator,
    max_iter: usize,
    r: &[f64],
    gamma: &mut [f64],
    s: &SolverSettings,
) -> Option<Outcome> {
    run_with(
        kind,
        op,
        max_iter,
        r,
        gamma,
        s,
        &mut SolverMemory::default(),
    )
}

/// Run one of the operator-only iterations with the state kept between
/// solves (see [`SchurProblem::solve_with`]). Settings the operator cannot
/// serve ([`Operator::supports`]) are refused.
pub fn run_with(
    kind: SolverType,
    op: &mut impl Operator,
    max_iter: usize,
    r: &[f64],
    gamma: &mut [f64],
    s: &SolverSettings,
    memory: &mut SolverMemory,
) -> Option<Outcome> {
    if r.len() != op.size()
        || gamma.len() != op.size()
        || max_iter > MAX_ITERATIONS
        || !op.supports(kind, s)
        || !power_valid(s)
    {
        return None;
    }
    match kind {
        SolverType::Apgd => apgd(op, max_iter, r, gamma, s, memory),
        SolverType::ApgdRef => Some(apgd_ref(op, max_iter, r, gamma, s)),
        SolverType::Bb => Some(bb(op, max_iter, r, gamma, s, memory)),
        SolverType::Spgqp => Some(spgqp(op, max_iter, r, gamma, s, memory)),
        SolverType::ConjugateGradient => Some(cg(op, max_iter, r, gamma)),
        SolverType::MinRes => Some(minres(op, max_iter, r, gamma, s)),
        // The node solvers run elsewhere; the other values name no solver.
        _ => None,
    }
}

// The settings of LargestEigenValue, when it runs.
fn power_valid(s: &SolverSettings) -> bool {
    !s.use_power_iteration
        || ((0..=MAX_ITERATIONS as i32).contains(&s.max_power_iteration)
            && s.power_iter_tolerance.is_finite())
}

// Bound on the doubling of the step estimate in one line search. The C++
// loops leave on a NaN comparison; this bound ends them on an infinite one.
const MAX_BACKTRACKS: usize = 1100;

/// ChSolverMulticoreAPGD::Solve. Without a cached or power-iteration
/// estimate, its initial estimate calls `SchurProduct(temp, temp)`, which
/// clears its own input, so L starts at 1 whenever γ ≠ 1. `None` when
/// `UpdateR` fails.
fn apgd(
    op: &mut impl Operator,
    max_iter: usize,
    r: &[f64],
    gamma: &mut [f64],
    s: &SolverSettings,
    memory: &mut SolverMemory,
) -> Option<Outcome> {
    let size = op.size();
    let mut out = Outcome::default();
    if size == 0 {
        return Some(out);
    }
    out.residual = 10e30;
    let g_diff = 1. / (size as f64).powi(2);
    let mut r = r.to_vec();
    let r = &mut r[..];
    let mut l = 1.;
    if s.cache_step_length {
        l = memory.step_lengths[slot(s.solver_mode)];
    } else if s.use_power_iteration {
        let mut temp = vec![0.; size];
        memory.lambda_max = largest_eigenvalue(op, &mut temp, memory, s);
        l = memory.lambda_max;
    }
    let mut theta = 1_f64;
    let mut temp = vec![0.; size];
    let mut g = vec![0.; size];
    let mut gamma_new = vec![0.; size];
    let mut n_gamma_new = vec![0.; size];
    let mut y = gamma.to_vec();
    let mut gamma_hat = gamma.to_vec();
    let mut t = 1. / l;
    let mut current = 0;
    while current < max_iter {
        op.product(&y, &mut temp);
        for i in 0..size {
            g[i] = temp[i] - r[i];
            gamma_new[i] = y[i] - t * g[i];
        }
        op.project(&mut gamma_new);
        op.product(&gamma_new, &mut n_gamma_new);
        let obj2 = 0.5 * dot(&y, &temp) - dot(&y, r);
        for i in 0..size {
            temp[i] = gamma_new[i] - y[i];
        }
        let mut backtracks = 0;
        while 0.5 * dot(&gamma_new, &n_gamma_new) - dot(&gamma_new, r)
            > obj2 + dot(&temp, &g) + 0.5 * l * dot(&temp, &temp)
            && backtracks < MAX_BACKTRACKS
        {
            l *= 2.;
            t = 1. / l;
            for i in 0..size {
                gamma_new[i] = y[i] - t * g[i];
            }
            op.project(&mut gamma_new);
            op.product(&gamma_new, &mut n_gamma_new);
            for i in 0..size {
                temp[i] = gamma_new[i] - y[i];
            }
            backtracks += 1;
        }
        let theta_new = (-theta.powi(2) + theta * (theta.powi(2) + 4.).sqrt()) / 2.;
        let beta_new = theta * (1. - theta) / (theta.powi(2) + theta_new);
        for i in 0..size {
            temp[i] = gamma_new[i] - gamma[i];
            y[i] = beta_new * temp[i] + gamma_new[i];
        }
        let dot_g_temp = dot(&g, &temp);
        for i in 0..size {
            temp[i] = gamma_new[i] - g_diff * (n_gamma_new[i] - r[i]);
        }
        op.project(&mut temp);
        for i in 0..size {
            temp[i] = (1. / g_diff) * (gamma_new[i] - temp[i]);
        }
        let res = norm(&temp);
        if res < out.residual {
            out.residual = res;
            gamma_hat.copy_from_slice(&gamma_new);
            out.objective = 0.5 * dot(&gamma_new, &n_gamma_new) - dot(&gamma_new, r);
        }
        if out.end_iteration(out.residual, out.objective, s) {
            break;
        }
        let mut theta_next = theta_new;
        if dot_g_temp > 0. {
            y.copy_from_slice(&gamma_new);
            theta_next = 1.;
        }
        l *= 0.9;
        t = 1. / l;
        theta = theta_next;
        gamma.copy_from_slice(&gamma_new);
        if s.update_rhs && !op.update_rhs(gamma, r) {
            return None;
        }
        current += 1;
    }
    memory.step_lengths[slot(s.solver_mode)] = l;
    out.iterations = current;
    gamma.copy_from_slice(&gamma_hat);
    Some(out)
}

/// ChSolverMulticoreAPGDREF::Solve. Warm started; the step estimate is the
/// Rayleigh quotient of γ − 1, with the non-strict backtracking test.
fn apgd_ref(
    op: &mut impl Operator,
    max_iter: usize,
    r: &[f64],
    gamma: &mut [f64],
    s: &SolverSettings,
) -> Outcome {
    let size = op.size();
    let mut out = Outcome::default();
    if size == 0 {
        return out;
    }
    let gdiff = 1. / (size as f64).powi(2);
    out.residual = 10e30;
    let mut gamma_hat = vec![1.; size];
    let mut y = gamma.to_vec();
    let mut theta = 1_f64;
    let mut tmp: Vec<f64> = (0..size).map(|i| gamma[i] - gamma_hat[i]).collect();
    let mut prod = vec![0.; size];
    // `SchurProduct(tmp, tmp)` clears its own input before it reads it, so
    // the Rayleigh quotient is zero and the estimate falls back to 1.
    let mut l = if norm(&tmp) > 0. { 0. } else { 1. };
    let mut t;
    if l > 0. {
        t = 1. / l;
    } else {
        l = 1.;
        t = 1.;
    }
    let mut g = vec![0.; size];
    let mut gamma_new = vec![0.; size];
    let mut y_new = vec![0.; size];
    let mut current = 0;
    while current < max_iter {
        op.product(&y, &mut g);
        for i in 0..size {
            g[i] -= r[i];
            gamma_new[i] = y[i] - t * g[i];
        }
        op.project(&mut gamma_new);
        let (mut obj1, mut obj2) = ref_objectives(op, &gamma_new, &y, &g, r, &mut tmp, l);
        let mut backtracks = 0;
        while obj1 >= obj2 && backtracks < MAX_BACKTRACKS {
            l *= 2.;
            t = 1. / l;
            for i in 0..size {
                gamma_new[i] = y[i] - t * g[i];
            }
            op.project(&mut gamma_new);
            (obj1, obj2) = ref_objectives(op, &gamma_new, &y, &g, r, &mut tmp, l);
            backtracks += 1;
        }
        let mut theta_new = (-theta.powi(2) + theta * (theta.powi(2) + 4.).sqrt()) / 2.;
        let beta = theta * (1. - theta) / (theta.powi(2) + theta_new);
        for i in 0..size {
            y_new[i] = gamma_new[i] + beta * (gamma_new[i] - gamma[i]);
        }
        // Res4.
        op.product(&gamma_new, &mut tmp);
        let res = projected_residual(op, &gamma_new, &mut tmp, r, gdiff);
        if res < out.residual {
            out.residual = res;
            gamma_hat.copy_from_slice(&gamma_new);
        }
        op.product(&gamma_new, &mut prod);
        for i in 0..size {
            prod[i] = 0.5 * prod[i] - r[i];
        }
        out.objective = dot(&gamma_new, &prod);
        out.maxd_hist.push(out.residual);
        out.maxdeltalambda_hist.push(out.objective);
        out.performed += 1;
        if out.residual < s.tol_speed {
            break;
        }
        let diff = redux(size, |i| g[i] * (gamma_new[i] - gamma[i]));
        if diff > 0. {
            y_new.copy_from_slice(&gamma_new);
            theta_new = 1.;
        }
        l *= 0.9;
        t = 1. / l;
        theta = theta_new;
        gamma.copy_from_slice(&gamma_new);
        y.copy_from_slice(&y_new);
        current += 1;
    }
    out.iterations = current;
    gamma.copy_from_slice(&gamma_hat);
    out
}

// obj1 and obj2 of the APGDREF line search; `tmp` ends as γ_new − y.
fn ref_objectives(
    op: &mut impl Operator,
    gamma_new: &[f64],
    y: &[f64],
    g: &[f64],
    r: &[f64],
    tmp: &mut [f64],
    l: f64,
) -> (f64, f64) {
    op.product(gamma_new, tmp);
    let obj1 = 0.5 * dot(tmp, gamma_new) - dot(r, gamma_new);
    op.product(y, tmp);
    let mut obj2 = 0.5 * dot(y, tmp) - dot(y, r);
    for i in 0..tmp.len() {
        tmp[i] = gamma_new[i] - y[i];
    }
    obj2 = obj2 + dot(g, tmp) + 0.5 * l * dot(tmp, tmp);
    (obj1, obj2)
}

/// ChSolverMulticoreBB::Solve: Barzilai-Borwein steps with alternating
/// formulas and a nonmonotone Armijo test. The test starts its maximum at
/// 10e29, so it only backtracks above that value, and its history grows on
/// every trial while it is read by iteration index.
fn bb(
    op: &mut impl Operator,
    max_iter: usize,
    r: &[f64],
    gamma: &mut [f64],
    s: &SolverSettings,
    memory: &mut SolverMemory,
) -> Outcome {
    let size = op.size();
    let mut out = Outcome::default();
    if size == 0 {
        return out;
    }
    let (a_min, a_max, sigma_min, sigma_max) = (1e-13, 1e13, 0.1, 0.9);
    let mut alpha = 0.0001;
    if s.cache_step_length {
        alpha = memory.step_lengths[slot(s.solver_mode)];
    } else if s.use_power_iteration {
        let mut temp = vec![0.; size];
        memory.lambda_max = largest_eigenvalue(op, &mut temp, memory, s);
        alpha = 1.95 / memory.lambda_max;
    }
    let gmma = 1e-4;
    let gdiff = 1. / (size as f64).powi(2);
    let (neg_bb1_fallback, neg_bb2_fallback) = (0.11, 0.12);
    let mut ml = gamma.to_vec();
    out.residual = 10e30;
    let mut ml_candidate = ml.clone();
    let mut temp = vec![0.; size];
    op.product(&ml, &mut temp);
    let mut mg: Vec<f64> = (0..size).map(|i| temp[i] - r[i]).collect();
    let mut mg_p = mg.clone();
    let mut ml_p = vec![0.; size];
    let mut mdir = vec![0.; size];
    let mut ms = vec![0.; size];
    let mut my = vec![0.; size];
    let mut mf_p;
    let mut mf = 1e29;
    let n_armijo = 10;
    let max_armijo_backtrace = 3;
    let mut f_hist: Vec<f64> = Vec::new();
    let mut current = 0;
    while current < max_iter {
        for i in 0..size {
            temp[i] = ml[i] - alpha * mg[i];
        }
        op.project(&mut temp);
        for i in 0..size {
            mdir[i] = temp[i] - ml[i];
        }
        let d_t_g = dot(&mdir, &mg);
        let mut lambda = 1_f64;
        let mut n_backtracks = 0;
        loop {
            for i in 0..size {
                ml_p[i] = ml[i] + lambda * mdir[i];
            }
            op.product(&ml_p, &mut temp);
            for i in 0..size {
                mg_p[i] = temp[i] - r[i];
            }
            mf_p = 0.5 * dot(&ml_p, &temp) - dot(&ml_p, r);
            f_hist.push(mf_p);
            let mut max_compare = 10e29;
            for h in 1..=current.min(n_armijo) {
                let compare = f_hist[current - h] + gmma * lambda * d_t_g;
                if compare > max_compare {
                    max_compare = compare;
                }
            }
            let mut repeat = false;
            if mf_p > max_compare {
                repeat = true;
                if current > 0 {
                    mf = f_hist[current - 1];
                }
                let lambdanew = -lambda * lambda * d_t_g / (2. * (mf_p - mf - lambda * d_t_g));
                lambda = cmax(sigma_min * lambda, cmin(sigma_max * lambda, lambdanew));
            }
            n_backtracks += 1;
            if !repeat || n_backtracks > max_armijo_backtrace {
                break;
            }
        }
        for i in 0..size {
            ms[i] = ml_p[i] - ml[i];
            my[i] = mg_p[i] - mg[i];
        }
        ml.copy_from_slice(&ml_p);
        mg.copy_from_slice(&mg_p);
        let sy = dot(&ms, &my);
        alpha = if current % 2 == 0 {
            let s_d_s = dot(&ms, &ms);
            if sy <= 0. {
                neg_bb1_fallback
            } else {
                cmin(a_max, cmax(a_min, s_d_s / sy))
            }
        } else {
            let y_d_y = dot(&my, &my);
            if sy <= 0. {
                neg_bb2_fallback
            } else {
                cmin(a_max, cmax(a_min, sy / y_d_y))
            }
        };
        for i in 0..size {
            temp[i] = ml[i] - gdiff * mg[i];
        }
        op.project(&mut temp);
        for i in 0..size {
            temp[i] = (ml[i] - temp[i]) / -gdiff;
        }
        let g_proj_norm = norm(&temp);
        if g_proj_norm < out.residual {
            out.residual = g_proj_norm;
            out.objective = mf_p;
            ml_candidate.copy_from_slice(&ml);
        }
        if out.end_iteration(out.residual, out.objective, s) {
            break;
        }
        current += 1;
    }
    memory.step_lengths[slot(s.solver_mode)] = alpha;
    out.iterations = current;
    gamma.copy_from_slice(&ml_candidate);
    out
}

/// ChSolverMulticoreSPGQP::Solve: spectral projected gradient with the
/// nonmonotone spectral step.
fn spgqp(
    op: &mut impl Operator,
    max_iter: usize,
    r: &[f64],
    gamma: &mut [f64],
    s: &SolverSettings,
    memory: &mut SolverMemory,
) -> Outcome {
    let size = op.size();
    let mut out = Outcome::default();
    if size == 0 {
        return out;
    }
    let (sigma_max, gam, m) = (0.9999, 0.1, 10);
    let gdiff = 1. / (size as f64).powi(2);
    out.residual = 10e30;
    let mut f_hist = vec![0.; max_iter + 1];
    let mut temp = vec![0.; size];
    let mut ad_k = vec![0.; size];
    let mut d_k = vec![0.; size];
    let mut alpha = 0.0001;
    if s.cache_step_length {
        alpha = memory.step_lengths[slot(s.solver_mode)];
    } else if s.use_power_iteration {
        memory.lambda_max = largest_eigenvalue(op, &mut temp, memory, s);
        alpha = 1.95 / memory.lambda_max;
    }
    let mut x = gamma.to_vec();
    let mut x_candidate = gamma.to_vec();
    op.product(&x, &mut temp);
    let mut g: Vec<f64> = (0..size).map(|i| temp[i] - r[i]).collect();
    f_hist[0] = 0.5 * redux(size, |i| (g[i] - r[i]) * x[i]);
    let mut current = 0;
    while current < max_iter {
        for i in 0..size {
            temp[i] = x[i] - alpha * g[i];
        }
        op.project(&mut temp);
        for i in 0..size {
            d_k[i] = temp[i] - x[i];
        }
        let mut f_max = -10e29;
        for h in 1..=current.min(m) {
            f_max = cmax(f_max, f_hist[current - h]);
        }
        op.product(&d_k, &mut ad_k);
        let ad_dot_d = dot(&ad_k, &d_k);
        let xi = (f_max - f_hist[current]) / ad_dot_d;
        let beta_bar = -dot(&g, &d_k) / ad_dot_d;
        let beta_tilde = gam * beta_bar + (gam * gam * beta_bar * beta_bar + 2. * xi).sqrt();
        let beta_k = cmin(sigma_max, beta_tilde);
        for i in 0..size {
            x[i] += beta_k * d_k[i];
            g[i] += beta_k * ad_k[i];
        }
        f_hist[current + 1] = 0.5 * redux(size, |i| (g[i] - r[i]) * x[i]);
        alpha = dot(&d_k, &d_k) / ad_dot_d;
        for i in 0..size {
            temp[i] = x[i] - gdiff * g[i];
        }
        op.project(&mut temp);
        for i in 0..size {
            temp[i] = (x[i] - temp[i]) / -gdiff;
        }
        let g_proj_norm = norm(&temp);
        if g_proj_norm < out.residual {
            out.residual = g_proj_norm;
            out.objective = f_hist[current + 1];
            x_candidate.copy_from_slice(&x);
        }
        out.maxd_hist.push(out.residual);
        out.maxdeltalambda_hist.push(out.objective);
        out.performed += 1;
        if out.residual < s.tol_speed {
            break;
        }
        current += 1;
    }
    memory.step_lengths[slot(s.solver_mode)] = alpha;
    out.iterations = current;
    gamma.copy_from_slice(&x_candidate);
    out
}

/// ChSolverMulticoreCG::Solve: unprojected conjugate gradients with a
/// restart every 100 iterations and the fixed tolerance 1e-4 on the
/// largest norm of three consecutive residual entries. A partial last
/// triple counts its missing entries as zero; the compiled code reads past
/// the end of the vector there.
fn cg(op: &mut impl Operator, max_iter: usize, b: &[f64], x: &mut [f64]) -> Outcome {
    let size = op.size();
    let mut out = Outcome::default();
    let mut r = vec![0.; size];
    let mut q = vec![0.; size];
    let mut s = vec![0.; size];
    let mut rho_old = f64::MAX;
    let tolerance = 1e-4;
    let convergence_norm = |r: &[f64]| {
        let mut result = 0_f64;
        for c in r.chunks(3) {
            let v = [c[0], *c.get(1).unwrap_or(&0.), *c.get(2).unwrap_or(&0.)];
            result = cmax(result, (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt());
        }
        result
    };
    let mut iterations = 0;
    loop {
        let restart = iterations == 0 || iterations % 100 == 0;
        if restart {
            op.product(x, &mut q);
            for i in 0..size {
                r[i] = b[i] - q[i];
            }
        }
        let norm_r = convergence_norm(&r);
        if norm_r <= tolerance || iterations == max_iter {
            break;
        }
        let rho = dot(&r, &r);
        for i in 0..size {
            s[i] = if restart {
                r[i]
            } else {
                rho / rho_old * s[i] + r[i]
            };
        }
        op.product(&s, &mut q);
        let s_dot_q = dot(&s, &q);
        let alpha = if s_dot_q != 0. {
            rho / s_dot_q
        } else {
            f64::MAX
        };
        for i in 0..size {
            x[i] += alpha * s[i];
            r[i] += -alpha * q[i];
        }
        rho_old = rho;
        iterations += 1;
        out.performed = iterations;
    }
    out
}

// Keep the ordinary reduction order for well-scaled systems. When the
// sum of squares is outside the normal range, scale before squaring.
fn minres_norm(x: &[f64]) -> f64 {
    let squared = dot(x, x);
    if squared.is_normal() {
        return squared.sqrt();
    }
    x.iter().fold(0., |h, &v| crate::math::hypot(h, v))
}

fn minres_residual(
    op: &mut impl Operator,
    x: &[f64],
    b: &[f64],
    work: &mut [f64],
    norm_r0: f64,
) -> f64 {
    op.product(x, work);
    for (r, &rhs) in work.iter_mut().zip(b) {
        *r = rhs - *r;
    }
    minres_norm(work) / norm_r0
}

/// ChSolverMulticoreMinRes::Solve: unprojected MINRES with the relative
/// residual as the exit test.
fn minres(
    op: &mut impl Operator,
    max_iter: usize,
    mb: &[f64],
    x: &mut [f64],
    s_: &SolverSettings,
) -> Outcome {
    let size = op.size();
    let mut out = Outcome::default();
    if size == 0 {
        return out;
    }
    let mut v_hat = vec![0.; size];
    op.product(x, &mut v_hat);
    for i in 0..size {
        v_hat[i] = mb[i] - v_hat[i];
    }
    let mut beta = minres_norm(&v_hat);
    let mut w = vec![0.; size];
    let mut w_old = w.clone();
    let mut w_oold;
    let mut v = vec![0.; size];
    let mut v_old;
    let mut av = vec![0.; size];
    let mut eta = beta;
    let mut norm_rmr = beta;
    let norm_r0 = beta;
    let (mut c, mut c_old, mut s_old, mut s) = (1_f64, 1_f64, 0_f64, 0_f64);
    if beta == 0. {
        return out;
    }
    out.residual = 1.;
    if out.residual < s_.tol_speed {
        return out;
    }
    let mut candidate = vec![0.; size];
    let mut current = 0;
    while current < max_iter {
        if !beta.is_finite() {
            break;
        }
        v_old = v.clone();
        for i in 0..size {
            v[i] = if beta < f64::MIN_POSITIVE {
                v_hat[i] / beta
            } else {
                1. / beta * v_hat[i]
            };
        }
        op.product(&v, &mut av);
        let alpha = dot(&v, &av);
        for i in 0..size {
            v_hat[i] = av[i] - alpha * v[i];
            v_hat[i] -= beta * v_old[i];
        }
        let beta_old = beta;
        beta = minres_norm(&v_hat);
        let c_oold = c_old;
        c_old = c;
        let s_oold = s_old;
        s_old = s;
        let r1_hat = c_old * alpha - c_oold * s_old * beta_old;
        let scale = r1_hat.abs().max(beta);
        let pivot = if scale >= f64::MIN_POSITIVE.sqrt() && scale < (f64::MAX / 2.).sqrt() {
            (r1_hat * r1_hat + beta * beta).sqrt()
        } else {
            crate::math::hypot(r1_hat, beta)
        };
        if !pivot.is_finite() || pivot == 0. {
            break;
        }
        let r1 = 1. / pivot;
        if !r1.is_finite() {
            break;
        }
        let r2 = s_old * alpha + c_oold * c_old * beta_old;
        let r3 = s_oold * beta_old;
        c = r1_hat * r1;
        s = beta * r1;
        w_oold = std::mem::replace(&mut w_old, w.clone());
        for i in 0..size {
            w[i] = v[i] - r3 * w_oold[i];
            w[i] -= r2 * w_old[i];
            w[i] *= r1;
            candidate[i] = x[i] + c * eta * w[i];
        }
        if !candidate.iter().all(|v| v.is_finite()) {
            break;
        }
        norm_rmr *= s.abs();
        eta *= -s;
        out.residual = norm_rmr / norm_r0;
        // Verify a predicted success before exposing the new multipliers.
        if out.residual < s_.tol_speed || out.residual == 0. || beta == 0. {
            let actual = minres_residual(op, &candidate, mb, &mut av, norm_r0);
            if !actual.is_finite() {
                break;
            }
            if actual == 0. || actual < s_.tol_speed {
                if out.residual == 0. || actual == 0. {
                    out.residual = actual;
                }
                x.copy_from_slice(&candidate);
                out.end_iteration(out.residual, 0., s_);
                out.iterations = current;
                return out;
            }
            out.residual = actual;
        }
        x.copy_from_slice(&candidate);
        if beta == 0. {
            break;
        }
        out.end_iteration(out.residual, 0., s_);
        current += 1;
    }
    if current < max_iter {
        // A breakdown returns the limit and the residual of the last
        // finite iterate, even when no update could be committed.
        let actual = minres_residual(op, x, mb, &mut av, norm_r0);
        out.residual = if actual.is_finite() { actual } else { f64::MAX };
        out.end_iteration(out.residual, 0., s_);
    }
    out.iterations = max_iter;
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stabilization_solves_the_bilateral_rows_alone() {
        // One bilateral row and one free row of a 3-DOF container on
        // column 0: PerformStabilization passes only the bilateral segment
        // of R_full and gamma to MINRES (ChIterativeSolverMulticore.cpp:
        // 256-261), whose product ChSchurProductBilateral leaves out the
        // other rows, so the container row keeps its impulse and neither
        // it nor its right-hand side plays a part.
        let nodes = NodeRows {
            free: 1,
            particles: 1,
            ..NodeRows::default()
        };
        let d_t = [(0, 0, 2.), (1, 0, 1.)];
        let m_inv_d = [(0, 0, 2.), (0, 1, 1.)];
        let p = SchurProblem::with_nodes(Mode::Normal, &[], 1, nodes, 1, &d_t, &m_inv_d, &[0., 0.])
            .unwrap();
        let alone =
            SchurProblem::with_bilaterals(Mode::Normal, &[], 1, 1, &d_t[..1], &m_inv_d[..1], &[0.])
                .unwrap();
        let s = SolverSettings::default();
        let mut gamma = [0., 7.];
        let out = p.stabilize(10, &[1., 5.], &mut gamma, &s).unwrap();
        let mut single = [0.];
        let one = alone.stabilize(10, &[1.], &mut single, &s).unwrap();
        assert_eq!(gamma, [single[0], 7.]);
        assert_eq!(gamma[0], 0.25);
        assert_eq!(out.performed, one.performed);
        assert_eq!(out.residual, one.residual);
    }
}
