//! Direct sparse solves with the factor/solve split of Chrono's
//! ChSolverSparseLU, by one left-looking elimination with row pivoting.
//! [CsrMatrix::factor_lu] keeps the natural column order and partial
//! pivoting; [CsrMatrix::factor_lu_ordered] first applies a fill-reducing
//! symmetric order, as Eigen's SparseLU applies COLAMD.
use super::{CsrMatrix, LinearError};

mod direct;
mod left;
mod order;
pub use direct::{DirectSolution, DirectSolver, FactorReport};
pub use order::minimum_degree_order;
mod solve;

/// Threshold of the diagonal pivot of [CsrMatrix::factor_lu_ordered]: the
/// diagonal entry stays the pivot while its magnitude is at least this
/// fraction of the largest candidate of its column, which keeps the
/// fill-reducing order and bounds the growth of each step by its inverse.
/// The value of UMFPACK's symmetric strategy: the rows of the slopes of
/// ANCF nodes are some 100 times smaller than those of their positions,
/// and a threshold of 0.1 there picks off-diagonal pivots that triple the
/// fill of a shell mesh.
pub const ORDERED_PIVOT_THRESHOLD: f64 = 1e-3;

/// A zero-diagonal row may be ordered after its neighbours ([CsrMatrix::factor_lu_ordered]) when the diagonal of
/// each neighbour is at least this multiple of their coupling. That is the condition under which the neighbour's
/// diagonal stays the pivot of its own column. A stricter rule would leave out the joints of light bodies, whose
/// inertia is much smaller than the lever arms of the joints.
pub const DEFERRED_DOMINANCE: f64 = ORDERED_PIVOT_THRESHOLD;

/// Reusable LU factors of a real square matrix. The original matrix may
/// be dropped once factorization succeeds.
#[derive(Clone, Debug)]
pub struct SparseLu {
    // P A = L U, L with an implicit unit diagonal; row i of P A is row
    // permutation[i] of the (reordered) matrix.
    factors: left::Columns,
    permutation: Vec<usize>,
    // Symmetric order: row and column `k` of the factored matrix are row
    // and column `order[k]` of the input. Empty for the natural order.
    order: Vec<usize>,
}

impl SparseLu {
    /// Number of equations.
    pub fn size(&self) -> usize {
        self.permutation.len()
    }

    /// Number of stored nonzeros, excluding the implicit unit diagonal of L.
    pub fn stored_entries(&self) -> usize {
        self.factors.stored_entries()
    }

    /// The pivot of step `i` (the diagonal entry of U).
    fn pivot(&self, i: usize) -> f64 {
        self.factors.diagonal[i]
    }
}

impl CsrMatrix {
    /// Factor a nonempty square matrix using sparse Gaussian elimination
    /// in the natural column order with partial row pivoting.
    /// Use [Self::factor_lu_with_limit] when fill-in may exhaust memory.
    pub fn factor_lu(&self) -> Result<SparseLu, LinearError> {
        self.factor_lu_with_limit(usize::MAX)
    }

    /// Bound the number of stored factor entries, including fill-in.
    /// Index structures and temporary workspace are separate.
    pub fn factor_lu_with_limit(&self, max_entries: usize) -> Result<SparseLu, LinearError> {
        if self.offsets.len() <= 1 {
            return Err(LinearError::InvalidInput);
        }
        let pivoting = left::Pivoting {
            tolerance: 0.,
            diagonal: None,
        };
        if self.values.len() > max_entries {
            return Err(LinearError::StorageLimit);
        }
        let columns = left::Compressed::columns_of(self, None)?;
        left::factor_left(&columns, max_entries, 0, pivoting, None)?
            .ok_or(LinearError::NumericalBreakdown)
    }

    /// A square matrix from compressed rows: `offsets` of `n + 1`
    /// ascending row starts from zero, strictly ascending `columns` below
    /// `n` in each row, and finite `values`, explicit zeros included.
    pub fn from_sorted_parts(
        offsets: Vec<usize>,
        columns: Vec<usize>,
        values: Vec<f64>,
    ) -> Result<Self, LinearError> {
        let n = offsets
            .len()
            .checked_sub(1)
            .ok_or(LinearError::InvalidInput)?;
        if offsets[0] != 0 || offsets[n] != columns.len() || columns.len() != values.len() {
            return Err(LinearError::InvalidInput);
        }
        for span in offsets.windows(2) {
            let row = columns
                .get(span[0]..span[1])
                .ok_or(LinearError::InvalidInput)?;
            if row.windows(2).any(|pair| pair[0] >= pair[1]) || row.last().is_some_and(|&j| j >= n)
            {
                return Err(LinearError::InvalidEntry);
            }
        }
        if values.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::InvalidEntry);
        }
        Ok(Self {
            offsets,
            columns,
            values,
        })
    }

    /// The rows that the deferred order places after their neighbours: a zero diagonal, and couplings that no neighbour's
    /// diagonal is smaller than ([DEFERRED_DOMINANCE] times the coupling). The columns of those neighbours then keep
    /// their diagonal pivots, and the deferred row receives its diagonal from them. A zero-diagonal row coupled to a
    /// smaller diagonal (a light node held by a joint) is taken as an off-diagonal pivot by that neighbour's column in
    /// any order, and deferring it gains nothing.
    fn deferred_rows(&self) -> Vec<bool> {
        let n = self.offsets.len() - 1;
        let diagonal: Vec<f64> = (0..n).map(|i| self.entry(i, i).abs()).collect();
        let mut deferred: Vec<bool> = diagonal.iter().map(|&d| d == 0.).collect();
        for i in 0..n {
            for k in self.offsets[i]..self.offsets[i + 1] {
                let (j, coupling) = (self.columns[k], DEFERRED_DOMINANCE * self.values[k].abs());
                if diagonal[j] < coupling {
                    deferred[i] = false;
                }
                if diagonal[i] < coupling {
                    deferred[j] = false;
                }
            }
        }
        deferred
    }

    /// Factor a nonempty square matrix after the symmetric approximate
    /// minimum degree order of the pattern of `A + Aᵀ`, with threshold
    /// partial pivoting ([ORDERED_PIVOT_THRESHOLD]) by a left-looking
    /// elimination whose work is proportional to its arithmetic. The
    /// solutions equal those of [Self::factor_lu] up to rounding; the fill,
    /// bounded by `max_entries` stored factor entries, is much smaller for
    /// the matrices of meshes. With zero-diagonal rows that can wait for
    /// their neighbours ([DEFERRED_DOMINANCE]), a second order defers them,
    /// and the order of smaller fill is kept.
    pub fn factor_lu_ordered(&self, max_entries: usize) -> Result<SparseLu, LinearError> {
        let n = self.offsets.len().saturating_sub(1);
        if n == 0 {
            return Err(LinearError::InvalidInput);
        }
        if self.values.len() > max_entries {
            return Err(LinearError::StorageLimit);
        }
        let entries = (0..n).flat_map(|i| {
            self.columns[self.offsets[i]..self.offsets[i + 1]]
                .iter()
                .map(move |&j| (i, j))
        });
        let plain = order::order_and_fill(n, entries.clone(), &[])?;
        let deferred = self.deferred_rows();
        if !deferred.contains(&true) {
            return self.factor_in_order(plain, max_entries);
        }
        // Two orders; the symbolic fill assumes diagonal pivots, which the plain order does not keep for the
        // zero-diagonal rows. The deferred order goes first unless its fill is clearly larger. A try stops at twice
        // its expected entries, and the plain one already where the deferred one is expected to end. The last
        // resort is the plain order with the whole budget, after any failure of a try, so whatever the plain order
        // factors within `max_entries` still factors.
        let later = order::order_and_fill(n, entries, &deferred)?;
        let expected = |fill: usize| fill.saturating_mul(2).saturating_add(n);
        let twice = |fill: usize| expected(fill).saturating_mul(2).min(max_entries);
        let budget = twice(plain.1).min(expected(later.1));
        let mut plain_failure = None;
        if 4 * later.1 > 5 * plain.1 {
            match self.factor_in_order(plain.clone(), budget) {
                Err(error) if budget == max_entries => plain_failure = Some(error),
                Err(_) => {}
                done => return done,
            }
        }
        let budget = twice(later.1);
        if let Ok(lu) = self.factor_in_order(later, budget) {
            return Ok(lu);
        }
        match plain_failure {
            Some(error) => Err(error),
            None => self.factor_in_order(plain, max_entries),
        }
    }

    /// [Self::factor_lu_ordered] in the order `position` (the new place of each variable) with the expected
    /// strictly lower fill `fill`.
    fn factor_in_order(
        &self,
        (position, fill): (Vec<usize>, usize),
        max_entries: usize,
    ) -> Result<SparseLu, LinearError> {
        let n = position.len();
        let mut order = vec![0; n];
        for (i, &k) in position.iter().enumerate() {
            order[k] = i;
        }
        let permuted = left::Compressed::columns_of(self, Some(&position))?;
        let pivoting = left::Pivoting {
            tolerance: 0.,
            diagonal: Some(ORDERED_PIVOT_THRESHOLD),
        };
        let mut lu = left::factor_left(&permuted, max_entries, fill, pivoting, None)?
            .ok_or(LinearError::NumericalBreakdown)?;
        lu.order = order;
        Ok(lu)
    }
}
