//! Direct sparse solves with the factor/solve split of Chrono's
//! ChSolverSparseLU, by one left-looking elimination with row pivoting.
//! [CsrMatrix::factor_lu] keeps the natural column order and partial
//! pivoting; [CsrMatrix::factor_lu_ordered] first applies a fill-reducing
//! symmetric order, as Eigen's SparseLU applies COLAMD.
use super::{CsrMatrix, LinearError};

mod condensed;
pub(crate) use condensed::Condensed;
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

    /// Keep the ordinary order when it fits. For separate finite element components
    /// coupled through rigid bodies, off-diagonal pivots can connect one component
    /// to the next, producing much more fill than the symbolic estimate.
    pub(crate) fn factor_lu_joined(
        &self,
        mesh: std::ops::Range<usize>,
        max_entries: usize,
    ) -> Result<SparseLu, LinearError> {
        match self.factor_lu_ordered(max_entries) {
            Err(LinearError::StorageLimit)
                if !mesh.is_empty() && self.values.len() <= max_entries => {}
            result => return result,
        }
        let n = self.offsets.len() - 1;
        if mesh.end > n {
            return Err(LinearError::InvalidInput);
        }

        let (mut group, components) = self.mesh_components(mesh.clone());
        if components < 2 {
            return Err(LinearError::StorageLimit);
        }

        // Place each component immediately before its attachment rows. Use
        // minimum degree within each group, then the original order for the
        // remaining rigid system. The pivot test and factor budget are unchanged.
        let entries = (0..n).flat_map(|i| {
            self.columns[self.offsets[i]..self.offsets[i + 1]]
                .iter()
                .map(move |&j| (i, j))
        });
        let (degree, _) = order::order_and_fill(n, entries, &self.deferred_rows())?;
        let factor = |group: &[usize], keep_node_order: bool, reverse_components: bool| {
            let mut sequence: Vec<_> = (0..n).collect();
            sequence.sort_unstable_by_key(|&i| {
                if i < mesh.start || group[i] == n {
                    (group[i], 2, i)
                } else {
                    let original = keep_node_order && mesh.contains(&i);
                    (
                        if reverse_components {
                            n - 1 - group[i]
                        } else {
                            group[i]
                        },
                        u8::from(i >= mesh.end),
                        if original { i } else { degree[i] },
                    )
                }
            });
            let mut position = vec![0; n];
            for (k, i) in sequence.into_iter().enumerate() {
                position[i] = k;
            }
            self.factor_in_order((position, 0), max_entries)
        };
        // On a structured web the input node order follows adjacent sections.
        // Keep that order if minimum degree creates too much fill at the
        // interior nodes. The attachments and rigid system stay in place.
        for keep_node_order in [false, true] {
            match factor(&group, keep_node_order, false) {
                Err(LinearError::StorageLimit) => {}
                result => return result,
            }
        }
        // An attachment pivot can fill the next web through a shared body.
        // Try the opposite traversal with the same within-web degree order.
        // Rigid rows stay last. Only a storage failure reaches this retry.
        match factor(&group, false, true) {
            Err(LinearError::StorageLimit) => {}
            result => return result,
        }

        // On long chains, leaving every body until the end can connect many
        // distant webs through off-diagonal pivots. Place a rigid variable
        // just after the last component attached to it, in forward order.
        // Unattached variables and rigid-only constraints still come last.
        for i in 0..mesh.start {
            let last = self.columns[self.offsets[i]..self.offsets[i + 1]]
                .iter()
                .copied()
                .filter(|&j| j >= mesh.start && group[j] != n)
                .map(|j| group[j])
                .max();
            if let Some(component) = last {
                group[i] = component;
            }
        }
        factor(&group, false, false)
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

impl CsrMatrix {
    fn mesh_components(&self, mesh: std::ops::Range<usize>) -> (Vec<usize>, usize) {
        let n = self.offsets.len() - 1;
        // The descriptor stores rigid variables, mesh variables, then constraint rows.
        // Find the components that remain when the rigid variables are taken out.
        // The node blocks and the paired Jacobian blocks have symmetric patterns.
        let mut group = vec![n; n];
        let mut stack = Vec::new();
        let mut components = 0;
        for seed in mesh.clone() {
            if group[seed] != n {
                continue;
            }
            components += 1;
            group[seed] = seed;
            stack.push(seed);
            while let Some(i) = stack.pop() {
                for &j in &self.columns[self.offsets[i]..self.offsets[i + 1]] {
                    if j >= mesh.start && group[j] == n {
                        group[j] = seed;
                        stack.push(j);
                    }
                }
            }
        }

        (group, components)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coupled_mesh_fallback_respects_the_same_storage_limit() {
        // Two light, two-node webs join the same rigid pair in opposite directions.
        let k = 1e-4;
        let mut entries = vec![(0, 0, 1.), (1, 1, 1.)];
        for q in [2, 4] {
            entries.extend([(q, q + 1, -k), (q + 1, q, -k)]);
        }
        for (q, body) in [(2, 0), (3, 1), (4, 1), (5, 0)] {
            let row = q + 4;
            entries.extend([
                (q, q, 2. * k),
                (q, row, 1.),
                (row, q, 1.),
                (body, row, -1.),
                (row, body, -1.),
            ]);
        }
        let a = CsrMatrix::from_triplets(10, entries).unwrap();
        let standard = a.factor_lu_ordered(64).unwrap();
        let joined = a.factor_lu_joined(2..6, 64).unwrap();
        let rhs = [1., 2., 0., 3. * k, 3. * k, 0., 0., 0., 0., 0.];
        assert_eq!(joined.stored_entries(), standard.stored_entries());
        assert_eq!(joined.solve(&rhs).unwrap(), standard.solve(&rhs).unwrap());
        // The ordinary order takes 46 entries. The two separate webs take 36.
        let cap = 36;
        assert!(matches!(
            a.factor_lu_ordered(cap),
            Err(LinearError::StorageLimit)
        ));
        assert!(matches!(
            a.factor_lu_joined(2..2, cap),
            Err(LinearError::StorageLimit)
        ));
        let fallback = a.factor_lu_joined(2..6, cap).unwrap();
        assert!(fallback.stored_entries() <= cap);
        for (x, expected) in fallback
            .solve(&rhs)
            .unwrap()
            .iter()
            .zip([1., 2., 1., 2., 2., 1., 0., 0., 0., 0.])
        {
            assert!((x - expected).abs() < 1e-12);
        }
        assert!(matches!(
            a.factor_lu_joined(2..6, cap - 1),
            Err(LinearError::StorageLimit)
        ));
    }

    #[test]
    fn coupled_mesh_preserves_node_order_when_degree_order_exceeds_storage() {
        // Two 3×2 grids with two coordinates per node join the same rigid pair.
        // The end nodes are constrained in a rotated basis.
        let mut entries: Vec<_> = (0..4).map(|i| (i, i, 1.)).collect();
        for web in 0..2 {
            for node in 0..6 {
                let q = 4 + 12 * web + 2 * node;
                for i in 0..2 {
                    for j in 0..2 {
                        let k = if i == j { 1e-5 } else { 5e-6 };
                        entries.push((q + i, q + j, 5. * k));
                        if node < 4 {
                            entries.extend([(q + i, q + 4 + j, -k), (q + 4 + j, q + i, -k)]);
                        }
                        if node % 2 == 0 {
                            entries.extend([(q + i, q + 2 + j, -k), (q + 2 + j, q + i, -k)]);
                        }
                    }
                }
            }
            // Attach the first and last pair of nodes to opposite bodies.
            for (end, first) in [4, 12].into_iter().enumerate() {
                let body = 2 * ((web + end) % 2);
                for coordinate in 0..4 {
                    let row = 28 + 8 * web + 4 * end + coordinate;
                    let q = first + 12 * web + coordinate;
                    entries.extend([(q, row, 1.), (row, q, 1.)]);
                    let rotation = [[0.8, 0.6], [-0.6, 0.8]];
                    for (j, v) in rotation[coordinate % 2].into_iter().enumerate() {
                        entries.extend([(body + j, row, v), (row, body + j, v)]);
                    }
                }
            }
        }
        let mut rhs = [0.; 44];
        for &(i, j, v) in &entries {
            rhs[i] += v * (j + 1) as f64;
        }
        let a = CsrMatrix::from_triplets(44, entries).unwrap();
        // The component ordering by degree needs 393 entries.
        let lu = a.factor_lu_joined(4..28, 386).unwrap();
        assert_eq!(lu.stored_entries(), 386);
        for (j, v) in lu.solve(&rhs).unwrap().iter().enumerate() {
            assert!((v - (j + 1) as f64).abs() < 1e-8);
        }
        assert!(matches!(
            a.factor_lu_joined(4..28, 385),
            Err(LinearError::StorageLimit)
        ));
    }

    #[test]
    fn attached_body_columns_can_follow_their_last_web() {
        // Three light webs join three bodies in a loop. Each endpoint
        // constrains two coordinates in the corresponding body frame.
        let mut entries: Vec<_> = (0..6).map(|i| (i, i, 1.)).collect();
        for web in 0..3 {
            let rotation = if web == 1 {
                [[0.6, -0.8], [0.8, 0.6]]
            } else {
                [[0.8, 0.6], [-0.6, 0.8]]
            };
            for end in 0..2 {
                let first = 6 + 4 * web + 2 * end;
                let body = 2 * ((web + end) % 3);
                for (i, axes) in rotation.iter().enumerate() {
                    let q = first + i;
                    let row = q + 12;
                    entries.extend([(q, row, 1.), (row, q, 1.)]);
                    for (j, &value) in axes.iter().enumerate() {
                        let k = if i == j { 1e-4 } else { 5e-5 };
                        entries.push((q, first + j, 5. * k));
                        if end == 0 {
                            entries.extend([(q, first + 2 + j, -k), (first + 2 + j, q, -k)]);
                        }
                        entries.extend([(body + j, row, value), (row, body + j, value)]);
                    }
                }
            }
        }
        let mut rhs = [0.; 30];
        for &(i, j, v) in &entries {
            rhs[i] += v * (j + 1) as f64;
        }
        let a = CsrMatrix::from_triplets(30, entries).unwrap();
        // The previous orders require at least 204 stored entries.
        let lu = a.factor_lu_joined(6..18, 203).unwrap();
        assert_eq!(lu.stored_entries(), 203);
        for (j, v) in lu.solve(&rhs).unwrap().iter().enumerate() {
            assert!((v - (j + 1) as f64).abs() < 1e-11);
        }
        assert!(matches!(
            a.factor_lu_joined(6..18, 202),
            Err(LinearError::StorageLimit)
        ));
    }
}
