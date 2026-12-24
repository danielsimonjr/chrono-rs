//! Portable real sparse direct solver. Reuses Chrono-style pattern learning,
//! then recomputes numeric pivots and fill for every set of input values.
//! Supports explicit symmetric reorderings and lower-triangle storage.
//! No vendor-specific factor format or rank-deficient solution.
use super::{left, CsrMatrix, LinearError, SparseLu};
use crate::sparsity::{FixedMatrix, SparsityPattern};

#[derive(Debug)]
pub struct DirectSolver {
    assembly: FixedMatrix,
    writes: usize,
    // Lower-triangle writes copied into the upper triangle, in write order.
    mirrors: Vec<usize>,
    // Internal row or column position -> original variable index.
    original: Option<Vec<usize>>,
    assembled: bool,
    max_entries: usize,
    factors: Option<SparseLu>,
}

#[derive(Debug, PartialEq)]
pub struct FactorReport {
    /// Nonzeros of packed LU, excluding unit L diagonal. Zero on rank loss.
    pub stored_entries: usize,
    /// Zero-based columns lacking a pivot above the absolute threshold,
    /// in elimination order, expressed in original input coordinates.
    pub null_pivots: Vec<usize>,
}

#[derive(Debug, PartialEq)]
pub struct DirectSolution {
    pub x: Vec<f64>,
    /// Infinity norm of the residual computed against the assembled input.
    pub residual_inf: f64,
    /// Normwise error `||b-Ax||∞ / (||A||∞ ||x||∞ + ||b||∞)`, zero for 0/0.
    pub backward_error: f64,
}

fn infinity(x: &[f64]) -> f64 {
    x.iter().fold(0_f64, |m, v| m.max(v.abs()))
}

impl DirectSolver {
    /// Analyze the square matrix's zero-based coordinate writes once.
    /// Repeated coordinates accumulate. Explicit zeros retain structural slots.
    /// `max_entries` bounds the numeric LU including fill, excluding workspace.
    pub fn analyze(
        size: usize,
        pattern: &[[usize; 2]],
        max_entries: usize,
    ) -> Result<Self, LinearError> {
        Self::analyze_ordered(size, pattern, max_entries, false, None)
    }

    /// Analyze with an optional simultaneous row and column permutation.
    /// `permutation[i]` is the new zero-based position of variable `i`,
    /// as in MUMPS PERM_IN converted to zero-based indices. This solver
    /// uses those positions directly without symbolic postordering.
    ///
    /// With `symmetric_lower`, supply only entries `row >= column`. Every
    /// off-diagonal write is mirrored, including duplicates. The LU storage
    /// budget applies to the expanded matrix including fill. This supports
    /// symmetric indefinite equations via ordinary partial-pivot LU.
    /// Solutions, diagnostics and right-hand sides use original variable IDs.
    pub fn analyze_ordered(
        size: usize,
        pattern: &[[usize; 2]],
        max_entries: usize,
        symmetric_lower: bool,
        permutation: Option<&[usize]>,
    ) -> Result<Self, LinearError> {
        if max_entries == 0 {
            return Err(LinearError::InvalidInput);
        }
        let original = if let Some(order) = permutation {
            if order.len() != size {
                return Err(LinearError::InvalidInput);
            }
            let mut inverse = vec![size; size];
            for (i, &k) in order.iter().enumerate() {
                if k >= size || inverse[k] != size {
                    return Err(LinearError::InvalidInput);
                }
                inverse[k] = i;
            }
            Some(inverse)
        } else {
            None
        };
        let mut mirrors = Vec::new();
        let assembly = if symmetric_lower || permutation.is_some() {
            let mut positions = Vec::with_capacity(pattern.len());
            for (k, &[row, col]) in pattern.iter().enumerate() {
                if row >= size || col >= size || (symmetric_lower && row < col) {
                    return Err(LinearError::InvalidEntry);
                }
                if symmetric_lower && row != col {
                    mirrors.push(k);
                }
                positions.push(permutation.map_or([row, col], |p| [p[row], p[col]]));
            }
            for &k in &mirrors {
                let [row, col] = positions[k];
                positions.push([col, row]);
            }
            SparsityPattern::learn(size, size, &positions)?.apply()
        } else {
            SparsityPattern::learn(size, size, pattern)?.apply()
        };
        Ok(Self {
            assembly,
            writes: pattern.len(),
            mirrors,
            original,
            assembled: false,
            max_entries,
            factors: None,
        })
    }

    pub fn size(&self) -> usize {
        self.assembly.pattern().rows()
    }

    fn original_id(&self, i: usize) -> usize {
        self.original.as_ref().map_or(i, |ids| ids[i])
    }

    /// Return the original row selected at each numeric LU pivot, after
    /// the requested symbolic reordering. Unavailable without valid factors.
    pub fn pivot_rows(&self) -> Option<Vec<usize>> {
        let lu = self.factors.as_ref()?;
        Some(
            lu.permutation
                .iter()
                .map(|&i| self.original_id(i))
                .collect(),
        )
    }

    /// Return `(sign, ln(abs(det(A))))` without forming a potentially
    /// overflowing product. A simultaneous row and column reordering has
    /// positive net sign. Each numeric row swap negates the determinant.
    pub fn signed_log_determinant(&self) -> Option<(i8, f64)> {
        let lu = self.factors.as_ref()?;
        let mut sign = 1;
        let mut log = 0.;
        let mut visited = vec![false; self.size()];
        for i in 0..self.size() {
            let value = lu.pivot(i);
            if value < 0. {
                sign = -sign;
            }
            log += value.abs().ln();
            if !visited[i] {
                // A cycle of k rows accounts for k-1 transpositions.
                visited[i] = true;
                let mut j = lu.permutation[i];
                while !visited[j] {
                    sign = -sign;
                    visited[j] = true;
                    j = lu.permutation[j];
                }
            }
        }
        Some((sign, log))
    }

    /// Reassemble in the original write order. A malformed assembly preserves
    /// the previous factors. A successful assembly invalidates them, including
    /// when the new matrix is singular or factor storage is exhausted.
    pub fn factor(
        &mut self,
        values: &[f64],
        pivot_tolerance: f64,
    ) -> Result<FactorReport, LinearError> {
        if !pivot_tolerance.is_finite() || pivot_tolerance < 0. || values.len() != self.writes {
            return Err(LinearError::InvalidInput);
        }
        if self.mirrors.is_empty() {
            self.assembly.assemble(values, false)?;
        } else {
            let mut expanded = Vec::with_capacity(values.len() + self.mirrors.len());
            expanded.extend_from_slice(values);
            expanded.extend(self.mirrors.iter().map(|&k| values[k]));
            self.assembly.assemble(&expanded, false)?;
        }
        self.factors = None;
        self.assembled = true;
        let p = self.assembly.pattern();
        // The learned structure is already sorted. Compact only numerical
        // zeros, so that they don't enter LU's active pivot index.
        let mut a = CsrMatrix {
            offsets: vec![0],
            columns: Vec::new(),
            values: Vec::new(),
        };
        for span in p.offsets().windows(2) {
            for k in span[0]..span[1] {
                let value = self.assembly.values()[k];
                if value != 0. {
                    if a.values.len() == self.max_entries {
                        return Err(LinearError::StorageLimit);
                    }
                    a.columns.push(p.indices()[k]);
                    a.values.push(value);
                }
            }
            a.offsets.push(a.values.len());
        }
        let mut null_pivots = Vec::new();
        let pivoting = left::Pivoting {
            tolerance: pivot_tolerance,
            diagonal: None,
        };
        let columns = left::Compressed::columns_of(&a, None)?;
        self.factors = left::factor_left(
            &columns,
            self.max_entries,
            0,
            pivoting,
            Some(&mut null_pivots),
        )?;
        for column in &mut null_pivots {
            *column = self.original_id(*column);
        }
        Ok(FactorReport {
            stored_entries: self.factors.as_ref().map_or(0, SparseLu::stored_entries),
            null_pivots,
        })
    }

    /// Solve with the current factors, optionally for the transposed matrix.
    pub fn solve(&self, rhs: &[f64], transpose: bool) -> Result<DirectSolution, LinearError> {
        self.solve_refined(rhs, transpose, 0, 0.)
            .map(|(result, _)| result)
    }

    /// Iterative refinement using the same LU for residual corrections.
    /// Returns the solution and accepted correction count. Stop once the
    /// normwise backward error reaches `tolerance`, or if a correction
    /// fails to decrease the residual or increases backward error.
    /// The budget may be zero (plain solve) through 100 corrections.
    pub fn solve_refined(
        &self,
        rhs: &[f64],
        transpose: bool,
        max_refinements: usize,
        tolerance: f64,
    ) -> Result<(DirectSolution, usize), LinearError> {
        if max_refinements > 100 || !tolerance.is_finite() || tolerance < 0. {
            return Err(LinearError::InvalidInput);
        }
        let x = self.substitute(rhs, transpose)?;
        let (mut residual, residual_inf, backward_error) = self.residual(&x, rhs, transpose)?;
        let mut best = DirectSolution {
            x,
            residual_inf,
            backward_error,
        };
        let mut accepted = 0;
        while accepted < max_refinements && best.backward_error > tolerance {
            let mut candidate = self.substitute(&residual, transpose)?;
            for (v, &x) in candidate.iter_mut().zip(&best.x) {
                *v += x;
                if !v.is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
            }
            let (next, residual_inf, backward_error) = self.residual(&candidate, rhs, transpose)?;
            if residual_inf >= best.residual_inf || backward_error > best.backward_error {
                break;
            }
            best = DirectSolution {
                x: candidate,
                residual_inf,
                backward_error,
            };
            residual = next;
            accepted += 1;
        }
        Ok((best, accepted))
    }

    fn substitute(&self, rhs: &[f64], transpose: bool) -> Result<Vec<f64>, LinearError> {
        let lu = self.factors.as_ref().ok_or(LinearError::InvalidInput)?;
        let solve = |v: &[f64]| {
            if transpose {
                lu.solve_transpose(v)
            } else {
                lu.solve(v)
            }
        };
        if let Some(ids) = &self.original {
            if rhs.len() != self.size() {
                return Err(LinearError::InvalidInput);
            }
            let mut reordered: Vec<_> = ids.iter().map(|&i| rhs[i]).collect();
            let result = solve(&reordered)?;
            for (&i, value) in ids.iter().zip(result) {
                reordered[i] = value;
            }
            Ok(reordered)
        } else {
            solve(rhs)
        }
    }

    /// Accept consecutive dense right-hand sides, one complete vector at a time.
    pub fn solve_many(
        &self,
        rhs: &[f64],
        transpose: bool,
    ) -> Result<Vec<DirectSolution>, LinearError> {
        if rhs.is_empty() || !rhs.len().is_multiple_of(self.size()) {
            return Err(LinearError::InvalidInput);
        }
        rhs.chunks(self.size())
            .map(|b| self.solve(b, transpose))
            .collect()
    }

    /// Return the residual infinity norm and normwise backward error for
    /// an arbitrary candidate against the most recently assembled matrix.
    pub fn errors(
        &self,
        x: &[f64],
        rhs: &[f64],
        transpose: bool,
    ) -> Result<(f64, f64), LinearError> {
        let (_, residual, error) = self.residual(x, rhs, transpose)?;
        Ok((residual, error))
    }

    fn residual(
        &self,
        x: &[f64],
        rhs: &[f64],
        transpose: bool,
    ) -> Result<(Vec<f64>, f64, f64), LinearError> {
        let n = self.size();
        if !self.assembled
            || x.len() != n
            || rhs.len() != n
            || !x.iter().chain(rhs).all(|x| x.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        let mut sums = vec![0.; n];
        let mut product = vec![0.; n];
        let p = self.assembly.pattern();
        for (i, span) in p.offsets().windows(2).enumerate() {
            let i = self.original_id(i);
            for k in span[0]..span[1] {
                let j = self.original_id(p.indices()[k]);
                let (row, col) = if transpose { (j, i) } else { (i, j) };
                let a = self.assembly.values()[k];
                product[row] += a * x[col];
                sums[row] += a.abs();
            }
        }
        for (r, &b) in product.iter_mut().zip(rhs) {
            *r = b - *r;
            if !r.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        let residual = infinity(&product);
        if residual == 0. {
            return Ok((product, 0., 0.));
        }
        // A finite matrix and product can have a row norm larger than
        // f64::MAX. In that case express the norm as MAX times a small
        // multiplier, summing again only on the exceptional path.
        let mut a = infinity(&sums);
        let mut multiplier = 1.;
        if !a.is_finite() {
            sums.fill(0.);
            for (i, span) in p.offsets().windows(2).enumerate() {
                for k in span[0]..span[1] {
                    let row = if transpose { p.indices()[k] } else { i };
                    sums[self.original_id(row)] += self.assembly.values()[k].abs() / f64::MAX;
                }
            }
            a = f64::MAX;
            multiplier = infinity(&sums);
        }
        let x = infinity(x);
        let b = infinity(rhs);
        let scale = a * x * multiplier + b;
        let error = if scale.is_finite() {
            residual / scale
        } else {
            // Scale both numerator and denominator before multiplying.
            let m = a.max(x).max(b);
            (residual / m / multiplier) / ((a / m) * x + b / m / multiplier)
        };
        Ok((product, residual, error))
    }
}
