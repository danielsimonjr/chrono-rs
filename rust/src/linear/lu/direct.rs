//! Portable real sparse direct solver. Reuses Chrono-style pattern learning,
//! then recomputes numeric pivots and fill for every set of input values.
//! No vendor-specific factor format, reordering or rank-deficient solution.
use super::{factor, CsrMatrix, LinearError, SparseLu};
use crate::sparsity::{FixedMatrix, SparsityPattern};

#[derive(Debug)]
pub struct DirectSolver {
    assembly: FixedMatrix,
    assembled: bool,
    max_entries: usize,
    factors: Option<SparseLu>,
}

#[derive(Debug, PartialEq)]
pub struct FactorReport {
    /// Nonzeros of packed LU, excluding unit L diagonal. Zero on rank loss.
    pub stored_entries: usize,
    /// Zero-based columns lacking a pivot above the absolute threshold,
    /// in natural column order after partial row pivoting.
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
        if max_entries == 0 {
            return Err(LinearError::InvalidInput);
        }
        let assembly = SparsityPattern::learn(size, size, pattern)?.apply();
        Ok(Self {
            assembly,
            assembled: false,
            max_entries,
            factors: None,
        })
    }

    pub fn size(&self) -> usize {
        self.assembly.pattern().rows()
    }

    /// Reassemble in the original write order. A malformed assembly preserves
    /// the previous factors. A successful assembly invalidates them, including
    /// when the new matrix is singular or factor storage is exhausted.
    pub fn factor(
        &mut self,
        values: &[f64],
        pivot_tolerance: f64,
    ) -> Result<FactorReport, LinearError> {
        if !pivot_tolerance.is_finite() || pivot_tolerance < 0. {
            return Err(LinearError::InvalidInput);
        }
        self.assembly.assemble(values, false)?;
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
        self.factors = factor::eliminate(
            &a,
            self.max_entries,
            pivot_tolerance,
            Some(&mut null_pivots),
        )?;
        Ok(FactorReport {
            stored_entries: self.factors.as_ref().map_or(0, SparseLu::stored_entries),
            null_pivots,
        })
    }

    /// Solve with the current factors, optionally for the transposed matrix.
    pub fn solve(&self, rhs: &[f64], transpose: bool) -> Result<DirectSolution, LinearError> {
        let lu = self.factors.as_ref().ok_or(LinearError::InvalidInput)?;
        let x = if transpose {
            lu.solve_transpose(rhs)?
        } else {
            lu.solve(rhs)?
        };
        let (residual_inf, backward_error) = self.errors(&x, rhs, transpose)?;
        Ok(DirectSolution {
            x,
            residual_inf,
            backward_error,
        })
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
            for k in span[0]..span[1] {
                let j = p.indices()[k];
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
            return Ok((0., 0.));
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
                    sums[row] += self.assembly.values()[k].abs() / f64::MAX;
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
        Ok((residual, error))
    }
}
