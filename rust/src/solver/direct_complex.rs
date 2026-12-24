//! ChDirectSolverLScomplex with ChSolverSparseComplexLU and ChSolverSparseComplexQR (Alessandro Tasora, Project Chrono,
//! BSD-3-Clause): direct solvers of `A x = b` with complex coefficients, for shift-and-invert eigenvalue iterations.
use super::direct::{
    error_message, general, norm, ComputationInfo, DirectKind, QrFactor, DIRECT_LS_MAX_ENTRIES,
};
use crate::linear::{ComplexLu, LinearError};
use crate::sparsity::SparseMatrix;
use std::fmt::Write;

#[derive(Clone, Debug)]
enum Factor {
    None,
    Lu(ComplexLu),
    // Of the real matrix with the block [[a, -b], [b, a]] for each coefficient a + ib.
    Qr(QrFactor),
}

/// ChDirectSolverLScomplex. Fill the matrix with [Self::set_matrix], factor it with [Self::setup], then call
/// [Self::solve] for each right-hand side. Real and imaginary parts are separate slices.
#[derive(Clone, Debug)]
pub struct ComplexDirectLs {
    kind: DirectKind,
    matrix: Option<SparseMatrix>,
    factor: Factor,
    solution: [Vec<f64>; 2],
    info: ComputationInfo,
    log: String,
    /// Describe each call in [Self::log].
    pub verbose: bool,
    /// Text of the set-up as compiled: `n = 0`, since C++ never sets the size.
    pub compiled_quirks: bool,
}

impl ComplexDirectLs {
    /// ChSolverSparseComplexLU or ChSolverSparseComplexQR without a matrix.
    pub fn new(kind: DirectKind) -> Self {
        Self {
            kind,
            matrix: None,
            factor: Factor::None,
            solution: [vec![], vec![]],
            info: ComputationInfo::Success,
            log: String::new(),
            verbose: false,
            compiled_quirks: false,
        }
    }
    pub fn kind(&self) -> DirectKind {
        self.kind
    }

    /// A.
    pub fn matrix(&self) -> Option<&SparseMatrix> {
        self.matrix.as_ref()
    }
    /// Fill A with a complex square matrix. The factors of the previous matrix are dropped.
    pub fn set_matrix(&mut self, matrix: SparseMatrix) -> Result<(), LinearError> {
        if !matrix.is_complex() || matrix.rows() != matrix.columns() {
            return Err(LinearError::InvalidInput);
        }
        self.matrix = Some(matrix);
        self.factor = Factor::None;
        Ok(())
    }

    /// Setup: factor the matrix. A singular matrix gives [LinearError::RankDeficient] from the LU; the QR then solves in the
    /// least-squares sense.
    pub fn setup(&mut self) -> Result<(), LinearError> {
        let matrix = self.matrix.as_ref().ok_or(LinearError::InvalidInput)?;
        let nonzeros = matrix.entries().len();
        let size = if self.compiled_quirks {
            0
        } else {
            matrix.rows()
        };
        let result = self.factorize_matrix();
        self.info = if result.is_ok() {
            ComputationInfo::Success
        } else {
            ComputationInfo::NumericalIssue
        };
        self.log.clear();
        if self.verbose {
            let _ = writeln!(self.log, " Solver Setup()  n = {size}  nnz = {nonzeros}");
        }
        if result.is_err() {
            let _ = writeln!(
                self.log,
                "Solver SetupCurrent() failed\n{}",
                self.error_message()
            );
        }
        result
    }

    /// FactorizeMatrix.
    fn factorize_matrix(&mut self) -> Result<(), LinearError> {
        self.factor = Factor::None;
        let matrix = self.matrix.as_ref().ok_or(LinearError::InvalidInput)?;
        let n = matrix.rows();
        self.factor = match self.kind {
            DirectKind::SparseLu => {
                let lu =
                    ComplexLu::from_triplets_with_limit(n, matrix.entries(), DIRECT_LS_MAX_ENTRIES);
                Factor::Lu(lu.map_err(|error| match error {
                    LinearError::NumericalBreakdown => LinearError::RankDeficient,
                    other => other,
                })?)
            }
            DirectKind::SparseQr => {
                let entries: Vec<_> = matrix
                    .entries()
                    .flat_map(|(i, j, a, b)| {
                        let (r, c) = (2 * i, 2 * j);
                        [(r, c, a), (r, c + 1, -b), (r + 1, c, b), (r + 1, c + 1, a)]
                    })
                    .filter(|e| e.2 != 0.)
                    .collect();
                Factor::Qr(QrFactor::new(2 * n, &entries, DIRECT_LS_MAX_ENTRIES)?)
            }
        };
        Ok(())
    }

    /// Solve with the factors of the last [Self::setup]. The result is [Self::solution].
    pub fn solve(&mut self, real: &[f64], imaginary: &[f64]) -> Result<(), LinearError> {
        let n = self.matrix.as_ref().map_or(0, SparseMatrix::rows);
        if real.len() != n
            || imaginary.len() != n
            || real.iter().chain(imaginary).any(|v| !v.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        self.solution = match &self.factor {
            Factor::None => return Err(LinearError::InvalidInput),
            Factor::Lu(lu) => {
                let (x, y) = lu.solve(real, imaginary)?;
                [x, y]
            }
            Factor::Qr(qr) => {
                let rhs: Vec<f64> = real
                    .iter()
                    .zip(imaginary)
                    .flat_map(|(&a, &b)| [a, b])
                    .collect();
                let x = qr.solve(&rhs)?;
                [0, 1].map(|part| x[part..].iter().step_by(2).copied().collect())
            }
        };
        self.log.clear();
        if self.verbose {
            let residual = general(self.residual_norm(real, imaginary).unwrap_or(f64::NAN));
            let _ = writeln!(self.log, " Solver  |residual| = {residual}\n");
        }
        Ok(())
    }

    /// x of the last solve: the real and the imaginary parts.
    pub fn solution(&self) -> [&[f64]; 2] {
        [&self.solution[0], &self.solution[1]]
    }
    /// The QR found dependent columns: the solution is the least-squares solution of least norm.
    pub fn is_rank_deficient(&self) -> bool {
        matches!(&self.factor, Factor::Qr(qr) if qr.is_rank_deficient())
    }
    /// Euclidean norm of `b - A x` for the last solution.
    pub fn residual_norm(&self, real: &[f64], imaginary: &[f64]) -> Option<f64> {
        let matrix = self.matrix.as_ref()?;
        let [x, y] = self.solution();
        if [real.len(), imaginary.len(), x.len()] != [matrix.rows(); 3] {
            return None;
        }
        let (mut re, mut im) = (real.to_vec(), imaginary.to_vec());
        for (i, j, a, b) in matrix.entries() {
            re[i] -= a * x[j] - b * y[j];
            im[i] -= a * y[j] + b * x[j];
        }
        Some(norm(re.into_iter().chain(im)))
    }
    /// The status of the last set-up, as Eigen reports it.
    pub fn computation_info(&self) -> ComputationInfo {
        self.info
    }
    /// PrintErrorMessage of the solver for the last status.
    pub fn error_message(&self) -> &'static str {
        error_message(self.kind, self.info)
    }
    /// The text that C++ prints during the last call.
    pub fn log(&self) -> &str {
        &self.log
    }
}
