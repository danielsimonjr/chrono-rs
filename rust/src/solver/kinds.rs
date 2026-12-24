//! ChSolver::Type with the queries of the solver hierarchy, and the debugging checks of ChIterativeSolver.
use crate::descriptor::{output, Diagnostic, SystemDescriptor};
use crate::linear::LinearError;

/// ChSolver::Type. The queries answer IsIterative, IsDirect, AsIterative, AsDirect and SolveRequiresMatrix of the C++
/// class with this type; a solver of this crate is a separate Rust type, so the casts are these queries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolverType {
    /// Projected successive over-relaxation.
    Psor,
    /// Removed in Chrono, which uses PSOR for it.
    Pssor,
    /// Projected Jacobi.
    PJacobi,
    /// Removed in Chrono, which uses MINRES for it.
    Pminres,
    /// Barzilai-Borwein.
    BarzilaiBorwein,
    /// Accelerated projected gradient descent.
    Apgd,
    /// Alternating direction method of multipliers.
    Admm,
    /// Sparse LU ([super::DirectLs]).
    SparseLu,
    /// Sparse QR ([super::DirectLs]).
    SparseQr,
    /// Pardiso MKL.
    PardisoMkl,
    /// MUMPS.
    Mumps,
    /// Generalized minimal residual.
    Gmres,
    /// Minimal residual.
    Minres,
    /// Stabilized bi-conjugate gradient.
    Bicgstab,
    /// ChSolver::GetType of a class without its own type.
    Custom,
}

impl SolverType {
    /// Every type, in the order of the C++ enumeration.
    pub const ALL: [Self; 15] = [
        Self::Psor,
        Self::Pssor,
        Self::PJacobi,
        Self::Pminres,
        Self::BarzilaiBorwein,
        Self::Apgd,
        Self::Admm,
        Self::SparseLu,
        Self::SparseQr,
        Self::PardisoMkl,
        Self::Mumps,
        Self::Gmres,
        Self::Minres,
        Self::Bicgstab,
        Self::Custom,
    ];

    /// ChSolver::GetTypeAsString.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Psor => "PSOR",
            Self::Pssor => "PSSOR",
            Self::PJacobi => "PJACOBI",
            Self::Pminres => "PMINRES",
            Self::BarzilaiBorwein => "BARZILAIBORWEIN",
            Self::Apgd => "APGD",
            Self::Admm => "ADMM",
            Self::SparseLu => "SPARSE_LU",
            Self::SparseQr => "SPARSE_QR",
            Self::PardisoMkl => "PARDISO_MKL",
            Self::Mumps => "MUMPS",
            Self::Gmres => "GMRES",
            Self::Minres => "MINRES",
            Self::Bicgstab => "BICGSTAB",
            Self::Custom => "CUSTOM",
        }
    }

    /// The type with this name, as an archive stores it.
    pub fn parse(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|t| t.as_str() == name)
    }

    /// ChSolver::IsIterative: AsIterative then returns the solver. False for [Self::Custom], whose class decides.
    pub const fn is_iterative(self) -> bool {
        !self.is_direct() && !matches!(self, Self::Custom)
    }

    /// ChSolver::IsDirect: AsDirect then returns the solver.
    pub const fn is_direct(self) -> bool {
        matches!(
            self,
            Self::SparseLu | Self::SparseQr | Self::PardisoMkl | Self::Mumps
        )
    }

    /// ChSolver::SolveRequiresMatrix: the solve multiplies by the system matrix, so the matrix blocks must be current.
    /// A direct solver needs them only in its set-up.
    pub const fn solve_requires_matrix(self) -> bool {
        self.is_iterative()
    }
}

/// The four files of ChIterativeSolver::WriteMatrices as text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MatrixDump {
    /// `Z1.dat`: the assembled system matrix as `row column value` lines.
    pub z1: String,
    /// `Z2.dat`: the dense matrix whose columns are the matrix-free products of the unit vectors.
    pub z2: String,
    /// `rhs1.dat`: the right-hand side assembled with the matrix.
    pub rhs1: String,
    /// `rhs2.dat`: the right-hand side of ChSystemDescriptor::BuildDiVector.
    pub rhs2: String,
}

/// Most unknowns of [write_matrices]: Z2 has the square of their number of values.
pub const MAX_DUMP: usize = 1024;

/// ChIterativeSolver::WriteMatrices: the assembled matrix next to the matrix-free one, so that a difference shows a wrong
/// product. The caller stores the text; C++ writes the files in the working directory. `one_indexed` applies to Z1.
/// Refused above [MAX_DUMP] unknowns.
pub fn write_matrices(
    system: &SystemDescriptor,
    one_indexed: bool,
) -> Result<MatrixDump, LinearError> {
    let n = system.active_dofs() + system.active_constraints();
    if n > MAX_DUMP {
        return Err(LinearError::StorageLimit);
    }
    let mut columns = Vec::with_capacity(n);
    let mut unit = vec![0.; n];
    for j in 0..n {
        unit[j] = 1.;
        columns.push(system.product(&unit)?);
        unit[j] = 0.;
    }
    let mut z2 = String::with_capacity(20 * n * n);
    for i in 0..n {
        for (j, column) in columns.iter().enumerate() {
            if j > 0 {
                z2.push(' ');
            }
            output::scientific(&mut z2, column[i]);
        }
        z2.push('\n');
    }
    let rhs = system.diagnostic(Diagnostic::Rhs, one_indexed)?;
    Ok(MatrixDump {
        z1: system.diagnostic(Diagnostic::System, one_indexed)?,
        z2,
        rhs1: rhs.clone(),
        rhs2: rhs,
    })
}

/// ChIterativeSolver::CheckSolution: the Euclidean norms of `Z x - b`, first with the assembled matrix (the value C++
/// returns), then with the matrix-free product. `x` holds the unknowns `(q, -λ)`.
pub fn check_solution(system: &SystemDescriptor, x: &[f64]) -> Result<[f64; 2], LinearError> {
    let b = system.rhs(1.)?;
    if x.len() != b.len() || x.iter().any(|v| !v.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let mut full = vec![0.; b.len()];
    for (i, j, value, _) in system.matrix(1.)?.entries() {
        full[i] += value * x[j];
    }
    let norm = |y: &[f64]| {
        y.iter()
            .zip(&b)
            .fold(0., |r, (y, b)| crate::math::hypot(r, y - b))
    };
    let norms = [norm(&full), norm(&system.product(x)?)];
    if norms.iter().all(|v| v.is_finite()) {
        Ok(norms)
    } else {
        Err(LinearError::NumericalBreakdown)
    }
}
