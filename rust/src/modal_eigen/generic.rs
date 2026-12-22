//! Generic eigenvalue problems `A x = λ B x` (Chrono `ChGeneralizedEigenSolverKrylovSchur::Solve` and
//! `ChGeneralizedEigenSolverLanczos::Solve`). `B` may be singular: the unknowns that it does not
//! multiply have infinite eigenvalues, which are left out.
use super::{
    complex::{norm, C64},
    krylov_schur::{random_vector, KrylovSchur, Operator},
    lanczos::{find_eigenpairs, Settings},
    search::{KrylovSchurSolver, LanczosSolver, ModalSolution},
    ModalError, SparseMatrix,
};
use crate::distribution::Random;
use crate::linear::{ComplexLu, CsrMatrix};

// Smallest Krylov subspace of the Krylov-Schur search (`m_min_subspace_size`).
const MIN_SUBSPACE_SIZE: usize = 30;

fn check_pencil(a: &SparseMatrix, b: &SparseMatrix) -> Result<usize, ModalError> {
    let n = a.rows();
    if a.cols() != n || b.rows() != n || b.cols() != n {
        return Err(ModalError::InvalidInput);
    }
    Ok(n)
}

// Sort the eigenpairs by increasing magnitude of the eigenvalue (`SortRitzPairs`), keeping the
// order of equal magnitudes.
fn sort_pairs(solution: &mut ModalSolution) {
    let mut order: Vec<usize> = (0..solution.eigenvalues.len()).collect();
    order.sort_by(|&i, &j| {
        solution.eigenvalues[i]
            .abs()
            .total_cmp(&solution.eigenvalues[j].abs())
    });
    solution.eigenvalues = order.iter().map(|&i| solution.eigenvalues[i]).collect();
    solution.eigenvectors = order
        .iter()
        .map(|&i| solution.eigenvectors[i].clone())
        .collect();
}

// x -> (A - σ B)⁻¹ B x on the unknowns that B multiplies (`ReducedShiftInvertOperator`).
struct ReducedShiftInvert<'a> {
    lu: ComplexLu,
    b: &'a SparseMatrix,
    unknowns: &'a [usize],
}

impl ReducedShiftInvert<'_> {
    // The product with all unknowns: for an eigenvector of the operator, one of the problem.
    fn apply_full(&self, x: &[C64]) -> Result<Vec<C64>, ModalError> {
        let mut full = vec![C64::ZERO; self.b.cols()];
        for (&i, &z) in self.unknowns.iter().zip(x) {
            full[i] = z;
        }
        let bx = self.b.multiply_complex(&full);
        let re: Vec<f64> = bx.iter().map(|z| z.re).collect();
        let im: Vec<f64> = bx.iter().map(|z| z.im).collect();
        let (yr, yi) = self
            .lu
            .solve(&re, &im)
            .map_err(|_| ModalError::Factorization)?;
        let y: Vec<C64> = yr
            .into_iter()
            .zip(yi)
            .map(|(a, b)| C64::new(a, b))
            .collect();
        if y.iter().all(|z| z.is_finite()) {
            Ok(y)
        } else {
            Err(ModalError::Factorization)
        }
    }
}

impl Operator for ReducedShiftInvert<'_> {
    fn apply(&mut self, x: &[C64]) -> Result<Vec<C64>, ModalError> {
        let y = self.apply_full(x)?;
        Ok(self.unknowns.iter().map(|&i| y[i]).collect())
    }
}

impl KrylovSchurSolver {
    /// Eigenpairs of `A x = λ B x` with the `num_modes` eigenvalues closest to the complex shift
    /// `sigma`, from the largest eigenvalues `1 / (λ - σ)` of the shift-and-invert operator
    /// (`ChGeneralizedEigenSolverKrylovSchur::Solve`). Only the columns of `B` with a nonzero entry
    /// are unknowns of the iteration, which caps the number of modes; the eigenvectors have all
    /// unknowns and unit norm. Eigenpairs are sorted by increasing `|λ|` when `sort` is set
    /// (`SetSortRitzPairs`), otherwise they come by increasing distance from the shift. A start
    /// vector from a fixed seed replaces the `std::rand` vector of Chrono, so eigenvectors agree up
    /// to a complex factor. A shift at an eigenvalue fails with [ModalError::Factorization].
    pub fn solve(
        &self,
        a: &SparseMatrix,
        b: &SparseMatrix,
        num_modes: usize,
        sigma: C64,
        sort: bool,
    ) -> Result<ModalSolution, ModalError> {
        let size = check_pencil(a, b)?;
        if !sigma.is_finite() || !(self.tolerance > 0.) || self.max_iterations == 0 {
            return Err(ModalError::InvalidInput);
        }
        let mut multiplied = vec![false; size];
        for (_, j, _) in b.entries() {
            multiplied[j] = true;
        }
        let unknowns: Vec<usize> = (0..size).filter(|&i| multiplied[i]).collect();
        let n = unknowns.len();
        let num_modes = num_modes.min(n);
        let mut solution = ModalSolution {
            eigenvalues: Vec::new(),
            eigenvectors: Vec::new(),
        };
        if num_modes < 1 {
            return Ok(solution);
        }
        let m = (2 * num_modes).max(MIN_SUBSPACE_SIZE).min(n);
        let entries = a
            .entries()
            .map(|(i, j, v)| (i, j, v, 0.))
            .chain(b.entries().map(|(i, j, v)| {
                let z = sigma * (-v);
                (i, j, z.re, z.im)
            }));
        let lu = ComplexLu::from_triplets(size, entries).map_err(|_| ModalError::Factorization)?;
        let mut op = ReducedShiftInvert {
            lu,
            b,
            unknowns: &unknowns,
        };
        let start = random_vector(&mut Random::new(5489), n);
        let mut iteration = KrylovSchur::default();
        iteration.max_iterations = self.max_iterations;
        iteration.tolerance = self.tolerance;
        let result = iteration.solve(&mut op, &start, num_modes, m)?;
        // Infinite eigenvalues of the problem are zero eigenvalues of the operator up to roundoff.
        let largest = result.eigenvalues.first().map_or(0., |z| z.abs());
        for (theta, x) in result.eigenvalues.iter().zip(&result.eigenvectors) {
            if !(theta.abs() > 1e-14 * largest) {
                break;
            }
            let y = op.apply_full(x)?;
            let y: Vec<C64> = y.into_iter().map(|z| z / *theta).collect();
            let length = norm(&y);
            if !(length > 0.) {
                return Err(ModalError::NoConvergence);
            }
            solution.eigenvalues.push(C64::ONE / *theta + sigma);
            solution
                .eigenvectors
                .push(y.into_iter().map(|z| z / length).collect());
        }
        if sort {
            sort_pairs(&mut solution);
        }
        Ok(solution)
    }
}

impl LanczosSolver {
    /// Eigenpairs of `A x = λ B x` for symmetric `A` and positive semidefinite `B`, with the
    /// `num_modes` eigenvalues closest to the real `shift` (`ChGeneralizedEigenSolverLanczos::Solve`).
    /// The rows of `B` with a nonzero entry cap the number of modes. The eigenvectors are real and
    /// orthonormal in `B`. Eigenpairs are sorted by increasing `|λ|` when `sort` is set, otherwise
    /// they come in the order of the iteration. A shift at an eigenvalue fails with
    /// [ModalError::Factorization].
    pub fn solve(
        &self,
        a: &SparseMatrix,
        b: &SparseMatrix,
        num_modes: usize,
        shift: f64,
        sort: bool,
    ) -> Result<ModalSolution, ModalError> {
        let size = check_pencil(a, b)?;
        if !shift.is_finite() || !(self.tolerance > 0.) || self.max_iterations == 0 {
            return Err(ModalError::InvalidInput);
        }
        let rank = (0..size).filter(|&i| !b.row(i).is_empty()).count();
        let num_modes = num_modes.min(rank);
        let mut solution = ModalSolution {
            eigenvalues: Vec::new(),
            eigenvectors: Vec::new(),
        };
        if num_modes < 1 {
            return Ok(solution);
        }
        let matrix = CsrMatrix::from_triplets(
            size,
            a.entries()
                .chain(b.entries().map(|(i, j, v)| (i, j, -shift * v))),
        )
        .map_err(|_| ModalError::InvalidInput)?;
        let lu = matrix.factor_lu().map_err(|_| ModalError::Factorization)?;
        let shift_invert = |x: &[f64]| -> Result<Vec<f64>, ModalError> {
            let y = lu.solve(x).map_err(|_| ModalError::Factorization)?;
            if y.iter().all(|v| v.is_finite()) {
                Ok(y)
            } else {
                Err(ModalError::Factorization)
            }
        };
        let settings = Settings {
            max_iterations: self.max_iterations,
            tolerance: self.tolerance,
            max_eigenvalue: f64::INFINITY,
        };
        let result = find_eigenpairs(&shift_invert, b, &[], shift, num_modes, rank, &settings)?;
        solution.eigenvalues = result.eigenvalues.iter().map(|&l| C64::real(l)).collect();
        solution.eigenvectors = result
            .eigenvectors
            .iter()
            .map(|v| v.iter().map(|&x| C64::real(x)).collect())
            .collect();
        if sort {
            sort_pairs(&mut solution);
        }
        Ok(solution)
    }
}
