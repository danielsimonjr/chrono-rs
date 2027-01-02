//! The one linear system of a step that also holds finite element meshes: `ChSystemDescriptor` with the bodies, the
//! shafts and the mesh nodes as variables, the `KRM` blocks of the elements and the loads, and the bilateral rows of
//! every link. A direct solver of Chrono (ChSolverSparseLU or ChSolverSparseQR) factors
//!
//! `[H, Jᵀ; J, -C] [v; -λ] = [p; -b]`, `H = M + dt R + dt² K`.
//!
//! Limits, bounded rows and contacts are complementarity rows. They stay for the solver of the world, which sees each of them
//! through its response `J_i K⁻¹ J_jᵀ`; one more solution with their impulses gives all velocities and multipliers.
use super::{Stiffness, RESIDUAL};
use crate::{
    linear::{Condensed, CsrMatrix, LinearError, SparseLu, SparseQr},
    physics::StepFailure,
    solver::Constraint,
};
use std::collections::BTreeSet;

/// Most stored entries of the factors of the system.
const MAX_FACTOR_ENTRIES: usize = if cfg!(target_arch = "wasm32") {
    1 << 21
} else {
    1 << 27
};
/// Most entries and Givens rotations that the sparse QR factorization can store.
const MAX_QR_FACTOR_ENTRIES: usize = 1_000_000;
/// Most stored entries of the system itself, those of the meshes and of the rows together.
const MAX_MATRIX_ENTRIES: usize = crate::ancf_core::MAX_MATRIX_ENTRIES;
/// Most stored entries of the responses of the rows that stay for the solver of the world.
const MAX_RESPONSE_ENTRIES: usize = if cfg!(target_arch = "wasm32") {
    1 << 20
} else {
    1 << 26
};
/// Relative residual that a solution of the factored system has to reach.
const ACCURACY: f64 = 1e-9;
/// Compliance of the rows in the solution of a redundant system, relative to their mobility.
const PROXIMAL: f64 = 1e-7;
const PROXIMAL_STEPS: usize = 64;
/// A response below this part of the mobility of the row is rounding: the joints hold the direction of the row.
const NOISE: f64 = 1e-12;

/// A row between the world and a mesh, with entries at the degrees of freedom of the projection.
pub(crate) struct WorldRow {
    pub world: Vec<(usize, f64)>,
    /// Entries at the unknowns of the block.
    pub block: Vec<(usize, f64)>,
    /// Residual of the row at zero velocity: the limited position error over the step (m/s or rad/s).
    pub bias: f64,
}

/// The unknowns of the meshes in the system of the step.
#[derive(Default)]
pub(crate) struct Block {
    /// Use the stock-belt assembly budget and default condensed factorization.
    pub stock_belts: bool,
    /// Use full-rank QR for the complete bordered system, including the body rows.
    pub use_qr: bool,
    /// Use a cold iterative solve for a system with only bilateral rows.
    pub krylov: Option<crate::linear::IterativeLsOptions>,
    /// The matrix of each mesh with its first unknown, in order: together they cover all unknowns.
    pub matrices: Vec<(usize, CsrMatrix)>,
    pub rhs: Vec<f64>,
    pub rows: Vec<WorldRow>,
}

/// The bordered tangent of a floating assembly with dry cables.
/// Keep the factorization until the integrator asks for a new tangent.
pub(crate) struct CableCorrection(Factored);

impl CableCorrection {
    pub(crate) fn new(
        rigid: &[f64],
        width: usize,
        block: &Block,
        rows: &[Vec<f64>],
    ) -> Option<Self> {
        // The floating cable correction requires reusable direct factors.
        if block.krylov.is_some() {
            return None;
        }
        let matrix_limit = block.matrix_limit();
        let end = width + block.rhs.len();
        let mut entries = Vec::new();
        for (i, &value) in rigid.iter().enumerate().filter(|(_, x)| **x != 0.) {
            entries.push((i / width, i % width, value));
        }
        for (k, row) in rows.iter().enumerate() {
            for (j, &value) in row.iter().enumerate().filter(|(_, x)| **x != 0.) {
                if entries.len() + 2 > matrix_limit {
                    return None;
                }
                entries.push((j, end + k, value));
                entries.push((end + k, j, value));
            }
        }
        let blocks: Vec<_> = block.matrices.iter().map(|(i, m)| (width + i, m)).collect();
        let matrix = CsrMatrix::bordered(end + rows.len(), &blocks, entries, matrix_limit).ok()?;
        let factors = Factored::new(matrix, None, width..end, vec![0.; rows.len()], block).ok()?;
        Some(Self(factors))
    }

    pub(crate) fn solve(&self, residual: &[f64], gaps: &[f64]) -> Option<Vec<f64>> {
        let mut rhs = residual.to_vec();
        rhs.extend(gaps.iter().map(|v| -v));
        self.0.solve(&rhs, 0.)
    }
}

/// The solution of a [`Block`].
#[derive(Debug, Default)]
pub(crate) struct BlockSolution {
    pub unknowns: Vec<f64>,
    /// Impulses of the rows between the world and the meshes.
    pub impulses: Vec<f64>,
}

impl Block {
    /// A pair of stock belts can each use the existing per-mesh budget.
    /// Other systems share one budget as before.
    pub(crate) fn matrix_limit(&self) -> usize {
        if self.stock_belts {
            2 * MAX_MATRIX_ENTRIES
        } else {
            MAX_MATRIX_ENTRIES
        }
    }

    /// Solve the bilateral position correction with the same sparse
    /// factorization and independent-row checks as the velocity solve.
    pub(crate) fn position_delta(
        &self,
        mass: &Stiffness,
        mut inverse: Vec<f64>,
    ) -> Option<Vec<f64>> {
        let first = inverse.len();
        let mut delta = vec![0.; first];
        let mut rows = Vec::new();
        self.append(&mut inverse, &mut delta, &mut rows);
        // All rows are bilateral, so the first solution is final.
        Joined::new(mass, self, first, (&inverse, &mut delta), &rows, rows.len()).ok()?;
        delta.iter().all(|v| v.is_finite()).then_some(delta)
    }

    /// Put the unknowns after the degrees of freedom of the world. Their inverse mass is zero: only the responses of
    /// [`Joined`] move them.
    pub(in crate::joints) fn append(
        &self,
        inverse: &mut Vec<f64>,
        free: &mut Vec<f64>,
        constraints: &mut Vec<Constraint>,
    ) {
        let first = free.len();
        let size = self.rhs.len();
        inverse.resize(first + size, 0.);
        free.resize(first + size, 0.);
        constraints.extend(self.rows.iter().map(|row| {
            let block = row.block.iter().map(|&(i, x)| (first + i, x));
            Constraint::bilateral(row.world.iter().copied().chain(block).collect(), row.bias)
        }));
    }
}

/// The factored system of a step, and the rows that stay for the solver of the world.
pub(in crate::joints) struct Joined {
    pub(in crate::joints) rows: Vec<Constraint>,
    /// Number of scalar rows, before the contact rows.
    pub(in crate::joints) scalar: usize,
    kept: Vec<usize>,
    removed: Vec<usize>,
    /// Unknown of each degree of freedom, `NONE` for a fixed one.
    slot: Vec<usize>,
    // Without a factorization, the bilateral solution is already final.
    system: Option<Factored>,
    rhs_or_solution: Vec<f64>,
}

const NONE: usize = usize::MAX;

enum Factors {
    Lu(SparseLu),
    Qr(SparseQr),
    Belts(Condensed),
}

/// The system matrix with its factors. `compliance` is zero, or the one of each redundant row.
struct Factored {
    matrix: CsrMatrix,
    /// None for a system without unknowns and rows.
    factors: Option<Factors>,
    first_row: usize,
    compliance: Vec<f64>,
}

fn largest(v: &[f64]) -> f64 {
    v.iter().fold(0., |m, x| m.max(x.abs()))
}

impl Factored {
    /// Factor `shifted`, which is `matrix` with the compliance of the redundant rows, or `matrix` itself. A failure
    /// returns the matrix.
    fn new(
        matrix: CsrMatrix,
        shifted: Option<CsrMatrix>,
        mesh: std::ops::Range<usize>,
        compliance: Vec<f64>,
        block: &Block,
    ) -> Result<Self, (LinearError, CsrMatrix)> {
        let first_row = mesh.end;
        if first_row + compliance.len() == 0 {
            return Ok(Self {
                matrix,
                factors: None,
                first_row,
                compliance,
            });
        }
        let target = shifted.as_ref().unwrap_or(&matrix);
        let factors = if block.use_qr {
            matrix
                .factor_qr_with_limit(MAX_QR_FACTOR_ENTRIES)
                .map(Factors::Qr)
        } else if block.stock_belts {
            Condensed::build(target, mesh, MAX_FACTOR_ENTRIES.min(1 << 21)).map(Factors::Belts)
        } else {
            target
                .factor_lu_joined(mesh, MAX_FACTOR_ENTRIES)
                .map(Factors::Lu)
        };
        let factors = match factors {
            Ok(factors) => factors,
            Err(error) => return Err((error, matrix)),
        };
        Ok(Self {
            matrix,
            factors: Some(factors),
            first_row,
            compliance,
        })
    }

    /// The solution for `rhs`, or `None` when the residual does not fall below [`ACCURACY`]. Redundant rows take the
    /// method of multipliers: each pass solves with the compliance around the last multipliers, so its error leaves the
    /// solution and consistent rows are met. `speed` is the size that the velocities would have without rows: rows that
    /// hold all of it leave rounding alone, which has no relative error.
    fn solve(&self, rhs: &[f64], speed: f64) -> Option<Vec<f64>> {
        let Some(factors) = &self.factors else {
            return Some(Vec::new());
        };
        let mut x = vec![0.; rhs.len()];
        let mut product = vec![0.; rhs.len()];
        let mut left = rhs.to_vec();
        let steps = if self.compliance.iter().all(|&c| c == 0.) {
            3
        } else {
            PROXIMAL_STEPS
        };
        let (scale, row_scale) = (
            largest(&rhs[..self.first_row]),
            largest(&rhs[self.first_row..]),
        );
        let mut best = f64::INFINITY;
        for _ in 0..steps {
            let step = match factors {
                Factors::Lu(lu) => lu.solve(&left).ok()?,
                Factors::Qr(qr) => qr.solve(&left).ok()?.x,
                Factors::Belts(belts) => belts.solve(&left).ok()?,
            };
            let next: Vec<f64> = x.iter().zip(&step).map(|(a, b)| a + b).collect();
            self.matrix.multiply(&next, &mut product);
            left = rhs.iter().zip(&product).map(|(b, p)| b - p).collect();
            // Momentum and rows have different units: each part is measured by its own size.
            let momentum = largest(&left[..self.first_row]) / scale.max(f64::MIN_POSITIVE);
            let rows = largest(&left[self.first_row..]);
            let error = if scale == 0. { 0. } else { momentum }.max(
                rows / row_scale
                    .max(largest(&next[..self.first_row]))
                    .max(speed)
                    .max(f64::MIN_POSITIVE),
            );
            if !error.is_finite() {
                return None;
            }
            // Refine until the rounding of the residual stops the gain.
            if error >= 0.5 * best {
                break;
            }
            best = error;
            x = next;
            if error < 1e-15 {
                break;
            }
        }
        (best <= ACCURACY).then_some(x)
    }
}

impl Joined {
    /// The system of `stiffness` with its block, whose unknowns start at the degree of freedom `first`, and the bilateral rows
    /// among the first `scalar` rows. `free` becomes the velocity without impulses of the remaining rows.
    pub(in crate::joints) fn new(
        stiffness: &Stiffness,
        block: &Block,
        first: usize,
        (inverse, free): (&[f64], &mut [f64]),
        constraints: &[Constraint],
        scalar: usize,
    ) -> Result<Self, StepFailure> {
        const SINGULAR: StepFailure = StepFailure::SingularSystem;
        let failure = |e: LinearError| match e {
            LinearError::StorageLimit => StepFailure::StorageLimit,
            _ => SINGULAR,
        };
        let mut slot = vec![NONE; free.len()];
        let mut size = 0;
        for (i, s) in slot.iter_mut().enumerate() {
            if i >= first || inverse[i] != 0. {
                *s = size;
                size += 1;
            }
        }
        let (mut removed, kept): (Vec<usize>, Vec<usize>) =
            (0..constraints.len()).partition(|&i| i < scalar && constraints[i].is_bilateral());
        // A row between fixed ends is not active (ChConstraint::IsActive) and carries no load.
        let live = |&i: &usize| constraints[i].jacobian().iter().any(|e| slot[e.0] != NONE);
        removed.retain(live);
        let mut entries: Vec<(usize, usize, f64)> = Vec::new();
        let mut rhs = vec![0.; size + removed.len()];
        for (i, &s) in slot[..first].iter().enumerate().filter(|(_, &s)| s != NONE) {
            let mass = 1. / inverse[i];
            entries.push((s, s, mass));
            rhs[s] = mass * free[i];
        }
        for (&(i, j), &v) in &stiffness.entries {
            if slot[i] != NONE && slot[j] != NONE {
                entries.push((slot[i], slot[j], v));
            }
        }
        for (&i, &v) in stiffness.momentum.iter().filter(|(&i, _)| slot[i] != NONE) {
            rhs[slot[i]] += v;
        }
        // The unknowns of the meshes are all free, so they stay together after those of the world.
        let base = size - block.rhs.len();
        rhs[base..size].copy_from_slice(&block.rhs);
        for (k, &i) in removed.iter().enumerate() {
            let row = &constraints[i];
            for &(j, x) in row.jacobian() {
                if slot[j] != NONE {
                    entries.push((size + k, slot[j], x));
                    entries.push((slot[j], size + k, x));
                }
            }
            if row.compliance != 0. {
                entries.push((size + k, size + k, -row.compliance));
            }
            rhs[size + k] = -row.bias;
        }
        let total = rhs.len();
        let blocks: Vec<(usize, &CsrMatrix)> =
            block.matrices.iter().map(|(i, m)| (base + i, m)).collect();
        let matrix = CsrMatrix::bordered(total, &blocks, entries.clone(), block.matrix_limit())
            .map_err(failure)?;
        if let Some(options) = block.krylov {
            // The response to limits and contacts needs a factored system.
            // Do not substitute a direct solve for a Krylov request.
            if !kept.is_empty() {
                return Err(StepFailure::UnsupportedKrylov);
            }
            let inverse =
                crate::linear::inverse_diagonal(&matrix.diagonal(total), options.precondition);
            // ChSystem::StateSolveCorrection scatters the last finite
            // iterate even at the budget limit. solve_operator rejects
            // non-finite solutions before any speed is changed.
            let (x, _) = options
                .solve_operator(
                    &mut |v, out| {
                        matrix.multiply(v, out);
                        Ok(())
                    },
                    &rhs,
                    &inverse,
                    None,
                )
                .map_err(failure)?;
            for (v, &s) in free.iter_mut().zip(&slot).filter(|(_, &s)| s != NONE) {
                *v = x[s];
            }
            return Ok(Self {
                rows: Vec::new(),
                scalar: 0,
                kept,
                removed,
                slot,
                system: None,
                rhs_or_solution: x,
            });
        }
        let diagonal = matrix.diagonal(size);
        let moved = |row: &Constraint| -> f64 {
            let live = row.jacobian().iter().filter(|e| slot[e.0] != NONE);
            live.map(|&(i, x)| match diagonal[slot[i]].abs() {
                0. => 0.,
                d => x * x / d,
            })
            .sum()
        };
        let none = vec![0.; removed.len()];
        let direct = Factored::new(matrix, None, base..size, none, block);
        let direct = match direct {
            Ok(f) => match f.solve(&rhs, 0.) {
                Some(x) => Ok((f, x)),
                None => Err(f.matrix),
            },
            Err((LinearError::StorageLimit, _)) if block.stock_belts && block.use_qr => {
                return Err(StepFailure::SparseQrStorageLimit(MAX_QR_FACTOR_ENTRIES));
            }
            Err((LinearError::StorageLimit, _)) => return Err(StepFailure::StorageLimit),
            Err((_, matrix)) => Err(matrix),
        };
        let (system, solution) = match direct {
            Ok(found) => found,
            // A QR request requires independent rows. Do not retry with a
            // modified constraint matrix or fall back to a different solver.
            Err(_) if block.use_qr => return Err(SINGULAR),
            // Rows that repeat each other, such as those of a closed loop of hinges, have a velocity but no unique
            // multipliers. Rows that contradict each other have no solution.
            Err(matrix) => {
                let soft: Vec<f64> = removed
                    .iter()
                    .map(|&i| PROXIMAL * moved(&constraints[i]).max(f64::MIN_POSITIVE))
                    .collect();
                entries.extend((size..).zip(&soft).map(|(i, &c)| (i, i, -c)));
                let shifted = CsrMatrix::bordered(total, &blocks, entries, block.matrix_limit());
                let f = Factored::new(
                    matrix,
                    Some(shifted.map_err(failure)?),
                    base..size,
                    soft,
                    block,
                )
                .map_err(|(e, _)| failure(e))?;
                let x = f.solve(&rhs, 0.).ok_or(SINGULAR)?;
                (f, x)
            }
        };
        for (v, &s) in free.iter_mut().zip(&slot).filter(|(_, &s)| s != NONE) {
            *v = solution[s];
        }
        for (k, &i) in removed.iter().enumerate() {
            let residual = constraints[i].residual(free, -solution[size + k]);
            if residual.map_err(|_| SINGULAR)?.abs() > RESIDUAL {
                return Err(SINGULAR);
            }
        }
        // The solver of the world needs the velocity of the degrees of freedom of its rows only.
        let used: BTreeSet<usize> = kept
            .iter()
            .flat_map(|&i| constraints[i].jacobian())
            .map(|e| e.0)
            .filter(|&i| slot[i] != NONE)
            .collect();
        if used.len().saturating_mul(kept.len()) > MAX_RESPONSE_ENTRIES {
            return Err(StepFailure::StorageLimit);
        }
        let mut rows = Vec::with_capacity(kept.len());
        for &i in &kept {
            let row = &constraints[i];
            let mut load = vec![0.; total];
            for &(j, x) in row.jacobian().iter().filter(|e| slot[e.0] != NONE) {
                load[slot[j]] = x;
            }
            let response = if largest(&load) == 0. {
                load.clone()
            } else {
                let speeds = load.iter().zip(&diagonal).filter(|(_, &d)| d != 0.);
                let speed = speeds.fold(0f64, |m, (j, d)| m.max((j / d).abs()));
                system.solve(&load, speed).ok_or(SINGULAR)?
            };
            let schur: f64 = load.iter().zip(&response).map(|(j, x)| j * x).sum();
            let mut next = row.clone();
            let noise = NOISE * moved(row);
            if schur + row.compliance > noise || schur < -noise {
                let column = used.iter().map(|&j| (j, response[slot[j]]));
                next.set_response(column.filter(|e| e.1 != 0.).collect(), schur);
            } else {
                let residual = row.residual(free, 0.).map_err(|_| SINGULAR)?;
                next = row
                    .held(residual, moved(row).max(1e-300), RESIDUAL)
                    .ok_or(SINGULAR)?;
            }
            rows.push(next);
        }
        Ok(Self {
            rows,
            scalar: kept.iter().filter(|&&i| i < scalar).count(),
            kept,
            removed,
            slot,
            system: Some(system),
            rhs_or_solution: rhs,
        })
    }

    /// The velocities and the impulses of all rows, from the impulses that the solver of the world gave to the remaining rows.
    /// `velocity` holds the free velocity of [`Self::new`], or the one of that solver, which is replaced.
    pub(in crate::joints) fn finish(
        self,
        velocity: &mut [f64],
        constraints: &mut [Constraint],
    ) -> Option<()> {
        let mut rhs = self.rhs_or_solution;
        for (&i, row) in self.kept.iter().zip(&self.rows) {
            constraints[i].lambda = row.lambda;
            for &(j, x) in constraints[i].jacobian() {
                if self.slot[j] != NONE {
                    rhs[self.slot[j]] += x * row.lambda;
                }
            }
        }
        let solution = match self.system {
            Some(system) => system.solve(&rhs, 0.)?,
            None => rhs,
        };
        let first_row = solution.len() - self.removed.len();
        for (v, &s) in velocity
            .iter_mut()
            .zip(&self.slot)
            .filter(|(_, &s)| s != NONE)
        {
            *v = solution[s];
        }
        for (k, &i) in self.removed.iter().enumerate() {
            constraints[i].lambda = -solution[first_row + k];
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::linear::IterativeLsOptions;

    fn mesh_block(stock_belts: bool) -> Block {
        Block {
            stock_belts,
            matrices: vec![(0, CsrMatrix::from_triplets(1, [(0, 0, 2.)]).unwrap())],
            rhs: vec![4.],
            ..Default::default()
        }
    }

    fn join(
        block: &Block,
        free: &mut [f64; 2],
        rows: &[Constraint],
        scalar: usize,
    ) -> Result<Joined, StepFailure> {
        Joined::new(
            &Stiffness::default(),
            block,
            1,
            (&[1., 0.], free),
            rows,
            scalar,
        )
    }

    fn repeated_rows() -> [Constraint; 2] {
        [
            Constraint::bilateral(vec![(1, 1.)], -1.),
            Constraint::bilateral(vec![(1, 1.)], -1.),
        ]
    }

    #[test]
    fn stock_belts_use_condensed_factors_with_or_without_a_shift() {
        let block = mesh_block(true);
        assert_eq!(block.matrix_limit(), 2 * MAX_MATRIX_ENTRIES);
        let mut free = [3., 0.];
        let solved = join(&block, &mut free, &[], 0).unwrap().system.unwrap();
        assert!(matches!(solved.factors, Some(Factors::Belts(_))));
        assert!((free[1] - 2.).abs() < ACCURACY);

        let solved = join(&block, &mut free, &repeated_rows(), 2)
            .unwrap()
            .system
            .unwrap();
        assert!(matches!(solved.factors, Some(Factors::Belts(_))));
        assert!(solved.compliance.iter().all(|&value| value > 0.));
        assert!((free[1] - 1.).abs() < ACCURACY);
    }

    #[test]
    fn stock_belts_honor_qr_and_reject_dependent_rows() {
        let mut block = mesh_block(true);
        block.use_qr = true;
        let mut free = [3., 0.];
        let rows = repeated_rows();
        let solved = join(&block, &mut free, &rows[..1], 1)
            .unwrap()
            .system
            .unwrap();
        assert!(matches!(solved.factors, Some(Factors::Qr(_))));
        assert!((free[1] - 1.).abs() < ACCURACY);

        let mut free = [3., 0.];
        assert_eq!(
            join(&block, &mut free, &rows, 2).err(),
            Some(StepFailure::SingularSystem)
        );
        assert_eq!(free, [3., 0.]);
    }

    #[test]
    fn stock_belts_report_the_qr_storage_limit() {
        let size = 1_000;
        let entries =
            (0..size).flat_map(|i| (0..size).map(move |j| (i, j, if i == j { 2. } else { 1. })));
        let block = Block {
            stock_belts: true,
            use_qr: true,
            matrices: vec![(0, CsrMatrix::from_triplets(size, entries).unwrap())],
            rhs: vec![4.; size],
            ..Default::default()
        };
        // The rigid diagonal adds one entry beyond the QR budget.
        let inverse = vec![1.; size + 1];
        let mut free = vec![3.; size + 1];
        let error = Joined::new(
            &Stiffness::default(),
            &block,
            1,
            (&inverse, &mut free),
            &[],
            0,
        )
        .err()
        .expect("explicit QR must reject the oversized factorization");
        assert_eq!(
            error.to_string(),
            "sparse QR factorization exceeds its 1000000-entry storage limit"
        );
        assert_eq!(free, vec![3.; size + 1]);
    }

    #[test]
    fn stock_belts_honor_krylov_without_direct_fallback() {
        let mut block = mesh_block(true);
        block.krylov = Some(IterativeLsOptions::default());
        let mut free = [3., 0.];
        assert!(join(&block, &mut free, &[], 0).unwrap().system.is_none());
        assert!((free[0] - 3.).abs() < ACCURACY);
        assert!((free[1] - 2.).abs() < ACCURACY);

        let row = Constraint::unilateral(vec![(0, 1.)], 0.);
        for scalar in [0, 1] {
            // The same unilateral row can be a contact or a scalar limit.
            let mut free = [3., 0.];
            assert_eq!(
                join(&block, &mut free, std::slice::from_ref(&row), scalar).err(),
                Some(StepFailure::UnsupportedKrylov)
            );
            assert_eq!(free, [3., 0.]);
        }

        block.krylov.as_mut().unwrap().max_iterations = Some(0);
        let mut free = [3., 0.];
        assert_eq!(
            join(&block, &mut free, &[], 0).err(),
            Some(StepFailure::SingularSystem)
        );
        assert_eq!(free, [3., 0.]);
    }

    #[test]
    fn non_stock_meshes_keep_lu_as_the_default() {
        let block = mesh_block(false);
        assert_eq!(block.matrix_limit(), MAX_MATRIX_ENTRIES);
        let mut free = [3., 0.];
        let solved = join(&block, &mut free, &repeated_rows(), 2)
            .unwrap()
            .system
            .unwrap();
        assert!(matches!(solved.factors, Some(Factors::Lu(_))));
        assert!(solved.compliance.iter().all(|&value| value > 0.));
        assert!((free[1] - 1.).abs() < ACCURACY);
    }
}
