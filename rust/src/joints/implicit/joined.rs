//! The one linear system of a step that also holds finite element meshes: `ChSystemDescriptor` with the bodies, the
//! shafts and the mesh nodes as variables, the `KRM` blocks of the elements and the loads, and the bilateral rows of
//! every link. A direct solver of Chrono (ChSolverSparseLU) factors
//!
//! `[H, Jᵀ; J, -C] [v; -λ] = [p; -b]`, `H = M + dt R + dt² K`.
//!
//! Limits, bounded rows and contacts are complementarity rows. They stay for the solver of the world, which sees each of them
//! through its response `J_i K⁻¹ J_jᵀ`; one more solution with their impulses gives all velocities and multipliers.
use super::{Stiffness, RESIDUAL};
use crate::{
    linear::{CsrMatrix, SparseLu},
    solver::Constraint,
};
use std::collections::BTreeSet;

/// Most stored entries of the factors of the system.
const MAX_FACTOR_ENTRIES: usize = if cfg!(target_arch = "wasm32") {
    1 << 21
} else {
    1 << 27
};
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
    /// Entries (row, column, value) between the unknowns of the block.
    pub entries: Vec<(usize, usize, f64)>,
    pub rhs: Vec<f64>,
    pub rows: Vec<WorldRow>,
}

/// The solution of a [`Block`].
#[derive(Debug, Default)]
pub(crate) struct BlockSolution {
    pub unknowns: Vec<f64>,
    /// Impulses of the rows between the world and the meshes.
    pub impulses: Vec<f64>,
}

impl Block {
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
    system: Factored,
    rhs: Vec<f64>,
}

const NONE: usize = usize::MAX;

/// The system matrix with its factors. `compliance` is zero, or the one of each redundant row.
struct Factored {
    matrix: CsrMatrix,
    factors: SparseLu,
    first_row: usize,
    compliance: Vec<f64>,
}

fn largest(v: &[f64]) -> f64 {
    v.iter().fold(0., |m, x| m.max(x.abs()))
}

impl Factored {
    fn new(
        size: usize,
        first_row: usize,
        entries: &[(usize, usize, f64)],
        compliance: Vec<f64>,
    ) -> Option<Self> {
        let matrix = CsrMatrix::from_triplets(size, entries.iter().copied()).ok()?;
        let soft = (0..).zip(&compliance).filter(|(_, &c)| c != 0.);
        let shifted = soft.map(|(i, &c)| (first_row + i, first_row + i, -c));
        let factors = CsrMatrix::from_triplets(size, entries.iter().copied().chain(shifted))
            .and_then(|m| m.factor_lu_ordered(MAX_FACTOR_ENTRIES))
            .ok()?;
        Some(Self {
            matrix,
            factors,
            first_row,
            compliance,
        })
    }

    /// The solution for `rhs`, or `None` when the residual does not fall below [`ACCURACY`]. Redundant rows take the
    /// method of multipliers: each pass solves with the compliance around the last multipliers, so its error leaves the
    /// solution and consistent rows are met.
    fn solve(&self, rhs: &[f64]) -> Option<Vec<f64>> {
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
            let step = self.factors.solve(&left).ok()?;
            let next: Vec<f64> = x.iter().zip(&step).map(|(a, b)| a + b).collect();
            self.matrix.multiply(&next, &mut product);
            left = rhs.iter().zip(&product).map(|(b, p)| b - p).collect();
            // Momentum and rows have different units: each part is measured by its own size.
            let momentum = largest(&left[..self.first_row]) / scale.max(f64::MIN_POSITIVE);
            let rows = largest(&left[self.first_row..]);
            let error = if scale == 0. { 0. } else { momentum }.max(
                rows / row_scale
                    .max(largest(&next[..self.first_row]))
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
    ) -> Option<Self> {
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
        let at = |i: usize| slot[first + i];
        entries.extend(block.entries.iter().map(|&(i, j, v)| (at(i), at(j), v)));
        for (i, v) in block.rhs.iter().enumerate() {
            rhs[at(i)] = *v;
        }
        let mut mobility = Vec::with_capacity(removed.len());
        let diagonal: Vec<f64> = {
            let mut d = vec![0.; size];
            for &(i, j, v) in entries.iter().filter(|e| e.0 == e.1) {
                debug_assert_eq!(i, j);
                d[i] += v;
            }
            d
        };
        let moved = |row: &Constraint| -> f64 {
            let live = row.jacobian().iter().filter(|e| slot[e.0] != NONE);
            live.map(|&(i, x)| match diagonal[slot[i]].abs() {
                0. => 0.,
                d => x * x / d,
            })
            .sum()
        };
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
            mobility.push(moved(row));
        }
        let total = rhs.len();
        let direct = Factored::new(total, size, &entries, vec![0.; removed.len()])
            .and_then(|f| f.solve(&rhs).map(|x| (f, x)));
        let (system, solution) = match direct {
            Some(found) => found,
            // Rows that repeat each other, such as those of a closed loop of hinges, have a velocity but no unique
            // multipliers. Rows that contradict each other have no solution.
            None => {
                let soft = mobility.iter().map(|m| PROXIMAL * m.max(f64::MIN_POSITIVE));
                let f = Factored::new(total, size, &entries, soft.collect())?;
                let x = f.solve(&rhs)?;
                (f, x)
            }
        };
        for (v, &s) in free.iter_mut().zip(&slot).filter(|(_, &s)| s != NONE) {
            *v = solution[s];
        }
        for (k, &i) in removed.iter().enumerate() {
            let residual = constraints[i].residual(free, -solution[size + k]).ok()?;
            if residual.abs() > RESIDUAL {
                return None;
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
            return None;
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
                system.solve(&load)?
            };
            let schur: f64 = load.iter().zip(&response).map(|(j, x)| j * x).sum();
            let mut next = row.clone();
            let noise = NOISE * moved(row);
            if schur + row.compliance > noise || schur < -noise {
                let column = used.iter().map(|&j| (j, response[slot[j]]));
                next.set_response(column.filter(|e| e.1 != 0.).collect(), schur);
            } else {
                next = row.held(
                    row.residual(free, 0.).ok()?,
                    moved(row).max(1e-300),
                    RESIDUAL,
                )?;
            }
            rows.push(next);
        }
        Some(Self {
            rows,
            scalar: kept.iter().filter(|&&i| i < scalar).count(),
            kept,
            removed,
            slot,
            system,
            rhs,
        })
    }

    /// The velocities and the impulses of all rows, from the impulses that the solver of the world gave to the remaining rows.
    /// `velocity` holds the free velocity of [`Self::new`], or the one of that solver, which is replaced.
    pub(in crate::joints) fn finish(
        self,
        velocity: &mut [f64],
        constraints: &mut [Constraint],
    ) -> Option<()> {
        let mut rhs = self.rhs;
        for (&i, row) in self.kept.iter().zip(&self.rows) {
            constraints[i].lambda = row.lambda;
            for &(j, x) in constraints[i].jacobian() {
                if self.slot[j] != NONE {
                    rhs[self.slot[j]] += x * row.lambda;
                }
            }
        }
        let solution = self.system.solve(&rhs)?;
        for (v, &s) in velocity
            .iter_mut()
            .zip(&self.slot)
            .filter(|(_, &s)| s != NONE)
        {
            *v = solution[s];
        }
        for (k, &i) in self.removed.iter().enumerate() {
            constraints[i].lambda = -solution[self.system.first_row + k];
        }
        Some(())
    }
}
