//! Linearised implicit Euler terms of stiff loads, as ChTimestepperEulerImplicitLinearized applies them to
//! ChLoadBodyBodyBushing*: the velocity after the step solves `H v = M v0 + dt f + Jᵀ λ` under the constraints, with the
//! system matrix `H = M + dt R + dt² K`, `R = -dQ/dv` and `K = -dQ/dx` of the load. `H` is not symmetric.
//!
//! The solution is the one of a direct solver of Chrono (ChSolverSparseLU, ChSolverSparseQR) and, with contacts, of
//! ChSolverADMM. The other solvers of Chrono refuse a system with `K` or `R`. A sparse LU factorization of `H` gives each row
//! its response column `H⁻¹ Jᵀ`, which is `Eq` of ChConstraint. The bilateral rows then leave the system by a direct solution.
//! Only limits, bounded rows and contacts remain for the solver of the world, with columns that contain the joints. When the
//! joints hold the direction of such a row, no impulse of the row changes the motion: the row keeps its residual without a
//! Jacobian and stays without load, or the joints violate it and the full system decides.
use crate::{dense::solve_general, linear::CsrMatrix, loads::ImplicitTerms, solver::Constraint};
use std::collections::{BTreeMap, BTreeSet};

mod joined;
pub(super) use joined::Joined;
pub(crate) use joined::{Block, BlockSolution, WorldRow};

/// Largest dense matrix of bilateral rows, as for the refinement of joint systems. More rows stay in the iterative solution.
const MAX_ROWS: usize = 512;
/// Accepted velocity residual of an eliminated row, as for the contact solution of the step.
const RESIDUAL: f64 = 1e-7;
/// A Schur diagonal below this multiple of its estimated error counts as zero: the eliminated rows hold that direction.
const NOISE: f64 = 16.;

/// Velocity per unit impulse of a row, as (degree of freedom, value).
type Column = Vec<(usize, f64)>;

/// `dt R + dt² K` of the stiff loads of one step, as sparse entries between degrees of freedom of the projection (six per body:
/// world velocity, then angular velocity in the frame of the body at the start of the step).
#[derive(Default)]
pub(crate) struct Stiffness {
    entries: BTreeMap<(usize, usize), f64>,
    /// Momentum of the loads on a degree of freedom, beside the force of the start of the step.
    momentum: BTreeMap<usize, f64>,
    /// Unknowns of finite element meshes: with them the whole step is one linear system.
    pub(crate) block: Option<Block>,
    /// Whether a load gave `K` or `R`, and not mass alone (`ChKRMBlock::HasKRComponents`).
    has_kr: bool,
}

impl Stiffness {
    /// Add the terms of a load between the bodies `ids`. Fixed bodies carry no degrees of freedom.
    pub(crate) fn add(&mut self, ids: [usize; 2], fixed: [bool; 2], terms: &ImplicitTerms) {
        self.has_kr = true;
        self.add_mass(ids, fixed, terms);
    }

    /// As [Self::add] for a load with mass alone (`ChKRMBlock::SetNoKRComponents`), which every solver of the world takes.
    pub(crate) fn add_mass(&mut self, ids: [usize; 2], fixed: [bool; 2], terms: &ImplicitTerms) {
        for (i, &value) in terms.momentum.iter().enumerate() {
            if !fixed[i / 6] && value != 0. {
                *self.momentum.entry(6 * ids[i / 6] + i % 6).or_insert(0.) += value;
            }
        }
        for (i, row) in terms.matrix.iter().enumerate() {
            for (j, &value) in row.iter().enumerate() {
                if !fixed[i / 6] && !fixed[j / 6] {
                    let key = (6 * ids[i / 6] + i % 6, 6 * ids[j / 6] + j % 6);
                    *self.entries.entry(key).or_insert(0.) += value;
                }
            }
        }
    }

    /// Whether the matrix has `K` or `R` terms. A finite element mesh always brings them.
    pub(crate) fn has_kr(&self) -> bool {
        self.has_kr || self.block.is_some()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.entries.is_empty() && self.block.is_none()
    }

    /// Add the same linearized load blocks as the LU reduction to a direct
    /// velocity solve. The full system numbers six coordinates per body,
    /// while the descriptor omits the fixed bodies.
    pub(crate) fn append_to_descriptor(
        &self,
        columns: &[Option<usize>],
        momentum: &mut [f64],
        entries: &mut Vec<(usize, usize, f64)>,
    ) -> Option<()> {
        for (&(i, j), &value) in &self.entries {
            if value != 0. {
                entries.push((columns[i]?, columns[j]?, value));
            }
        }
        for (&i, &value) in &self.momentum {
            momentum[columns[i]?] += value;
        }
        Some(())
    }

    /// Bodies with stiff loads in the order of elimination. The body with the fewest remaining neighbours comes first (minimum
    /// degree), so a hub with many bushings comes last and the factors stay sparse.
    fn order(&self) -> Vec<usize> {
        let mut near: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
        for &(i, j) in self.entries.keys() {
            near.entry(i / 6).or_default().insert(j / 6);
            near.entry(j / 6).or_default().insert(i / 6);
        }
        let mut order = Vec::with_capacity(near.len());
        while let Some(body) = near.iter().min_by_key(|(_, n)| n.len()).map(|(&b, _)| b) {
            let mut others = near.remove(&body).unwrap_or_default();
            others.remove(&body);
            for other in &others {
                if let Some(set) = near.get_mut(other) {
                    set.remove(&body);
                    set.extend(&others);
                }
            }
            order.push(body);
        }
        order
    }

    /// Put the loads into the system matrix: replace the free velocity by `H⁻¹ M v_free` and give each row on a stiff degree of
    /// freedom its response column. Returns None when `H` is singular or a value is not finite.
    fn respond(
        &self,
        inverse: &[f64],
        free: &mut [f64],
        constraints: &mut [Constraint],
    ) -> Option<()> {
        const NONE: usize = usize::MAX;
        let mut slot = vec![NONE; inverse.len()];
        let bodies = self.order().into_iter();
        let dofs: Vec<usize> = bodies.flat_map(|body| 6 * body..6 * body + 6).collect();
        for (i, &dof) in dofs.iter().enumerate() {
            *slot.get_mut(dof)? = i;
        }
        let n = dofs.len();
        let mass: Vec<f64> = dofs.iter().map(|&d| 1. / inverse[d]).collect();
        let loads = self
            .entries
            .iter()
            .map(|(&(i, j), &v)| (slot[i], slot[j], v));
        let diagonal = mass.iter().enumerate().map(|(i, &m)| (i, i, m));
        let factors = CsrMatrix::from_triplets(n, loads.chain(diagonal))
            .and_then(|h| h.factor_lu())
            .ok()?;
        let mut momentum: Vec<f64> = dofs.iter().zip(&mass).map(|(&d, m)| m * free[d]).collect();
        for (&dof, value) in &self.momentum {
            momentum[slot[dof]] += value;
        }
        let velocity = factors.solve(&momentum).ok()?;
        for row in constraints.iter_mut() {
            let mut load = vec![0.; n];
            let mut column = Vec::with_capacity(n);
            let (mut touched, mut schur) = (false, 0.);
            for &(dof, value) in row.jacobian() {
                if slot[dof] == NONE {
                    column.push((dof, value * inverse[dof]));
                    schur += value * inverse[dof] * value;
                } else {
                    load[slot[dof]] = value;
                    touched = true;
                }
            }
            if !touched {
                continue;
            }
            let response = factors.solve(&load).ok()?;
            schur += load.iter().zip(&response).map(|(j, x)| j * x).sum::<f64>();
            let stiff = dofs.iter().zip(response).filter(|&(_, x)| x != 0.);
            column.extend(stiff.map(|(&d, x)| (d, x)));
            row.set_response(column, schur);
        }
        for (d, v) in dofs.into_iter().zip(velocity) {
            free[d] = v;
        }
        Some(())
    }

    /// Put the loads into the system matrix and solve the bilateral rows among the first `scalar` rows. `free` becomes the
    /// velocity without impulses of the remaining rows. Returns None when `H` is singular.
    pub(super) fn reduce(
        &self,
        inverse: &[f64],
        free: &mut [f64],
        constraints: &mut [Constraint],
        scalar: usize,
    ) -> Option<Reduced> {
        self.respond(inverse, free, constraints)?;
        Some(
            Reduced::eliminate(inverse, free, constraints, scalar).unwrap_or_else(|| Reduced {
                rows: constraints.to_vec(),
                scalar,
                kept: (0..constraints.len()).collect(),
                ..Reduced::default()
            }),
        )
    }
}

/// The rows that remain after the direct solution of the bilateral rows.
#[derive(Default)]
pub(super) struct Reduced {
    pub(super) rows: Vec<Constraint>,
    /// Number of scalar rows, before the contact rows.
    pub(super) scalar: usize,
    // Row numbers in the full system.
    kept: Vec<usize>,
    removed: Vec<usize>,
    // Positions in `rows` of the remaining rows that load a removed row.
    coupled: Vec<usize>,
    // Impulse of each removed row without the remaining rows, then per unit impulse of each coupled row.
    gain: Vec<f64>,
}

impl Reduced {
    fn eliminate(
        inverse: &[f64],
        free: &mut [f64],
        constraints: &[Constraint],
        scalar: usize,
    ) -> Option<Self> {
        let (removed, kept): (Vec<usize>, Vec<usize>) =
            (0..constraints.len()).partition(|&i| i < scalar && constraints[i].is_bilateral());
        let n = removed.len();
        if n > MAX_ROWS {
            return None;
        }
        let product = |i: usize, v: &[f64]| -> f64 {
            let row = constraints[i].jacobian();
            row.iter().map(|&(k, x)| x * v[k]).sum()
        };
        // Velocity per unit impulse. A row that moves no degree of freedom of a removed row keeps its column.
        let own: Vec<Column> = removed
            .iter()
            .map(|&i| constraints[i].column(inverse))
            .collect();
        let mut moved = vec![false; free.len()];
        for &i in &removed {
            constraints[i]
                .jacobian()
                .iter()
                .for_each(|&(k, _)| moved[k] = true);
        }
        let mut coupled = Vec::new();
        let mut other = Vec::new();
        for (at, &i) in kept.iter().enumerate() {
            let column = constraints[i].column(inverse);
            if column.iter().any(|&(k, x)| x != 0. && moved[k]) {
                coupled.push(at);
                other.push(column);
            }
        }
        let m = coupled.len() + 1;
        // Always zero between two uses.
        let mut work = vec![0.; free.len()];
        let mut scale = Vec::with_capacity(n);
        let mut matrix = vec![0.; n * n];
        for (j, (&i, column)) in removed.iter().zip(&own).enumerate() {
            column.iter().for_each(|&(k, x)| work[k] = x);
            for (row, &i) in removed.iter().enumerate() {
                matrix[row * n + j] = product(i, &work);
            }
            column.iter().for_each(|&(k, _)| work[k] = 0.);
            matrix[j * n + j] += constraints[i].compliance;
            scale.push(matrix[j * n + j].abs().sqrt());
        }
        let mut gain = Vec::new();
        if n > 0 {
            if scale.contains(&0.) {
                return None;
            }
            let mut rhs = vec![0.; n * m];
            for (row, (&i, s)) in removed.iter().zip(&scale).enumerate() {
                let line = matrix[row * n..(row + 1) * n].iter_mut();
                line.zip(&scale).for_each(|(v, t)| *v /= s * t);
                rhs[row * m] = -constraints[i].residual(free, 0.).ok()? / s;
            }
            for (j, column) in other.iter().enumerate() {
                column.iter().for_each(|&(k, x)| work[k] = x);
                for (row, (&i, s)) in removed.iter().zip(&scale).enumerate() {
                    rhs[row * m + j + 1] = -product(i, &work) / s;
                }
                column.iter().for_each(|&(k, _)| work[k] = 0.);
            }
            gain = solve_general(&matrix, &rhs, n)?;
            for (values, s) in gain.chunks_exact_mut(m).zip(&scale) {
                values.iter_mut().for_each(|v| *v /= s);
            }
        }
        let mut velocity = free.to_vec();
        for (column, values) in own.iter().zip(gain.chunks_exact(m)) {
            for &(k, x) in column {
                velocity[k] += values[0] * x;
            }
        }
        for (k, &i) in removed.iter().enumerate() {
            let residual = constraints[i].residual(&velocity, gain[k * m]).ok()?;
            if residual.abs() > RESIDUAL {
                return None;
            }
        }
        let mut rows: Vec<_> = kept.iter().map(|&i| constraints[i].clone()).collect();
        // Sum of the magnitudes that make each entry of `work`.
        let mut size = vec![0.; free.len()];
        for (j, (&at, column)) in coupled.iter().zip(&other).enumerate() {
            let i = kept[at];
            let mut used = Vec::new();
            let mut add = |column: &Column, factor: f64| {
                for &(k, x) in column {
                    if size[k] == 0. {
                        used.push(k);
                    }
                    work[k] += factor * x;
                    // The smallest number marks an entry with a term of zero.
                    size[k] += (factor * x).abs() + f64::MIN_POSITIVE;
                }
            };
            add(column, 1.);
            let factors = gain.iter().skip(j + 1).step_by(m);
            for (column, &factor) in own.iter().zip(factors.clone()) {
                if factor != 0. {
                    add(column, factor);
                }
            }
            let diagonal = product(i, &work);
            // Rounding of the sum, and the error of the solution that the removed rows show.
            let jacobian = constraints[i].jacobian().iter();
            let rounding: f64 = jacobian.map(|&(k, x)| x.abs() * size[k]).sum();
            let error: f64 = removed
                .iter()
                .zip(factors)
                .map(|(&i, &x)| (x * (product(i, &work) + constraints[i].compliance * x)).abs())
                .sum();
            let noise = NOISE * (f64::EPSILON * rounding + error);
            used.sort_unstable();
            let sparse = used.iter().map(|&k| (k, work[k]));
            let sparse = sparse.filter(|&(_, x)| x != 0.).collect();
            for k in used {
                (work[k], size[k]) = (0., 0.);
            }
            if diagonal + constraints[i].compliance > noise || diagonal < -noise {
                rows[at].set_response(sparse, diagonal);
            } else {
                let residual = constraints[i].residual(&velocity, 0.).ok()?;
                rows[at] = constraints[i].held(residual, rounding, RESIDUAL)?;
            }
        }
        free.copy_from_slice(&velocity);
        Some(Self {
            rows,
            scalar: kept.iter().filter(|&&i| i < scalar).count(),
            kept,
            removed,
            coupled,
            gain,
        })
    }

    /// Write the impulses of all rows into the full system.
    pub(super) fn finish(self, constraints: &mut [Constraint]) {
        for (&i, row) in self.kept.iter().zip(&self.rows) {
            constraints[i].lambda = row.lambda;
        }
        let m = self.coupled.len() + 1;
        for (&i, gain) in self.removed.iter().zip(self.gain.chunks_exact(m)) {
            let sum: f64 = gain[1..]
                .iter()
                .zip(&self.coupled)
                .map(|(x, &at)| x * self.rows[at].lambda)
                .sum();
            constraints[i].lambda = gain[0] + sum;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solver::{coulomb, refine, Bb, Psor};

    const NO_TERMS: ImplicitTerms = ImplicitTerms {
        matrix: [[0.; 12]; 12],
        momentum: [0.; 12],
    };

    // Two bodies of unit mass, coupled by an unsymmetric block on the first axis of each body.
    fn coupled() -> Stiffness {
        let mut terms = NO_TERMS;
        let m = &mut terms.matrix;
        (m[0][0], m[0][6], m[6][0], m[6][6]) = (1., 1., -1., 1.);
        let mut stiffness = Stiffness::default();
        stiffness.add([0, 1], [false; 2], &terms);
        stiffness
    }

    #[test]
    fn free_velocity_and_rows_use_the_unsymmetric_matrix() {
        // H = [[2, 1], [-1, 2]] on the degrees of freedom 0 and 6, so H⁻¹ (5, 10) = (0, 5) and H⁻¹ (1, 0) = (0.4, 0.2).
        let inverse = [1.; 12];
        let mut free = [0.; 12];
        (free[0], free[1], free[6]) = (5., 7., 10.);
        let mut rows = [
            Constraint::bilateral(vec![(0, 1.), (1, 1.)], 0.),
            Constraint::bilateral(vec![(1, 1.), (7, 2.)], 0.),
        ];
        coupled().respond(&inverse, &mut free, &mut rows).unwrap();
        for (d, e) in [(0, 0.), (1, 7.), (6, 5.)] {
            assert!((free[d] - e).abs() < 1e-14, "{d}: {}", free[d]);
        }
        let v = refine(&inverse, &free, &mut rows, 1e-12).unwrap();
        assert!((v[0] + v[1]).abs() < 1e-12 && (v[1] + 2. * v[7]).abs() < 1e-12);
        assert!((v[0] - 0.4 * rows[0].lambda).abs() < 1e-12);
        assert!((v[6] - 5. - 0.2 * rows[0].lambda).abs() < 1e-12);
    }

    #[test]
    fn a_singular_matrix_is_reported_and_fixed_bodies_have_no_entries() {
        let mut terms = NO_TERMS;
        terms.matrix[0][0] = -1.;
        let mut stiffness = Stiffness::default();
        stiffness.add([0, 1], [true, false], &terms);
        assert!(stiffness.entries.values().all(|v| *v == 0.));
        let mut stiffness = Stiffness::default();
        stiffness.add([0, 1], [false; 2], &terms);
        let mut free = [1.; 12];
        assert!(stiffness.reduce(&[1.; 12], &mut free, &mut [], 0).is_none());
        assert_eq!(free, [1.; 12]);
    }

    #[test]
    fn eliminated_rows_and_a_limit_agree_with_the_full_solution() {
        let rows = [
            Constraint::bilateral(vec![(0, 1.), (1, 1.)], 0.5),
            Constraint::unilateral(vec![(6, 1.), (1, -0.5)], -9.),
            Constraint::bilateral(vec![(1, 1.), (7, 2.)], 0.),
            // A copy of the first row.
            Constraint::bilateral(vec![(0, 2.), (1, 2.)], 1.),
        ];
        let inverse = [1.; 12];
        let mut free = [0.; 12];
        (free[0], free[1], free[6]) = (5., 7., 10.);
        let (mut full, mut start) = (rows.clone(), free);
        coupled().respond(&inverse, &mut start, &mut full).unwrap();
        let expected = refine(&inverse, &start, &mut full, 1e-12).unwrap();

        let mut rows = rows;
        let mut reduced = coupled().reduce(&inverse, &mut free, &mut rows, 4).unwrap();
        assert_eq!((reduced.rows.len(), reduced.scalar), (1, 1));
        let v = refine(&inverse, &free, &mut reduced.rows, 1e-12).unwrap();
        reduced.finish(&mut rows);
        assert!(rows[1].lambda > 0.);
        for (a, b) in v.iter().zip(&expected) {
            assert!((a - b).abs() < 1e-12, "{v:?} {expected:?}");
        }
        for (i, (row, other)) in rows.iter().zip(&full).enumerate() {
            assert!(row.residual(&v, 0.).unwrap() >= -1e-12);
            // The impulse of the copied row is not unique, but the sum of the two is.
            if i == 1 || i == 2 {
                assert!((row.lambda - other.lambda).abs() < 1e-12);
            }
        }
        let sum = |r: &[Constraint]| r[0].lambda + 2. * r[3].lambda;
        assert!((sum(&rows) - sum(&full)).abs() < 1e-12);
    }

    #[test]
    fn a_singular_system_matrix_is_the_named_cause() {
        use crate::{
            joints::{project_stiff, Solver, SolverSettings},
            math::Vec3,
            physics::{Body, StepFailure},
        };
        let previous = [Vec3::ZERO, Vec3::X].map(|p| Body::new(1., p).unwrap());
        let mut terms = NO_TERMS;
        terms.matrix[0][0] = -1.;
        let mut stiffness = Stiffness::default();
        stiffness.add([0, 1], [false; 2], &terms);
        let result = project_stiff(
            (Solver::Psor, SolverSettings::default()),
            (&[], &[], Some(&stiffness)),
            None,
            None,
            &previous,
            &mut previous.clone(),
            0.01,
        );
        assert_eq!(result.err(), Some(StepFailure::SingularSystem));
    }

    // Uniform numbers in [-1, 1).
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1_u64 << 52) as f64 - 1.
        }
    }

    struct Problem {
        inverse: Vec<f64>,
        free: Vec<f64>,
        stiffness: Stiffness,
        rows: Vec<Constraint>,
        scalar: usize,
        friction: Vec<[f64; 3]>,
    }

    // Four bodies, the first one fixed. Three bushings with unsymmetric matrices, two of them on one pair.
    fn random_problem(
        rng: &mut Rng,
        stiff: f64,
        contacts: usize,
        spread: f64,
        extra: bool,
    ) -> Problem {
        const BODIES: usize = 4;
        let fixed = |id: usize| id == 0;
        let (mut inverse, mut free) = (Vec::new(), Vec::new());
        for id in 0..BODIES {
            for _ in 0..6 {
                let (m, v) = (10_f64.powf(spread * rng.next()), 2. * rng.next());
                inverse.push(if fixed(id) { 0. } else { m });
                free.push(if fixed(id) { 0. } else { v });
            }
        }
        let mut stiffness = Stiffness::default();
        for ids in [[0, 1], [1, 2], [2, 1]] {
            let mut g = [[0.; 12]; 6];
            g.iter_mut().flatten().for_each(|v| *v = rng.next());
            let mut d = [[0.; 6]; 6];
            for (i, row) in d.iter_mut().enumerate() {
                for (j, v) in row.iter_mut().enumerate() {
                    *v = stiff
                        * if i == j {
                            1.5 + rng.next()
                        } else {
                            0.15 * rng.next()
                        };
                }
            }
            let mut terms = NO_TERMS;
            for i in 0..12 {
                for j in 0..12 {
                    for k in 0..6 {
                        for l in 0..6 {
                            terms.matrix[i][j] += g[k][i] * d[k][l] * g[l][j];
                        }
                    }
                }
            }
            stiffness.add(ids, ids.map(fixed), &terms);
        }
        let row = |rng: &mut Rng| -> Vec<(usize, f64)> {
            let a = 1 + ((rng.next() + 1.) * 1.5) as usize % 3;
            let b = (a + 1 + ((rng.next() + 1.) * 1.5) as usize % 3) % BODIES;
            (0..12)
                .map(|k| (6 * [a, b][k / 6] + k % 6, rng.next()))
                .collect()
        };
        let mut rows = Vec::new();
        for i in 0..10 {
            let (jac, bias) = (row(rng), rng.next());
            rows.push(match i {
                1 | 4 | 8 => Constraint::unilateral(jac, bias),
                2 | 6 => {
                    let limit = 0.2 + 0.2 * rng.next();
                    Constraint::bounded(jac, bias, -limit, limit)
                }
                _ => Constraint::bilateral(jac, bias),
            });
        }
        rows[3].compliance = 0.1;
        // Rows in directions that the bilateral rows 0 and 5 hold: a sum of the two with the residual `rest`.
        let held = |rng: &mut Rng, rest: f64, rows: &[Constraint]| {
            let mut jac = vec![0.; 6 * BODIES];
            let mut bias = rest;
            for i in [0, 5] {
                let weight = 1. + rng.next();
                bias += weight * rows[i].bias;
                for &(k, x) in rows[i].jacobian() {
                    jac[k] += weight * x;
                }
            }
            (jac.into_iter().enumerate().collect::<Vec<_>>(), bias)
        };
        if extra {
            for (k, rest) in [0., 0.5, 0., 0.7, -0.7, -0.5].into_iter().enumerate() {
                let (jac, bias) = held(rng, rest, &rows);
                rows.push(match k {
                    0 | 1 => Constraint::unilateral(jac, bias),
                    5 => Constraint::bounded(jac, bias, f64::NEG_INFINITY, 0.),
                    _ => Constraint::bounded(jac, bias, -0.3, 0.2),
                });
            }
        }
        let scalar = rows.len();
        let mut friction = Vec::new();
        for _ in 0..contacts {
            rows.push(Constraint::unilateral(row(rng), rng.next()));
            for _ in 0..2 {
                rows.push(Constraint::bilateral(row(rng), 0.));
            }
            friction.push([0.5 + 0.4 * rng.next(), 0., 0.]);
        }
        if extra && contacts > 0 {
            for rest in [0., 0.5] {
                let (jac, bias) = held(rng, rest, &rows);
                rows.push(Constraint::unilateral(jac, bias));
                let (jac, bias) = held(rng, 0., &rows);
                rows.push(Constraint::bilateral(jac, bias));
                rows.push(Constraint::bilateral(row(rng), 0.));
                friction.push([0.5, 0., 0.]);
            }
        }
        Problem {
            inverse,
            free,
            stiffness,
            rows,
            scalar,
            friction,
        }
    }

    // Largest violation of the momentum balance `M (v - v_free) + K v = Jᵀ λ` (as a velocity), of the scalar rows and of the
    // contact rows with a friction disk.
    fn violations(p: &Problem, rows: &[Constraint], v: &[f64]) -> [f64; 3] {
        let mut balance: Vec<f64> = (0..v.len())
            .map(|i| {
                if p.inverse[i] == 0. {
                    0.
                } else {
                    (v[i] - p.free[i]) / p.inverse[i]
                }
            })
            .collect();
        for (&(i, j), x) in &p.stiffness.entries {
            balance[i] += x * v[j];
        }
        for row in rows {
            for &(i, x) in row.jacobian() {
                balance[i] -= x * row.lambda;
            }
        }
        let momentum = balance.iter().zip(&p.inverse).map(|(b, m)| (b * m).abs());
        let mut worst = [momentum.fold(0., f64::max), 0., 0.];
        for (row, original) in rows[..p.scalar].iter().zip(&p.rows) {
            let r = original.residual(v, row.lambda).unwrap();
            let (lower, upper) = (
                original.project(f64::NEG_INFINITY),
                original.project(f64::INFINITY),
            );
            assert!(row.lambda >= lower && row.lambda <= upper);
            let e = if row.lambda == lower && row.lambda < upper {
                (-r).max(0.)
            } else if row.lambda == upper {
                r.max(0.)
            } else {
                r.abs()
            };
            worst[1] = f64::max(worst[1], e);
        }
        for (k, mu) in p.friction.iter().enumerate() {
            let at = p.scalar + 3 * k;
            let l = [0, 1, 2].map(|i| rows[at + i].lambda);
            let r = [0, 1, 2].map(|i| p.rows[at + i].residual(v, 0.).unwrap());
            assert!(l[0] >= 0.);
            let normal = if l[0] > 0. {
                r[0].abs()
            } else {
                (-r[0]).max(0.)
            };
            let (size, slip) = (
                crate::math::hypot(l[1], l[2]),
                crate::math::hypot(r[1], r[2]),
            );
            assert!(size <= mu[0] * l[0] * (1. + 1e-12) + 1e-14, "{l:?} {mu:?}");
            // Slip opposes a saturated impulse. A smaller impulse stops the slip.
            let slide = if size < mu[0] * l[0] * (1. - 1e-9) {
                slip
            } else {
                (r[1] * l[1] + r[2] * l[2] + slip * size).abs() / size.max(1e-300)
            };
            worst[2] = f64::max(worst[2], normal.max(if l[0] > 0. { slide } else { 0. }));
        }
        worst
    }

    /// Stiffness, spread of the masses in powers of ten, and the limit for the momentum balance.
    const SYSTEMS: [(f64, f64, f64); 4] = [
        (0.1, 1., 1e-11),
        (10., 1., 1e-10),
        (1e4, 1., 1e-7),
        (1e4, 3., 1e-5),
    ];

    #[test]
    fn random_systems_satisfy_the_equations_of_motion() {
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
        for (stiff, spread, limit) in SYSTEMS {
            for (extra, contacts, sweeps) in [
                (false, 0, true),
                (false, 4, true),
                (true, 0, true),
                (true, 0, false),
                (true, 4, true),
            ] {
                let mut solved = 0;
                for _ in 0..40 {
                    let p = random_problem(&mut rng, stiff, contacts, spread, extra);
                    let (mut free, mut rows) = (p.free.clone(), p.rows.clone());
                    let mut reduced = p
                        .stiffness
                        .reduce(&p.inverse, &mut free, &mut rows, p.scalar)
                        .unwrap();
                    assert_eq!(reduced.removed.len(), 5);
                    // Exactly the rows on held directions lose their Jacobian.
                    let held = reduced.rows.iter().filter(|r| r.jacobian().is_empty());
                    let expected = if extra { 6 + contacts } else { 0 };
                    assert_eq!(held.count(), expected, "{stiff} {spread}");
                    let part = &mut reduced.rows;
                    let solution = if contacts > 0 {
                        let (at, mu) = (reduced.scalar, &p.friction);
                        coulomb::solve_resistance(&p.inverse, &free, part, at, mu, 1e-9, 4096)
                    } else if sweeps {
                        let solver = Psor {
                            tolerance: 1e-10,
                            max_iterations: 768,
                            ..Psor::default()
                        };
                        solver.solve(&p.inverse, &free, part)
                    } else {
                        Bb::default().solve(&p.inverse, &free, part)
                    }
                    .unwrap();
                    let v = if solution.converged {
                        solution.velocity
                    } else if contacts == 0 {
                        refine(&p.inverse, &free, part, 1e-10).unwrap()
                    } else {
                        // The sweeps can need more iterations for a stiff contact.
                        continue;
                    };
                    solved += 1;
                    reduced.finish(&mut rows);
                    let [balance, scalar, contact] = violations(&p, &rows, &v);
                    assert!(balance <= limit, "{stiff} {spread}: {balance:e}");
                    assert!(scalar <= 1e-9 && contact <= 2e-9, "{scalar:e} {contact:e}");
                }
                assert!(solved >= 10, "{stiff} {spread} {contacts}: {solved}");
            }
        }
    }

    /// A bilateral row holds the direction of a one-sided row that has a residual of the wrong sign. No direct solution exists,
    /// so the full system stays, and its refinement finds no velocity.
    #[test]
    fn a_violated_row_on_a_held_direction_has_no_solution() {
        for (sign, lower, upper) in [(1., 0., f64::INFINITY), (-1., f64::NEG_INFINITY, 0.)] {
            for (residual, solved) in [(0.1, true), (1e-9, true), (-1e-9, true), (-0.1, false)] {
                let mut rows = [
                    Constraint::bilateral(vec![(0, 1.)], 0.),
                    Constraint::bounded(vec![(0, 1.)], sign * residual, lower, upper),
                ];
                let mut free = vec![1.; 12];
                let reduced = coupled()
                    .reduce(&[1.; 12], &mut free, &mut rows, 2)
                    .unwrap();
                assert_eq!(reduced.removed.is_empty(), !solved, "{sign} {residual}");
            }
        }
    }

    /// A hub with many bushings keeps sparse factors when it leaves the system last.
    #[test]
    fn a_hub_is_eliminated_after_its_bushings() {
        let mut stiffness = Stiffness::default();
        for id in 1..50 {
            stiffness.add([0, id], [false; 2], &NO_TERMS);
        }
        let order = stiffness.order();
        assert_eq!(order.len(), 50);
        assert!(order[48..].contains(&0), "{order:?}");
    }

    /// Contacts of loose bodies beside a mount and a joint stay as they are, without dense columns.
    #[test]
    fn rows_apart_from_the_joints_keep_their_columns() {
        const LOOSE: usize = 20;
        let n = 6 * (3 + LOOSE);
        let inverse = vec![1.; n];
        // A joint on the free body 2, then one row per loose body, then a limit on the bushed body 0.
        let mut rows = vec![Constraint::bilateral(vec![(12, 1.)], 0.)];
        rows.extend((3..3 + LOOSE).map(|b| Constraint::unilateral(vec![(6 * b, 1.)], 0.)));
        rows.push(Constraint::unilateral(vec![(0, 1.), (12, -1.)], 0.));
        let scalar = rows.len();
        let reduced = coupled()
            .reduce(&inverse, &mut vec![1.; n], &mut rows, scalar)
            .unwrap();
        assert_eq!(reduced.rows.len(), LOOSE + 1);
        assert_eq!(reduced.coupled, [LOOSE]);
        assert_eq!(reduced.gain.len(), 2);
    }
}
