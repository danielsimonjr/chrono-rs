//! Linearised implicit Euler terms of stiff loads, as ChTimestepperEulerImplicitLinearized applies them to
//! ChLoadBodyBodyBushing*: the velocity after the step solves `H v = M v0 + dt f + Jᵀ λ` under the constraints, with the
//! system matrix `H = M + dt R + dt² K`, `R = -dQ/dv` and `K = -dQ/dx` of the load. `H` is not symmetric.
//!
//! The solution is the one of a direct solver of Chrono (ChSolverSparseLU, ChSolverSparseQR) and, with contacts, of
//! ChSolverADMM. The other solvers of Chrono refuse a system with `K` or `R`. A sparse LU factorization of `H` gives each row
//! its response column `H⁻¹ Jᵀ`, which is `Eq` of ChConstraint. The bilateral rows then leave the system by a direct solution.
//! Only limits, bounded rows and contacts remain for the solver of the world, with columns that contain the joints.
use crate::{dense::solve_general, linear::CsrMatrix, loads::ImplicitTerms, solver::Constraint};
use std::collections::{BTreeMap, BTreeSet};

/// Largest dense matrix of bilateral rows, as for the refinement of joint systems. More rows stay in the iterative solution.
const MAX_ROWS: usize = 512;
/// Accepted velocity residual of an eliminated row, as for the contact solution of the step.
const RESIDUAL: f64 = 1e-7;

/// Velocity per unit impulse of a row, as (degree of freedom, value).
type Column = Vec<(usize, f64)>;

/// `dt R + dt² K` of the stiff loads of one step, as sparse entries between degrees of freedom of the projection (six per body:
/// world velocity, then angular velocity in the frame of the body at the start of the step).
#[derive(Default)]
pub(crate) struct Stiffness {
    entries: BTreeMap<(usize, usize), f64>,
    /// Momentum of the loads on a degree of freedom, beside the force of the start of the step.
    momentum: BTreeMap<usize, f64>,
}

impl Stiffness {
    /// Add the terms of a load between the bodies `ids`. Fixed bodies carry no degrees of freedom.
    pub(crate) fn add(&mut self, ids: [usize; 2], fixed: [bool; 2], terms: &ImplicitTerms) {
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

    pub(crate) fn is_empty(&self) -> bool {
        self.entries.is_empty()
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
        let mut touched = vec![false; free.len()];
        for (j, (&at, column)) in coupled.iter().zip(&other).enumerate() {
            let i = kept[at];
            let mut used = Vec::new();
            let mut add = |column: &Column, factor: f64| {
                for &(k, x) in column {
                    if !touched[k] {
                        touched[k] = true;
                        used.push(k);
                    }
                    work[k] += factor * x;
                }
            };
            add(column, 1.);
            let factors = gain.iter().skip(j + 1).step_by(m);
            for (column, &factor) in own.iter().zip(factors) {
                if factor != 0. {
                    add(column, factor);
                }
            }
            let diagonal = product(i, &work);
            used.sort_unstable();
            let sparse = used.iter().map(|&k| (k, work[k]));
            let sparse = sparse.filter(|&(_, x)| x != 0.).collect();
            for k in used {
                (work[k], touched[k]) = (0., false);
            }
            rows[at].set_response(sparse, diagonal);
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
    use crate::solver::refine;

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
