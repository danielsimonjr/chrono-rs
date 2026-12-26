//! Active-set correction after a projected solve stalls on a small joint or shaft assembly.
//! Start with the projected impulses and update which rows are at a bound.
//! Free rows enforce equality, including compliance on the Schur diagonal.
//! Rows with their own response column (stiff loads) give a Schur matrix without symmetry.
use super::{initialize, Constraint};
use crate::{
    dense::{solve_general, Cholesky},
    linear::CsrMatrix,
};

// Rows that [refine] takes. The two chains of a tracked vehicle have about 700.
const MAX_ROWS: usize = 4096;

/// Rows that [refine] factors as a dense matrix; it factors a larger set, up to 4,096 rows, as a sparse one.
///
/// Four solid axles alone contribute 296 rows, before steering and driveline constraints. The bound limits each dense
/// f64 matrix to 2 MiB without changing the coordinate limit used by modal and structural models.
pub const MAX_DENSE_ROWS: usize = 512;

// Entries of the sparse factors, fill-in included: 16 MiB in f64 values.
const MAX_SPARSE_ENTRIES: usize = 1 << 21;

/// Correct the active set, leaving every impulse untouched on failure.
/// Only independent scalar bounds are supported, never Coulomb triples.
///
/// `inverse` is the diagonal inverse mass (per degree of freedom), `free` the velocity without impulses and `tolerance` the
/// absolute limit on each row residual `J v + bias + compliance λ`, in the units of the row. A consistent singular set of
/// rows, such as a closed loop of revolute joints with parallel axes, is solved by QR factorization with column
/// pivoting, which reveals its rank: the dependent rows share their impulse. Rows that stall at the rounding error of their own
/// terms (light and heavy bodies in one loop) are accepted there. Returns the velocity and writes each `lambda`, or returns
/// None with the impulses unchanged: more than 4,096 rows, an invalid row or tolerance, rows that contradict each other.
/// More than [MAX_DENSE_ROWS] rows are factored as a sparse matrix, which takes neither dependent rows nor rows of stiff loads.
pub fn refine(
    inverse: &[f64],
    free: &[f64],
    constraints: &mut [Constraint],
    tolerance: f64,
) -> Option<Vec<f64>> {
    if constraints.len() > MAX_ROWS || !tolerance.is_finite() || tolerance < 0. {
        return None;
    }
    let initial = initialize(inverse, free, constraints, true).ok()?;
    let mut impulse: Vec<_> = initial.rows.iter().map(|&(_, lambda)| lambda).collect();
    let mut velocity = initial.velocity;
    let mut active: Vec<_> = constraints
        .iter()
        .zip(&impulse)
        .map(|(c, &lambda)| lambda == c.lower || lambda == c.upper)
        .collect();
    let bounded = constraints
        .iter()
        .filter(|c| c.lower < c.upper && (c.lower.is_finite() || c.upper.is_finite()))
        .count();

    // A sliding brake can stick, or a sticking clutch can start sliding.
    // Cap the number of active sets even for degenerate, cycling sets.
    let mut sets = 1..(2 * bounded + 2).min(32);
    let mut error = f64::INFINITY;
    loop {
        let unknown: Vec<_> = initial
            .rows
            .iter()
            .enumerate()
            .filter(|(i, _)| !active[*i])
            .map(|(i, &(diagonal, _))| (i, diagonal.abs().sqrt()))
            .collect();
        if !unknown.is_empty() {
            let (values, change) = free_step(inverse, constraints, &unknown, &velocity, &impulse)?;
            // Stop at the first bound on the path to the free minimizer.
            // Stepping all the way then clamping individual impulses would
            // leave the other rows unsatisfied.
            let mut fraction = 1.;
            let mut hit = None;
            for (&(id, scale), &value) in unknown.iter().zip(&values) {
                let c = &constraints[id];
                let delta = value / scale;
                let target = impulse[id] + delta;
                if !target.is_finite() {
                    return None;
                }
                let bound = c.project(target);
                if target != bound {
                    let step = (bound - impulse[id]) / delta;
                    if step <= fraction {
                        fraction = step;
                        hit = Some((id, bound));
                    }
                }
            }
            for (&(id, scale), value) in unknown.iter().zip(values) {
                impulse[id] = constraints[id].project(impulse[id] + fraction * (value / scale));
            }
            if let Some((id, bound)) = hit {
                active[id] = true;
                impulse[id] = bound;
            }
            match change {
                // A singular or sparse step moves the velocity by its own change, not by the sum of the large impulses.
                Some(change) => {
                    for (k, x) in change {
                        velocity[k] += fraction * x;
                        if !velocity[k].is_finite() {
                            return None;
                        }
                    }
                }
                None => {
                    velocity.copy_from_slice(free);
                    for (c, &lambda) in constraints.iter().zip(&impulse) {
                        c.increment(&mut velocity, inverse, lambda).ok()?;
                    }
                }
            }
            if hit.is_some() {
                sets.next()?;
                error = f64::INFINITY;
                continue;
            }
        }

        // Release a bound whose residual points into the feasible interval.
        // Check every row in original units before committing any impulses.
        let mut release = None;
        let mut worst = tolerance;
        let mut largest = 0_f64;
        for (i, c) in constraints.iter().enumerate() {
            let lambda = impulse[i];
            let residual = c.residual(&velocity, lambda).ok()?;
            let violation = c.violation(residual, initial.rows[i].0, lambda);
            largest = largest.max(violation);
            if active[i] && violation > worst {
                worst = violation;
                release = Some(i);
            }
        }
        if largest <= tolerance {
            for (c, lambda) in constraints.iter_mut().zip(impulse) {
                c.lambda = lambda;
            }
            return Some(velocity);
        }
        if let Some(id) = release {
            active[id] = false;
            sets.next()?;
            error = f64::INFINITY;
        } else if largest < 0.5 * error {
            // No bound changes. The linear solution meets a target relative to its right side, so a poor start leaves rows
            // above the absolute tolerance. Solve again for the rest. Rows that contradict each other do not improve.
            error = largest;
        } else {
            return None;
        }
    }
}

fn free_step(
    inverse: &[f64],
    constraints: &[Constraint],
    unknown: &[(usize, f64)],
    velocity: &[f64],
    impulse: &[f64],
) -> Option<Step> {
    let n = unknown.len();
    // Scale to a unit diagonal before factoring. Bodies and shafts
    // can have very different inertias, especially across reductions.
    let symmetric = unknown
        .iter()
        .all(|&(id, _)| constraints[id].response.is_none());
    if n > MAX_DENSE_ROWS {
        return if symmetric {
            sparse_step(inverse, constraints, unknown, velocity, impulse)
        } else {
            None
        };
    }
    let mut matrix = vec![0.; n * n];
    let mut rhs = Vec::with_capacity(n);
    let mut delta = vec![0.; velocity.len()];
    for (i, &(id, scale)) in unknown.iter().enumerate() {
        let c = &constraints[id];
        rhs.push(-c.residual(velocity, impulse[id]).ok()? / scale);
        c.increment(&mut delta, inverse, 1. / scale).ok()?;
        let dot = |other: usize| -> f64 {
            constraints[other]
                .jacobian
                .iter()
                .map(|&(k, x)| x * delta[k])
                .sum()
        };
        if symmetric {
            matrix[i * n + i] = 1.;
            for (j, &(other, weight)) in unknown[..i].iter().enumerate() {
                let value = dot(other) / weight;
                matrix[i * n + j] = value;
                matrix[j * n + i] = value;
            }
        } else {
            for (j, &(other, weight)) in unknown.iter().enumerate() {
                matrix[j * n + i] = dot(other) / weight;
            }
            matrix[i * n + i] += c.compliance / (scale * scale);
        }
        c.clear_increment(&mut delta);
    }
    if !symmetric {
        // Redundant rows are consistent up to rounding. The caller checks every row.
        return solve_general(&matrix, &rhs, n).map(|values| (values, None));
    }
    if let Ok(factor) = Cholesky::with_limit(&matrix, MAX_DENSE_ROWS) {
        // Reject tiny pivots that could yield large cancelling reactions.
        if (0..n).all(|i| factor.lower()[i * n + i].powi(2) > n as f64 * f64::EPSILON) {
            return factor.solve(&rhs).ok().map(|values| (values, None));
        }
    }
    singular_step(inverse, constraints, unknown, &rhs)
}

/// The free step of a large set: u = A y and Aᵀ u + D y = rhs with the columns A = M^-1/2 Jᵀ / scale, the scaled
/// velocity change u = M^1/2 dv, the scaled impulses y and D = compliance / scale^2, factored in a minimum degree order.
/// A chain of joints keeps the factors sparse where the Schur matrix of the dense step would fill.
fn sparse_step(
    inverse: &[f64],
    constraints: &[Constraint],
    unknown: &[(usize, f64)],
    velocity: &[f64],
    impulse: &[f64],
) -> Option<Step> {
    let mut dofs: Vec<usize> = unknown
        .iter()
        .flat_map(|&(id, _)| constraints[id].jacobian.iter().map(|&(k, _)| k))
        .filter(|&k| inverse[k] > 0.)
        .collect();
    dofs.sort_unstable();
    dofs.dedup();
    let m = dofs.len();
    let size = m + unknown.len();
    let mut entries: Vec<(usize, usize, f64)> = (0..m).map(|i| (i, i, 1.)).collect();
    let mut rhs = vec![0.; size];
    for (j, &(id, scale)) in unknown.iter().enumerate() {
        let c = &constraints[id];
        rhs[m + j] = -c.residual(velocity, impulse[id]).ok()? / scale;
        for &(k, x) in &c.jacobian {
            if let Ok(row) = dofs.binary_search(&k) {
                let value = inverse[k].sqrt() * x / scale;
                entries.push((row, m + j, -value));
                entries.push((m + j, row, value));
            }
        }
        if c.compliance > 0. {
            entries.push((m + j, m + j, c.compliance / (scale * scale)));
        }
    }
    let matrix = CsrMatrix::from_triplets(size, entries).ok()?;
    let factors = matrix.factor_lu_ordered(MAX_SPARSE_ENTRIES).ok()?;
    let mut solution = factors.solve(&rhs).ok()?;
    let values = solution.split_off(m);
    let change = dofs
        .iter()
        .zip(solution)
        .map(|(&k, x)| (k, inverse[k].sqrt() * x))
        .collect();
    Some((values, Some(change)))
}

/// Scaled impulses of the free rows and, from a singular or a large set, the velocity change as (degree of freedom, value).
type Step = (Vec<f64>, Option<Vec<(usize, f64)>>);

// Entries of the dense matrix of a singular step: 64 Mi bytes in f64.
const MAX_SINGULAR_ENTRIES: usize = 1 << 23;

/// Differential locks become redundant when all hubs are locked, and a closed loop of revolute joints with parallel axes
/// repeats its out-of-plane rows. QR with column pivoting of the columns M^-1/2 Jᵀ / scale (with √compliance / scale below)
/// reveals the rank and gives the least velocity change in the scaled velocities M^1/2 v. The impulses that hold a heavy body
/// can be large and cancel on a light one; the velocity change comes from the orthogonal factor and does not carry their
/// rounding error.
fn singular_step(
    inverse: &[f64],
    constraints: &[Constraint],
    unknown: &[(usize, f64)],
    rhs: &[f64],
) -> Option<Step> {
    let n = unknown.len();
    let mut dofs: Vec<usize> = unknown
        .iter()
        .flat_map(|&(id, _)| constraints[id].jacobian.iter().map(|&(k, _)| k))
        .collect();
    dofs.sort_unstable();
    dofs.dedup();
    let compliant: Vec<usize> = (0..n)
        .filter(|&i| constraints[unknown[i].0].compliance > 0.)
        .collect();
    let m = dofs.len() + compliant.len();
    if m.checked_mul(n)? > MAX_SINGULAR_ENTRIES {
        return None;
    }
    let mut a = vec![0.; m * n];
    for (j, &(id, scale)) in unknown.iter().enumerate() {
        let c = &constraints[id];
        for &(k, x) in &c.jacobian {
            let row = dofs.binary_search(&k).ok()?;
            a[j * m + row] = inverse[k].sqrt() * x / scale;
        }
        if let Ok(slot) = compliant.binary_search(&j) {
            a[j * m + dofs.len() + slot] = c.compliance.sqrt() / scale;
        }
    }
    let (u, values) =
        crate::dense::constrained_correction(&a, m, n, rhs, MAX_SINGULAR_ENTRIES).ok()?;
    let change = dofs
        .iter()
        .zip(&u)
        .map(|(&k, &x)| (k, inverse[k].sqrt() * x))
        .collect();
    Some((values, Some(change)))
}

#[cfg(test)]
mod tests {
    use super::*;

    // Rows of a system matrix H = [[2, 1], [-1, 2]] with H⁻¹ = [[2, -1], [1, 2]] / 5.
    fn unsymmetric(rows: &mut [Constraint]) {
        for row in rows {
            let mut j = [0.; 2];
            row.jacobian.iter().for_each(|&(i, v)| j[i] = v);
            let column = [(2. * j[0] - j[1]) / 5., (j[0] + 2. * j[1]) / 5.];
            let diagonal = j[0] * column[0] + j[1] * column[1];
            row.set_response(vec![(0, column[0]), (1, column[1])], diagonal);
        }
    }

    #[test]
    fn rows_with_a_response_solve_the_unsymmetric_system() {
        // One row v0 - v1 = 1 from v = (3, 4): H⁻¹ (1, -1) = (0.6, -0.2), so λ = 2 / 0.8.
        let mut rows = [Constraint::bilateral(vec![(0, 1.), (1, -1.)], -1.)];
        unsymmetric(&mut rows);
        let v = refine(&[9., 9.], &[3., 4.], &mut rows, 1e-12).unwrap();
        assert!((rows[0].lambda - 2.5).abs() < 1e-14);
        assert!((v[0] - 4.5).abs() < 1e-14 && (v[1] - 3.5).abs() < 1e-14);
        // Two rows that fix both velocities, then a redundant copy of the first row.
        let mut rows = [
            Constraint::bilateral(vec![(0, 1.)], -1.),
            Constraint::bilateral(vec![(1, 1.)], -2.),
            Constraint::bilateral(vec![(0, 1.)], -1.),
        ];
        unsymmetric(&mut rows);
        let v = refine(&[9., 9.], &[3., 4.], &mut rows, 1e-12).unwrap();
        assert!((v[0] - 1.).abs() < 1e-12 && (v[1] - 2.).abs() < 1e-12);
        // H (v - v0) = (2 (-2) + (-2), 2 + 2 (-2)) = (-6, -2).
        assert!((rows[0].lambda + rows[2].lambda + 6.).abs() < 1e-11);
        assert!((rows[1].lambda + 2.).abs() < 1e-11);
        // A limit that stays open and one that closes: λ1 = 1 / 0.4 and H⁻¹ (0, 1) = (-0.2, 0.4).
        let mut rows = [
            Constraint::unilateral(vec![(0, 1.)], -1.),
            Constraint::unilateral(vec![(1, 1.)], -5.),
        ];
        unsymmetric(&mut rows);
        let v = refine(&[9., 9.], &[3., 4.], &mut rows, 1e-12).unwrap();
        assert_eq!(rows[0].lambda, 0.);
        assert!((rows[1].lambda - 2.5).abs() < 1e-14);
        assert!((v[0] - 2.5).abs() < 1e-14 && (v[1] - 5.).abs() < 1e-14);
    }

    #[test]
    fn large_joint_systems_have_a_separate_bounded_correction_budget() {
        let n = crate::dense::MAX_DOF + 1;
        let mut rows: Vec<_> = (0..n)
            .map(|i| Constraint::bilateral(vec![(i, 1.)], -1.))
            .collect();
        let v = refine(&vec![1.; n], &vec![0.; n], &mut rows, 1e-12).unwrap();
        assert_eq!(v, vec![1.; n]);
        assert_eq!(
            crate::dense::validate(&vec![0.; n * n]),
            Err(crate::linear::LinearError::InvalidInput)
        );

        let mut oversized = vec![Constraint::bounded(vec![(0, 1.)], 0., 0., 0.); MAX_ROWS + 1];
        oversized[0].lambda = 1.;
        assert!(refine(&[1.], &[0.], &mut oversized, 1e-12).is_none());
        assert_eq!(oversized[0].lambda, 1.);
    }

    // A chain of point masses hanging from a fixed one, with one compliant and one closed bounded row: more rows than the
    // dense step takes. Every row holds and the impulses balance the change of momentum.
    #[test]
    fn a_long_chain_is_factored_as_a_sparse_system() {
        let n = 2 * MAX_DENSE_ROWS;
        let inverse: Vec<f64> = (0..n)
            .map(|i| [0., 1., 0.1, 4.][i.min(1 + i % 3)])
            .collect();
        let free: Vec<f64> = (0..n)
            .map(|i| if i == 0 { 0. } else { (i as f64).sin() })
            .collect();
        let mut rows: Vec<_> = (1..n)
            .map(|i| Constraint::bilateral(vec![(i - 1, -1.), (i, 1.)], 0.01 * (i % 5) as f64))
            .collect();
        rows[7].compliance = 0.25;
        rows[9] = Constraint::unilateral(vec![(9, 1.), (10, -1.)], -0.5);
        let v = refine(&inverse, &free, &mut rows, 1e-11).unwrap();
        for (i, c) in rows.iter().enumerate() {
            assert!(
                c.residual(&v, c.lambda).unwrap().abs() < 1e-11,
                "row {i} {}",
                c.lambda
            );
        }
        assert!(rows[9].lambda >= 0.);
        for i in 0..n {
            let push: f64 = rows
                .iter()
                .flat_map(|c| c.jacobian.iter().map(move |&(k, x)| (k, x * c.lambda)))
                .filter(|&(k, _)| k == i)
                .map(|(_, x)| x)
                .sum();
            assert!((v[i] - free[i] - inverse[i] * push).abs() < 1e-10, "{i}");
        }
    }

    #[test]
    fn scaled_rows_compliance_and_prescribed_impulses() {
        let mut rows = [
            Constraint::bounded(vec![(0, 1.)], 0., -2., -2.),
            Constraint::bilateral(vec![(0, 1.), (1, -1.)], 0.),
            Constraint::bilateral(vec![(1, 1e-4)], -1e-4),
        ];
        rows[1].lambda = 0.4;
        rows[2].lambda = 7.;
        rows[2].compliance = 1e-8;
        let v = refine(&[1., 0.5], &[6., 0.], &mut rows, 1e-12).unwrap();
        // v0 = 4 + lambda1, 2*v1 = -lambda1 + 1e-4*lambda2,
        // v0 = v1 and v1 + 1e-4*lambda2 = 1.
        for speed in v {
            assert!((speed - 1.25).abs() < 1e-12);
        }
        assert_eq!(rows[0].lambda, -2.);
        assert!((rows[2].lambda + 2500.).abs() < 1e-9);
    }

    #[test]
    fn duplicate_constraints_must_be_consistent() {
        let c = Constraint::bilateral(vec![(1, 1.), (0, -1.)], 0.);
        let mut rows = [c.clone(), c];
        let v = refine(&[1., 1.], &[2., 0.], &mut rows, 1e-10).unwrap();
        assert!(v.iter().all(|x| (*x - 1.).abs() < 1e-10));
        assert!(rows.iter().all(|r| (r.lambda - 0.5).abs() < 1e-10));
        rows[1].bias = 1.;
        let previous = rows.clone().map(|c| c.lambda);
        assert!(refine(&[1., 1.], &[2., 0.], &mut rows, 1e-10).is_none());
        assert_eq!(rows.map(|c| c.lambda), previous);
    }

    #[test]
    fn redundant_rows_can_have_roundoff_below_the_absolute_tolerance() {
        // A tiny correction with an irreducible 5e-13 velocity residual: the copies share the difference of their targets.
        let row = Constraint::bilateral(vec![(0, 1.)], -1e-6);
        let mut rows = [row.clone(), row];
        rows[1].bias += 1e-12;
        let v = refine(&[1.], &[0.], &mut rows, 1e-10).unwrap();
        assert!((v[0] - (1e-6 - 5e-13)).abs() < 1e-15);
        assert!((rows[0].lambda - rows[1].lambda).abs() < 1e-12);
        // Targets 1.5 times the tolerance apart: each copy keeps 0.75 times the tolerance.
        let row = Constraint::bilateral(vec![(0, 1.)], -1e-3);
        let mut rows = [row.clone(), row];
        rows[1].bias += 1.5e-10;
        let v = refine(&[1.], &[0.], &mut rows, 1e-10).unwrap();
        for r in &rows {
            assert!((r.residual(&v, 0.).unwrap().abs() - 0.75e-10).abs() < 1e-16);
        }
    }

    #[test]
    fn a_closed_loop_meets_the_absolute_tolerance_from_a_poor_start() {
        // Masses in a ring, each held to the next: the last row is redundant. The first linear solution stops at a relative
        // 1e-9, which leaves up to 1e-8 m/s of the speeds of 100 m/s. All masses end at the speed of the total momentum.
        for n in 3..80 {
            let mass = |i: usize| 1. + (i * i % 11) as f64;
            let inverse: Vec<f64> = (0..n).map(|i| 1. / mass(i)).collect();
            let free: Vec<f64> = (0..n).map(|i| 100. * (3. * i as f64).sin()).collect();
            let mut rows: Vec<_> = (0..n)
                .map(|i| Constraint::bilateral(vec![(i, 1.), ((i + 1) % n, -1.)], 0.))
                .collect();
            let v = refine(&inverse, &free, &mut rows, 1e-10)
                .unwrap_or_else(|| panic!("ring of {n} masses"));
            let momentum: f64 = (0..n).map(|i| mass(i) * free[i]).sum();
            let common = momentum / (0..n).map(mass).sum::<f64>();
            for speed in v {
                assert!((speed - common).abs() < 1e-8, "{n}: {speed} and {common}");
            }
        }
    }

    #[test]
    fn redundant_rows_must_meet_the_original_unscaled_tolerance() {
        // Scaled residuals are tiny, but the two velocity targets differ
        // by more than twice the permitted error in the original units.
        let row = Constraint::bilateral(vec![(0, 1e4)], -1.);
        let mut rows = [row.clone(), row];
        rows[1].bias += 3e-10;
        assert!(refine(&[1.], &[0.], &mut rows, 1e-10).is_none());
        assert_eq!(rows.map(|row| row.lambda), [0., 0.]);
    }

    #[test]
    fn release_and_reapply_bounds_when_clutches_switch_state() {
        for sign in [-1., 1.] {
            for start in [-1., 0.5, 1.] {
                let mut row = Constraint::bounded(vec![(0, 1.)], 0., -1., 1.);
                row.lambda = start;
                let mut rows = [row];
                let v = refine(&[1.], &[sign * 3.], &mut rows, 1e-10).unwrap();
                assert_eq!(rows[0].lambda, -sign);
                assert_eq!(v, [sign * 2.]);
                let v = refine(&[1.], &[sign * 0.5], &mut rows, 1e-10).unwrap();
                assert_eq!(rows[0].lambda, -sign * 0.5);
                assert_eq!(v, [0.]);
            }
        }
    }

    #[test]
    fn dependent_bounded_rows_share_the_impulse_up_to_capacity() {
        let row = Constraint::bounded(vec![(0, 1.)], 0., -1., 1.);
        let mut rows = [row.clone(), row];
        let v = refine(&[1.], &[3.], &mut rows, 1e-10).unwrap();
        assert_eq!(rows.map(|c| c.lambda), [-1., -1.]);
        assert_eq!(v, [1.]);
    }
}

#[cfg(test)]
mod ladder {
    use super::*;
    /// Spatial ladder of `cells` four-bar cells with parallel revolute axes.
    fn ladder(cells: usize, ratio: f64) -> (Vec<f64>, Vec<f64>, Vec<Constraint>) {
        // bodies: per cell a left post, a right post and a top rung; the bottom rung of cell 0 is the ground.
        let mut centers = vec![];
        let mut masses = vec![];
        for c in 0..cells {
            let y = c as f64;
            centers.push([0., y + 0.5, 0.]);
            masses.push(1.);
            centers.push([2., y + 0.5, 0.]);
            masses.push(1.);
            centers.push([1., y + 1., 0.]);
            masses.push(ratio);
        }
        let mut inverse = vec![];
        for &m in &masses {
            inverse.extend([1. / m; 3]);
            inverse.extend([12. / m, 12. / m, 6. / m]);
        }
        let mut rows = vec![];
        let mut pin = |a: Option<usize>, b: usize, p: [f64; 3]| {
            for k in 0..5 {
                let mut jac = vec![];
                for (body, sign) in [(a, 1.), (Some(b), -1.)] {
                    let Some(i) = body else { continue };
                    let x: [f64; 3] = centers[i];
                    let r = [p[0] - x[0], p[1] - x[1], p[2] - x[2]];
                    if k < 3 {
                        jac.push((6 * i + k, sign));
                        // (w x r)_k
                        let w = match k {
                            0 => [0., r[2], -r[1]],
                            1 => [-r[2], 0., r[0]],
                            _ => [r[1], -r[0], 0.],
                        };
                        for (j, v) in w.into_iter().enumerate() {
                            if v != 0. {
                                jac.push((6 * i + 3 + j, sign * v));
                            }
                        }
                    } else {
                        jac.push((6 * i + k, sign));
                    }
                }
                rows.push(Constraint::bilateral(jac, 0.));
            }
        };
        for c in 0..cells {
            let y = c as f64;
            let below = if c == 0 { None } else { Some(3 * c - 1) };
            pin(below, 3 * c, [0., y, 0.]);
            pin(below, 3 * c + 1, [2., y, 0.]);
            pin(Some(3 * c), 3 * c + 2, [0., y + 1., 0.]);
            pin(Some(3 * c + 1), 3 * c + 2, [2., y + 1., 0.]);
        }
        let free = (0..inverse.len()).map(|i| (1.7 * i as f64).sin()).collect();
        (inverse, free, rows)
    }

    /// Closed loops of revolute joints with parallel axes repeat 3 rows of each cell, and the rungs are 1e4 to 1e8 times
    /// heavier than the posts. An iterative solve of the singular Schur system stalls there.
    #[test]
    fn singular_badly_scaled_ladders_of_four_bar_cells() {
        for (cells, ratio) in [(3, 1e5), (1, 1e8), (8, 1e4), (3, 1.)] {
            let (inverse, free, mut rows) = ladder(cells, ratio);
            assert!(
                refine(&inverse, &free, &mut rows, 1e-10).is_some(),
                "{cells} {ratio}"
            );
        }
    }
}
