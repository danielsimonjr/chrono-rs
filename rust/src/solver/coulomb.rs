//! Sequential projected impulses for scalar joints and Coulomb contacts.
//! As in ChSolverPSOR, friction rows are grouped by contact and updates
//! affect subsequent constraints immediately. The normal is unilateral,
//! followed by a two-dimensional projection at fixed normal impulse.

use super::{finite, initialize, Constraint, InitialState, Solution, SolveError};

fn scalar_step(
    constraint: &Constraint,
    (diagonal, lambda): &mut (f64, f64),
    inverse_mass: &[f64],
    velocity: &mut [f64],
) -> Result<(), SolveError> {
    let residual = constraint.residual(velocity, *lambda)?;
    let next = constraint.project(finite(*lambda - residual / *diagonal)?);
    constraint.increment(velocity, inverse_mass, next - *lambda)?;
    *lambda = next;
    Ok(())
}

// Evaluate both tangents at the same velocity. The trace of their 2×2
// positive semidefinite Schur block bounds its largest eigenvalue. A common
// step of 1/trace makes the sliding impulse oppose the physical slip even
// for unequal tangent effective masses and rotated tangent bases.
fn tangent_step(
    contact: &[Constraint],
    rows: &[(f64, f64)],
    velocity: &[f64],
    friction: f64,
) -> Result<([f64; 2], f64), SolveError> {
    let radius = finite(friction * rows[0].1)?;
    let trace = finite(rows[1].0 + rows[2].0)?;
    if radius == 0.0 {
        return Ok(([0.0; 2], 0.0));
    }
    let mut next = [0.0; 2];
    let mut residual = [0.0; 2];
    for i in 0..2 {
        let lambda = rows[i + 1].1;
        residual[i] = contact[i + 1].residual(velocity, lambda)?;
        next[i] = finite(lambda - residual[i] / trace)?;
    }
    let length = finite(next[0].hypot(next[1]))?;
    if length > radius {
        let scale = radius / length;
        for i in 0..2 {
            next[i] *= scale;
            residual[i] = (rows[i + 1].1 - next[i]) * trace;
        }
    }
    Ok((next, finite(residual[0].hypot(residual[1]))?))
}

/// Solve joint and contact constraints with a cold start. The first
/// `joint_rows` rows may have arbitrary scalar bounds. Each subsequent
/// triple is one unilateral normal and two unbounded orthonormal tangents.
/// Friction limits the tangent impulse norm to μ times the normal impulse.
///
/// The tolerance is an absolute projected velocity residual. Zero runs
/// a fixed number of sweeps. Errors leave all input multipliers unchanged.
/// An unconverged solution contains the last iterate.
pub fn solve(
    inverse_mass: &[f64],
    free_velocity: &[f64],
    constraints: &mut [Constraint],
    joint_rows: usize,
    friction: f64,
    tolerance: f64,
    max_iterations: usize,
) -> Result<Solution, SolveError> {
    if !friction.is_finite() || friction < 0.0 {
        return Err(SolveError::InvalidSettings);
    }
    solve_with(
        inverse_mass,
        free_velocity,
        constraints,
        joint_rows,
        |_| friction,
        tolerance,
        max_iterations,
    )
}

/// Like [solve], with one finite, nonnegative coefficient per contact triple
/// in the order following the initial joint rows.
pub fn solve_pairs(
    inverse_mass: &[f64],
    free_velocity: &[f64],
    constraints: &mut [Constraint],
    joint_rows: usize,
    friction: &[f64],
    tolerance: f64,
    max_iterations: usize,
) -> Result<Solution, SolveError> {
    if friction.len() != constraints.len().saturating_sub(joint_rows) / 3
        || friction.iter().any(|&mu| !mu.is_finite() || mu < 0.0)
    {
        return Err(SolveError::InvalidSettings);
    }
    solve_with(
        inverse_mass,
        free_velocity,
        constraints,
        joint_rows,
        |i| friction[i],
        tolerance,
        max_iterations,
    )
}

fn solve_with(
    inverse_mass: &[f64],
    free_velocity: &[f64],
    constraints: &mut [Constraint],
    joint_rows: usize,
    friction: impl Fn(usize) -> f64,
    tolerance: f64,
    max_iterations: usize,
) -> Result<Solution, SolveError> {
    if !tolerance.is_finite()
        || tolerance < 0.0
        || max_iterations == 0
        || joint_rows > constraints.len()
        || !(constraints.len() - joint_rows).is_multiple_of(3)
    {
        return Err(SolveError::InvalidSettings);
    }
    let (joints, contacts) = constraints.split_at(joint_rows);
    for (i, c) in contacts.iter().enumerate() {
        let lower = if i % 3 == 0 { 0.0 } else { f64::NEG_INFINITY };
        if c.lower != lower || c.upper != f64::INFINITY {
            return Err(SolveError::InvalidConstraint(joint_rows + i));
        }
    }
    let InitialState {
        mut velocity,
        mut rows,
    } = initialize(inverse_mass, free_velocity, constraints, false)?;
    let mut iterations = 0;
    let mut max_violation = 0.0_f64;
    while !rows.is_empty() && iterations < max_iterations {
        for (joint, row) in joints.iter().zip(&mut rows) {
            scalar_step(joint, row, inverse_mass, &mut velocity)?;
        }
        for (index, (contact, group)) in contacts
            .as_chunks::<3>()
            .0
            .iter()
            .zip(rows[joint_rows..].as_chunks_mut::<3>().0)
            .enumerate()
        {
            scalar_step(&contact[0], &mut group[0], inverse_mass, &mut velocity)?;
            let (next, _) = tangent_step(contact, group, &velocity, friction(index))?;
            for (i, value) in next.into_iter().enumerate() {
                let lambda = &mut group[i + 1].1;
                contact[i + 1].increment(&mut velocity, inverse_mass, value - *lambda)?;
                *lambda = value;
            }
        }
        iterations += 1;

        // Later impulses can perturb earlier rows. Re-evaluate all residuals
        // at the end of the sweep, including the projection of sliding contacts.
        max_violation = 0.0;
        let scalar_rows = joints.iter().zip(&rows).chain(
            contacts
                .iter()
                .step_by(3)
                .zip(rows[joint_rows..].iter().step_by(3)),
        );
        for (c, &(diagonal, lambda)) in scalar_rows {
            let residual = c.residual(&velocity, lambda)?;
            max_violation = max_violation.max(c.violation(residual, diagonal, lambda));
        }
        for (index, (contact, group)) in contacts
            .as_chunks::<3>()
            .0
            .iter()
            .zip(rows[joint_rows..].as_chunks::<3>().0)
            .enumerate()
        {
            let (_, violation) = tangent_step(contact, group, &velocity, friction(index))?;
            max_violation = max_violation.max(violation);
        }
        if max_violation < tolerance {
            break;
        }
    }
    for (c, (_, lambda)) in constraints.iter_mut().zip(rows) {
        c.lambda = lambda;
    }
    Ok(Solution {
        velocity,
        iterations,
        max_violation,
        converged: max_violation <= tolerance,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn contact() -> [Constraint; 3] {
        [
            Constraint::unilateral(vec![(0, 1.0)], 0.0),
            Constraint::bilateral(vec![(1, 1.0)], 0.0),
            Constraint::bilateral(vec![(2, 1.0)], 0.0),
        ]
    }

    #[test]
    fn sticking_cancels_small_slip_and_ignores_old_impulses() {
        let mut rows = contact();
        rows[0].lambda = 100.0;
        rows[1].lambda = -90.0;
        let result = solve(&[1.; 3], &[-2., 0.3, -0.4], &mut rows, 0, 0.5, 1e-11, 100).unwrap();
        assert!(result.converged);
        assert!(result.velocity.iter().all(|v| v.abs() < 1e-11));
        assert_eq!(rows[0].lambda, 2.0);
        assert!((rows[1].lambda + 0.3).abs() < 1e-11);
        assert!((rows[2].lambda - 0.4).abs() < 1e-11);
    }

    #[test]
    fn sliding_impulse_opposes_final_slip_for_unequal_tangent_masses() {
        let mut rows = contact();
        let result = solve(
            &[1., 0.5, 2.],
            &[-2., 3., 4.],
            &mut rows,
            0,
            0.5,
            1e-11,
            100,
        )
        .unwrap();
        assert!(result.converged);
        let (u, v) = (result.velocity[1], result.velocity[2]);
        let (p, q) = (rows[1].lambda, rows[2].lambda);
        assert!((p.hypot(q) - 1.0).abs() < 1e-12);
        assert!((u * q - v * p).abs() < 1e-10 && u * p + v * q < 0.0);
        assert!(u.hypot(v) > 1.0);
    }

    #[test]
    fn rotating_the_tangent_basis_preserves_the_solution() {
        let mut rotated = contact();
        rotated[1] = Constraint::bilateral(vec![(1, 0.6), (2, 0.8)], 0.);
        rotated[2] = Constraint::bilateral(vec![(1, -0.8), (2, 0.6)], 0.);
        let run = |rows: &mut [Constraint]| {
            solve(&[1., 0.5, 2.], &[-2., 3., 4.], rows, 0, 0.5, 1e-11, 100).unwrap()
        };
        let a = run(&mut contact());
        let b = run(&mut rotated);
        assert!(a.converged && b.converged);
        for (u, v) in a.velocity.iter().zip(b.velocity) {
            assert!((u - v).abs() < 1e-10);
        }
    }

    #[test]
    fn zero_friction_and_separation_have_no_tangent_impulse() {
        for (normal, mu) in [(-1., 0.), (1., 2.)] {
            let mut rows = contact();
            let result = solve(&[1.; 3], &[normal, 1., 2.], &mut rows, 0, mu, 1e-10, 10).unwrap();
            assert!(result.converged);
            assert_eq!(result.velocity, [normal.max(0.), 1., 2.]);
            assert_eq!([rows[1].lambda, rows[2].lambda], [0., 0.]);
        }
    }

    #[test]
    fn joint_couples_two_masses_to_one_contact() {
        // Impact on body 0 must also stop body 3 through the rod.
        let mut rows = vec![Constraint::bilateral(vec![(0, 1.), (3, -1.)], 0.)];
        rows.extend(contact());
        let run = |rows: &mut [Constraint], limit| {
            solve(&[1.; 4], &[-1., 4., 0., -1.], rows, 1, 0.5, 1e-11, limit).unwrap()
        };
        let first = run(&mut rows, 1);
        assert!(!first.converged);
        assert_eq!(first.max_violation, 1.0);
        let result = run(&mut rows, 100);
        assert!(result.converged);
        assert!(result.velocity[3].abs() < 1e-11);
        assert!((rows[1].lambda - 2.0).abs() < 1e-10);
        assert!((result.velocity[1] - 3.0).abs() < 1e-10);
    }

    #[test]
    fn malformed_triples_fail_without_mutating_impulses() {
        let mut rows = contact();
        rows[0].lambda = 7.0;
        let run = |rows: &mut [Constraint], n| {
            solve(&[1.; 3], &[0.; 3], rows, n, 0.5, 1e-10, 10).unwrap_err()
        };
        assert_eq!(run(&mut rows, 4), SolveError::InvalidSettings);
        assert_eq!(run(&mut rows, 1), SolveError::InvalidSettings);
        rows[2] = Constraint::unilateral(vec![(2, 1.)], 0.);
        assert_eq!(run(&mut rows, 0), SolveError::InvalidConstraint(2));
        assert_eq!(rows[0].lambda, 7.0);
    }

    #[test]
    fn independent_contact_friction_after_joint_rows() {
        let mut rows = vec![Constraint::bilateral(vec![(6, 1.)], -1.)];
        rows.extend(contact());
        rows.extend([
            Constraint::unilateral(vec![(3, 1.)], 0.),
            Constraint::bilateral(vec![(4, 1.)], 0.),
            Constraint::bilateral(vec![(5, 1.)], 0.),
        ]);
        let free = [-2., 1., 0., -2., 1., 0., 0.];
        let result = solve_pairs(&[1.; 7], &free, &mut rows, 1, &[0.25, 1.], 1e-11, 100).unwrap();
        assert!(result.converged);
        // Contact one slides at its limit, while contact two sticks.
        assert_eq!(result.velocity[1], 0.5);
        assert!(result.velocity[4].abs() < 1e-11);
        assert_eq!(result.velocity[6], 1.);
        assert_eq!(rows[2].lambda, -0.5);
        assert!((rows[5].lambda + 1.).abs() < 1e-11);
    }

    #[test]
    fn pair_coefficients_must_match_triples_and_be_finite_nonnegative() {
        let mut rows = contact();
        rows[0].lambda = 7.;
        for mu in [&[][..], &[0., 1.], &[-0.1], &[f64::NAN], &[f64::INFINITY]] {
            assert_eq!(
                solve_pairs(&[1.; 3], &[0.; 3], &mut rows, 0, mu, 1e-10, 10).unwrap_err(),
                SolveError::InvalidSettings
            );
            assert_eq!(rows[0].lambda, 7.);
        }
        assert!(
            solve_pairs(&[], &[], &mut [], 0, &[], 1e-10, 10)
                .unwrap()
                .converged
        );
    }
}
