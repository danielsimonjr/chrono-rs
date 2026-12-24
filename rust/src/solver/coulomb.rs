//! Sequential projected impulses for scalar joints and Coulomb contacts.
//! As in ChSolverPSOR, friction rows are grouped by contact and updates
//! affect subsequent constraints immediately. The normal is unilateral,
//! followed by sliding and optional spinning and rolling projections.
//! Each projection uses the current fixed normal impulse. Unlike Chrono
//! ChConstraintRollingNormal, torque projection does not adjust that impulse.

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
    radius: f64,
) -> Result<([f64; 2], f64), SolveError> {
    let trace = finite(rows[0].0 + rows[1].0)?;
    if radius == 0.0 {
        return Ok(([0.0; 2], 0.0));
    }
    let mut next = [0.0; 2];
    let mut residual = [0.0; 2];
    for i in 0..2 {
        let lambda = rows[i].1;
        residual[i] = contact[i].residual(velocity, lambda)?;
        next[i] = finite(lambda - residual[i] / trace)?;
    }
    let length = finite(crate::math::hypot(next[0], next[1]))?;
    if length > radius {
        let scale = radius / length;
        for i in 0..2 {
            next[i] *= scale;
            residual[i] = (rows[i].1 - next[i]) * trace;
        }
    }
    Ok((next, finite(crate::math::hypot(residual[0], residual[1]))?))
}

fn apply_disk(
    constraints: &[Constraint],
    rows: &mut [(f64, f64)],
    inverse_mass: &[f64],
    velocity: &mut [f64],
    radius: f64,
) -> Result<(), SolveError> {
    let (next, _) = tangent_step(constraints, rows, velocity, radius)?;
    for (i, value) in next.into_iter().enumerate() {
        constraints[i].increment(velocity, inverse_mass, value - rows[i].1)?;
        rows[i].1 = value;
    }
    Ok(())
}

fn spin_step(
    constraint: &Constraint,
    (diagonal, lambda): (f64, f64),
    velocity: &[f64],
    limit: f64,
) -> Result<(f64, f64), SolveError> {
    if limit == 0. {
        return Ok((0., 0.));
    }
    let residual = constraint.residual(velocity, lambda)?;
    let next = finite(lambda - residual / diagonal)?.clamp(-limit, limit);
    let violation = residual.clamp(diagonal * (lambda - limit), diagonal * (lambda + limit));
    Ok((next, violation.abs()))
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
    let count = constraints.len().saturating_sub(joint_rows) / 3;
    solve_with::<false>(
        inverse_mass,
        free_velocity,
        constraints,
        joint_rows,
        std::iter::repeat_n([friction, 0., 0.], count),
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
    solve_with::<false>(
        inverse_mass,
        free_velocity,
        constraints,
        joint_rows,
        friction.iter().map(|&mu| [mu, 0., 0.]),
        tolerance,
        max_iterations,
    )
}

/// Each `[sliding, rolling, spinning]` contact starts with N,U,V. A nonzero
/// rolling or spinning coefficient (in metres) adds three angular rows in
/// spin, roll-U, roll-V order. Each zero coefficient disables its own torque.
/// The normal lower bound is minus the cohesive impulse. The scalar step
/// clamps at that limit. Only sliding uses the shifted normal load.
pub(crate) fn solve_resistance(
    inverse_mass: &[f64],
    free_velocity: &[f64],
    constraints: &mut [Constraint],
    joint_rows: usize,
    friction: &[[f64; 3]],
    tolerance: f64,
    max_iterations: usize,
) -> Result<Solution, SolveError> {
    solve_with::<true>(
        inverse_mass,
        free_velocity,
        constraints,
        joint_rows,
        friction.iter().copied(),
        tolerance,
        max_iterations,
    )
}

fn width([_, roll, spin]: [f64; 3]) -> usize {
    if roll > 0. || spin > 0. {
        6
    } else {
        3
    }
}

fn solve_with<const COHESIVE: bool>(
    inverse_mass: &[f64],
    free_velocity: &[f64],
    constraints: &mut [Constraint],
    joint_rows: usize,
    friction: impl Iterator<Item = [f64; 3]> + Clone,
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
    let joints = &constraints[..joint_rows];
    let mut offset = joint_rows;
    for mu in friction.clone() {
        let count = width(mu);
        if mu.iter().any(|v| !v.is_finite() || *v < 0.) || constraints.len() - offset < count {
            return Err(SolveError::InvalidSettings);
        }
        for (i, c) in constraints[offset..offset + count].iter().enumerate() {
            let valid_lower = if i == 0 {
                c.lower == 0. || (COHESIVE && c.lower.is_finite() && c.lower < 0.)
            } else {
                c.lower == f64::NEG_INFINITY
            };
            if !valid_lower || c.upper != f64::INFINITY {
                return Err(SolveError::InvalidConstraint(offset + i));
            }
        }
        offset += count;
    }
    if offset != constraints.len() {
        return Err(SolveError::InvalidSettings);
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
        let mut start = joint_rows;
        for mu @ [slide, roll, spin] in friction.clone() {
            let end = start + width(mu);
            let group = &mut rows[start..end];
            let c = &constraints[start..end];
            scalar_step(&c[0], &mut group[0], inverse_mass, &mut velocity)?;
            let normal = group[0].1;
            apply_disk(
                &c[1..3],
                &mut group[1..3],
                inverse_mass,
                &mut velocity,
                finite(slide * finite(normal - c[0].lower)?)?,
            )?;
            if group.len() == 6 {
                let (next, _) =
                    spin_step(&c[3], group[3], &velocity, finite(spin * normal.max(0.))?)?;
                c[3].increment(&mut velocity, inverse_mass, next - group[3].1)?;
                group[3].1 = next;
                apply_disk(
                    &c[4..],
                    &mut group[4..],
                    inverse_mass,
                    &mut velocity,
                    finite(roll * normal.max(0.))?,
                )?;
            }
            start = end;
        }
        iterations += 1;

        // Later impulses can perturb earlier rows. Include projected angular
        // velocities as well as linear velocities in the final residual.
        max_violation = 0.0;
        for (c, &(diagonal, lambda)) in joints.iter().zip(&rows) {
            let residual = c.residual(&velocity, lambda)?;
            max_violation = max_violation.max(c.violation(residual, diagonal, lambda));
        }
        let mut start = joint_rows;
        for mu @ [slide, roll, spin] in friction.clone() {
            let end = start + width(mu);
            let group = &rows[start..end];
            let c = &constraints[start..end];
            let (diagonal, normal) = group[0];
            let residual = c[0].residual(&velocity, normal)?;
            max_violation = max_violation.max(c[0].violation(residual, diagonal, normal));
            let (_, violation) = tangent_step(
                &c[1..3],
                &group[1..3],
                &velocity,
                slide * (normal - c[0].lower),
            )?;
            max_violation = max_violation.max(violation);
            if group.len() == 6 {
                let (_, twist) = spin_step(&c[3], group[3], &velocity, spin * normal.max(0.))?;
                let (_, rolling) =
                    tangent_step(&c[4..], &group[4..], &velocity, roll * normal.max(0.))?;
                max_violation = max_violation.max(twist).max(rolling);
            }
            start = end;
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
        assert!((crate::math::hypot(p, q) - 1.0).abs() < 1e-12);
        assert!((u * q - v * p).abs() < 1e-10 && u * p + v * q < 0.0);
        assert!(crate::math::hypot(u, v) > 1.0);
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

    fn angular_contact() -> Vec<Constraint> {
        let mut rows = contact().to_vec();
        rows.extend((3..6).map(|i| Constraint::bilateral(vec![(i, 1.)], 0.)));
        rows
    }

    #[test]
    fn resistance_uses_normal_impulse_and_is_independent_of_sliding() {
        let mut rows = angular_contact();
        let free = [-2., 1., 2., -1., 3., 4.];
        for (roll, spin) in [(0., 0.125), (0.25, 0.), (0.25, 0.125)] {
            let result = solve_resistance(
                &[1.; 6],
                &free,
                &mut rows,
                0,
                &[[0., roll, spin]],
                1e-11,
                100,
            )
            .unwrap();
            assert!(result.converged);
            assert_eq!(rows[0].lambda, 2.);
            assert_eq!(&result.velocity[..3], &[0., 1., 2.]);
            assert_eq!(rows[3].lambda, 2. * spin);
            assert!((rows[4].lambda + 1.2 * roll).abs() < 1e-12);
            assert!((rows[5].lambda + 1.6 * roll).abs() < 1e-12);
        }
        let mut separating = free;
        separating[0] = 1.;
        let result = solve_resistance(
            &[1.; 6],
            &separating,
            &mut rows,
            0,
            &[[1., 1., 1.]],
            1e-11,
            100,
        )
        .unwrap();
        assert_eq!(result.velocity, separating);
        assert!(rows.iter().all(|row| row.lambda == 0.));
    }

    #[test]
    fn mixed_contact_sizes_after_a_joint_include_angular_residuals() {
        let mut rows = vec![Constraint::bilateral(vec![(9, 1.)], -2.)];
        rows.extend(angular_contact());
        rows.push(Constraint::unilateral(vec![(6, 1.)], 0.));
        rows.extend((7..9).map(|i| Constraint::bilateral(vec![(i, 1.)], 0.)));
        let free = [-2., 0., 0., 0.1, 0.1, -0.2, -1., 3., 0., 0.];
        let run = |rows: &mut [Constraint], n| {
            solve_resistance(
                &[1.; 10],
                &free,
                rows,
                1,
                &[[0., 1., 1.], [0.5, 0., 0.]],
                1e-11,
                n,
            )
            .unwrap()
        };
        let early = run(&mut rows, 1);
        assert!(!early.converged && early.max_violation > 0.1);
        let result = run(&mut rows, 100);
        assert!(result.converged);
        assert!(result.velocity[..7].iter().all(|v| v.abs() < 1e-11));
        assert_eq!(&result.velocity[7..], &[2.5, 0., 2.]);
    }

    #[test]
    fn later_rolling_impulse_requires_rechecking_spin() {
        let mut rows = angular_contact();
        rows[4] = Constraint::bilateral(vec![(3, 0.5), (4, 1.)], 0.);
        let run = |rows: &mut [Constraint], n| {
            solve_resistance(
                &[1.; 6],
                &[-2., 0., 0., 0., 1., 0.],
                rows,
                0,
                &[[0., 1., 1.]],
                1e-11,
                n,
            )
            .unwrap()
        };
        let early = run(&mut rows, 1);
        assert!(!early.converged);
        let result = run(&mut rows, 100);
        assert!(result.converged);
        assert!((rows[3].lambda - 0.5).abs() < 1e-10);
        assert!((rows[4].lambda + 1.).abs() < 1e-10);
    }

    #[test]
    fn invalid_resistance_blocks_are_atomic() {
        let mut rows = angular_contact();
        rows[0].lambda = 7.;
        let run = |rows: &mut [Constraint], mu| {
            solve_resistance(&[1.; 6], &[0.; 6], rows, 0, &[mu], 1e-10, 10).unwrap_err()
        };
        for mu in [
            [0.; 3],
            [0., -0.1, 0.],
            [0., 0., f64::NAN],
            [1., f64::INFINITY, 0.],
        ] {
            assert_eq!(run(&mut rows, mu), SolveError::InvalidSettings);
        }
        assert_eq!(run(&mut rows[..3], [1.; 3]), SolveError::InvalidSettings);
        rows[3] = Constraint::unilateral(vec![(3, 1.)], 0.);
        assert_eq!(run(&mut rows, [1.; 3]), SolveError::InvalidConstraint(3));
        assert_eq!(rows[0].lambda, 7.);
    }

    #[test]
    fn cohesive_disk_clamps_tension_but_only_compression_resists_rotation() {
        let mut rows = angular_contact();
        rows[0] = Constraint::bounded(vec![(0, 1.)], 0., -0.25, f64::INFINITY);
        for (speed, normal, shear, angular) in [
            (0.5, -0.25, 0., 0.),
            (0.125, -0.125, -0.0625, 0.),
            (0., 0., -0.125, 0.),
            (-0.25, 0.25, -0.25, -0.25),
        ] {
            let result = solve_resistance(
                &[1.; 6],
                &[speed, 2., 0., 2., 2., 0.],
                &mut rows,
                0,
                &[[0.5, 1., 1.]],
                1e-10,
                100,
            )
            .unwrap();
            assert!(result.converged);
            assert_eq!(rows[0].lambda, normal);
            assert_eq!(rows[1].lambda, shear);
            assert_eq!(rows[3].lambda, angular);
            assert_eq!(rows[4].lambda, angular);
        }
    }

    #[test]
    fn cohesive_lower_bounds_are_internal_only() {
        let mut rows = contact();
        rows[0] = Constraint::bounded(vec![(0, 1.)], 0., -0.25, f64::INFINITY);
        let expected = SolveError::InvalidConstraint(0);
        assert_eq!(
            solve(&[1.; 3], &[0.; 3], &mut rows, 0, 0., 1e-10, 10).unwrap_err(),
            expected
        );
        assert_eq!(
            solve_pairs(&[1.; 3], &[0.; 3], &mut rows, 0, &[0.], 1e-10, 10).unwrap_err(),
            expected
        );
        for lower in [f64::NEG_INFINITY, 0.1, f64::NAN] {
            rows[0] = Constraint::bounded(vec![(0, 1.)], 0., lower, f64::INFINITY);
            assert_eq!(
                solve_resistance(&[1.; 3], &[0.; 3], &mut rows, 0, &[[0.; 3]], 1e-10, 10)
                    .unwrap_err(),
                expected
            );
        }
    }
}
