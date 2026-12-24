//! NSC impulse projections from ChConstraintContactNormal::Project and
//! ChConstraintRollingNormal::Project. Unlike the disk
//! solver, these projections can change the normal impulse.
use super::{finite, Constraint, SolveError};

const ORIGIN: f64 = 1e-14;

pub(super) fn slide([n, u, v]: &mut [f64; 3], mu: f64, cohesion: f64) -> Result<(), SolveError> {
    // ChConstraintContactNormal tests the shifted normal, but stores the
    // physical impulse. The polar branch drops the bond, resetting N to
    // zero rather than saturating at the tensile limit.
    let shifted = finite(*n + cohesion)?;
    if mu == 0. {
        *u = 0.;
        *v = 0.;
        if shifted < 0. {
            *n = 0.;
        }
        return Ok(());
    }

    if shifted >= ORIGIN && *u == 0. && *v == 0. {
        return Ok(());
    }
    let mu2 = finite(mu * mu)?;
    // Squaring an extremely small coefficient can erase the cone
    // altogether, even for a positive normal with exactly zero slip.
    if mu2 < f64::MIN_POSITIVE / (ORIGIN * ORIGIN) {
        let t = finite(crate::math::hypot(*u, *v))?;
        if (shifted <= 0. && t * mu < -shifted) || shifted.abs() < ORIGIN {
            [*n, *u, *v] = [0.; 3];
        } else if t > 0. && t >= shifted.abs() * mu {
            let projected = finite(t * mu + shifted)?;
            *n = finite(projected - cohesion)?;
            let radius = projected * mu;
            *u = (*u / t) * radius;
            *v = (*v / t) * radius;
        }
        return Ok(());
    }
    let n2 = finite(shifted * shifted)?;
    let t2 = finite(*v * *v + *u * *u)?;
    // Order and strict inequalities matter, including for negative normal
    // guesses when the friction coefficient exceeds one.
    if (shifted <= 0. && t2 < n2 / mu2) || shifted.abs() < ORIGIN {
        [*n, *u, *v] = [0.; 3];
    } else if t2 >= n2 * mu2 {
        let t = t2.sqrt();
        let projected = finite((t * mu + shifted) / (mu2 + 1.))?;
        let scale = finite(projected * mu / t)?;
        *n = finite(projected - cohesion)?;
        *u = finite(*u * scale)?;
        *v = finite(*v * scale)?;
    }
    Ok(())
}

// A single spin component or a pair of rolling components. Chrono stores
// these coefficients as floats and evaluates the denominator in float.
fn angular(
    n: &mut f64,
    original: f64,
    torque: &mut [f64],
    coefficient: f32,
) -> Result<(), SolveError> {
    if coefficient == 0. {
        // ChConstraintRollingNormal skips spin altogether at zero spin
        // friction. Its rolling shortcut instead clears both components.
        if torque.len() == 2 {
            torque.fill(0.);
            if original < 0. {
                *n = 0.;
            }
        }
        return Ok(());
    }
    let mu = f64::from(coefficient);
    let t = match torque {
        [spin] => spin.abs(),
        [u, v] => finite(*v * *v + *u * *u)?.sqrt(),
        _ => return Err(SolveError::InvalidSettings),
    };
    if t < mu * original {
        // In particular, leave any earlier change to the normal intact.
        return Ok(());
    }
    if t < -(1. / mu) * original || original.abs() < ORIGIN {
        *n = 0.;
        torque.fill(0.);
    } else {
        let denominator = finite(f64::from(coefficient * coefficient + 1.))?;
        *n = finite((t * mu + original) / denominator)?;
        let scale = finite(*n * mu / t)?;
        for value in torque {
            *value = finite(*value * scale)?;
        }
    }
    Ok(())
}

// Angular coefficients are cast to f32 during projection. A positive
// coefficient lost in that cast would request angular rows but bypass
// the spin projection, letting a tiny resistance stop an arbitrary spin.
fn contact_width([slide, roll, spin]: [f64; 3]) -> Result<usize, SolveError> {
    if !slide.is_finite()
        || slide < 0.
        || !crate::physics::valid_nsc_coefficient(roll)
        || !crate::physics::valid_nsc_coefficient(spin)
    {
        return Err(SolveError::InvalidSettings);
    }
    Ok(if roll > 0. || spin > 0. { 6 } else { 3 })
}

pub(super) fn validate_layout(
    constraints: &[Constraint],
    joint_rows: usize,
    friction: &[[f64; 3]],
) -> Result<(), SolveError> {
    let mut offset = joint_rows;
    if offset > constraints.len() {
        return Err(SolveError::InvalidSettings);
    }
    for &coefficients in friction {
        let size = contact_width(coefficients)?;
        if constraints.len() - offset < size {
            return Err(SolveError::InvalidSettings);
        }
        for (i, c) in constraints[offset..offset + size].iter().enumerate() {
            let valid_lower = if i == 0 {
                c.lower.is_finite() && c.lower <= 0.
            } else {
                c.lower == f64::NEG_INFINITY
            };
            if !valid_lower || c.upper != f64::INFINITY {
                return Err(SolveError::InvalidConstraint(offset + i));
            }
        }
        offset += size;
    }
    if offset != constraints.len() {
        return Err(SolveError::InvalidSettings);
    }
    Ok(())
}

pub(super) fn resistance(
    n: &mut f64,
    torque: &mut [f64; 3],
    roll: f64,
    spin: f64,
) -> Result<(), SolveError> {
    // Both projections use the same incoming normal. Rolling may
    // overwrite the normal set by spin, as in ChConstraintRollingNormal.
    let original = *n;
    angular(n, original, &mut torque[..1], spin as f32)?;
    angular(n, original, &mut torque[1..], roll as f32)
}

/// Project contact rows only, ordered N,U,V then optional spin,roll-U,roll-V.
/// Coefficients are sliding, rolling and spinning in that order.
/// The callback returns the cohesion impulse at a normal row offset.
pub(crate) fn project(
    mut impulses: &mut [f64],
    friction: &[[f64; 3]],
    cohesion: impl Fn(usize) -> f64,
) -> Result<(), SolveError> {
    let mut expected = 0;
    for &coefficients in friction {
        expected += contact_width(coefficients)?;
    }
    if impulses.len() != expected {
        return Err(SolveError::InvalidSettings);
    }
    if impulses.iter().any(|x| !x.is_finite()) {
        return Err(SolveError::NumericalOverflow);
    }

    for &[mu, roll, spin] in friction {
        let shift = cohesion(expected - impulses.len());
        if !shift.is_finite() || shift < 0. {
            return Err(SolveError::InvalidSettings);
        }
        let (force, rest) = impulses
            .split_first_chunk_mut()
            .ok_or(SolveError::InvalidSettings)?;
        slide(force, mu, shift)?;
        impulses = rest;
        if roll > 0. || spin > 0. {
            let (torque, rest) = impulses
                .split_first_chunk_mut()
                .ok_or(SolveError::InvalidSettings)?;
            resistance(&mut force[0], torque, roll, spin)?;
            impulses = rest;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn project(x: &mut [f64], friction: &[[f64; 3]]) -> Result<(), SolveError> {
        super::project(x, friction, |_| 0.)
    }

    #[test]
    fn cohesion_axis_cutoff_is_strict_and_resets_overload() {
        for (trial, expected) in [(-0.125, -0.125), (-0.25, -0.25), (-0.5, 0.)] {
            let mut x = [trial, 3., 4.];
            slide(&mut x, 0., 0.25).unwrap();
            assert_eq!(x, [expected, 0., 0.]);
        }
    }

    #[test]
    fn cohesion_generator_interior_polar_and_origin() {
        let mut x = [
            -0.125, 0.25, 0., -0.125, 0.05, 0., -0.5, 0.1, 0., -0.25, 3., 4.,
        ];
        super::project(&mut x, &[[0.5, 0., 0.]; 4], |_| 0.25).unwrap();
        near(
            x,
            [-0.05, 0.1, 0., -0.125, 0.05, 0., 0., 0., 0., 0., 0., 0.],
        );
    }

    #[test]
    fn cohesion_uses_row_offsets_and_does_not_shift_angular_projection() {
        let mut x = [1., 0., 0., 2., 0., 0., -0.125, 0., 0.];
        super::project(&mut x, &[[0., 0., 1.], [0.; 3]], |i| match i {
            0 => 2.,
            6 => 0.25,
            _ => unreachable!(),
        })
        .unwrap();
        near(x, [1.5, 0., 0., 1.5, 0., 0., -0.125, 0., 0.]);
        assert!(super::project(&mut [f64::MAX, 0., 0.], &[[0.; 3]], |_| f64::MAX).is_err());
    }

    fn near<const N: usize>(actual: [f64; N], expected: [f64; N]) {
        for (a, b) in actual.into_iter().zip(expected) {
            assert!((a - b).abs() < 1e-14, "{a} vs {b}");
        }
    }

    #[test]
    fn sliding_axis_polar_interior_and_generator() {
        let mut x = [-2., 3., 4., -3., 3., 4., 4., 1., 1., 1., 3., -4.];
        project(
            &mut x,
            &[[0.; 3], [0.5, 0., 0.], [0.5, 0., 0.], [0.5, 0., 0.]],
        )
        .unwrap();
        near(x, [0., 0., 0., 0., 0., 0., 4., 1., 1., 2.8, 0.84, -1.12]);
        let mut x = [-1., 1., 0.];
        project(&mut x, &[[2., 0., 0.]]).unwrap();
        assert_eq!(x, [-1., 1., 0.]);
    }

    #[test]
    fn angular_underflow_is_rejected_before_any_projection() {
        let mut rows = vec![Constraint::unilateral(vec![(0, 1.)], 0.)];
        rows.extend((1..6).map(|i| Constraint::bilateral(vec![(i, 1.)], 0.)));
        let smallest = f64::from(f32::from_bits(1));
        for axis in [1, 2] {
            let mut coefficients = [0.; 3];
            coefficients[axis] = smallest;
            assert_eq!(super::validate_layout(&rows, 0, &[coefficients]), Ok(()));
            coefficients[axis] = smallest / 2.;
            assert_eq!(
                super::validate_layout(&rows, 0, &[coefficients]),
                Err(SolveError::InvalidSettings)
            );
            let mut impulses = [-1., 2., 3., 1., 0., 0., 4., 5., 6.];
            let before = impulses;
            assert_eq!(
                project(&mut impulses, &[[0.; 3], coefficients]),
                Err(SolveError::InvalidSettings)
            );
            assert_eq!(impulses, before);
        }
    }

    #[test]
    fn spin_and_roll_reuse_the_post_slide_normal() {
        // Slide gives N=2. Spin projects to (5,-5). Rolling then uses
        // N=2 to give (3.6,1.08,1.44), retaining the projected spin.
        let mut x = [1., 3., 0., -8., 3., 4.];
        project(&mut x, &[[1., 0.5, 1.]]).unwrap();
        near(x, [3.6, 2., 0., -5., 1.08, 1.44]);

        // An interior roll leaves the spin projection's normal intact.
        let mut x = [2., 1., 0., -8., 0.5, 0.];
        project(&mut x, &[[1., 0.5, 1.]]).unwrap();
        near(x, [5., 1., 0., -5., 0.5, 0.]);
    }

    #[test]
    fn zero_spin_skips_spin_but_zero_roll_clears_rolling() {
        let mut x = [
            2., 0., 0., -8., 3., 4., 2., 0., 0., -8., 3., 4., -2., 1., 2.,
        ];
        project(&mut x, &[[0., 0.5, 0.], [0., 0., 1.], [0.; 3]]).unwrap();
        near(
            x,
            [
                3.6, 0., 0., -8., 1.08, 1.44, 5., 0., 0., -5., 0., 0., 0., 0., 0.,
            ],
        );
    }

    #[test]
    fn origin_guard_and_strict_boundary() {
        let mut x = [0.9e-14, 3., 4., 1e-14, 3., 4., 0., 0., 0., -1., 2., 3.];
        project(&mut x, &[[1., 0., 0.], [1., 0., 0.], [0., 0.5, 1.]]).unwrap();
        let n = (5. + 1e-14) / 2.;
        near(x, [0., 0., 0., n, 0.6 * n, 0.8 * n, 0., 0., 0., 0., 0., 0.]);
    }

    #[test]
    fn angular_denominator_is_single_precision() {
        let mut x = [1., 0., 0., -2., 0., 0.];
        project(&mut x, &[[0., 0., 0.3]]).unwrap();
        let mu = 0.3f32;
        let n = (1. + 2. * f64::from(mu)) / f64::from(mu * mu + 1.);
        assert_eq!(x, [n, 0., 0., -n * f64::from(mu), 0., 0.]);
    }

    #[test]
    fn microscopic_sliding_radius_uses_unsquared_projection() {
        let mut v = [1., 3., 4.];
        super::slide(&mut v, 1e-200, 0.).unwrap();
        assert_eq!(v[0], 1.);
        assert!((v[1] * 1e200 - 0.6).abs() < 1e-15);
        assert!((v[2] * 1e200 - 0.8).abs() < 1e-15);
    }

    #[test]
    fn invalid_blocks_and_unrepresentable_values_are_rejected() {
        assert_eq!(project(&mut [], &[]), Ok(()));
        for coeff in [
            [0., 0., 1.],
            [0., -1., 0.],
            [f64::NAN, 0., 0.],
            [0., f64::MAX, 0.],
        ] {
            assert_eq!(
                project(&mut [1.; 3], &[coeff]),
                Err(SolveError::InvalidSettings)
            );
        }
        assert_eq!(
            project(&mut [0.; 6], &[[0.; 3]]),
            Err(SolveError::InvalidSettings)
        );
        assert_eq!(
            project(&mut [1., f64::MAX, 0.], &[[1., 0., 0.]]),
            Err(SolveError::NumericalOverflow)
        );
        assert!(project(&mut [1.; 6], &[[0., 1e30, 1e30]]).is_ok());
        assert!(project(&mut [1., 0., 0., 1e31, 0., 0.], &[[0., 0., 1e30]]).is_err());
    }
}
