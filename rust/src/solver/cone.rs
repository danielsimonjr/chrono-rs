//! NSC impulse projections from ChConstraintContactNormal::Project and
//! ChConstraintRollingNormal::Project, without cohesion. Unlike the disk
//! solver, these projections can change the normal impulse.
use super::{finite, SolveError};

const ORIGIN: f64 = 1e-14;

fn slide([n, u, v]: &mut [f64; 3], mu: f64) -> Result<(), SolveError> {
    if mu == 0. {
        *u = 0.;
        *v = 0.;
        if *n < 0. {
            *n = 0.;
        }
        return Ok(());
    }

    let mu2 = finite(mu * mu)?;
    let n2 = finite(*n * *n)?;
    let t2 = finite(*v * *v + *u * *u)?;
    // Order and strict inequalities matter, including for negative normal
    // guesses when the friction coefficient exceeds one.
    if (*n <= 0. && t2 < n2 / mu2) || n.abs() < ORIGIN {
        [*n, *u, *v] = [0.; 3];
    } else if t2 >= n2 * mu2 {
        let t = t2.sqrt();
        *n = finite((t * mu + *n) / (mu2 + 1.))?;
        let scale = finite(*n * mu / t)?;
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

/// Project contact rows only, ordered N,U,V then optional spin,roll-U,roll-V.
/// Coefficients are sliding, rolling and spinning in that order.
pub(super) fn project(mut impulses: &mut [f64], friction: &[[f64; 3]]) -> Result<(), SolveError> {
    let mut expected = 0;
    for &[slide, roll, spin] in friction {
        if !slide.is_finite()
            || slide < 0.
            || !(roll as f32).is_finite()
            || roll < 0.
            || !(spin as f32).is_finite()
            || spin < 0.
        {
            return Err(SolveError::InvalidSettings);
        }
        expected += if roll > 0. || spin > 0. { 6 } else { 3 };
    }
    if impulses.len() != expected {
        return Err(SolveError::InvalidSettings);
    }
    if impulses.iter().any(|x| !x.is_finite()) {
        return Err(SolveError::NumericalOverflow);
    }

    for &[mu, roll, spin] in friction {
        let (force, rest) = impulses
            .split_first_chunk_mut()
            .ok_or(SolveError::InvalidSettings)?;
        slide(force, mu)?;
        impulses = rest;
        if roll > 0. || spin > 0. {
            let (torque, rest) = impulses.split_at_mut(3);
            // Both projections use the same normal after sliding. Rolling
            // may overwrite the normal set by spin, just as in Chrono.
            let original = force[0];
            angular(&mut force[0], original, &mut torque[..1], spin as f32)?;
            angular(&mut force[0], original, &mut torque[1..], roll as f32)?;
            impulses = rest;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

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
