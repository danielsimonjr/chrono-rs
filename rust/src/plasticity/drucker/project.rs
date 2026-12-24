//! Backward-Euler return to the Drucker–Prager cone, tension positive.
use super::{Branch, DruckerPrager, Return};
use crate::tetra::Error;
use std::f64::consts::FRAC_1_SQRT_2;

pub(super) fn project(m: &DruckerPrager, trial: [f64; 6]) -> Result<Return, Error> {
    if !trial.iter().all(|x| x.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    let mean = m.bulk * (trial[0] + trial[1] + trial[2]);
    let mut dev = [0.; 6];
    for i in 0..3 {
        // Taking differences first preserves small strains superposed on
        // a large volumetric strain. Shear inputs are engineering strains.
        let a = trial[i] - trial[(i + 1) % 3];
        let b = trial[i] - trial[(i + 2) % 3];
        dev[i] = m.mu * (2. * (a / 3. + b / 3.));
        dev[i + 3] = m.mu * trial[i + 3];
    }
    // J2 = s:s / 2, with two copies of every off-diagonal component.
    let mut radius = 0_f64;
    for i in 0..3 {
        radius = crate::math::hypot(
            crate::math::hypot(radius, dev[i] * FRAC_1_SQRT_2),
            dev[i + 3],
        );
    }
    let capacity = m.intercept - 3. * m.alpha * mean;
    let excess = radius - capacity;
    if !mean.is_finite() || !excess.is_finite() {
        return Err(Error::NumericalFailure);
    }

    let mut flow = [0.; 6];
    let (branch, scale, updated_mean) = if excess <= 0. {
        (Branch::Elastic, 1., mean)
    } else {
        let dilatation = m.bulk * m.dilatancy;
        let coupling = 9. * m.alpha * dilatation;
        let denominator = m.mu + coupling;
        let delta = excess / denominator;
        if !denominator.is_finite() || !delta.is_finite() || delta <= 0. {
            return Err(Error::NumericalFailure);
        }
        // Equivalent to r - mu*delta, without subtracting nearly equal
        // numbers. In particular, for alpha=0 the retained radius equals
        // the intercept even for arbitrarily large trial shear.
        let retained = radius * (coupling / denominator) + capacity * (m.mu / denominator);
        if !retained.is_finite() {
            return Err(Error::NumericalFailure);
        }
        if radius == 0. || retained <= 0. {
            // The vertex is a tensile cutoff even with zero dilatancy.
            let apex = m.intercept / (3. * m.alpha);
            let normal_strain = (apex / m.bulk) / 3.;
            flow = trial;
            for normal in &mut flow[..3] {
                *normal -= normal_strain;
            }
            (Branch::Apex, 0., apex)
        } else {
            for i in 0..3 {
                flow[i] = delta * (0.5 * (dev[i] / radius) + m.dilatancy);
                flow[i + 3] = delta * (dev[i + 3] / radius);
            }
            (
                Branch::Face,
                retained / radius,
                mean - 3. * dilatation * delta,
            )
        }
    };
    let mut stress = dev.map(|s| s * scale);
    for normal in &mut stress[..3] {
        *normal += updated_mean;
    }
    if !stress.iter().chain(&flow).all(|x| x.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    Ok(Return {
        mean: updated_mean,
        stress,
        flow,
        dev,
        radius,
        scale,
        branch,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    // K=800 Pa and mu=480 Pa.
    fn cone(dilatancy: f64) -> DruckerPrager {
        DruckerPrager::new(1200., 0.25, 12., 0.2, dilatancy).unwrap()
    }

    fn near(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-12, "{actual} vs {expected}");
    }

    #[test]
    fn compression_increases_shear_capacity() {
        let p = project(&cone(0.1), [-0.01, -0.01, -0.01, 0.05, 0., 0.]).unwrap();
        assert!(matches!(p.branch, Branch::Elastic));
        assert_eq!(p.flow, [0.; 6]);
        near(p.scale, 1.);
        near(p.radius, 24.);
        near(p.stress[0], -24.);
        near(p.stress[3], 24.);
    }

    #[test]
    fn nonassociated_shear_return_lies_on_the_face() {
        for shear in 3..6 {
            let mut trial = [0.; 6];
            trial[shear] = -0.05;
            let p = project(&cone(0.1), trial).unwrap();
            assert!(matches!(p.branch, Branch::Face));
            let delta = 12. / 624.;
            near(p.flow[shear], -delta);
            near(p.dev[shear], -24.);
            near(p.stress[shear], -24. + 480. * delta);
            for i in 0..3 {
                near(p.flow[i], 0.1 * delta);
                near(p.stress[i], -240. * delta);
            }
            near(
                p.stress[shear].abs() + 0.2 * p.stress[..3].iter().sum::<f64>(),
                12.,
            );
        }
    }

    #[test]
    fn tensile_apex_removes_shear_even_without_dilation() {
        for (dilatancy, shear) in [(0., 0.), (0., 0.005), (0.1, 0.005)] {
            let p = project(&cone(dilatancy), [0.02, 0.02, 0.02, shear, 0., 0.]).unwrap();
            assert!(matches!(p.branch, Branch::Apex));
            near(p.scale, 0.);
            for i in 0..3 {
                near(p.stress[i], 20.);
                near(p.flow[i], 0.02 - 20. / 2400.);
            }
            near(p.flow[3], shear);
            near(p.stress[3], 0.);
        }
    }

    #[test]
    fn cylindrical_limit_keeps_the_hydrostatic_stress() {
        let cylinder = DruckerPrager::new(1200., 0.25, 8. * 3_f64.sqrt(), 0., 0.).unwrap();
        let p = project(&cylinder, [0.05, 0., 0., 0., 0., 0.]).unwrap();
        assert!(matches!(p.branch, Branch::Face));
        near(p.scale, 0.5);
        near(p.stress[0], 56.);
        near(p.stress[1], 32.);
        near(p.flow[0], 1. / 60.);
        near(p.flow[1], -1. / 120.);
        let extreme = project(&cylinder, [0., 0., 0., 1e190, 0., 0.]).unwrap();
        near(extreme.stress[3], 8. * 3_f64.sqrt());
        assert!(matches!(
            project(&cylinder, [f64::MAX; 6]),
            Err(Error::NumericalFailure)
        ));
    }
}
