//! Backward Euler tangent for the pressure-dependent cone return.
use super::{Branch, DruckerPrager, Return};
use crate::tetra::Error;

/// Stress rows and engineering strain columns, ordered xx, yy, zz, xy, yz, xz.
pub(super) fn stiffness(m: &DruckerPrager, p: &Return) -> Result<[[f64; 6]; 6], Error> {
    // On the apex the returned stress is a constant hydrostatic pressure.
    let (direction, bulk, radial) = match p.branch {
        Branch::Apex => return Ok([[0.; 6]; 6]),
        Branch::Elastic => ([0.; 6], m.bulk, 0.),
        Branch::Face => {
            let coupling = 9. * m.alpha * (m.bulk * m.dilatancy);
            let denominator = m.mu + coupling;
            if !denominator.is_finite() || denominator <= 0. || p.radius <= 0. {
                return Err(Error::NumericalFailure);
            }
            // With n = s_trial / r, dr = μ nᵀ de_eng. Both tensor shear
            // contributions are included by the engineering strain convention.
            let n = p.dev.map(|s| s / p.radius);
            (
                n,
                m.bulk * (m.mu / denominator),
                m.mu * (coupling / denominator),
            )
        }
    };

    // Differentiate the returned stress mean_new I + r_new n. The scaled
    // deviatoric projection captures changes of direction. Changes to mean
    // stress depend on dilatancy, while changes to radius depend on alpha.
    // Expanding the return avoids subtracting nearly equal bulk moduli.
    let shear = m.mu * p.scale;
    let mut tangent = [[0.; 6]; 6];
    for (i, row) in tangent.iter_mut().enumerate() {
        for (j, value) in row.iter_mut().enumerate() {
            let mut entry = if i < 3 && j < 3 {
                bulk - (2. / 3.) * shear
            } else {
                0.
            };
            if i == j {
                entry += if i < 3 { 2. * shear } else { shear };
            }
            entry += (radial - shear) * (direction[i] * direction[j]);
            let flow = if i < 3 {
                m.dilatancy * direction[j]
            } else {
                0.
            };
            let yield_term = if j < 3 { m.alpha * direction[i] } else { 0. };
            entry -= bulk * (3. * (flow + yield_term));
            if !entry.is_finite() {
                return Err(Error::NumericalFailure);
            }
            *value = entry;
        }
    }
    Ok(tangent)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check_derivative(m: &DruckerPrager, strain: [f64; 6]) -> [[f64; 6]; 6] {
        let tangent = m.trial(strain).unwrap().tangent;
        let h = 1e-7;
        for col in 0..6 {
            let sample = |delta| {
                let mut e = strain;
                e[col] += delta;
                m.trial(e).unwrap().stress
            };
            let plus = sample(h);
            let minus = sample(-h);
            for row in 0..6 {
                let expected = (plus[row] - minus[row]) / (2. * h);
                let actual = tangent[row][col];
                assert!(
                    (actual - expected).abs() < 2e-6,
                    "({row},{col}): {actual} vs {expected}"
                );
            }
        }
        tangent
    }

    #[test]
    fn elastic_response_and_hydrostatic_apex() {
        let model = DruckerPrager::new(1200., 0.25, 8., 0.2, 0.1).unwrap();
        let elastic = check_derivative(&model, [0.; 6]);
        assert_eq!(elastic[3][3], 480.);
        let apex = check_derivative(&model, [0.05, 0.05, 0.05, 0., 0., 0.]);
        assert_eq!(apex, [[0.; 6]; 6]);
    }

    #[test]
    fn mixed_shear_on_cone_distinguishes_flow_and_yield_directions() {
        let strain = [0.025, -0.021, -0.008, 0.04, -0.026, 0.017];
        for dilatancy in [0., 0.05, 0.2] {
            let model = DruckerPrager::new(1200., 0.25, 8., 0.2, dilatancy).unwrap();
            let tangent = check_derivative(&model, strain);
            let difference = (tangent[0][3] - tangent[3][0]).abs();
            if dilatancy == 0.2 {
                assert!(difference < 1e-12);
            } else {
                assert!(difference > 1.);
            }
        }
    }
}
