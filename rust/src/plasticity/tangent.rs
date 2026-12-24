//! Algorithmic tangent of the strain-based von Mises return in
//! ChContinuumPlasticVonMises::ComputeReturnMapping.
use super::{Projection, VonMises};
use crate::tetra::Error;

/// Derivative of stress with respect to the trial engineering strain.
/// At the yield boundary use the elastic branch, as in the return map.
pub(super) fn stiffness(
    material: &VonMises,
    trial: [f64; 6],
    projection: &Projection,
) -> Result<[[f64; 6]; 6], Error> {
    let q = projection.equivalent;
    let scale = projection.scale;
    let mut direction = [0.; 6];
    if q > material.elastic_yield {
        // n = dev(e)/q in tensor components. Form diagonal differences first
        // to avoid subtracting a rounded mean from nearly equal strains.
        let difference = |x: f64, y: f64| {
            let delta = x - y;
            if delta.is_finite() {
                delta / q
            } else {
                x / q - y / q
            }
        };
        for i in 0..3 {
            let a = difference(trial[i], trial[(i + 1) % 3]);
            let b = difference(trial[i], trial[(i + 2) % 3]);
            direction[i] = (a + b) / 3.;
            direction[i + 3] = 0.5 * (trial[i + 3] / q);
        }
    }

    // σ = bulk tr(e) I + 2 μ scale dev(e). On the active branch
    // dq = 3/2 nᵀ de_eng, since engineering shear absorbs the two equal
    // tensor shear terms. Differentiating scale = yield/q therefore adds
    // the symmetric rank-one correction −3 μ scale n nᵀ.
    let shear = material.mu * scale;
    let volumetric = material.lambda + (2. / 3.) * material.mu * (1. - scale);
    let mut tangent = [[0.; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let mut value = if i < 3 { volumetric } else { 0. };
            if i == j {
                value += if i < 3 { 2. * shear } else { shear };
            }
            value -= shear * (3. * direction[i] * direction[j]);
            if !value.is_finite() {
                return Err(Error::NumericalFailure);
            }
            tangent[i][j] = value;
            tangent[j][i] = value;
        }
    }
    Ok(tangent)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn elastic_and_projected_stress_derivatives_match_centered_differences() {
        let material = VonMises::new(1200., 0.25, 0.02).unwrap();
        let trial = [0.041, -0.017, 0.026, 0.053, -0.012, 0.022];
        for factor in [0.1, 1.] {
            let strain = trial.map(|e| e * factor);
            let response = material.trial(strain).unwrap();
            let h = 1e-7;
            for col in 0..6 {
                let sample = |delta| {
                    let mut x = strain;
                    x[col] += delta;
                    material.trial(x).unwrap().stress
                };
                let plus = sample(h);
                let minus = sample(-h);
                for row in 0..6 {
                    let numeric = (plus[row] - minus[row]) / (2. * h);
                    let value = response.tangent[row][col];
                    assert_eq!(value, response.tangent[col][row]);
                    assert!(
                        (numeric - value).abs() < 1e-6,
                        "({row},{col}): {numeric} vs {value}"
                    );
                }
            }
        }
    }

    #[test]
    fn finite_norm_with_overflowing_normal_difference() {
        // q = sqrt(3) x fits even when 2x overflows. Scaling the strain and
        // limit together must leave the tangent unchanged.
        let tangent = |scale: f64| {
            let m = VonMises::new(1., 0.25, 0.25 * scale).unwrap();
            let x: f64 = 0.55 * scale;
            let trial = [x, -x, 0., 0., 0., 0.];
            let p = crate::plasticity::return_map::project(&m, trial).unwrap();
            stiffness(&m, trial, &p).unwrap()
        };
        let large = tangent(f64::MAX);
        let reference = tangent(1.);
        for (a, b) in large.iter().flatten().zip(reference.iter().flatten()) {
            assert!((a - b).abs() < 1e-14);
        }
    }

    #[test]
    fn pure_shear_has_no_post_yield_radial_stiffness() {
        let material = VonMises::new(100., 0.25, 0.01).unwrap();
        let elastic = material.trial([0.; 6]).unwrap().tangent;
        assert_eq!(elastic[3][3], 40.);
        let tangent = material.trial([0., 0., 0., 0.1, 0., 0.]).unwrap().tangent;
        assert!(tangent[3][3].abs() < 1e-12);
        assert!(tangent[4][4] > 0. && tangent[4][4] < 40.);
        for row in &tangent[..3] {
            assert!((row[..3].iter().sum::<f64>() - 200.).abs() < 1e-12);
        }
    }
}
