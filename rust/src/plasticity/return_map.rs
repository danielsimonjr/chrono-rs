//! Strain-space return mapping from ChContinuumPlasticVonMises.
use super::{Projection, VonMises};
use crate::tetra::Error;

// Normal differences are invariant under hydrostatic shifts. Divide first
// only when a direct subtraction would overflow (the norm may still fit).
fn differences([x, y, z, _, _, _]: [f64; 6]) -> ([f64; 3], f64) {
    let d = [x - y, y - z, z - x];
    if d.iter().all(|v| v.is_finite()) {
        (d, 1.)
    } else {
        (
            [x * 0.5 - y * 0.5, y * 0.5 - z * 0.5, z * 0.5 - x * 0.5],
            2.,
        )
    }
}

// Normalize before squaring so small and large strains are treated alike.
// Engineering shear gamma is twice the tensor shear, giving weight 3/4.
fn equivalent(values: [f64; 6], shear_weight: f64) -> f64 {
    let (d, factor) = differences(values);
    let shear = &values[3..];
    let scale = d.iter().chain(shear).fold(0_f64, |m, x| m.max(x.abs()));
    if scale == 0. {
        return 0.;
    }
    let normal_sq: f64 = d.iter().map(|v| (factor * (v / scale)).powi(2)).sum();
    let shear_sq: f64 = shear.iter().map(|v| (v / scale).powi(2)).sum();
    scale * (0.5 * normal_sq + shear_weight * shear_sq).sqrt()
}

pub(super) fn equivalent_stress(stress: [f64; 6]) -> f64 {
    equivalent(stress, 3.)
}

pub(super) fn project(material: &VonMises, trial: [f64; 6]) -> Result<Projection, Error> {
    let limit = material.elastic_yield;
    if !limit.is_finite() || limit <= 0. {
        return Err(Error::InvalidMaterial);
    }
    if !trial.iter().all(|v| v.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    let equivalent = equivalent(trial, 0.75);
    if !equivalent.is_finite() {
        return Err(Error::NumericalFailure);
    }
    if equivalent <= limit {
        return Ok(Projection {
            elastic: trial,
            flow: [0.; 6],
            scale: 1.,
            equivalent,
        });
    }

    // Build the deviator from differences to avoid subtracting an almost
    // equal mean from each component in a highly confined state.
    let (d, factor) = differences(trial);
    let mut dev = trial;
    for i in 0..3 {
        dev[i] = (d[i] / 3. - d[(i + 2) % 3] / 3.) * factor;
    }
    let scale = limit / equivalent;
    let fraction = (equivalent - limit) / equivalent;
    let flow = dev.map(|v| fraction * v);
    let mut elastic = std::array::from_fn(|i| trial[i] - flow[i]);
    if scale < 0.5 {
        // Deep in the plastic regime, trial - flow can cancel entirely.
        // Compute the retained component directly instead.
        let mut normal = [trial[0], trial[1], trial[2]];
        normal.sort_unstable_by(f64::total_cmp);
        let sum = normal[0] + normal[2] + normal[1];
        let mean = if sum.is_finite() {
            sum / 3.
        } else {
            normal[1] + (normal[0] - normal[1]) / 3. + (normal[2] - normal[1]) / 3.
        };
        for i in 0..6 {
            let retained = (dev[i] / equivalent) * limit;
            elastic[i] = if i < 3 { mean + retained } else { retained };
        }
    }
    if !elastic.iter().chain(&flow).all(|v| v.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    Ok(Projection {
        elastic,
        flow,
        scale,
        equivalent,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn material(limit: f64) -> VonMises {
        VonMises::new(1200., 0.2, limit).unwrap()
    }

    #[test]
    fn uniaxial_return_preserves_volume_and_stops_at_yield() {
        let m = material(0.01);
        let onset = [0.01, 0., 0., 0., 0., 0.];
        let at = project(&m, onset).unwrap();
        assert_eq!(at.elastic, onset);
        assert_eq!(at.flow, [0.; 6]);
        assert_eq!(at.scale, 1.);
        let returned = project(&m, [0.04, 0.01, 0.01, 0., 0., 0.]).unwrap();
        assert!((returned.equivalent - 0.03).abs() < 1e-16);
        assert!((returned.scale - 1. / 3.).abs() < 1e-15);
        assert!(returned.flow[..3].iter().sum::<f64>().abs() < 1e-16);
        assert!((returned.elastic[..3].iter().sum::<f64>() - 0.06).abs() < 1e-16);
        assert!((returned.elastic[0] - returned.elastic[1] - 0.01).abs() < 1e-16);
    }

    #[test]
    fn engineering_shear_is_twice_tensor_shear() {
        for i in 3..6 {
            let mut trial = [0.; 6];
            trial[i] = -0.04;
            let p = project(&material(0.01), trial).unwrap();
            assert!((p.equivalent - 0.02 * 3_f64.sqrt()).abs() < 1e-16);
            assert!((equivalent_stress(trial) - 2. * p.equivalent).abs() < 1e-16);
            assert!((p.elastic[i] + 0.02 / 3_f64.sqrt()).abs() < 1e-16);
            assert!((p.flow[i] + p.elastic[i] - trial[i]).abs() < 1e-16);
        }
    }

    #[test]
    fn hydrostatic_and_extreme_scales() {
        let m = material(0.01);
        let hydro = [f64::MAX, f64::MAX, f64::MAX, 0., 0., 0.];
        assert_eq!(project(&m, hydro).unwrap().flow, [0.; 6]);
        for value in [1e-250, 1e250] {
            assert_eq!(equivalent_stress([0., value, 0., 0., 0., 0.]), value);
        }
        let p = project(&m, [1e308, -1e308, 0., 0., 0., 0.]).unwrap();
        assert!((p.equivalent / 1e308 - 3_f64.sqrt()).abs() < 1e-15);
        assert!((p.elastic[0] - 0.01 / 3_f64.sqrt()).abs() < 1e-16);
        assert!(matches!(
            project(&m, [f64::NAN; 6]),
            Err(Error::NumericalFailure)
        ));
        assert!(matches!(
            project(&m, [f64::MAX; 6]),
            Err(Error::NumericalFailure)
        ));
    }
}
