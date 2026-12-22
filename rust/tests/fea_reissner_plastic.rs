//! Replay of `fea-reissner-plastic.csv`, written by `src/tests/rust/fea-reissner-plastic.sh` from the compiled
//! `ChMaterialShellReissner`, `ChPlasticityReissner` (its finite-difference tangent and `CreatePlasticityData`) and
//! `ChShellReissnerInternalData`. Chrono has no concrete plasticity model for this shell, so the generator derives a
//! test model from `ChPlasticityReissner`; [`Cap`] below is the same model.
//!
//! Tolerance, declared before the comparison: each record passes when
//! `max|got - want| <= 1e-11 * max(1, max|want|)`. The finite-difference tangent divides stress differences by the
//! step 1e-6, which turns a rounding of one ulp of the stress into about `|stress| 2e-10` in the tangent. In the plastic
//! records the largest tangent entry is only 20 to 50 times the capped stress (about 9e4 against 2e3 to 4e3), so this
//! noise reaches about 5e-12 of the record scale: the measured worst error is 5.1e-12, half the bound.
use chrono_rs::shell_reissner::{
    finite_difference_tangent, Elasticity, Error, InternalData, Material, Matrix12, Plasticity,
    Strain12, RETURN_ITERATIONS, RETURN_TOLERANCE,
};

#[path = "common/replay.rs"]
mod replay;
use replay::{close, parse, Report};

const TOL: f64 = 1e-11;

/// The test model of the generator: the stress vector is scaled back to the length `sy (1 + h acc)`.
struct Cap {
    sy: f64,
    h: f64,
}

impl Plasticity for Cap {
    fn return_mapping(
        &self,
        elasticity: &Elasticity,
        strain: &Strain12,
        data: &InternalData,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Result<(Strain12, InternalData, bool), Error> {
        let s = elasticity.stress(strain, z_inf, z_sup, angle);
        let length2 = |v: &[f64]| v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
        let norm =
            (length2(&s[0..3]) + length2(&s[3..6]) + length2(&s[6..9]) + length2(&s[9..12])).sqrt();
        let limit = self.sy * (1.0 + self.h * data.accumulated);
        if norm <= limit {
            return Ok((s, *data, false));
        }
        let f = limit / norm;
        let updated = InternalData {
            accumulated: data.accumulated + (norm - limit) / norm,
        };
        Ok((s.map(|v| v * f), updated, true))
    }
}

#[test]
fn reissner_plasticity_matches_chrono() {
    let rows = parse(include_str!("fea-reissner-plastic.csv"));
    let mut worst = Report::default();
    let mut counts = [0usize; 6];
    let mut case: Option<(Material, Cap, [f64; 3])> = None;
    let mut plastic_seen = [0usize; 2];
    for (code, r) in &rows {
        counts[*code as usize] += 1;
        match code {
            1 => {
                let p = &r[2..10];
                let e = if r[1] == 0. {
                    Elasticity::isotropic(p[0], p[2], p[6], p[7]).unwrap()
                } else {
                    Elasticity::orthotropic(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]).unwrap()
                };
                let m = Material::new(0., e, None).unwrap();
                case = Some((
                    m,
                    Cap {
                        sy: r[10],
                        h: r[11],
                    },
                    [r[12], r[13], r[14]],
                ));
            }
            3 => {
                let (m, model, [z_inf, z_sup, angle]) = case.as_ref().unwrap();
                let label = format!("case {} strain scale {:e} acc {}", r[0], r[1], r[13]);
                let strain: Strain12 = r[1..13].try_into().unwrap();
                let data = InternalData { accumulated: r[13] };
                let (_, _, plastic) = model
                    .return_mapping(m.elasticity(), &strain, &data, *z_inf, *z_sup, *angle)
                    .unwrap();
                assert_eq!(plastic, r[14] == 1., "{label}: plastic flag");
                plastic_seen[usize::from(plastic)] += 1;
                let (stress, updated) = m
                    .stress_with(Some(model), &strain, Some(&data), *z_inf, *z_sup, *angle)
                    .unwrap();
                close(
                    &format!("{label} stress"),
                    &stress,
                    &r[15..27],
                    0.,
                    TOL,
                    &mut worst,
                );
                close(
                    &format!("{label} acc"),
                    &[updated.unwrap().accumulated],
                    &r[27..28],
                    0.,
                    TOL,
                    &mut worst,
                );
                let k = m
                    .stiffness_with(Some(model), &strain, Some(&data), *z_inf, *z_sup, *angle)
                    .unwrap();
                close(
                    &format!("{label} K"),
                    k.as_flattened(),
                    &r[28..172],
                    0.,
                    TOL,
                    &mut worst,
                );
                let direct = finite_difference_tangent(
                    model,
                    m.elasticity(),
                    &strain,
                    &data,
                    *z_inf,
                    *z_sup,
                    *angle,
                )
                .unwrap();
                assert_eq!(direct, k);
                let (elastic, none) = m
                    .stress_with(Some(model), &strain, None, *z_inf, *z_sup, *angle)
                    .unwrap();
                assert_eq!(none, None);
                close(
                    &format!("{label} elastic stress"),
                    &elastic,
                    &r[172..184],
                    0.,
                    TOL,
                    &mut worst,
                );
                let ke = m
                    .stiffness_with(None, &strain, Some(&data), *z_inf, *z_sup, *angle)
                    .unwrap();
                close(
                    &format!("{label} elastic K"),
                    ke.as_flattened(),
                    &r[184..328],
                    0.,
                    TOL,
                    &mut worst,
                );
            }
            4 => {
                let (_, model, _) = case.as_ref().unwrap();
                let n = r[1] as usize;
                let data: Vec<f64> = (0..n).map(|_| model.create_data().accumulated).collect();
                close(
                    &format!("case {} data", r[0]),
                    &data,
                    &r[2..2 + n],
                    0.,
                    TOL,
                    &mut worst,
                );
            }
            5 => {
                assert_eq!(RETURN_TOLERANCE, r[0]);
                assert_eq!(RETURN_ITERATIONS as f64, r[1]);
            }
            _ => panic!("record {code}"),
        }
    }
    println!("worst relative error {:e}", worst.max);
    worst.finish();
    assert_eq!((counts[1], counts[3], counts[4], counts[5]), (3, 36, 3, 1));
    assert!(plastic_seen.iter().all(|&n| n > 0));
}

#[test]
fn bad_strains_are_refused() {
    let m = Material::new(0., Elasticity::isotropic(2e9, 0.3, 1., 0.1).unwrap(), None).unwrap();
    let model = Cap { sy: 1e3, h: 0. };
    let mut strain = [0.; 12];
    strain[7] = f64::INFINITY;
    let data = InternalData::default();
    assert_eq!(
        m.stiffness_with(Some(&model), &strain, Some(&data), -0.005, 0.005, 0.),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        m.stress_with(Some(&model), &[0.; 12], Some(&data), f64::NAN, 0.005, 0.),
        Err(Error::InvalidInput)
    );
}

/// A model with its own tangent, as a C++ model that overrides `ComputeStiffnessMatrixElastoplastic`.
struct OwnTangent;

impl Plasticity for OwnTangent {
    fn return_mapping(
        &self,
        elasticity: &Elasticity,
        strain: &Strain12,
        data: &InternalData,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Result<(Strain12, InternalData, bool), Error> {
        Ok((elasticity.stress(strain, z_inf, z_sup, angle), *data, true))
    }

    fn tangent(
        &self,
        _: &Elasticity,
        _: &Strain12,
        _: &InternalData,
        _: f64,
        _: f64,
        _: f64,
    ) -> Result<Matrix12, Error> {
        Ok([[7.; 12]; 12])
    }
}

#[test]
fn the_tangent_of_the_model_replaces_the_forward_difference() {
    let m = Material::new(0., Elasticity::isotropic(2e9, 0.3, 1., 0.1).unwrap(), None).unwrap();
    let data = InternalData::default();
    let k = m
        .stiffness_with(
            Some(&OwnTangent),
            &[1e-3; 12],
            Some(&data),
            -0.005,
            0.005,
            0.,
        )
        .unwrap();
    assert_eq!(k, [[7.; 12]; 12]);
}
