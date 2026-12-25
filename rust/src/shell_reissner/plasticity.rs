//! The plasticity interface of the Reissner shell layer: `ChShellReissnerInternalData`, the abstract
//! `ChPlasticityReissner` with its finite-difference elastoplastic tangent, and the dispatch of
//! `ChMaterialShellReissner::ComputeStress` and `ComputeStiffnessMatrix` between elasticity and plasticity.
//!
//! Chrono has no concrete plasticity model for this shell: a model is a type that implements [`Plasticity`], as a C++
//! model derives from `ChPlasticityReissner`. Strains and stresses are the 12-vectors of [`super::material`]
//! (`{eps_u, eps_v, kur_u, kur_v}` and `{n_u, n_v, m_u, m_v}`), layer bounds in metres and the angle in radians.
//! `ChElementShellReissner4` never passes internal data to the material, so in Chrono the plasticity of a layer is
//! reached only by calling the material directly.
use super::material::{Elasticity, Material, Matrix12, Strain12};
use super::Error;

/// `ChShellReissnerInternalData`: the accumulated plastic flow `p_strain_acc` (dimensionless).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct InternalData {
    pub accumulated: f64,
}

/// `nr_yeld_tolerance` and `nr_yeld_maxiters`, the defaults that `ChPlasticityReissner` gives to the Newton loops of
/// its models.
pub const RETURN_TOLERANCE: f64 = 1e-7;
pub const RETURN_ITERATIONS: usize = 5;

/// Step of the forward difference of [`finite_difference_tangent`], as in Chrono.
pub const TANGENT_STEP: f64 = 1e-6;

/// A plasticity model of a Reissner shell layer (`ChPlasticityReissner`).
pub trait Plasticity {
    /// `ComputeStressWithReturnMapping`: the stress of the trial strain `strain` for the internal data `data` of the
    /// last converged state, the updated internal data, and whether a return mapping was needed. The elastic part
    /// uses `elasticity`, the elasticity of the material that owns the model.
    fn return_mapping(
        &self,
        elasticity: &Elasticity,
        strain: &Strain12,
        data: &InternalData,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Result<(Strain12, InternalData, bool), Error>;

    /// `ComputeStiffnessMatrixElastoplastic`; by default the forward difference of Chrono's base class.
    fn tangent(
        &self,
        elasticity: &Elasticity,
        strain: &Strain12,
        data: &InternalData,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Result<Matrix12, Error> {
        finite_difference_tangent(self, elasticity, strain, data, z_inf, z_sup, angle)
    }

    /// `CreatePlasticityData`: the internal data of a new integration point.
    fn create_data(&self) -> InternalData {
        InternalData::default()
    }
}

/// The base `ComputeStiffnessMatrixElastoplastic` of Chrono: the elastic tangent when the strain needs no return
/// mapping, otherwise the forward difference of the return-mapped stress with the step [`TANGENT_STEP`], each strain
/// component raised and lowered again in place as Chrono does.
pub fn finite_difference_tangent<P: Plasticity + ?Sized>(
    model: &P,
    elasticity: &Elasticity,
    strain: &Strain12,
    data: &InternalData,
    z_inf: f64,
    z_sup: f64,
    angle: f64,
) -> Result<Matrix12, Error> {
    let (stress_0, _, plastic) =
        model.return_mapping(elasticity, strain, data, z_inf, z_sup, angle)?;
    if !plastic {
        return Ok(elasticity.stiffness(z_inf, z_sup, angle));
    }
    let delta = TANGENT_STEP;
    let inverse = 1.0 / delta;
    let mut strain_0 = *strain;
    let mut k = [[0.; 12]; 12];
    for i in 0..12 {
        strain_0[i] += delta;
        let (stress_1, _, _) =
            model.return_mapping(elasticity, &strain_0, data, z_inf, z_sup, angle)?;
        for (r, row) in k.iter_mut().enumerate() {
            row[i] = inverse * (stress_1[r] - stress_0[r]);
        }
        strain_0[i] -= delta;
    }
    if k.iter().flatten().all(|v| v.is_finite()) {
        Ok(k)
    } else {
        Err(Error::NumericalFailure)
    }
}

/// A stress cap: the elastic stress 12-vector is scaled back to the length
/// `yield_norm (1 + hardening acc)` when it is longer, and the accumulated
/// flow grows by the relative excess. Chrono derives no concrete model from
/// `ChPlasticityReissner`; this is the model that the generator
/// fea-reissner-plastic.sh derives, so that the plasticity dispatch can be
/// replayed. Units: N/m for the membrane and N for the bending entries mixed
/// in one norm, as in that model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StressCap {
    yield_norm: f64,
    hardening: f64,
}

impl StressCap {
    /// `None` unless `yield_norm` is positive and `hardening` is not
    /// negative, both finite.
    pub fn new(yield_norm: f64, hardening: f64) -> Option<Self> {
        let ok =
            yield_norm.is_finite() && yield_norm > 0. && hardening.is_finite() && hardening >= 0.;
        ok.then_some(Self {
            yield_norm,
            hardening,
        })
    }

    /// The norm at which a layer with no accumulated flow yields.
    pub fn yield_norm(&self) -> f64 {
        self.yield_norm
    }

    /// The linear hardening of the limit per unit accumulated flow.
    pub fn hardening(&self) -> f64 {
        self.hardening
    }
}

impl Plasticity for StressCap {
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
        let limit = self.yield_norm * (1.0 + self.hardening * data.accumulated);
        if !(norm.is_finite() && limit.is_finite()) {
            return Err(Error::NumericalFailure);
        }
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

fn finite(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}

impl Material {
    /// `ChMaterialShellReissner::ComputeStress` with a plasticity model (`SetPlasticity`) and the internal data of
    /// the point: the elastic stress when the model or the data is missing, otherwise the return-mapped stress and the
    /// updated data.
    pub fn stress_with(
        &self,
        plasticity: Option<&dyn Plasticity>,
        strain: &Strain12,
        data: Option<&InternalData>,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Result<(Strain12, Option<InternalData>), Error> {
        if !finite(strain) || !finite(&[z_inf, z_sup, angle]) {
            return Err(Error::InvalidInput);
        }
        match (plasticity, data) {
            (Some(p), Some(d)) => {
                let (stress, updated, _) =
                    p.return_mapping(self.elasticity(), strain, d, z_inf, z_sup, angle)?;
                if !finite(&stress) || !updated.accumulated.is_finite() {
                    return Err(Error::NumericalFailure);
                }
                Ok((stress, Some(updated)))
            }
            _ => Ok((self.stress(strain, z_inf, z_sup, angle), None)),
        }
    }

    /// `ChMaterialShellReissner::ComputeStiffnessMatrix` with a plasticity model and the internal data of the point:
    /// the elastic tangent when the model or the data is missing, otherwise the elastoplastic tangent of the model.
    pub fn stiffness_with(
        &self,
        plasticity: Option<&dyn Plasticity>,
        strain: &Strain12,
        data: Option<&InternalData>,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Result<Matrix12, Error> {
        if !finite(strain) || !finite(&[z_inf, z_sup, angle]) {
            return Err(Error::InvalidInput);
        }
        match (plasticity, data) {
            (Some(p), Some(d)) => p.tangent(self.elasticity(), strain, d, z_inf, z_sup, angle),
            _ => Ok(self.stiffness(z_inf, z_sup, angle)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Perfect plasticity on the membrane force `n_u.x` only.
    struct Bar(f64);

    impl Plasticity for Bar {
        fn return_mapping(
            &self,
            elasticity: &Elasticity,
            strain: &Strain12,
            data: &InternalData,
            z_inf: f64,
            z_sup: f64,
            angle: f64,
        ) -> Result<(Strain12, InternalData, bool), Error> {
            let mut s = elasticity.stress(strain, z_inf, z_sup, angle);
            if s[0].abs() <= self.0 {
                return Ok((s, *data, false));
            }
            s[0] = self.0.copysign(s[0]);
            Ok((
                s,
                InternalData {
                    accumulated: data.accumulated + 1.,
                },
                true,
            ))
        }
    }

    #[test]
    fn dispatch_and_finite_difference_tangent() {
        let e = Elasticity::isotropic(2e9, 0.3, 1., 0.1).unwrap();
        let m = Material::new(1000., e.clone(), None).unwrap();
        let bar = Bar(1e5);
        let mut strain = [0.; 12];
        strain[0] = 1e-6;
        let d = InternalData::default();
        // Elastic: the tangent is the elastic one and the data is unchanged.
        let (s, out) = m
            .stress_with(Some(&bar), &strain, Some(&d), -0.005, 0.005, 0.)
            .unwrap();
        assert_eq!(s, m.stress(&strain, -0.005, 0.005, 0.));
        assert_eq!(out, Some(d));
        assert_eq!(
            m.stiffness_with(Some(&bar), &strain, Some(&d), -0.005, 0.005, 0.)
                .unwrap(),
            m.stiffness(-0.005, 0.005, 0.)
        );
        // Plastic: n_u.x is capped, so its row of the tangent vanishes while the others stay elastic.
        strain[0] = 1e-2;
        let (s, out) = m
            .stress_with(Some(&bar), &strain, Some(&d), -0.005, 0.005, 0.)
            .unwrap();
        assert_eq!(s[0], 1e5);
        assert_eq!(out.unwrap().accumulated, 1.);
        let k = m
            .stiffness_with(Some(&bar), &strain, Some(&d), -0.005, 0.005, 0.)
            .unwrap();
        let ke = m.stiffness(-0.005, 0.005, 0.);
        assert!(k[0].iter().all(|v| *v == 0.));
        assert!((k[3][3] - ke[3][3]).abs() < 1e-6 * ke[3][3]);
        // Without data the material is elastic.
        let (s, out) = m
            .stress_with(Some(&bar), &strain, None, -0.005, 0.005, 0.)
            .unwrap();
        assert_eq!((s, out), (m.stress(&strain, -0.005, 0.005, 0.), None));
        // Bad input is refused.
        strain[4] = f64::NAN;
        assert_eq!(
            m.stress_with(Some(&bar), &strain, Some(&d), -0.005, 0.005, 0.),
            Err(Error::InvalidInput)
        );
    }
}
