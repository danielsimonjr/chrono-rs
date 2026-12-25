//! The continuum materials of `ChContinuumMaterial.h`: the isotropic elastic law with Rayleigh damping
//! (`ChContinuumElastic`), the elastoplastic interface (`ChContinuumElastoplastic`) and its two laws, Von Mises
//! (`ChContinuumPlasticVonMises`) and Drucker-Prager (`ChContinuumDruckerPrager`), with their JSON archives.
//!
//! Tensors are `[f64; 6]` in the order of `ChTensors.h`: XX, YY, ZZ, YZ, XZ, XY, with the shear terms stored as they
//! are (a `ChStrainTensor` keeps the tensor shear, not the engineering one). Stresses and moduli are in pascals,
//! strains are dimensionless and densities are in kg/m³.
//!
//! The elastic constants, the density and the Rayleigh coefficients live in a [`crate::hexa::Material`], which also
//! builds the stress-strain matrix; the invariants come from [`crate::tensor::Tensor`].

use crate::hexa::Material;
use crate::tensor::Tensor;
use crate::tetra::Rayleigh;
use crate::variables::archive_number;
use crate::vehicle_json::Object;

/// A symmetric tensor in the order XX, YY, ZZ, YZ, XZ, XY.
pub type Voigt = [f64; 6];

const MAX_ARCHIVE: usize = 1 << 16;
const MATERIAL_VERSION: &str = "_version_ChContinuumMaterial";
const ELASTIC_VERSION: &str = "_version_ChContinuumElastic";
/// The class `ChContinuumElastoplastic` is not registered, so the archive names its mangled type.
const ELASTOPLASTIC_VERSION: &str = "_version_N6chrono3fea24ChContinuumElastoplasticE";
const ELASTIC_FIELDS: [&str; 5] = [
    "m_density",
    "m_E",
    "m_poisson",
    "m_rayl_damping_alpha",
    "m_rayl_damping_beta",
];

/// The invariants of a finite tensor; a tensor with a component that is not finite gives NaN results.
fn tensor(t: Voigt) -> Option<Tensor> {
    Tensor::from_voigt(t)
}

fn von_mises(t: Voigt) -> f64 {
    tensor(t).map_or(f64::NAN, Tensor::von_mises)
}

fn trace(t: Voigt) -> f64 {
    tensor(t).map_or(f64::NAN, Tensor::trace)
}

/// `GetInvariant_J2` as `ChVoigtTensor` writes it: `max(0, I1² / 3 - I2)` with `I1² · (1/3)`.
fn invariant_j2(t: Voigt) -> f64 {
    tensor(t).map_or(f64::NAN, |t| {
        let [i1, i2, _] = t.invariants();
        0f64.max(i1.powi(2) * (1. / 3.) - i2)
    })
}

fn deviator(t: Voigt) -> Voigt {
    tensor(t).map_or([f64::NAN; 6], |t| t.deviator().voigt())
}

/// `ChContinuumMaterial`: the density that every continuum material has.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContinuumMaterial {
    density: f64,
}

impl Default for ContinuumMaterial {
    /// The C++ default of 1000 kg/m³.
    fn default() -> Self {
        Self { density: 1000. }
    }
}

impl ContinuumMaterial {
    /// `ChContinuumMaterial(density)` in kg/m³. Refused for a negative or non-finite value.
    pub fn new(density: f64) -> Option<Self> {
        (density.is_finite() && density >= 0.).then_some(Self { density })
    }

    /// `GetDensity` (kg/m³).
    pub fn density(&self) -> f64 {
        self.density
    }

    /// `SetDensity` (kg/m³). Refused, unchanged, for a negative or non-finite value.
    pub fn set_density(&mut self, density: f64) -> Option<()> {
        *self = Self::new(density)?;
        Some(())
    }

    /// `ArchiveOut`: the JSON text of `ChArchiveOutJSON` under `name`. None for an empty name or one above 64 bytes.
    pub fn archive_json(&self, name: &str) -> Option<String> {
        write(name, &[], &[("m_density", self.density)])
    }

    /// `ArchiveIn` from the text of [`Self::archive_json`] or of `ChArchiveOutJSON`. Refused, unchanged, for text above
    /// 64 KiB, other keys, other versions or invalid values.
    pub fn read_archive(&mut self, text: &str, name: &str) -> Option<()> {
        self.set_density(parse(text, name, &[], &["m_density"])?[0])
    }
}

/// `ChContinuumElastic`: an isotropic linear elastic continuum with Rayleigh damping.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContinuumElastic {
    material: Material,
    // A stress-strain matrix that a caller has written over the one of the constants.
    stress_strain: Option<[[f64; 6]; 6]>,
    compiled_quirks: bool,
}

impl Default for ContinuumElastic {
    /// The C++ defaults: E = 1e7 Pa, ν = 0.4, ρ = 1000 kg/m³, no damping.
    fn default() -> Self {
        Self::new(1e7, 0.4, 1000.).unwrap_or(Self {
            material: Material {
                young: 1e7,
                poisson: 0.4,
                density: 1000.,
                damping: Rayleigh::default(),
            },
            stress_strain: None,
            compiled_quirks: false,
        })
    }
}

impl ContinuumElastic {
    /// `ChContinuumElastic(young, poisson, density)`. Refused for E ≤ 0, ν outside (-1, 0.5), ρ < 0 or values that
    /// are not finite.
    pub fn new(young: f64, poisson: f64, density: f64) -> Option<Self> {
        Material::new(young, poisson, density)
            .ok()
            .map(|material| Self {
                material,
                stress_strain: None,
                compiled_quirks: false,
            })
    }

    /// The validated elastic constants, density and damping.
    pub fn material(&self) -> &Material {
        &self.material
    }

    fn with(&mut self, change: impl FnOnce(&mut Material)) -> Option<()> {
        let mut trial = self.material;
        change(&mut trial);
        trial.validate().ok()?;
        self.material = trial;
        Some(())
    }

    // A change of E, nu or G computes the stress-strain matrix again.
    fn with_constants(&mut self, change: impl FnOnce(&mut Material)) -> Option<()> {
        self.with(change)?;
        self.stress_strain = None;
        Some(())
    }

    /// `ChContinuumMaterial::SetDensity` (kg/m³). Refused, unchanged, for a negative or non-finite value.
    pub fn set_density(&mut self, density: f64) -> Option<()> {
        self.with(|m| m.density = density)
    }

    /// `ChContinuumMaterial::GetDensity` (kg/m³).
    pub fn density(&self) -> f64 {
        self.material.density
    }

    /// `SetYoungModulus` (Pa). Refused, unchanged, for E ≤ 0 or a non-finite value.
    pub fn set_young_modulus(&mut self, young: f64) -> Option<()> {
        self.with_constants(|m| m.young = young)
    }

    /// `GetYoungModulus` (Pa).
    pub fn young_modulus(&self) -> f64 {
        self.material.young
    }

    /// `SetPoissonRatio`. Refused, unchanged, outside (-1, 0.5).
    pub fn set_poisson_ratio(&mut self, poisson: f64) -> Option<()> {
        self.with_constants(|m| m.poisson = poisson)
    }

    /// `GetPoissonRatio`.
    pub fn poisson_ratio(&self) -> f64 {
        self.material.poisson
    }

    /// `SetShearModulus` (Pa): keeps E and sets ν = E / (2G) - 1. Refused, unchanged, when that ratio leaves (-1, 0.5).
    pub fn set_shear_modulus(&mut self, shear: f64) -> Option<()> {
        self.with_constants(|m| m.poisson = (m.young / (2. * shear)) - 1.)
    }

    /// `GetShearModulus` (Pa): E / (2 (1 + ν)).
    pub fn shear_modulus(&self) -> f64 {
        let (e, v) = (self.material.young, self.material.poisson);
        e / (2. * (1. + v))
    }

    /// `GetLameFirstParam` (Pa): ν E / ((1 + ν)(1 - 2ν)).
    pub fn lame_first_param(&self) -> f64 {
        let (e, v) = (self.material.young, self.material.poisson);
        (v * e) / ((1. + v) * (1. - 2. * v))
    }

    /// `GetBulkModulus` (Pa): E / (3 (1 - 2ν)).
    pub fn bulk_modulus(&self) -> f64 {
        let (e, v) = (self.material.young, self.material.poisson);
        e / (3. * (1. - 2. * v))
    }

    /// `GetPWaveModulus` (Pa): E (1 - ν) / ((1 + ν)(1 - 2ν)), so that M / ρ is the square of the P-wave speed. With
    /// the compiled quirks, the C++ expression `E * ((1 - ν) / (1 + ν) * (1 - 2ν))` (ChContinuumMaterial.h:100), which
    /// multiplies by (1 - 2ν) where it should divide.
    pub fn p_wave_modulus(&self) -> f64 {
        let (e, v) = (self.material.young, self.material.poisson);
        if self.compiled_quirks {
            e * ((1. - v) / (1. + v) * (1. - 2. * v))
        } else {
            e * (1. - v) / ((1. + v) * (1. - 2. * v))
        }
    }

    /// Reproduce the compiled C++ defects (see [`Self::p_wave_modulus`]); off by default.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// Whether the compiled C++ defects are reproduced.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `ComputeStressStrainMatrix` and `GetStressStrainMatrix` (Pa): the 6×6 elasticity matrix, or the one of
    /// [`Self::set_stress_strain_matrix`].
    pub fn stress_strain_matrix(&self) -> [[f64; 6]; 6] {
        self.stress_strain
            .unwrap_or_else(|| self.material.stress_strain_matrix())
    }

    /// Write over the matrix that `GetStressStrainMatrix` refers to (Pa). As in C++ it stays until E, ν or G is set, and
    /// the stress and strain laws, the moduli and the archive keep the constants. Refused, unchanged, for a value that
    /// is not finite.
    pub fn set_stress_strain_matrix(&mut self, matrix: [[f64; 6]; 6]) -> Option<()> {
        matrix
            .as_flattened()
            .iter()
            .all(|x| x.is_finite())
            .then_some(())?;
        self.stress_strain = Some(matrix);
        Some(())
    }

    /// `ComputeElasticStress` (Pa) of a strain.
    pub fn compute_elastic_stress(&self, strain: Voigt) -> Voigt {
        let g = self.shear_modulus();
        let l = self.lame_first_param();
        let [xx, yy, zz, yz, xz, xy] = strain;
        [
            xx * (l + 2. * g) + yy * l + zz * l,
            xx * l + yy * (l + 2. * g) + zz * l,
            xx * l + yy * l + zz * (l + 2. * g),
            yz * 2. * g,
            xz * 2. * g,
            xy * 2. * g,
        ]
    }

    /// `ComputeElasticStrain`: the strain of a stress (Pa), the inverse of [`Self::compute_elastic_stress`].
    pub fn compute_elastic_strain(&self, stress: Voigt) -> Voigt {
        let inv_e = 1. / self.material.young;
        let inv_hg = 0.5 / self.shear_modulus();
        let v = self.material.poisson;
        let [xx, yy, zz, yz, xz, xy] = stress;
        [
            inv_e * (xx - yy * v - zz * v),
            inv_e * (-xx * v + yy - zz * v),
            inv_e * (-xx * v - yy * v + zz),
            yz * inv_hg,
            xz * inv_hg,
            xy * inv_hg,
        ]
    }

    /// `SetRayleighDampingAlpha` (1/s). Refused, unchanged, for a negative or non-finite value.
    pub fn set_rayleigh_damping_alpha(&mut self, alpha: f64) -> Option<()> {
        self.with(|m| m.damping.alpha = alpha)
    }

    /// `GetRayleighDampingAlpha` (1/s).
    pub fn rayleigh_damping_alpha(&self) -> f64 {
        self.material.damping.alpha
    }

    /// `SetRayleighDampingBeta` (s). Refused, unchanged, for a negative or non-finite value.
    pub fn set_rayleigh_damping_beta(&mut self, beta: f64) -> Option<()> {
        self.with(|m| m.damping.beta = beta)
    }

    /// `GetRayleighDampingBeta` (s).
    pub fn rayleigh_damping_beta(&self) -> f64 {
        self.material.damping.beta
    }

    fn archive_values(&self) -> [f64; 5] {
        let m = &self.material;
        [
            m.density,
            m.young,
            m.poisson,
            m.damping.alpha,
            m.damping.beta,
        ]
    }

    /// `ArchiveOut` of `ChContinuumMaterial` and `ChContinuumElastic`: the JSON text of `ChArchiveOutJSON` under
    /// `name`. None for an empty name or one above 64 bytes.
    pub fn archive_json(&self, name: &str) -> Option<String> {
        archive(name, &[ELASTIC_VERSION], self, &[])
    }

    /// `ArchiveIn` of `ChContinuumElastic` from the text of [`Self::archive_json`] or of `ChArchiveOutJSON`.
    /// Refused, unchanged, for text above 64 KiB, other keys, other versions or invalid values.
    pub fn read_archive(&mut self, text: &str, name: &str) -> Option<()> {
        let (elastic, _) = read(text, name, &[ELASTIC_VERSION], &[], self.compiled_quirks)?;
        *self = elastic;
        Some(())
    }
}

fn archive(
    name: &str,
    versions: &[&str],
    elastic: &ContinuumElastic,
    extra: &[(&str, f64)],
) -> Option<String> {
    let mut fields: Vec<(&str, f64)> = ELASTIC_FIELDS
        .into_iter()
        .zip(elastic.archive_values())
        .collect();
    fields.extend_from_slice(extra);
    write(name, versions, &fields)
}

// The versions of the derived classes, that of the base class and the fields.
fn write(name: &str, versions: &[&str], fields: &[(&str, f64)]) -> Option<String> {
    (!name.is_empty() && name.len() <= 64).then_some(())?;
    let mut record = Object::archive_components([]);
    for v in versions.iter().chain(&[MATERIAL_VERSION]) {
        record.insert_integer(v, 0);
    }
    for (key, value) in fields {
        archive_number(&mut record, key, *value);
    }
    Object::archive_record([(name, record)]).to_archive()
}

fn parse(text: &str, name: &str, versions: &[&str], fields: &[&str]) -> Option<Vec<f64>> {
    (text.len() <= MAX_ARCHIVE).then_some(())?;
    let root = Object::parse_archive(text)?;
    let record = root.object(name).filter(|_| root.only_keys(&[name]))?;
    let versions = [versions, &[MATERIAL_VERSION]].concat();
    let keys = [versions.as_slice(), fields].concat();
    (record.only_keys(&keys) && keys.iter().all(|k| record.contains(k))).then_some(())?;
    versions
        .iter()
        .all(|v| record.id(v) == Some(0))
        .then_some(())?;
    fields
        .iter()
        .map(|k| record.number(k).filter(|x| x.is_finite()))
        .collect()
}

fn read(
    text: &str,
    name: &str,
    versions: &[&str],
    extra: &[&str],
    quirks: bool,
) -> Option<(ContinuumElastic, Vec<f64>)> {
    let numbers = parse(text, name, versions, &[&ELASTIC_FIELDS, extra].concat())?;
    let mut elastic = ContinuumElastic::new(numbers[1], numbers[2], numbers[0])?;
    elastic.set_rayleigh_damping_alpha(numbers[3])?;
    elastic.set_rayleigh_damping_beta(numbers[4])?;
    elastic.compiled_quirks = quirks;
    Some((elastic, numbers[5..].to_vec()))
}

/// `ChContinuumElastoplastic`: an elastic continuum with a yield function, a plastic flow and a return mapping.
pub trait ContinuumElastoplastic {
    /// The elastic part.
    fn elastic(&self) -> &ContinuumElastic;
    /// `ComputeYieldFunction` (Pa): positive outside the yield surface.
    fn compute_yield_function(&self, stress: Voigt) -> f64;
    /// `ComputePlasticStrainFlow`: the plastic flow direction at a total elastic strain.
    fn compute_plastic_strain_flow(&self, strain: Voigt) -> Voigt;
    /// `ComputeReturnMapping`: the plastic strain flow of a strain increment from the last elastic and plastic
    /// strains (the last plastic strain is not used by either law).
    fn compute_return_mapping(
        &self,
        increment: Voigt,
        last_elastic: Voigt,
        last_plastic: Voigt,
    ) -> Voigt;
    /// `SetPlasticFlowRate` (1/s). Refused, unchanged, for a value that is not finite.
    fn set_plastic_flow_rate(&mut self, rate: f64) -> Option<()>;
    /// `GetPlasticFlowRate` (1/s).
    fn plastic_flow_rate(&self) -> f64;
}

fn finite_value(x: f64) -> Option<f64> {
    x.is_finite().then_some(x)
}

/// `ChContinuumPlasticVonMises`: the Von Mises yield criterion on the elastic strain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContinuumVonMises {
    elastic: ContinuumElastic,
    elastic_yield: f64,
    plastic_yield: f64,
    flow_rate: f64,
}

const VON_MISES_VERSIONS: [&str; 3] = [
    "_version_ChContinuumPlasticVonMises",
    ELASTOPLASTIC_VERSION,
    ELASTIC_VERSION,
];
const VON_MISES_FIELDS: [&str; 3] = ["m_elastic_yield", "m_plastic_yield", "m_plastic_flow_rate"];

impl Default for ContinuumVonMises {
    /// The C++ defaults: those of [`ContinuumElastic`], yields 0.1 (plastic flow) and 0.2 (fracture), flow rate 1.
    fn default() -> Self {
        Self {
            elastic: ContinuumElastic::default(),
            elastic_yield: 0.1,
            plastic_yield: 0.2,
            flow_rate: 1.,
        }
    }
}

impl ContinuumVonMises {
    /// `ChContinuumPlasticVonMises(young, poisson, density, elastic_yield, plastic_yield)` with flow rate 1. The yields
    /// are strains; refused for invalid elastic constants or values that are not finite.
    pub fn new(
        young: f64,
        poisson: f64,
        density: f64,
        elastic_yield: f64,
        plastic_yield: f64,
    ) -> Option<Self> {
        Some(Self {
            elastic: ContinuumElastic::new(young, poisson, density)?,
            elastic_yield: finite_value(elastic_yield)?,
            plastic_yield: finite_value(plastic_yield)?,
            flow_rate: 1.,
        })
    }

    /// The elastic part, to change its constants.
    pub fn elastic_mut(&mut self) -> &mut ContinuumElastic {
        &mut self.elastic
    }

    /// `SetElasticYield`. Refused, unchanged, for a value that is not finite.
    pub fn set_elastic_yield(&mut self, value: f64) -> Option<()> {
        self.elastic_yield = finite_value(value)?;
        Some(())
    }

    /// `GetElasticYield`.
    pub fn elastic_yield(&self) -> f64 {
        self.elastic_yield
    }

    /// `SetPlasticYield`: the fracture limit. Refused, unchanged, for a value that is not finite.
    pub fn set_plastic_yield(&mut self, value: f64) -> Option<()> {
        self.plastic_yield = finite_value(value)?;
        Some(())
    }

    /// `GetPlasticYield`.
    pub fn plastic_yield(&self) -> f64 {
        self.plastic_yield
    }

    fn flow(&self, strain: Voigt) -> Voigt {
        let vonm = von_mises(strain);
        if vonm > self.elastic_yield {
            let factor = (vonm - self.elastic_yield) / vonm;
            deviator(strain).map(|x| x * factor)
        } else {
            [0.; 6]
        }
    }

    /// `ArchiveOut`: the JSON text of `ChArchiveOutJSON` under `name`. None for an empty name or one above 64 bytes.
    pub fn archive_json(&self, name: &str) -> Option<String> {
        let extra = [self.elastic_yield, self.plastic_yield, self.flow_rate];
        let fields: Vec<(&str, f64)> = VON_MISES_FIELDS.into_iter().zip(extra).collect();
        archive(name, &VON_MISES_VERSIONS, &self.elastic, &fields)
    }

    /// `ArchiveIn` from the text of [`Self::archive_json`] or of `ChArchiveOutJSON`. Refused, unchanged, for text
    /// above 64 KiB, other keys, other versions or invalid values.
    pub fn read_archive(&mut self, text: &str, name: &str) -> Option<()> {
        let (elastic, v) = read(
            text,
            name,
            &VON_MISES_VERSIONS,
            &VON_MISES_FIELDS,
            self.elastic.compiled_quirks,
        )?;
        *self = Self {
            elastic,
            elastic_yield: v[0],
            plastic_yield: v[1],
            flow_rate: v[2],
        };
        Some(())
    }
}

impl ContinuumElastoplastic for ContinuumVonMises {
    fn elastic(&self) -> &ContinuumElastic {
        &self.elastic
    }

    /// The equivalent Von Mises stress less the elastic yield, as the C++ code compares them.
    fn compute_yield_function(&self, stress: Voigt) -> f64 {
        von_mises(stress) - self.elastic_yield
    }

    fn compute_plastic_strain_flow(&self, strain: Voigt) -> Voigt {
        self.flow(strain)
    }

    fn compute_return_mapping(
        &self,
        increment: Voigt,
        last_elastic: Voigt,
        _last_plastic: Voigt,
    ) -> Voigt {
        let mut guess = last_elastic;
        for (g, d) in guess.iter_mut().zip(increment) {
            *g += d;
        }
        self.flow(guess)
    }

    fn set_plastic_flow_rate(&mut self, rate: f64) -> Option<()> {
        self.flow_rate = finite_value(rate)?;
        Some(())
    }

    fn plastic_flow_rate(&self) -> f64 {
        self.flow_rate
    }
}

/// `ChContinuumDruckerPrager`: the Drucker-Prager yield criterion `α I1 + √J2 - yield` on the elastic stress.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContinuumDruckerPrager {
    elastic: ContinuumElastic,
    elastic_yield: f64,
    alpha: f64,
    dilatancy: f64,
    hardening_limit: f64,
    hardening_speed: f64,
    flow_rate: f64,
}

const DRUCKER_VERSIONS: [&str; 3] = [
    "_version_ChContinuumDruckerPrager",
    ELASTOPLASTIC_VERSION,
    ELASTIC_VERSION,
];
const DRUCKER_FIELDS: [&str; 6] = [
    "m_elastic_yield",
    "m_alpha",
    "m_dilatancy",
    "m_hardening_speed",
    "m_hardening_limit",
    "m_plastic_flow_rate",
];

impl Default for ContinuumDruckerPrager {
    /// The C++ defaults: those of [`ContinuumElastic`], yield 0.1 Pa, α = 0.5, no dilatancy and no hardening.
    fn default() -> Self {
        Self {
            elastic: ContinuumElastic::default(),
            elastic_yield: 0.1,
            alpha: 0.5,
            dilatancy: 0.,
            hardening_limit: 0.1,
            hardening_speed: 0.,
            flow_rate: 1.,
        }
    }
}

impl ContinuumDruckerPrager {
    /// `ChContinuumDruckerPrager(young, poisson, density, elastic_yield, alpha, dilatancy)`: the hardening limit starts
    /// at the elastic yield (Pa), the hardening speed at 0 and the flow rate at 1. Refused for invalid elastic
    /// constants or values that are not finite.
    pub fn new(
        young: f64,
        poisson: f64,
        density: f64,
        elastic_yield: f64,
        alpha: f64,
        dilatancy: f64,
    ) -> Option<Self> {
        Some(Self {
            elastic: ContinuumElastic::new(young, poisson, density)?,
            elastic_yield: finite_value(elastic_yield)?,
            alpha: finite_value(alpha)?,
            dilatancy: finite_value(dilatancy)?,
            hardening_limit: elastic_yield,
            hardening_speed: 0.,
            flow_rate: 1.,
        })
    }

    /// The elastic part, to change its constants.
    pub fn elastic_mut(&mut self) -> &mut ContinuumElastic {
        &mut self.elastic
    }

    /// `SetElasticYield` (Pa). Refused, unchanged, for a value that is not finite.
    pub fn set_elastic_yield(&mut self, value: f64) -> Option<()> {
        self.elastic_yield = finite_value(value)?;
        Some(())
    }

    /// `GetElasticYield` (Pa).
    pub fn elastic_yield(&self) -> f64 {
        self.elastic_yield
    }

    /// `SetInternalFriction`: the coefficient α. Refused, unchanged, for a value that is not finite.
    pub fn set_internal_friction(&mut self, alpha: f64) -> Option<()> {
        self.alpha = finite_value(alpha)?;
        Some(())
    }

    /// `GetInternalFriction`: α.
    pub fn internal_friction(&self) -> f64 {
        self.alpha
    }

    /// `SetFromMohrCoulomb`: α and the yield from the friction angle `phi` (rad) and the cohesion (Pa), on the inner
    /// (`inner_approx`) or outer cone. Refused, unchanged, for values that are not finite or a result that is not.
    pub fn set_from_mohr_coulomb(
        &mut self,
        phi: f64,
        cohesion: f64,
        inner_approx: bool,
    ) -> Option<()> {
        let s = if inner_approx {
            3.0 - phi.sin()
        } else {
            3.0 + phi.sin()
        };
        let alpha = (2. * phi.sin()) / (3.0f64.sqrt() * s);
        let yield_ = (6. * cohesion * phi.cos()) / (3.0f64.sqrt() * s);
        (alpha.is_finite() && yield_.is_finite()).then_some(())?;
        self.alpha = alpha;
        self.elastic_yield = yield_;
        Some(())
    }

    /// `SetDilatancy`. Refused, unchanged, for a value that is not finite.
    pub fn set_dilatancy(&mut self, value: f64) -> Option<()> {
        self.dilatancy = finite_value(value)?;
        Some(())
    }

    /// `GetDilatancy`.
    pub fn dilatancy(&self) -> f64 {
        self.dilatancy
    }

    /// `SetHardeningLimit` (Pa). Refused, unchanged, for a value that is not finite.
    pub fn set_hardening_limit(&mut self, value: f64) -> Option<()> {
        self.hardening_limit = finite_value(value)?;
        Some(())
    }

    /// `GetHardeningLimit` (Pa).
    pub fn hardening_limit(&self) -> f64 {
        self.hardening_limit
    }

    /// `SetHardeningSpeed`. Refused, unchanged, for a value that is not finite.
    pub fn set_hardening_speed(&mut self, value: f64) -> Option<()> {
        self.hardening_speed = finite_value(value)?;
        Some(())
    }

    /// `GetHardeningSpeed`.
    pub fn hardening_speed(&self) -> f64 {
        self.hardening_speed
    }

    /// `ArchiveOut`: the JSON text of `ChArchiveOutJSON` under `name`. None for an empty name or one above 64 bytes.
    pub fn archive_json(&self, name: &str) -> Option<String> {
        let extra = [
            self.elastic_yield,
            self.alpha,
            self.dilatancy,
            self.hardening_speed,
            self.hardening_limit,
            self.flow_rate,
        ];
        let fields: Vec<(&str, f64)> = DRUCKER_FIELDS.into_iter().zip(extra).collect();
        archive(name, &DRUCKER_VERSIONS, &self.elastic, &fields)
    }

    /// `ArchiveIn` from the text of [`Self::archive_json`] or of `ChArchiveOutJSON`. Refused, unchanged, for text
    /// above 64 KiB, other keys, other versions or invalid values.
    pub fn read_archive(&mut self, text: &str, name: &str) -> Option<()> {
        let (elastic, v) = read(
            text,
            name,
            &DRUCKER_VERSIONS,
            &DRUCKER_FIELDS,
            self.elastic.compiled_quirks,
        )?;
        *self = Self {
            elastic,
            elastic_yield: v[0],
            alpha: v[1],
            dilatancy: v[2],
            hardening_speed: v[3],
            hardening_limit: v[4],
            flow_rate: v[5],
        };
        Some(())
    }

    fn gradient(&self, stress: Voigt, devsq: f64, shift: f64) -> Voigt {
        let six = 6. * devsq;
        let [xx, yy, zz, yz, xz, xy] = stress;
        [
            shift + (2. * xx - yy - zz) / six,
            shift + (-xx + 2. * yy - zz) / six,
            shift + (-xx - yy + 2. * zz) / six,
            yz / devsq,
            xz / devsq,
            xy / devsq,
        ]
    }
}

fn dot(a: Voigt, b: Voigt) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl ContinuumElastoplastic for ContinuumDruckerPrager {
    fn elastic(&self) -> &ContinuumElastic {
        &self.elastic
    }

    fn compute_yield_function(&self, stress: Voigt) -> f64 {
        trace(stress) * self.alpha + invariant_j2(stress).sqrt() - self.elastic_yield
    }

    fn compute_plastic_strain_flow(&self, strain: Voigt) -> Voigt {
        let stress = self.elastic.compute_elastic_stress(strain);
        let j2 = invariant_j2(stress);
        let prager = trace(stress) * self.alpha + j2.sqrt();
        if prager <= self.elastic_yield || prager.is_nan() {
            return [0.; 6];
        }
        let mut dev = deviator(stress);
        let divisor = 2. * j2.sqrt();
        if divisor > 10e-20 {
            let inv = 1. / divisor;
            for x in &mut dev {
                *x *= inv;
            }
        }
        for x in &mut dev[..3] {
            *x += self.dilatancy;
        }
        dev
    }

    /// The C++ return: the vertex projection beyond the apex region, otherwise the flow `dG/dS` scaled by
    /// `(C dF/dS)·Δε / (C dF/dS)·dG/dS`; on the axis (√J2 ≤ 1e-15) both gradients are the unit diagonal.
    fn compute_return_mapping(
        &self,
        increment: Voigt,
        last_elastic: Voigt,
        _last_plastic: Voigt,
    ) -> Voigt {
        let mut guess = last_elastic;
        for (g, d) in guess.iter_mut().zip(increment) {
            *g += d;
        }
        let stress = self.elastic.compute_elastic_stress(guess);
        let yield_function = self.compute_yield_function(stress);
        if yield_function <= 0. || yield_function.is_nan() {
            return [0.; 6];
        }
        let i1 = trace(stress);
        let j2 = invariant_j2(stress);
        if i1 * self.alpha - j2.sqrt() * self.alpha * self.alpha - self.elastic_yield > 0. {
            let vertex = self.elastic_yield / (3. * self.alpha);
            let vertex_strain = self
                .elastic
                .compute_elastic_strain([vertex, vertex, vertex, 0., 0., 0.]);
            let mut flow = guess;
            for (f, v) in flow.iter_mut().zip(vertex_strain) {
                *f -= v;
            }
            return flow;
        }
        let devsq = j2.sqrt();
        let (dfds, dgds) = if devsq > 10e-16 {
            (
                self.gradient(stress, devsq, self.alpha),
                self.gradient(stress, devsq, self.dilatancy),
            )
        } else {
            let unit = [1., 1., 1., 0., 0., 0.];
            (unit, unit)
        };
        let c_dfds = self.elastic.compute_elastic_stress(dfds);
        let ratio = dot(c_dfds, increment) / dot(c_dfds, dgds);
        dgds.map(|x| x * ratio)
    }

    fn set_plastic_flow_rate(&mut self, rate: f64) -> Option<()> {
        self.flow_rate = finite_value(rate)?;
        Some(())
    }

    fn plastic_flow_rate(&self) -> f64 {
        self.flow_rate
    }
}
