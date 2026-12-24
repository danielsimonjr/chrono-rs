//! Linear elastic Kirchhoff–Love shell sections from ChMaterialShellKirchhoff.
//! The component order is 11, 22, 12, with engineering shear and twist.
//! Layer coordinates share a reference surface so membrane forces and
//! bending moments can couple in an asymmetric laminate.

use crate::math::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidMaterial,
    InvalidLayer,
    InvalidDamping,
    NonFinite,
}

/// In-plane stiffness in the principal material axes.
#[derive(Clone, Copy, Debug)]
pub struct Material {
    q11: f64,
    q22: f64,
    q12: f64,
    q66: f64,
}

/// Integrated section stiffness, including membrane, coupling and bending blocks.
/// A custom constitutive matrix can be supplied directly, as in
/// ChElasticityKirchhoffGeneric.
#[derive(Clone, Copy, Debug)]
pub struct Layer {
    pub stiffness: [[f64; 6]; 6],
}

impl Material {
    /// Young's modulus in Pa and Poisson ratio of a stable isotropic solid.
    pub fn isotropic(young: f64, poisson: f64) -> Result<Self, Error> {
        if poisson <= -1. || poisson >= 0.5 {
            return Err(Error::InvalidMaterial);
        }
        Self::orthotropic(young, young, poisson, young / (2. * (1. + poisson)))
    }

    /// Moduli in Pa. The reciprocal Poisson ratio is nu_xy * ey / ex.
    pub fn orthotropic(ex: f64, ey: f64, nu_xy: f64, g_xy: f64) -> Result<Self, Error> {
        if [ex, ey, g_xy].iter().any(|&v| !v.is_finite() || v <= 0.) || !nu_xy.is_finite() {
            return Err(Error::InvalidMaterial);
        }
        let nu_yx = nu_xy * (ey / ex);
        let denom = 1. - nu_xy * nu_yx;
        let q11 = ex / denom;
        let q22 = ey / denom;
        let q12 = nu_xy * q22;
        if denom <= 0. || !q11.is_finite() || !q22.is_finite() || !q12.is_finite() {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self {
            q11,
            q22,
            q12,
            q66: g_xy,
        })
    }

    /// Integrate between signed thickness coordinates in metres. The angle
    /// from the shell x axis to the material x axis is in radians.
    pub fn layer(self, z_inf: f64, z_sup: f64, angle: f64) -> Result<Layer, Error> {
        if !angle.is_finite() || !z_inf.is_finite() || !z_sup.is_finite() || z_sup <= z_inf {
            return Err(Error::InvalidLayer);
        }
        let (s, c) = angle.sin_cos();
        let (cc, ss, sc) = (c * c, s * s, s * c);
        // Rows of the material-to-shell stress transformation.
        let t = [
            Vec3::new(cc, ss, -2. * sc),
            Vec3::new(ss, cc, 2. * sc),
            Vec3::new(sc, -sc, cc - ss),
        ];
        // Moments of 1, z and z². Using the centroid avoids cancellation
        // when thin plies lie far from the reference surface.
        let h = z_sup - z_inf;
        let mid = z_inf + h / 2.;
        let moments = [h, h * mid, h * (mid * mid + h * h / 12.)];
        let mut stiffness = [[0.; 6]; 6];
        for (i, a) in t.iter().enumerate() {
            let qa = Vec3::new(
                self.q11 * a.x + self.q12 * a.y,
                self.q12 * a.x + self.q22 * a.y,
                self.q66 * a.z,
            );
            for (j, &b) in t.iter().enumerate().take(i + 1) {
                let q = qa.dot(b);
                for r in 0..2 {
                    for c in 0..2 {
                        let value = q * moments[r + c];
                        stiffness[3 * r + i][3 * c + j] = value;
                        stiffness[3 * r + j][3 * c + i] = value;
                    }
                }
            }
        }
        if stiffness.iter().flatten().any(|v| !v.is_finite()) {
            return Err(Error::NonFinite);
        }
        Ok(Layer { stiffness })
    }
}

impl Layer {
    /// Sum layers already integrated about a common reference surface.
    pub fn laminate(layers: &[Self]) -> Result<Self, Error> {
        if layers.is_empty() {
            return Err(Error::InvalidLayer);
        }
        let mut stiffness = [[0.; 6]; 6];
        for layer in layers {
            for (out, value) in stiffness
                .iter_mut()
                .flatten()
                .zip(layer.stiffness.iter().flatten())
            {
                *out += value;
                if !out.is_finite() {
                    return Err(Error::NonFinite);
                }
            }
        }
        Ok(Self { stiffness })
    }

    /// Force (N/m) and moment (N m/m) resultants per unit length.
    pub fn stress(&self, strain: Vec3, curvature: Vec3) -> (Vec3, Vec3) {
        let x = [
            strain.x,
            strain.y,
            strain.z,
            curvature.x,
            curvature.y,
            curvature.z,
        ];
        let y = self
            .stiffness
            .map(|row| row.iter().zip(x).map(|(k, e)| k * e).sum::<f64>());
        (Vec3::new(y[0], y[1], y[2]), Vec3::new(y[3], y[4], y[5]))
    }

    /// Stiffness-proportional Rayleigh damping. Beta is in seconds.
    pub fn damping(
        &self,
        strain_rate: Vec3,
        curvature_rate: Vec3,
        beta: f64,
    ) -> Result<(Vec3, Vec3), Error> {
        if beta < 0. || !beta.is_finite() {
            return Err(Error::InvalidDamping);
        }
        let (n, m) = self.stress(strain_rate * beta, curvature_rate * beta);
        if !n.is_finite() || !m.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok((n, m))
    }
}

/// Strains or stresses of a Kirchhoff section as one vector: the three membrane terms, then the three bending terms.
pub type Vector6 = [f64; 6];
/// A 6×6 section matrix, row major, in the order of [Vector6].
pub type Matrix6 = [[f64; 6]; 6];

/// The forward difference step of the base `ChElasticityKirchhoff::ComputeStiffnessMatrix` and
/// `ChDampingKirchhoff::ComputeDampingMatrix`.
pub const STIFFNESS_STEP: f64 = 1e-9;
/// The forward difference step of the base `ChPlasticityKirchhoff::ComputeStiffnessMatrixElastoplastic`.
pub const ELASTOPLASTIC_STEP: f64 = 1e-6;

fn join(a: Vec3, b: Vec3) -> Vector6 {
    [a.x, a.y, a.z, b.x, b.y, b.z]
}

fn split(v: &Vector6) -> (Vec3, Vec3) {
    (Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], v[4], v[5]))
}

/// The strains at which the forward difference of Chrono's Kirchhoff classes evaluates the stress: component `i` of
/// the strain raised by `delta` and lowered again in place before the next one, so a later point carries the
/// rounding of the earlier ones, as in C++.
pub fn tangent_points(strain: &Vector6, delta: f64) -> [Vector6; 6] {
    let mut s = *strain;
    let mut points = [[0.; 6]; 6];
    for (i, p) in points.iter_mut().enumerate() {
        s[i] += delta;
        *p = s;
        s[i] -= delta;
    }
    points
}

/// The forward difference matrix from the stress at the strain and the stresses at the [tangent_points]: column `i`
/// is `(1 / delta) (stress_i - stress_0)`. Refused when an entry is not finite.
pub fn tangent_columns(stress_0: &Vector6, stresses: &[Vector6; 6], delta: f64) -> Option<Matrix6> {
    let inverse = 1. / delta;
    let mut k = [[0.; 6]; 6];
    for (i, s) in stresses.iter().enumerate() {
        for (r, row) in k.iter_mut().enumerate() {
            row[i] = inverse * (s[r] - stress_0[r]);
        }
    }
    k.iter().flatten().all(|v| v.is_finite()).then_some(k)
}

/// The forward difference of a section law `stress` (strain to stress) at `strain`, as the base
/// `ChElasticityKirchhoff::ComputeStiffnessMatrix` and `ChDampingKirchhoff::ComputeDampingMatrix` (step
/// [STIFFNESS_STEP]) compute it. `None` when the law refuses a point or an entry is not finite.
pub fn finite_difference_tangent(
    mut stress: impl FnMut(&Vector6) -> Option<Vector6>,
    strain: &Vector6,
    delta: f64,
) -> Option<Matrix6> {
    let stress_0 = stress(strain)?;
    let points = tangent_points(strain, delta);
    let mut stresses = [[0.; 6]; 6];
    for (out, p) in stresses.iter_mut().zip(&points) {
        *out = stress(p)?;
    }
    tangent_columns(&stress_0, &stresses, delta)
}

/// `ChElasticityKirchhoff` and its three subclasses: the elastic law of one layer of a Kirchhoff shell, forces
/// (N/m) and moments (N m/m) per unit length from strains and curvatures (1/m). Moduli in Pa, thickness coordinates
/// in m, angles in radians. The isotropic and orthotropic laws integrate the layer with [Material::layer]; they
/// agree with the C++ formulas to a few ulps.
// A small value type: the 288 bytes of the generic matrix are kept inline so the law stays `Copy`.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum KirchhoffElasticity {
    /// `ChElasticityKirchhoffIsothropic(E, nu)`.
    Isotropic { young: f64, poisson: f64 },
    /// `ChElasticityKirchhoffOrthotropic(E_x, E_y, nu_xy, G_xy)`.
    Orthotropic {
        young_x: f64,
        young_y: f64,
        poisson_xy: f64,
        shear_xy: f64,
    },
    /// `ChElasticityKirchhoffGeneric`: a constant 6×6 matrix (`Ematrix`), the identity by default.
    Generic(Matrix6),
}

impl Default for KirchhoffElasticity {
    fn default() -> Self {
        Self::generic()
    }
}

impl KirchhoffElasticity {
    /// `ChElasticityKirchhoffIsothropic(E, nu)`. Refused unless `E > 0` and `-1 < nu < 1` (a plane stress law).
    pub fn isotropic(young: f64, poisson: f64) -> Option<Self> {
        let e = Self::Isotropic { young, poisson };
        e.material().ok().map(|_| e)
    }
    /// `ChElasticityKirchhoffOrthotropic(E_x, E_y, nu_xy, G_xy)`. Refused unless the moduli are positive and the
    /// in-plane law is positive definite.
    pub fn orthotropic(young_x: f64, young_y: f64, poisson_xy: f64, shear_xy: f64) -> Option<Self> {
        let e = Self::Orthotropic {
            young_x,
            young_y,
            poisson_xy,
            shear_xy,
        };
        e.material().ok().map(|_| e)
    }
    /// The `ChElasticityKirchhoffOrthotropic(E, nu)` constructor: `E_x = E_y = E`, `G_xy = E / (2 (1 + nu))`.
    pub fn orthotropic_isotropic(young: f64, poisson: f64) -> Option<Self> {
        Self::orthotropic(young, young, poisson, young / (2. * (1. + poisson)))
    }
    /// `ChElasticityKirchhoffGeneric()`: the identity matrix.
    pub fn generic() -> Self {
        let mut m = [[0.; 6]; 6];
        (0..6).for_each(|i| m[i][i] = 1.);
        Self::Generic(m)
    }
    /// `ChElasticityKirchhoffIsothropic::GetYoungModulus`.
    pub fn young_modulus(&self) -> Option<f64> {
        matches!(self, Self::Isotropic { .. }).then(|| self.moduli()[0])
    }
    /// `ChElasticityKirchhoffIsothropic::GetPoissonRatio`.
    pub fn poisson_ratio(&self) -> Option<f64> {
        matches!(self, Self::Isotropic { .. }).then(|| self.moduli()[2])
    }
    /// `ChElasticityKirchhoffOrthotropic::GetYoungModulusX`.
    pub fn young_modulus_x(&self) -> Option<f64> {
        matches!(self, Self::Orthotropic { .. }).then(|| self.moduli()[0])
    }
    /// `ChElasticityKirchhoffOrthotropic::GetYoungModulusY`.
    pub fn young_modulus_y(&self) -> Option<f64> {
        matches!(self, Self::Orthotropic { .. }).then(|| self.moduli()[1])
    }
    /// `ChElasticityKirchhoffOrthotropic::GetPoissonRatioXY`.
    pub fn poisson_ratio_xy(&self) -> Option<f64> {
        matches!(self, Self::Orthotropic { .. }).then(|| self.moduli()[2])
    }
    /// `ChElasticityKirchhoffOrthotropic::GetPoissonRatioYX`: `nu_xy E_y / E_x`.
    pub fn poisson_ratio_yx(&self) -> Option<f64> {
        let [ex, ey, nu, _] = self.moduli();
        matches!(self, Self::Orthotropic { .. }).then(|| nu * (ey / ex))
    }
    /// `ChElasticityKirchhoffOrthotropic::GetShearModulusXY`.
    pub fn shear_modulus_xy(&self) -> Option<f64> {
        matches!(self, Self::Orthotropic { .. }).then(|| self.moduli()[3])
    }
    /// `ChElasticityKirchhoffGeneric::Ematrix`.
    pub fn ematrix(&self) -> Option<Matrix6> {
        match self {
            Self::Generic(m) => Some(*m),
            _ => None,
        }
    }
    /// Write the matrix that `Ematrix` returns by reference. Refused for the other laws and for entries that are not
    /// finite.
    pub fn set_ematrix(&mut self, matrix: Matrix6) -> Option<()> {
        let Self::Generic(m) = self else { return None };
        matrix
            .iter()
            .flatten()
            .all(|v| v.is_finite())
            .then(|| *m = matrix)
    }

    fn moduli(&self) -> [f64; 4] {
        match *self {
            Self::Isotropic { young, poisson } => {
                [young, young, poisson, young / (2. * (1. + poisson))]
            }
            Self::Orthotropic {
                young_x,
                young_y,
                poisson_xy,
                shear_xy,
            } => [young_x, young_y, poisson_xy, shear_xy],
            Self::Generic(_) => [f64::NAN; 4],
        }
    }

    fn material(&self) -> Result<Material, Error> {
        let [ex, ey, nu, g] = self.moduli();
        if matches!(self, Self::Isotropic { .. }) && !(nu > -1. && nu < 1.) {
            return Err(Error::InvalidMaterial);
        }
        Material::orthotropic(ex, ey, nu, g)
    }

    /// The integrated stiffness of the layer between `z_inf` and `z_sup` at `angle`. Refused for an empty or
    /// reversed layer and inputs that are not finite.
    pub fn layer(&self, z_inf: f64, z_sup: f64, angle: f64) -> Option<Layer> {
        match self {
            Self::Generic(m) => ([z_inf, z_sup, angle].iter().all(|v| v.is_finite())
                && z_sup > z_inf)
                .then_some(Layer { stiffness: *m }),
            _ => self.material().ok()?.layer(z_inf, z_sup, angle).ok(),
        }
    }
    /// `ComputeStress`: forces and moments of the layer for the strains `eps` and curvatures `kur`.
    pub fn compute_stress(
        &self,
        eps: Vec3,
        kur: Vec3,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<(Vec3, Vec3)> {
        (eps.is_finite() && kur.is_finite()).then_some(())?;
        let (n, m) = self.layer(z_inf, z_sup, angle)?.stress(eps, kur);
        (n.is_finite() && m.is_finite()).then_some((n, m))
    }
    /// `ComputeStiffnessMatrix` of the three laws: the constant layer matrix (the strains do not enter).
    pub fn compute_stiffness_matrix(
        &self,
        eps: Vec3,
        kur: Vec3,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<Matrix6> {
        (eps.is_finite() && kur.is_finite()).then_some(())?;
        Some(self.layer(z_inf, z_sup, angle)?.stiffness)
    }
    /// The base `ChElasticityKirchhoff::ComputeStiffnessMatrix`: the forward difference of [Self::compute_stress]
    /// with the step [STIFFNESS_STEP], which a law without its own matrix inherits.
    pub fn finite_difference_stiffness(
        &self,
        eps: Vec3,
        kur: Vec3,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<Matrix6> {
        let law = |s: &Vector6| {
            let (e, k) = split(s);
            self.compute_stress(e, k, z_inf, z_sup, angle)
                .map(|(n, m)| join(n, m))
        };
        finite_difference_tangent(law, &join(eps, kur), STIFFNESS_STEP)
    }
}

fn times(beta: f64, m: &Matrix6, x: &Vector6) -> Vector6 {
    m.map(|row| row.iter().zip(x).map(|(k, e)| beta * k * e).sum::<f64>())
}

/// `ChDampingKirchhoffRayleigh`: damping forces `beta E_const` times the strain rates, with `E_const` the stiffness
/// matrix of the elasticity at zero strain (`beta` in s). By default `E_const` belongs to the layer of each call.
/// The compiled class fills `E_const` once, at the first `ComputeStress`, and keeps it for every later layer
/// (ChMaterialShellKirchhoff.cpp:387); [Self::set_compiled_quirks] reproduces that. `ChDampingKirchhoff` itself, the
/// base of user laws, is [finite_difference_tangent] over the law.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KirchhoffRayleigh {
    elasticity: KirchhoffElasticity,
    beta: f64,
    e_const: Option<Matrix6>,
    compiled_quirks: bool,
}

impl KirchhoffRayleigh {
    /// `ChDampingKirchhoffRayleigh(elasticity, beta)`. Refused for a negative or nonfinite `beta`.
    pub fn new(elasticity: KirchhoffElasticity, beta: f64) -> Option<Self> {
        (beta.is_finite() && beta >= 0.).then_some(Self {
            elasticity,
            beta,
            e_const: None,
            compiled_quirks: false,
        })
    }
    /// `GetBeta` (s).
    pub fn beta(&self) -> f64 {
        self.beta
    }
    /// `SetBeta`. Refused for a negative or nonfinite value.
    pub fn set_beta(&mut self, beta: f64) -> Option<()> {
        (beta.is_finite() && beta >= 0.).then(|| self.beta = beta)
    }
    /// Refuse [Self::compute_damping_matrix] before the first [Self::compute_stress], where the compiled class
    /// reads an unset `E_const` (ChMaterialShellKirchhoff.cpp:407). Off by default: the matrix of the layer of the
    /// call is used then.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }
    /// Whether [Self::set_compiled_quirks] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    // `E_const`: fetched once, at the first `ComputeStress`, and kept for every later layer
    // (ChMaterialShellKirchhoff.h:342 and .cpp:387).
    fn matrix(&mut self, z_inf: f64, z_sup: f64, angle: f64) -> Option<Matrix6> {
        if let Some(m) = self.e_const {
            return Some(m);
        }
        let m = self.elasticity.compute_stiffness_matrix(
            Vec3::ZERO,
            Vec3::ZERO,
            z_inf,
            z_sup,
            angle,
        )?;
        self.e_const = Some(m);
        Some(m)
    }
    /// `ComputeStress`: forces and moments of the strain rates `deps` and curvature rates `dkur` (1/s).
    pub fn compute_stress(
        &mut self,
        deps: Vec3,
        dkur: Vec3,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<(Vec3, Vec3)> {
        (deps.is_finite() && dkur.is_finite()).then_some(())?;
        let mut trial = *self;
        let e = trial.matrix(z_inf, z_sup, angle)?;
        let s = times(trial.beta, &e, &join(deps, dkur));
        s.iter().all(|v| v.is_finite()).then_some(())?;
        *self = trial;
        Some(split(&s))
    }
    /// `ComputeDampingMatrix`: `beta E_const`. Before the first `ComputeStress` the matrix of the layer of the call
    /// (not stored); with the compiled quirks that call is refused (the compiled class reads an unset matrix).
    pub fn compute_damping_matrix(
        &self,
        deps: Vec3,
        dkur: Vec3,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<Matrix6> {
        (deps.is_finite() && dkur.is_finite()).then_some(())?;
        let e = match self.e_const {
            Some(e) => e,
            None if self.compiled_quirks => return None,
            None => self.elasticity.compute_stiffness_matrix(
                Vec3::ZERO,
                Vec3::ZERO,
                z_inf,
                z_sup,
                angle,
            )?,
        };
        Some(e.map(|row| row.map(|k| self.beta * k)))
    }
    /// The base `ChDampingKirchhoff::ComputeDampingMatrix`: the forward difference of [Self::compute_stress] with
    /// the step [STIFFNESS_STEP].
    pub fn finite_difference_damping(
        &mut self,
        deps: Vec3,
        dkur: Vec3,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<Matrix6> {
        let mut trial = *self;
        let law = |s: &Vector6| {
            let (e, k) = split(s);
            trial
                .compute_stress(e, k, z_inf, z_sup, angle)
                .map(|(n, m)| join(n, m))
        };
        let r = finite_difference_tangent(law, &join(deps, dkur), STIFFNESS_STEP)?;
        *self = trial;
        Some(r)
    }
}

/// `ChShellKirchhoffInternalData`: the accumulated plastic flow of one integration point. `Copy` of C++ is
/// [Clone].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct KirchhoffInternalData {
    /// `p_strain_acc`.
    pub p_strain_acc: f64,
}

/// `ChPlasticityKirchhoff::ComputeStressWithReturnMapping`, the one method a plasticity law of a Kirchhoff shell
/// defines (Chrono has no concrete law): the stress of the trial strains for the data of the last converged state,
/// the updated data and whether a return mapping was needed. `elasticity` is the elasticity of the material.
pub trait KirchhoffReturnMapping {
    /// See the trait documentation.
    #[allow(clippy::too_many_arguments)]
    fn return_mapping(
        &self,
        elasticity: &KirchhoffElasticity,
        eps: Vec3,
        kur: Vec3,
        data: &KirchhoffInternalData,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<(Vec3, Vec3, KirchhoffInternalData, bool)>;
}

/// `ChPlasticityKirchhoff`: a return mapping law with the Newton settings of the base class.
pub struct KirchhoffPlasticity {
    /// `nr_yeld_tolerance`, 1e-7 by default.
    pub nr_yield_tolerance: f64,
    /// `nr_yeld_maxiters`, 5 by default.
    pub nr_yield_maxiters: u32,
    law: Box<dyn KirchhoffReturnMapping>,
}

impl KirchhoffPlasticity {
    /// `ChPlasticityKirchhoff()` with the law of a subclass.
    pub fn new(law: Box<dyn KirchhoffReturnMapping>) -> Self {
        Self {
            nr_yield_tolerance: 1e-7,
            nr_yield_maxiters: 5,
            law,
        }
    }
    /// `ComputeStressWithReturnMapping`: `(n, m, data_new, plastic)`. Refused for nonfinite inputs or results.
    #[allow(clippy::too_many_arguments)]
    pub fn compute_stress_with_return_mapping(
        &self,
        elasticity: &KirchhoffElasticity,
        eps: Vec3,
        kur: Vec3,
        data: &KirchhoffInternalData,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<(Vec3, Vec3, KirchhoffInternalData, bool)> {
        (eps.is_finite() && kur.is_finite() && data.p_strain_acc.is_finite()).then_some(())?;
        let r = self
            .law
            .return_mapping(elasticity, eps, kur, data, z_inf, z_sup, angle)?;
        (r.0.is_finite() && r.1.is_finite() && r.2.p_strain_acc.is_finite()).then_some(r)
    }
    /// `ComputeStiffnessMatrixElastoplastic`: the elastic matrix when the strain needs no return mapping, otherwise
    /// the forward difference of the return-mapped stress with the step [ELASTOPLASTIC_STEP].
    #[allow(clippy::too_many_arguments)]
    pub fn compute_stiffness_matrix_elastoplastic(
        &self,
        elasticity: &KirchhoffElasticity,
        eps: Vec3,
        kur: Vec3,
        data: &KirchhoffInternalData,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<Matrix6> {
        let (_, _, _, plastic) = self
            .compute_stress_with_return_mapping(elasticity, eps, kur, data, z_inf, z_sup, angle)?;
        if !plastic {
            return elasticity.compute_stiffness_matrix(eps, kur, z_inf, z_sup, angle);
        }
        let law = |s: &Vector6| {
            let (e, k) = split(s);
            self.compute_stress_with_return_mapping(elasticity, e, k, data, z_inf, z_sup, angle)
                .map(|(n, m, _, _)| join(n, m))
        };
        finite_difference_tangent(law, &join(eps, kur), ELASTOPLASTIC_STEP)
    }
    /// `CreatePlasticityData`: `count` fresh data, refused above 1 << 20.
    pub fn create_plasticity_data(&self, count: usize) -> Option<Vec<KirchhoffInternalData>> {
        (count <= 1 << 20).then(|| vec![KirchhoffInternalData::default(); count])
    }
}

/// `ChMaterialShellKirchhoff`: an elasticity with an optional plasticity and an optional Rayleigh damping.
pub struct KirchhoffMaterial {
    density: f64,
    elasticity: KirchhoffElasticity,
    plasticity: Option<KirchhoffPlasticity>,
    damping: Option<KirchhoffRayleigh>,
}

impl KirchhoffMaterial {
    /// `ChMaterialShellKirchhoff(elasticity, plasticity, damping)`; the shorter constructors pass `None`.
    pub fn new(
        elasticity: KirchhoffElasticity,
        plasticity: Option<KirchhoffPlasticity>,
        damping: Option<KirchhoffRayleigh>,
    ) -> Self {
        Self {
            density: 0.,
            elasticity,
            plasticity,
            damping,
        }
    }
    /// `ChMaterialFEA::GetDensity` (kg/m³). Zero until set; the compiled class leaves it unset.
    pub fn density(&self) -> f64 {
        self.density
    }
    /// `ChMaterialFEA::SetDensity`. Refused when negative or not finite.
    pub fn set_density(&mut self, density: f64) -> Option<()> {
        (density.is_finite() && density >= 0.).then(|| self.density = density)
    }
    /// `GetElasticity`.
    pub fn elasticity(&self) -> &KirchhoffElasticity {
        &self.elasticity
    }
    /// `SetElasticity`.
    pub fn set_elasticity(&mut self, elasticity: KirchhoffElasticity) {
        self.elasticity = elasticity;
    }
    /// `GetPlasticity`.
    pub fn plasticity(&self) -> Option<&KirchhoffPlasticity> {
        self.plasticity.as_ref()
    }
    /// `SetPlasticity`.
    pub fn set_plasticity(&mut self, plasticity: Option<KirchhoffPlasticity>) {
        self.plasticity = plasticity;
    }
    /// `GetDamping`.
    pub fn damping(&self) -> Option<&KirchhoffRayleigh> {
        self.damping.as_ref()
    }
    /// The damping, mutable: its `ComputeStress` can fill `E_const`.
    pub fn damping_mut(&mut self) -> Option<&mut KirchhoffRayleigh> {
        self.damping.as_mut()
    }
    /// `SetDamping`.
    pub fn set_damping(&mut self, damping: Option<KirchhoffRayleigh>) {
        self.damping = damping;
    }
    /// `ComputeStress`: the elastic stress without plasticity or data, otherwise the return-mapped stress and the
    /// updated data.
    pub fn compute_stress(
        &self,
        eps: Vec3,
        kur: Vec3,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
        data: Option<&KirchhoffInternalData>,
    ) -> Option<(Vec3, Vec3, Option<KirchhoffInternalData>)> {
        match (&self.plasticity, data) {
            (Some(p), Some(d)) => {
                let (n, m, d, _) = p.compute_stress_with_return_mapping(
                    &self.elasticity,
                    eps,
                    kur,
                    d,
                    z_inf,
                    z_sup,
                    angle,
                )?;
                Some((n, m, Some(d)))
            }
            _ => self
                .elasticity
                .compute_stress(eps, kur, z_inf, z_sup, angle)
                .map(|(n, m)| (n, m, None)),
        }
    }
    /// `ComputeStiffnessMatrix`: elastic without plasticity or data, otherwise elastoplastic.
    pub fn compute_stiffness_matrix(
        &self,
        eps: Vec3,
        kur: Vec3,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
        data: Option<&KirchhoffInternalData>,
    ) -> Option<Matrix6> {
        match (&self.plasticity, data) {
            (Some(p), Some(d)) => p.compute_stiffness_matrix_elastoplastic(
                &self.elasticity,
                eps,
                kur,
                d,
                z_inf,
                z_sup,
                angle,
            ),
            _ => self
                .elasticity
                .compute_stiffness_matrix(eps, kur, z_inf, z_sup, angle),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
    }

    #[test]
    fn centered_isotropic_shell() {
        // E/(1-nu²) = 16, G = 6. Thickness 2, bending factor h³/12.
        let layer = Material::isotropic(15., 0.25)
            .unwrap()
            .layer(-1., 1., 0.)
            .unwrap();
        let (n, m) = layer.stress(Vec3::new(1., 2., 3.), Vec3::new(3., 0., 2.));
        near(n, Vec3::new(48., 72., 36.));
        near(m, Vec3::new(32., 8., 8.));
        let (dn, dm) = layer.damping(Vec3::X, Vec3::Z, 0.5).unwrap();
        near(dn, Vec3::new(16., 4., 0.));
        near(dm, 2. * Vec3::Z);
    }

    #[test]
    fn offset_layer_coupling_and_laminate() {
        let material = Material::isotropic(12., 0.).unwrap();
        let top = material.layer(0., 1., 0.).unwrap();
        let bottom = material.layer(-1., 0., 0.).unwrap();
        let (n, m) = top.stress(Vec3::X, Vec3::Y);
        near(n, Vec3::new(12., 6., 0.));
        near(m, Vec3::new(6., 4., 0.));
        let pair = Layer::laminate(&[top, bottom]).unwrap();
        let centered = material.layer(-1., 1., 0.).unwrap();
        assert_eq!(pair.stiffness, centered.stiffness);
    }

    #[test]
    fn rotated_orthotropic_ply() {
        let material = Material::orthotropic(12., 4., 0., 2.).unwrap();
        let transverse = material.layer(-0.5, 0.5, FRAC_PI_2).unwrap();
        near(transverse.stress(Vec3::X, Vec3::ZERO).0, 4. * Vec3::X);
        let diagonal = material.layer(-0.5, 0.5, FRAC_PI_4).unwrap();
        near(
            diagonal.stress(Vec3::X, Vec3::ZERO).0,
            Vec3::new(6., 2., 2.),
        );
        near(
            diagonal.stress(Vec3::Z, Vec3::ZERO).0,
            Vec3::new(2., 2., 4.),
        );
    }

    #[test]
    fn isotropic_limit_is_angle_independent() {
        let ply = Material::orthotropic(15., 15., 0.25, 6.).unwrap();
        let a = ply.layer(-0.1, 0.3, 0.).unwrap();
        let b = ply.layer(-0.1, 0.3, 0.741).unwrap();
        for (x, y) in a
            .stiffness
            .iter()
            .flatten()
            .zip(b.stiffness.iter().flatten())
        {
            assert!((x - y).abs() < 1e-12);
        }
        assert!(Material::orthotropic(1., 4., 0.5, 1.).is_err());
        assert!(Material::isotropic(1., -1.).is_err());
        assert!(ply.layer(0.2, 0.2, 0.).is_err());
    }
}
