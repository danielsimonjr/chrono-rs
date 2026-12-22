//! Thermal materials and heat loads of the multiphysics finite element
//! framework: ChMaterial3DThermalLinear and ChMaterial3DThermalNonlinear
//! (with their bases ChMaterial3DThermal and ChMaterialPoisson), the older
//! ChContinuumPoisson3D, ChContinuumThermal and ChContinuumElectrostatics,
//! ChMaterial3DThermalStress, and the loaders ChLoaderHeatFlux,
//! ChLoaderHeatConvection, ChLoaderHeatRadiation and
//! ChLoaderHeatVolumetricSource on the faces and volume of a
//! ChFieldElementTetrahedron4.
//!
//! SI units: temperature in K, conductivity in W/(m K), specific heat in
//! J/(kg K), density in kg/m³, flux in W/m², volumetric source in W/m³,
//! nodal heat in W (positive into the body).

use super::stress::{Error, StressMaterial};
use crate::functions::Interpolator;
use crate::hexa::Matrix3;
use crate::math::Vec3;
use crate::quadrature::{tetrahedron_rule, triangle_rule};

/// Stefan–Boltzmann constant of ChLoaderHeatRadiation, in W/(m² K⁴).
pub const STEFAN_BOLTZMANN: f64 = 5.670374419e-8;
/// Vacuum permittivity of ChContinuumElectrostatics, in F/m.
pub const VACUUM_PERMITTIVITY: f64 = 8.854187817e-12;
/// Most knots of one temperature curve accepted by [ThermalMaterial::nonlinear].
pub const MAX_CURVE_POINTS: usize = 1024;

/// A material property as a constant or as a ChFunctionInterp of
/// temperature, held constant beyond the end knots.
#[derive(Clone, Debug)]
pub enum Curve {
    Constant(f64),
    Table(Interpolator),
}

impl Curve {
    fn table(points: &[(f64, f64)]) -> Result<Self, Error> {
        if points.is_empty()
            || points.len() > MAX_CURVE_POINTS
            || points.iter().any(|&(_, y)| !(y.is_finite() && y > 0.))
        {
            return Err(Error::InvalidParameter);
        }
        Ok(Self::Table(
            Interpolator::new(points.to_vec(), false).ok_or(Error::InvalidParameter)?,
        ))
    }

    /// Value at the temperature `t`.
    pub fn value(&self, t: f64) -> f64 {
        match self {
            Self::Constant(v) => *v,
            Self::Table(f) => f.value_slope(t).0,
        }
    }
}

fn positive(values: &[f64]) -> Result<(), Error> {
    if values.iter().all(|v| v.is_finite() && *v > 0.) {
        Ok(())
    } else {
        Err(Error::InvalidParameter)
    }
}

/// Isotropic Fourier conduction q = −k(T) ∇T with the storage term
/// ρ c(T) dT/dt: ChMaterial3DThermalLinear (constant k and c) and
/// ChMaterial3DThermalNonlinear (temperature curves). ChContinuumThermal is
/// the linear case.
#[derive(Clone, Debug)]
pub struct ThermalMaterial {
    conductivity: Curve,
    specific_heat: Curve,
    density: f64,
}

impl Default for ThermalMaterial {
    /// k = 1, c = 1000 and ρ = 1000, the defaults of the classes.
    fn default() -> Self {
        Self {
            conductivity: Curve::Constant(1.),
            specific_heat: Curve::Constant(1000.),
            density: 1000.,
        }
    }
}

impl ThermalMaterial {
    /// Constant k > 0, c > 0 and ρ > 0.
    pub fn linear(conductivity: f64, specific_heat: f64, density: f64) -> Result<Self, Error> {
        positive(&[conductivity, specific_heat, density])?;
        Ok(Self {
            conductivity: Curve::Constant(conductivity),
            specific_heat: Curve::Constant(specific_heat),
            density,
        })
    }

    /// k(T) and c(T) from (T, value) knots, at most [MAX_CURVE_POINTS]
    /// each, with positive values and distinct temperatures.
    pub fn nonlinear(
        conductivity: &[(f64, f64)],
        specific_heat: &[(f64, f64)],
        density: f64,
    ) -> Result<Self, Error> {
        positive(&[density])?;
        Ok(Self {
            conductivity: Curve::table(conductivity)?,
            specific_heat: Curve::table(specific_heat)?,
            density,
        })
    }

    pub fn conductivity(&self, temperature: f64) -> f64 {
        self.conductivity.value(temperature)
    }
    pub fn specific_heat(&self, temperature: f64) -> f64 {
        self.specific_heat.value(temperature)
    }
    pub fn density(&self) -> f64 {
        self.density
    }
    pub fn set_density(&mut self, density: f64) -> Result<(), Error> {
        positive(&[density])?;
        self.density = density;
        Ok(())
    }

    /// ComputeHeatFlux: q = −k(T) ∇T in W/m².
    pub fn heat_flux(&self, gradient: Vec3, temperature: f64) -> Result<Vec3, Error> {
        if !(gradient.is_finite() && temperature.is_finite()) {
            return Err(Error::InvalidDeformation);
        }
        let k = self.conductivity(temperature);
        Ok(Vec3::new(
            -(k * gradient.x),
            -(k * gradient.y),
            -(k * gradient.z),
        ))
    }

    /// ComputeTangentModulus and GetConductivityMatrix: k(T) I.
    pub fn tangent(&self, temperature: f64) -> Matrix3 {
        let k = self.conductivity(temperature);
        [[k, 0., 0.], [0., k, 0.], [0., 0., k]]
    }

    /// ComputeDtMultiplier: ρ c(T) in J/(m³ K).
    pub fn dt_multiplier(&self, temperature: f64) -> f64 {
        self.density * self.specific_heat(temperature)
    }
}

/// The older scalar continua of src/chrono/fea for −div(K ∇u) + Z du/dt = 0.
#[derive(Clone, Debug)]
pub enum Continuum {
    /// ChContinuumPoisson3D and ChMaterialPoisson: an editable constitutive
    /// matrix, identity by default, and no storage term.
    Poisson { matrix: Matrix3, density: f64 },
    /// ChContinuumThermal.
    Thermal(ThermalMaterial),
    /// ChContinuumElectrostatics, absolute permittivity in F/m.
    Electrostatics { permittivity: f64, density: f64 },
}

impl Continuum {
    /// Poisson continuum with the identity matrix and ρ = 1000.
    pub fn poisson() -> Self {
        Self::Poisson {
            matrix: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            density: 1000.,
        }
    }

    /// SetRelativePermettivity: ε = εᵣ ε₀ with εᵣ > 0.
    pub fn electrostatics_relative(relative: f64) -> Result<Self, Error> {
        positive(&[relative])?;
        Ok(Self::Electrostatics {
            permittivity: relative * VACUUM_PERMITTIVITY,
            density: 1000.,
        })
    }

    /// GetConstitutiveMatrix, GetConductivityMatrix or GetPermittivityMatrix.
    pub fn matrix(&self) -> Matrix3 {
        match self {
            Self::Poisson { matrix, .. } => *matrix,
            Self::Thermal(t) => t.tangent(0.),
            Self::Electrostatics {
                permittivity: e, ..
            } => [[*e, 0., 0.], [0., *e, 0.], [0., 0., *e]],
        }
    }

    /// Get_DtMultiplier: ρ c for heat, zero otherwise.
    pub fn dt_multiplier(&self) -> f64 {
        match self {
            Self::Thermal(t) => t.dt_multiplier(0.),
            _ => 0.,
        }
    }

    pub fn density(&self) -> f64 {
        match self {
            Self::Poisson { density, .. } | Self::Electrostatics { density, .. } => *density,
            Self::Thermal(t) => t.density(),
        }
    }

    pub fn set_density(&mut self, value: f64) -> Result<(), Error> {
        positive(&[value])?;
        match self {
            Self::Poisson { density, .. } | Self::Electrostatics { density, .. } => {
                *density = value
            }
            Self::Thermal(t) => t.density = value,
        }
        Ok(())
    }
}

/// ChMaterial3DThermalStress: a stress law, a thermal law, the linear
/// expansion coefficient (1/K) and the rest temperature (K).
#[derive(Clone, Debug)]
pub struct ThermoelasticMaterial {
    pub stress: StressMaterial,
    pub thermal: ThermalMaterial,
    expansion: f64,
    rest_temperature: f64,
    density: f64,
}

impl ThermoelasticMaterial {
    /// Expansion and rest temperature default to zero, as in the class.
    pub fn new(stress: StressMaterial, thermal: ThermalMaterial) -> Self {
        Self {
            stress,
            thermal,
            expansion: 0.,
            rest_temperature: 0.,
            density: 1000.,
        }
    }
    pub fn expansion(&self) -> f64 {
        self.expansion
    }
    /// Any finite coefficient.
    pub fn set_expansion(&mut self, expansion: f64) -> Result<(), Error> {
        if !expansion.is_finite() {
            return Err(Error::InvalidParameter);
        }
        self.expansion = expansion;
        Ok(())
    }
    pub fn rest_temperature(&self) -> f64 {
        self.rest_temperature
    }
    pub fn set_rest_temperature(&mut self, temperature: f64) -> Result<(), Error> {
        if !temperature.is_finite() {
            return Err(Error::InvalidParameter);
        }
        self.rest_temperature = temperature;
        Ok(())
    }
    pub fn density(&self) -> f64 {
        self.density
    }
    /// SetDensity: also sets the density of both parts.
    pub fn set_density(&mut self, density: f64) -> Result<(), Error> {
        positive(&[density])?;
        let mut stress = self.stress.clone();
        match &mut stress {
            StressMaterial::StVenant(e) | StressMaterial::NeoHookean(e) => {
                e.set_density(density)?
            }
            StressMaterial::Ogden(o) => o.set_density(density)?,
            StressMaterial::ViscoLinear(v) | StressMaterial::ViscoNewton(v) => {
                v.set_density(density)?
            }
            StressMaterial::Parallel(_, _, d) => *d = density,
        }
        self.stress = stress;
        self.thermal.density = density;
        self.density = density;
        Ok(())
    }
}

/// Surface heat load evaluated at a point of a face (ChLoaderUVdistributed::ComputeF).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HeatLoad {
    /// ChLoaderHeatFlux: imposed inward flux in W/m².
    Flux(f64),
    /// ChLoaderHeatConvection: −h (T − T_fluid), h ≥ 0 in W/(m² K).
    Convection { coefficient: f64, fluid: f64 },
    /// ChLoaderHeatRadiation: −ε σ (T⁴ − T_env⁴) by the Boltzmann law the
    /// class documents, with 0 ≤ ε ≤ 1 and absolute temperatures.
    Radiation { emissivity: f64, environment: f64 },
}

impl HeatLoad {
    fn validate(self) -> Result<(), Error> {
        let ok = match self {
            Self::Flux(q) => q.is_finite(),
            Self::Convection { coefficient, fluid } => {
                coefficient.is_finite() && coefficient >= 0. && fluid.is_finite()
            }
            Self::Radiation {
                emissivity,
                environment,
            } => (0. ..=1.).contains(&emissivity) && environment.is_finite() && environment >= 0.,
        };
        if ok {
            Ok(())
        } else {
            Err(Error::InvalidParameter)
        }
    }

    /// Inward flux in W/m² at the surface temperature `t`. With
    /// `compiled_quirks` radiation is the compiled −ε σ (T − T_env)⁴, which
    /// removes heat even when the environment is hotter.
    pub fn flux(self, t: f64, compiled_quirks: bool) -> f64 {
        match self {
            Self::Flux(q) => q,
            Self::Convection { coefficient, fluid } => -coefficient * (t - fluid),
            Self::Radiation {
                emissivity,
                environment,
            } => {
                if compiled_quirks {
                    -emissivity * STEFAN_BOLTZMANN * (t - environment).powi(4)
                } else {
                    -emissivity * STEFAN_BOLTZMANN * (t.powi(4) - environment.powi(4))
                }
            }
        }
    }
}

// ChFieldTetrahedron4Face::GetFaceNodeMapping.
const FACE_NODES: [[usize; 3]; 4] = [[1, 3, 2], [0, 2, 3], [0, 3, 1], [0, 1, 2]];

fn check_nodes(nodes: &[Vec3; 4]) -> Result<(), Error> {
    if nodes.iter().all(|n| n.is_finite()) {
        Ok(())
    } else {
        Err(Error::InvalidDeformation)
    }
}

/// ChFieldTetrahedron4Face::ComputeN at the face coordinates (u, v): the
/// weights of the three face nodes, in the order of the face node mapping.
pub fn tetra_face_shape(face: usize, u: f64, v: f64) -> Option<[f64; 3]> {
    let eta = match face {
        0 => [0.0, u, v],
        1 => [u, 0.0, v],
        2 => [u, v, 0.0],
        3 => [u, v, 1.0 - u - v],
        _ => return None,
    };
    let volume = [eta[0], eta[1], eta[2], 1.0 - eta[0] - eta[1] - eta[2]];
    Some(FACE_NODES[face].map(|i| volume[i]))
}

/// Global node indices of a face of ChFieldElementTetrahedron4, in the
/// order of the face shape functions.
pub fn tetra_face_nodes(face: usize) -> Option<[usize; 3]> {
    FACE_NODES.get(face).copied()
}

/// ChFieldTetrahedron4Face::ComputeJ: twice the face area. The compiled
/// face 3 uses the edges of face 2 (`compiled_quirks`); the default uses the
/// edges of face 3 itself.
pub fn tetra_face_jacobian(nodes: &[Vec3; 4], face: usize, compiled_quirks: bool) -> Option<f64> {
    let x = [
        nodes[0] - nodes[3],
        nodes[1] - nodes[3],
        nodes[2] - nodes[3],
    ];
    let (a, b) = match face {
        0 => (x[1], x[2]),
        1 => (x[0], x[2]),
        2 => (x[0], x[1]),
        3 if compiled_quirks => (x[0], x[1]),
        3 => (x[0] - x[2], x[1] - x[2]),
        _ => return None,
    };
    Some(a.cross(b).norm())
}

/// ChFieldTetrahedron4Face::ComputeNormal: the unit normal of the face,
/// outward for a positively oriented tetrahedron.
pub fn tetra_face_normal(nodes: &[Vec3; 4], face: usize) -> Result<Vec3, Error> {
    check_nodes(nodes)?;
    let [p0, p1, p2] = tetra_face_nodes(face)
        .ok_or(Error::InvalidParameter)?
        .map(|i| nodes[i]);
    let n = (p1 - p0).cross(p2 - p0);
    if n.norm() == 0. {
        return Err(Error::InvalidDeformation);
    }
    Ok(n.normalized())
}

/// ChLoaderUVdistributed::ComputeQ with the triangle rule of the given
/// order (1–5) on a ChFieldElementLoadableSurface of a tetrahedron face:
/// Σ N F(T) detJ w / 2. Returns the heat into the three face nodes, in W.
pub fn tetra_face_load(
    nodes: &[Vec3; 4],
    temperatures: &[f64; 4],
    face: usize,
    load: HeatLoad,
    order: usize,
    compiled_quirks: bool,
) -> Result<[f64; 3], Error> {
    check_nodes(nodes)?;
    load.validate()?;
    if temperatures.iter().any(|t| !t.is_finite()) {
        return Err(Error::InvalidDeformation);
    }
    let rule = triangle_rule(order).ok_or(Error::InvalidParameter)?;
    let ids = tetra_face_nodes(face).ok_or(Error::InvalidParameter)?;
    let det = tetra_face_jacobian(nodes, face, compiled_quirks).ok_or(Error::InvalidParameter)?;
    if det == 0. {
        return Err(Error::InvalidDeformation);
    }
    let mut q = [0.; 3];
    for &[u, v, w] in rule {
        let n = tetra_face_shape(face, u, v).ok_or(Error::InvalidParameter)?;
        let t =
            temperatures[ids[0]] * n[0] + temperatures[ids[1]] * n[1] + temperatures[ids[2]] * n[2];
        let f = load.flux(t, compiled_quirks);
        for (qi, ni) in q.iter_mut().zip(n) {
            *qi += ni * f * (det * w * (1. / 2.));
        }
    }
    Ok(q)
}

/// ChLoaderHeatVolumetricSource on a ChFieldElementLoadableVolume of a
/// ChFieldElementTetrahedron4 with the tetrahedron rule of the given order
/// (1–5): Σ N q detJ w / 6. detJ is signed, as in the class, so a
/// negatively oriented tetrahedron receives the opposite heat.
pub fn tetra_volume_source(
    nodes: &[Vec3; 4],
    source: f64,
    order: usize,
) -> Result<[f64; 4], Error> {
    check_nodes(nodes)?;
    if !source.is_finite() {
        return Err(Error::InvalidParameter);
    }
    let rule = tetrahedron_rule(order).ok_or(Error::InvalidParameter)?;
    let x = [
        nodes[0] - nodes[3],
        nodes[1] - nodes[3],
        nodes[2] - nodes[3],
    ];
    let det = x[0].dot(x[1].cross(x[2]));
    if det == 0. || !det.is_finite() {
        return Err(Error::InvalidDeformation);
    }
    let mut q = [0.; 4];
    for &[u, v, w, weight] in rule {
        let n = [u, v, w, 1.0 - u - v - w];
        for (qi, ni) in q.iter_mut().zip(n) {
            *qi += ni * source * (det * weight * (1.0 / 6.0));
        }
    }
    Ok(q)
}

#[cfg(test)]
mod tests;
