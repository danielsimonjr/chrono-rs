//! Hertz normal and Mindlin tangential coefficients for granular contacts.
use super::{Dem, Error, Friction, Vec3};

/// Isotropic sphere or wall material. Restitution is combined by minimum.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// Young's modulus in Pa, positive.
    pub young: f64,
    /// Poisson's ratio, strictly between -1 and 0.5.
    pub poisson: f64,
    /// Normal coefficient of restitution, from zero to one.
    pub restitution: f64,
}

impl Material {
    pub(super) fn valid(self) -> bool {
        self.young.is_finite()
            && self.young > 0.
            && self.poisson > -1.
            && self.poisson < 0.5
            && (0.0..=1.0).contains(&self.restitution)
    }

    // ChDemUtilities.h::materialPropertyCombine and ChSystemDem_impl.cpp.
    pub(super) fn combine(self, other: Self, boundary: bool) -> Option<Effective> {
        let (e, g) = super::utilities::material_property_combine(
            self.young,
            other.young,
            self.poisson,
            other.poisson,
        )?;
        let beta = restitution_beta(self.restitution.min(other.restitution), boundary);
        (e.is_finite() && g.is_finite() && e > 0. && g > 0.).then_some(Effective { e, g, beta })
    }
}

/// The damping factor beta = ln e / sqrt(ln² e + pi²) of the material-based
/// law for restitution `e`, as the compiled C++ computes it: `e` is stored
/// as `float` and clamped below at `EPSILON` = 1e-7, the logarithm is a
/// `float`. For sphere pairs (`calcSphereNormalForces_matBased` of
/// `ChDemSMC.cuh`) the sum under the root is double with `PI_F` =
/// 3.1415926 and beta is rounded to `float`; for boundaries
/// (`addBCForces_Sphere_matBased` and the plane and cylinder kernels of
/// `ChDemBoundaryConditions.cuh`) every operation is `float`, with
/// `GPU_PI_F`. `rust/tests/dem_restitution.rs` replays the host build of
/// both lines to one float ulp; the double formula differs from them by up
/// to 8.5e-8 relative. Returns NaN for a NaN restitution.
pub fn restitution_beta(restitution: f64, boundary: bool) -> f64 {
    let e = restitution as f32;
    // A double logarithm rounded to float is the correctly rounded float
    // logarithm on every target. The logf of the host build and of CUDA is
    // not correctly rounded: at 0.915, 0.975 and 0.985 the host value is one
    // ulp away.
    let log = if f64::from(e) < 1e-7 {
        1e-7_f64.ln() as f32
    } else {
        f64::from(e).ln() as f32
    };
    if boundary {
        let pi = super::record::BOUNDARY_PI as f32;
        f64::from(log / (log * log + pi * pi).sqrt())
    } else {
        let pi = super::record::PAIR_PI;
        f64::from((f64::from(log) / (f64::from(log * log) + pi * pi).sqrt()) as f32)
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Effective {
    pub(super) e: f64,
    g: f64,
    pub(super) beta: f64,
}

impl Effective {
    // ChDemSMC.cuh and ChDemHelpers.cuh. The square root of the overlap
    // is already in Sn and kt, so the caller uses a unit force multiplier.
    pub(super) fn response(
        self,
        radius: f64,
        mass: f64,
        overlap: f64,
        speed: f64,
        coefficient: f64,
    ) -> Result<(f64, Option<Friction>), Error> {
        let root = (radius * overlap).sqrt();
        let sn = 2. * self.e * root;
        let damping = |stiffness: f64| -2. * self.beta * ((5. / 6.) * mass * stiffness).sqrt();
        let load = (2. / 3.) * sn * overlap - damping(sn) * speed;
        if !load.is_finite() || sn <= 0. {
            return Err(Error::NonFinite);
        }
        if coefficient == 0. {
            return Ok((load, None));
        }
        let stiffness = 8. * self.g * root;
        // Friction stores a damping rate, and multi_step scales it by mass.
        let damping = damping(stiffness) / mass;
        if stiffness <= 0. || !stiffness.is_finite() || !damping.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok((
            load,
            Some(Friction {
                coefficient,
                stiffness,
                damping,
            }),
        ))
    }
}

impl Dem {
    /// Construct a material-based model. Positive friction enables contact history.
    #[allow(clippy::too_many_arguments)]
    pub fn from_materials(
        radius: f64,
        mass: f64,
        sphere: Material,
        wall: Material,
        coefficient: f64,
        gravity: Vec3,
        min: Vec3,
        max: Vec3,
    ) -> Option<Self> {
        let mut dem = Self::new(radius, mass, 1., 0., gravity, min, max)?;
        dem.set_materials(sphere, wall, coefficient).then_some(dem)
    }

    /// Replace the contact model and clear shear history. Invalid inputs leave
    /// the existing law unchanged. Rolling resistance is independent.
    pub fn set_materials(&mut self, sphere: Material, wall: Material, coefficient: f64) -> bool {
        if !sphere.valid() || !wall.valid() || !coefficient.is_finite() || coefficient < 0. {
            return false;
        }
        let (Some(pair), Some(boundary)) =
            (sphere.combine(sphere, false), sphere.combine(wall, true))
        else {
            return false;
        };
        self.materials = Some(([sphere, wall], coefficient));
        self.effective = Some([pair, boundary]);
        self.friction = None;
        // Coefficients set apart belong to the coefficient-based law, and a
        // mesh material to the previous sphere material.
        self.surfaces = None;
        self.mesh_material = None;
        self.multi_step = coefficient > 0.;
        self.history.clear();
        true
    }

    /// Combined Young's modulus, shear modulus and damping parameter beta,
    /// first for sphere pairs and then for sphere-wall contacts.
    pub fn material_parameters(&self) -> Option<[f64; 6]> {
        let [a, b] = self.effective?;
        Some([a.e, a.g, a.beta, b.e, b.g, b.beta])
    }
}
