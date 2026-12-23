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
    fn valid(self) -> bool {
        self.young.is_finite()
            && self.young > 0.
            && self.poisson > -1.
            && self.poisson < 0.5
            && (0.0..=1.0).contains(&self.restitution)
    }

    // ChDemUtilities.h::materialPropertyCombine and ChSystemDem_impl.cpp.
    fn combine(self, other: Self) -> Option<Effective> {
        let compliance = |m: Self| (1. - m.poisson * m.poisson) / m.young;
        let shear = |m: Self| 2. * (2. - m.poisson) * (1. + m.poisson) / m.young;
        let e = (compliance(self) + compliance(other)).recip();
        let g = (shear(self) + shear(other)).recip();
        let log = self.restitution.min(other.restitution).max(1e-7).ln();
        let beta = log / crate::math::hypot(log, std::f64::consts::PI);
        (e.is_finite() && g.is_finite() && e > 0. && g > 0.).then_some(Effective { e, g, beta })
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
        let (Some(pair), Some(boundary)) = (sphere.combine(sphere), sphere.combine(wall)) else {
            return false;
        };
        self.materials = Some(([sphere, wall], coefficient));
        self.effective = Some([pair, boundary]);
        self.friction = None;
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
