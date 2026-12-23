//! Coefficients of each contact surface of `ChSystemDem` and
//! `ChSystemDemMesh`: `SetKn_SPH2SPH`, `SetKn_SPH2WALL`, `SetKn_SPH2MESH`
//! and the `Gn`, `Kt`, `Gt`, static friction and spinning setters of the
//! same surfaces, `SetYoungModulus_MESH`, `SetPoissonRatio_MESH`,
//! `SetRestitution_MESH`, `SetAdhesionRatio_SPH2MESH` and
//! `EnableMeshCollision`.
use super::{Dem, Friction, Material};

/// The contact surfaces whose coefficients the C++ sets apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Surface {
    /// Grain on grain (`SPH2SPH`).
    Pair = 0,
    /// Grain on the box walls, planes, cylinders, cones and boundary
    /// spheres (`SPH2WALL`).
    Wall = 1,
    /// Grain on a triangle mesh (`SPH2MESH`).
    Mesh = 2,
}

/// The coefficient-based law of one surface. The Hertz factor
/// sqrt(overlap / R) multiplies each term, as in `ChDemSMC.cuh`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceCoefficients {
    /// `SetKn`: normal stiffness (N/m), positive.
    pub normal_stiffness: f64,
    /// `SetGn`: normal damping rate (1/s), not negative.
    pub normal_damping: f64,
    /// `SetStaticFrictionCoeff`: Coulomb limit, not negative. Zero keeps the
    /// surface frictionless.
    pub friction: f64,
    /// `SetKt`: tangential stiffness (N/m), not negative; positive under
    /// multi-step friction.
    pub tangential_stiffness: f64,
    /// `SetGt`: tangential damping rate (1/s), not negative.
    pub tangential_damping: f64,
    /// `SetSpinningCoeff`: kept for the record. The compiled kernels pass it
    /// to `computeRollingAngAcc`, whose only implemented rolling mode,
    /// SCHWARTZ, ignores it; so does the port.
    pub spinning: f64,
}

impl SurfaceCoefficients {
    fn valid(&self, multi_step: bool) -> bool {
        let values = [
            self.normal_stiffness,
            self.normal_damping,
            self.friction,
            self.tangential_stiffness,
            self.tangential_damping,
            self.spinning,
        ];
        values.iter().all(|v| v.is_finite() && *v >= 0.)
            && self.normal_stiffness > 0.
            && !(multi_step && self.friction > 0. && self.tangential_stiffness <= 0.)
    }

    // The friction law of this surface, None when frictionless.
    pub(super) fn friction_law(&self) -> Option<Friction> {
        (self.friction > 0.).then_some(Friction {
            coefficient: self.friction,
            stiffness: self.tangential_stiffness,
            damping: self.tangential_damping,
        })
    }
}

impl Dem {
    /// The coefficients of one surface: the values set apart, or else the
    /// stiffness and damping of [Dem::new] and the friction of
    /// [Dem::set_friction] that every surface shares.
    pub fn surface_coefficients(&self, surface: Surface) -> SurfaceCoefficients {
        if let Some(surfaces) = self.surfaces {
            return surfaces[surface as usize];
        }
        let f = self.friction.unwrap_or(Friction {
            coefficient: 0.,
            stiffness: 0.,
            damping: 0.,
        });
        SurfaceCoefficients {
            normal_stiffness: self.stiffness,
            normal_damping: self.damping,
            friction: f.coefficient,
            tangential_stiffness: f.stiffness,
            tangential_damping: f.damping,
            spinning: 0.,
        }
    }

    /// `GetStaticFrictionCoeff_SPH2SPH` and its siblings: the Coulomb limit
    /// of one surface, under either contact law.
    pub fn static_friction(&self, surface: Surface) -> f64 {
        match self.materials {
            Some((_, coefficient)) => coefficient,
            None => self.surface_coefficients(surface).friction,
        }
    }

    /// Set the coefficients of one surface of the coefficient-based law
    /// (`SetKn_*`, `SetGn_*`, `SetKt_*`, `SetGt_*`,
    /// `SetStaticFrictionCoeff_*`, `SetSpinningCoeff_*`). The other
    /// surfaces keep theirs. Returns false, with the state unchanged, under
    /// the material-based law, for a value that is negative or not finite,
    /// for a stiffness that is not positive, or for friction without
    /// tangential stiffness under multi-step friction. Shear history is
    /// kept. [Dem::set_friction] and [Dem::set_multi_step_friction] give
    /// every surface their friction again.
    pub fn set_surface_coefficients(&mut self, surface: Surface, c: SurfaceCoefficients) -> bool {
        if self.materials.is_some() || !c.valid(self.multi_step) {
            return false;
        }
        let mut surfaces = self.surfaces.unwrap_or_else(|| {
            [Surface::Pair, Surface::Wall, Surface::Mesh].map(|s| self.surface_coefficients(s))
        });
        surfaces[surface as usize] = c;
        self.surfaces = Some(surfaces);
        true
    }

    /// `SetYoungModulus_MESH`, `SetPoissonRatio_MESH` and
    /// `SetRestitution_MESH`: the material of the meshes under the
    /// material-based law, combined with the sphere material as a wall is.
    /// None returns to the wall material. Returns false for an invalid
    /// material or without the material-based law, with the state unchanged.
    pub fn set_mesh_material(&mut self, material: Option<Material>) -> bool {
        let Some(([sphere, _], _)) = self.materials else {
            return false;
        };
        if let Some(m) = material {
            if !m.valid() || sphere.combine(m, true).is_none() {
                return false;
            }
        }
        self.mesh_material = material;
        true
    }

    /// The mesh material, if set apart from the wall material.
    pub fn mesh_material(&self) -> Option<Material> {
        self.mesh_material
    }

    /// `SetAdhesionRatio_SPH2MESH`: the adhesion ratio of mesh contacts,
    /// times the grain weight as for walls. None returns to the wall ratio
    /// of [Dem::set_attraction]. Returns false for a negative or non-finite
    /// ratio, with the state unchanged.
    pub fn set_mesh_adhesion(&mut self, ratio: Option<f64>) -> bool {
        if ratio.is_some_and(|r| !r.is_finite() || r < 0.) {
            return false;
        }
        self.mesh_adhesion = ratio;
        true
    }

    /// The mesh adhesion ratio, if set apart from the wall ratio.
    pub fn mesh_adhesion(&self) -> Option<f64> {
        self.mesh_adhesion
    }

    /// `EnableMeshCollision`: whether grains touch the meshes, true by
    /// default. Meshes keep moving while it is off, and their reactions
    /// read zero.
    pub fn set_mesh_collision(&mut self, enabled: bool) {
        self.mesh_collision = enabled;
    }

    /// Whether grains touch the meshes.
    pub fn mesh_collision(&self) -> bool {
        self.mesh_collision
    }
}
