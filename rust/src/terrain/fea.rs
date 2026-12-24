//! FEATerrain (FEATerrain.h): a box of soil made of 9-node ANCF bricks
//! ([crate::hexa_ancf_3813_9]) with Hencky strain and Drucker-Prager
//! plasticity. Lengths are metres, stresses pascals, angles degrees.
//!
//! The height, point and normal queries are the flat stubs of the C++ class
//! (its GetHeight is a TODO that returns 0). Initialize builds the corner
//! nodes layer by layer from the bottom (`ix + iy N_x + iz N_x N_y`), then one
//! central curvature node per element, and fixes the bottom layer and the four
//! sides below the top layer.
use super::FrictionFunctor;
use crate::hexa_ancf_3813_9::{
    ConeMatch, Formulation, HenckyPlasticity, Hexa3813x9, Law, Material, Mesh,
};
use crate::math::Vec3;

/// Largest number of elements of [FeaTerrain::initialize].
pub const MAX_FEA_TERRAIN_ELEMENTS: usize = 1 << 10;

/// SetSoilParametersFEA, with the defaults of the FEATerrain constructor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FeaSoil {
    /// Density, kg/m³.
    pub density: f64,
    /// Young's modulus, Pa.
    pub young: f64,
    /// Poisson's ratio.
    pub poisson: f64,
    /// Yield stress of the plasticity, Pa.
    pub yield_stress: f64,
    /// Hardening slope, Pa.
    pub hardening_slope: f64,
    /// Internal friction angle, degrees.
    pub friction_angle: f64,
    /// Dilatancy angle, degrees.
    pub dilatancy_angle: f64,
}

impl Default for FeaSoil {
    fn default() -> Self {
        Self {
            density: 200.,
            young: 1.379e7,
            poisson: 0.3,
            yield_stress: 10000.,
            hardening_slope: 5000.,
            friction_angle: 0.00001,
            dilatancy_angle: 0.00001,
        }
    }
}

impl FeaSoil {
    fn material(&self) -> Option<Material> {
        Material::new(self.young, self.poisson, self.density).ok()
    }

    // SetPlasticity(true) with DruckerPrager, SetDPType(3), 50 iterations and
    // a tolerance of 1e-8, as Initialize sets them.
    fn plasticity(&self) -> Option<HenckyPlasticity> {
        let law = Law::DruckerPrager {
            friction: self.friction_angle,
            dilatancy: self.dilatancy_angle,
            cone: ConeMatch::Shear,
        };
        HenckyPlasticity::new(law, self.yield_stress, self.hardening_slope, 50, 1e-8).ok()
    }
}

/// FEATerrain: the soil parameters, the mesh of [Self::initialize] and the
/// ChTerrain queries.
#[derive(Clone)]
pub struct FeaTerrain {
    soil: FeaSoil,
    functor: Option<FrictionFunctor>,
    mesh: Option<Mesh>,
    fixed: Vec<bool>,
    plasticity: bool,
    compiled_quirks: bool,
}

impl std::fmt::Debug for FeaTerrain {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FeaTerrain")
            .field("soil", &self.soil)
            .field("functor", &self.functor.is_some())
            .field("nodes", &self.mesh.as_ref().map_or(0, Mesh::node_count))
            .finish_non_exhaustive()
    }
}

impl Default for FeaTerrain {
    fn default() -> Self {
        Self::new()
    }
}

/// Damping of every element (SetAlphaDamp in Initialize).
const ALPHA_DAMP: f64 = 5e-4;

impl FeaTerrain {
    /// FEATerrain(system): the default soil and no mesh.
    pub fn new() -> Self {
        Self {
            soil: FeaSoil::default(),
            functor: None,
            mesh: None,
            fixed: Vec::new(),
            plasticity: true,
            compiled_quirks: false,
        }
    }

    /// The soil parameters.
    pub fn soil(&self) -> FeaSoil {
        self.soil
    }

    /// SetSoilParametersFEA, used by the next [Self::initialize]; false
    /// (unchanged) for a material or plasticity law the element refuses
    /// (density below 0, modulus not positive, Poisson's ratio outside
    /// (-1, 0.5), angles outside [0, 90)).
    pub fn set_soil(&mut self, soil: FeaSoil) -> bool {
        let ok = soil.material().is_some() && soil.plasticity().is_some();
        if ok {
            self.soil = soil;
        }
        ok
    }

    /// With `on`, the side nodes of [Self::initialize] follow the compiled
    /// indices, `(iy + iz N_y) N_y` and `N_x - 1 + iz N_x N_y + iy N_y`
    /// (FEATerrain.cpp:147 and :151), which name the side nodes only when
    /// N_x = N_y. The mesh then also steps as compiled
    /// ([Mesh::set_compiled_quirks]: the
    /// `ChTimestepperEulerImplicitLinearized` step that damps twice); off, it
    /// takes the documented step.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
        if let Some(mesh) = &mut self.mesh {
            mesh.set_compiled_quirks(on);
        }
    }

    /// The setting of [Self::set_compiled_quirks].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// SetPlasticity of the next [Self::initialize] (on, as FEATerrain sets
    /// it); off gives elastic Hencky bricks.
    pub fn set_plasticity(&mut self, on: bool) {
        self.plasticity = on;
    }

    /// The setting of [Self::set_plasticity].
    pub fn plasticity(&self) -> bool {
        self.plasticity
    }

    /// Initialize(start_point, terrain_dimension, terrain_discretization):
    /// `divisions` bricks along x, y and z over the box from `start`, under
    /// `gravity` (m/s²). False (unchanged) for non-finite or non-positive
    /// sizes, no division, more than [MAX_FEA_TERRAIN_ELEMENTS] elements, or
    /// compiled side indices beyond the corner nodes (the C++ dereferences a
    /// node that is not a corner).
    pub fn initialize(
        &mut self,
        start: Vec3,
        size: Vec3,
        divisions: [usize; 3],
        gravity: [f64; 3],
    ) -> bool {
        self.build(start, size, divisions, gravity)
            .is_some_and(|(mesh, fixed)| {
                self.mesh = Some(mesh);
                self.fixed = fixed;
                true
            })
    }

    // Fixed flags of the corner nodes.
    fn fixed_nodes(&self, [nx, ny, nz]: [usize; 3]) -> Option<Vec<bool>> {
        let (cx, cy) = (nx + 1, ny + 1);
        let layer = cx * cy;
        let mut fixed = vec![false; layer * (nz + 1)];
        fixed[..layer].fill(true);
        let mut fix = |i: usize| fixed.get_mut(i).map(|f| *f = true);
        for iz in 0..nz {
            for ix in 0..cx {
                fix(iz * layer + ix)?;
                fix(cx * ny + iz * layer + ix)?;
            }
            for iy in 0..cy {
                if self.compiled_quirks {
                    fix((iy + iz * cy) * cy)?;
                    fix(nx + iz * layer + iy * cy)?;
                } else {
                    fix(iy * cx + iz * layer)?;
                    fix(nx + iy * cx + iz * layer)?;
                }
            }
        }
        Some(fixed)
    }

    fn build(
        &self,
        start: Vec3,
        size: Vec3,
        divisions: [usize; 3],
        gravity: [f64; 3],
    ) -> Option<(Mesh, Vec<bool>)> {
        let [nx, ny, nz] = divisions;
        let count = nx.checked_mul(ny)?.checked_mul(nz)?;
        let finite = [start.x, start.y, start.z, size.x, size.y, size.z]
            .iter()
            .all(|v| v.is_finite());
        if !finite
            || !(size.x > 0. && size.y > 0. && size.z > 0.)
            || count == 0
            || count > MAX_FEA_TERRAIN_ELEMENTS
        {
            return None;
        }
        let fixed = self.fixed_nodes(divisions)?;
        let d = [size.x / nx as f64, size.y / ny as f64, size.z / nz as f64];
        let (cx, cy) = (nx + 1, ny + 1);
        let layer = cx * cy;
        let mut mesh = Mesh::new_mixed(gravity).ok()?;
        mesh.set_compiled_quirks(self.compiled_quirks);
        for (i, &f) in fixed.iter().enumerate() {
            let p = [
                start.x + (i % cx) as f64 * d[0],
                start.y + ((i / cx) % cy) as f64 * d[1],
                start.z + (i / layer) as f64 * d[2],
            ];
            mesh.add_node(&p, &[0.; 3], f).ok()?;
        }
        for _ in 0..count {
            mesh.add_node(&[0.; 9], &[0.; 9], false).ok()?;
        }
        let material = self.soil.material()?;
        let formulation = Formulation::Hencky(if self.plasticity {
            Some(self.soil.plasticity()?)
        } else {
            None
        });
        for e in 0..count {
            let (k, j) = (e % (nx * ny), e / (nx * ny));
            let base = (k / nx) * cx + k % nx + j * layer;
            let mut ids = [
                base,
                base + 1,
                base + 1 + cx,
                base + cx,
                0,
                0,
                0,
                0,
                fixed.len() + e,
            ];
            for c in 0..4 {
                ids[4 + c] = ids[c] + layer;
            }
            let mut reference = mesh.gather(&ids[..8]).ok()?;
            reference.extend([0.; 9]);
            let brick = Hexa3813x9::new(&reference, d, &material, ALPHA_DAMP)
                .ok()?
                .with_formulation(formulation.clone());
            mesh.add_element(&ids, brick).ok()?;
        }
        Some((mesh, fixed))
    }

    /// GetMesh: None before [Self::initialize].
    pub fn mesh(&self) -> Option<&Mesh> {
        self.mesh.as_ref()
    }

    /// The mesh, to load and advance it.
    pub fn mesh_mut(&mut self) -> Option<&mut Mesh> {
        self.mesh.as_mut()
    }

    /// The fixed flags of the corner nodes.
    pub fn fixed(&self) -> &[bool] {
        &self.fixed
    }

    /// GetHeight: 0, as the C++ stub returns.
    pub fn height(&self, _loc: Vec3) -> f64 {
        0.
    }

    /// GetPoint: the location projected on the horizontal plane through the
    /// origin (ChWorldFrame::Project).
    pub fn point(&self, loc: Vec3) -> Vec3 {
        Vec3::new(loc.x, loc.y, 0.)
    }

    /// GetNormal: the vertical.
    pub fn normal(&self, _loc: Vec3) -> Vec3 {
        Vec3::Z
    }

    /// ChTerrain::RegisterFrictionFunctor, or None to remove it.
    pub fn register_friction_functor(&mut self, functor: Option<FrictionFunctor>) {
        self.functor = functor;
    }

    /// GetCoefficientFriction: the functor's value, else 0.8.
    pub fn coefficient_friction(&self, loc: Vec3) -> f32 {
        self.functor.as_ref().map_or(0.8, |f| f(loc))
    }
}
