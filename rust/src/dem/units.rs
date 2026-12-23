//! Simulation units and the subdomain partition of the granular solver.
//!
//! The C++ class `ChSystemDem_impl` runs in scaled simulation units (SU) and
//! stores each sphere as an owner subdomain (SD) plus an integer position
//! inside it. [SimulationUnits] reproduces `get_max_K`, `switchToSimUnits`,
//! `combineMaterialSurface`, `partitionBD` and `copyConstSphereDataToDevice`
//! of `ChSystemDem_impl.cpp`, the mesh override of `get_max_K` in
//! `ChSystemDemMesh_impl.cpp`, and the position conversions
//! `SetParticlePosition` and `GetParticlePosition`. The casts follow the
//! compiled code: inputs that C++ stores as `float` round to f32 first.
//!
//! User units (UU) are any consistent set of length, mass and time units.
//! Every conversion factor below gives the size of one SU in UU.
use super::Material;
use crate::math::Vec3;

/// Average number of sphere diameters along one subdomain edge
/// (`AVERAGE_SPHERES_PER_SD_X_DIR` in `ChDemDefines.h`).
pub const SPHERES_PER_SUBDOMAIN: f64 = 3.5;

/// The inputs of `ChSystemDem` that the simulation units depend on, in UU.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnitSettings {
    pub radius: f64,
    pub density: f64,
    /// Edge lengths of the big domain.
    pub size: Vec3,
    /// Centre of the big domain.
    pub origin: Vec3,
    pub gravity: Vec3,
    /// Fixed step size (`SetFixedStepSize`).
    pub step: f64,
    /// `SetPsiFactors`: time, length and radius factors. The defaults are
    /// 32, 16 and 1.
    pub psi: (u32, u32, f64),
    /// `EnableMinLength`: refine the length unit until the largest box edge
    /// spans `i32::MAX` units. On by default in C++.
    pub min_length: bool,
    /// Sphere-to-sphere and sphere-to-wall normal stiffness in force per
    /// length (`SetKn_SPH2SPH`, `SetKn_SPH2WALL`).
    pub normal_stiffness: [f64; 2],
    /// Sphere and wall materials. A zero Young modulus gives zero effective
    /// moduli, as in C++.
    pub materials: [Material; 2],
    /// `UseMaterialBasedModel`: the materials, not the normal stiffnesses,
    /// set the time and length units.
    pub material_law: bool,
    /// The sphere-to-mesh normal stiffness and the mesh material of a
    /// `ChSystemDemMesh`, which overrides `get_max_K`.
    pub mesh: Option<(f64, Material)>,
    /// Sphere-to-sphere and sphere-to-wall tangential stiffness, normal
    /// damping and tangential damping, converted for the coefficient law.
    pub tangential: [f64; 2],
    pub normal_damping: [f64; 2],
    pub tangential_damping: [f64; 2],
    /// Cohesion and wall adhesion as ratios to the gravity magnitude.
    pub cohesion: f64,
    pub adhesion: f64,
    /// Rolling resistance coefficients, sphere-to-sphere and sphere-to-wall.
    pub rolling: [f64; 2],
    /// With the material law, `ChSystemDem_impl::get_max_K` takes the wall
    /// compliance from the Poisson ratio of the spheres
    /// (`ChSystemDem_impl.cpp:848`), while the mesh override uses the wall
    /// ratio. By default both use the wall ratio. Set this to reproduce the
    /// compiled base class.
    pub compiled_quirks: bool,
}

impl Default for UnitSettings {
    fn default() -> Self {
        Self {
            radius: 1.,
            density: 1.,
            size: Vec3::new(1., 1., 1.),
            origin: Vec3::ZERO,
            gravity: Vec3::new(0., 0., -9.81),
            step: 1e-4,
            psi: (32, 16, 1.),
            min_length: true,
            normal_stiffness: [1., 1.],
            materials: [Material {
                young: 0.,
                poisson: 0.,
                restitution: 0.,
            }; 2],
            material_law: false,
            mesh: None,
            tangential: [0.; 2],
            normal_damping: [0.; 2],
            tangential_damping: [0.; 2],
            cohesion: 0.,
            adhesion: 0.,
            rolling: [0.; 2],
            compiled_quirks: false,
        }
    }
}

/// Conversion factors, SU parameters and the subdomain partition.
///
/// A position in SU is an integer. Pairs of values are sphere-to-sphere
/// first, then sphere-to-wall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimulationUnits {
    /// One SU of mass (the sphere mass), time, length, velocity, force and
    /// torque, in UU.
    pub mass: f64,
    pub time: f64,
    pub length: f64,
    pub velocity: f64,
    pub force: f64,
    pub torque: f64,
    /// The fixed step and the sphere radius in SU.
    pub step: f32,
    pub radius: u32,
    pub gravity: [f32; 3],
    /// Cohesion and adhesion accelerations in SU.
    pub cohesion: f32,
    pub adhesion: f32,
    pub normal_stiffness: [f32; 2],
    pub tangential_stiffness: [f32; 2],
    pub normal_damping: [f32; 2],
    pub tangential_damping: [f32; 2],
    /// Effective Young and shear moduli of the material law.
    pub young: [f32; 2],
    pub shear: [f32; 2],
    pub restitution: [f32; 2],
    pub rolling: [f32; 2],
    /// Subdomains along X, Y and Z. Each count is even.
    pub subdomains: [u32; 3],
    /// Subdomain edges in SU.
    pub subdomain_size: [u32; 3],
    /// Lower corner of the big domain in SU.
    pub frame: [i64; 3],
    /// Moment of inertia over radius in SU, for a unit SU mass.
    pub inertia_by_radius: f32,
}

/// The integer form of a position: the owner subdomain and the offset in SU
/// from its lower corner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LocalPosition {
    pub subdomain: u32,
    pub offset: [i32; 3],
}

/// What decides the size of the vectors of the C++ solver in
/// [SimulationUnits::memory_estimate].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MemoryCounts {
    /// `nSpheres`.
    pub grains: u32,
    pub friction: super::json::FrictionMode,
    /// `SetRecordingContactInfo`.
    pub recording: bool,
    /// Rolling mode other than `NO_RESISTANCE`.
    pub rolling: bool,
    /// The Chung integrator keeps the accelerations of the last step.
    pub chung: bool,
    /// The triangles of a `ChSystemDemMesh`, None for a `ChSystemDem`.
    pub triangles: Option<u32>,
}

impl SimulationUnits {
    /// `EstimateMemUsage` after `Initialize`: the bytes of the vectors that
    /// `TRACK_VECTOR_RESIZE` counts for a system with this partition. It is
    /// the memory of the C++ solver; the port holds its state in other
    /// structures. The C++ counter is one global of the process, so there it
    /// also holds every system made before.
    pub fn memory_estimate(&self, counts: &MemoryCounts) -> Option<u64> {
        use super::json::FrictionMode as F;
        const SLOTS: u64 = super::MAX_PARTNERS as u64;
        let when = |on: bool, bytes: u64| if on { bytes } else { 0 };
        let friction = counts.friction != F::Frictionless;
        // Owner, position, fixity, velocity and acceleration, two buffers of
        // the queries and two subdomain entries.
        let mut grain = 4 + 12 + 1 + 12 + 12 + 8 + 8;
        // Spin, angular acceleration, contact partners and their marks.
        grain += when(friction, 24 + SLOTS * (4 + 1));
        // Tangential displacement and contact duration.
        grain += when(counts.friction == F::MultiStep, SLOTS * (12 + 4));
        grain += when(counts.chung, 12 + when(friction, 12));
        // Normal and tangential force; torque, collision time and v_rot.
        grain += when(counts.recording, SLOTS * 12);
        grain += when(counts.recording && friction, SLOTS * 12);
        grain += when(counts.recording && counts.rolling, SLOTS * (12 + 4 + 12));
        let mesh = counts.triangles.is_some();
        let subdomains = u64::from(self.subdomain_count()?) * (12 + when(mesh, 8));
        // Each query buffer has one element more than there are grains.
        let total = u64::from(counts.grains) * grain + 8 + subdomains;
        Some(total + 8 * u64::from(counts.triangles.unwrap_or(0)))
    }

    /// Derive the units as `ChSystemDem::Initialize` does. Returns `None` when
    /// an input is not positive and finite where C++ divides by it, when
    /// gravity vanishes (the length unit is zero), or when a count or a size
    /// in SU exceeds its C++ integer type.
    pub fn new(settings: &UnitSettings) -> Option<Self> {
        let s = settings;
        let f = |v: f64| v as f32;
        let positive = |v: f32| v.is_finite() && v > 0.;
        let radius = f(s.radius);
        let size = [f(s.size.x), f(s.size.y), f(s.size.z)];
        let origin = [f(s.origin.x), f(s.origin.y), f(s.origin.z)];
        let gravity = [f(s.gravity.x), f(s.gravity.y), f(s.gravity.z)];
        let (psi_t, psi_l, psi_r) = (s.psi.0, s.psi.1, f(s.psi.2));
        let step = f(s.step);
        let ok = [radius, f(s.density), step, psi_r]
            .into_iter()
            .chain(size)
            .all(positive)
            && origin.iter().chain(&gravity).all(|v| v.is_finite())
            && psi_t > 0
            && psi_l > 0
            && s.finite_coefficients();
        if !ok {
            return None;
        }
        // CH_4_3 * CH_PI * r * r * r * density, with float inputs.
        let mass = 4.0 / 3.0
            * std::f64::consts::PI
            * radius as f64
            * radius as f64
            * radius as f64
            * f(s.density) as f64;
        let k_star = s.max_stiffness(radius)?;
        // The squares are float products, as in the C++ expression.
        let [gx, gy, gz] = gravity;
        let gravity_magnitude = ((gx * gx + gy * gy + gz * gz) as f64).sqrt();
        let time = (mass / k_star).sqrt() / psi_t as f64;
        let hertz = cube_root(
            mass * mass * gravity_magnitude * gravity_magnitude * radius as f64 / (k_star * k_star),
        ) / psi_l as f64;
        let mut length = ((radius * psi_r) as f64).min(hertz);
        if s.min_length {
            let largest = size[0].max(size[1].max(size[2])) as f64;
            length = (largest / i32::MAX as f64).min(length);
        }
        if !(length.is_finite() && length > 0. && time.is_finite() && time > 0.) {
            return None;
        }
        let acceleration = length / (time * time);
        let stiffness = mass / (time * time);
        let rate = 1. / time;
        let force = mass * acceleration;
        let radius_su = radius as f64 / length;
        let elastic = mass / (length * time * time);
        let pair = |values: [f64; 2], unit: f64| values.map(|v| (v / unit) as f32);
        let [sphere, wall] = s.materials;
        // materialPropertyCombine, then (float)E_eff / E_SU2UU stored as float.
        let combine = |a: Material, b: Material| {
            let inv_e =
                (1. - a.poisson * a.poisson) / a.young + (1. - b.poisson * b.poisson) / b.young;
            let inv_g = 2. * (2. - a.poisson) * (1. + a.poisson) / a.young
                + 2. * (2. - b.poisson) * (1. + b.poisson) / b.young;
            [1. / inv_e, 1. / inv_g].map(|v| (f(v) as f64 / elastic) as f32)
        };
        let [es, gs] = combine(sphere, sphere);
        let [ew, gw] = combine(sphere, wall);
        let mut units = Self {
            mass,
            time,
            length,
            velocity: length / time,
            force,
            torque: force * length,
            step: (step as f64 / time) as f32,
            radius: integer(radius_su)?,
            gravity: gravity.map(|g| (g as f64 / acceleration) as f32),
            cohesion: (gravity_magnitude * f(s.cohesion) as f64 / acceleration) as f32,
            adhesion: (gravity_magnitude * f(s.adhesion) as f64 / acceleration) as f32,
            normal_stiffness: pair(s.normal_stiffness, stiffness),
            tangential_stiffness: pair(s.tangential, stiffness),
            normal_damping: pair(s.normal_damping, rate),
            tangential_damping: pair(s.tangential_damping, rate),
            young: [es, ew],
            shear: [gs, gw],
            restitution: [
                sphere.restitution as f32,
                sphere.restitution.min(wall.restitution) as f32,
            ],
            rolling: s.rolling.map(|r| r as f32),
            subdomains: [0; 3],
            subdomain_size: [0; 3],
            frame: [0; 3],
            inertia_by_radius: 0.,
        };
        // partitionBD: an even count of subdomains of about 3.5 diameters.
        let scale = 2.0 * radius as f64 * SPHERES_PER_SUBDOMAIN;
        for axis in 0..3 {
            let count = even(integer((size[axis] as f64 / scale).ceil())?)?;
            let edge = integer((size[axis] as f64 / (count as f64 * length)).ceil())?;
            if edge > i32::MAX as u32 {
                return None;
            }
            let extent = count as i64 * edge as i64;
            let corner = -0.5 * extent as f64 + origin[axis] as f64 / length;
            if corner.is_nan() || corner.abs() >= i64::MAX as f64 {
                return None;
            }
            units.subdomains[axis] = count;
            units.subdomain_size[axis] = edge;
            units.frame[axis] = corner as i64;
        }
        units.subdomain_count()?;
        units.inertia_by_radius = (2.0 / 5.0 * units.radius as f64) as f32;
        Some(units)
    }

    /// `GetNumSDs`: the number of subdomains, if it fits in a `u32`.
    pub fn subdomain_count(&self) -> Option<u32> {
        let [x, y, z] = self.subdomains;
        x.checked_mul(y)?.checked_mul(z)
    }

    /// Upper corner of the big domain relative to [SimulationUnits::frame],
    /// in SU (`max_x_pos` and its siblings).
    pub fn extent(&self) -> [i64; 3] {
        std::array::from_fn(|k| self.subdomain_size[k] as i64 * self.subdomains[k] as i64)
    }

    /// `SDIDTriplet`: the subdomain indices along X, Y and Z.
    pub fn triplet(&self, subdomain: u32) -> Option<[u32; 3]> {
        if subdomain >= self.subdomain_count()? {
            return None;
        }
        let [_, ny, nz] = self.subdomains;
        Some([subdomain / (ny * nz), subdomain / nz % ny, subdomain % nz])
    }

    /// `SetParticlePosition`: truncate a user position to SU and find its
    /// owner. Returns `None` outside the big domain, where the C++ integer
    /// division would assign a wrong subdomain or an index past the end.
    pub fn local(&self, position: Vec3) -> Option<LocalPosition> {
        let mut subdomain = 0u32;
        let mut offset = [0; 3];
        for (axis, value) in [position.x, position.y, position.z].into_iter().enumerate() {
            let global = value / self.length;
            if global.is_nan() || global.abs() >= i64::MAX as f64 {
                return None;
            }
            let shifted = (global as i64).checked_sub(self.frame[axis])?;
            let edge = self.subdomain_size[axis] as i64;
            if !(0..self.extent()[axis]).contains(&shifted) {
                return None;
            }
            let owner = shifted / edge;
            offset[axis] = (shifted - owner * edge) as i32;
            subdomain = subdomain * self.subdomains[axis] + owner as u32;
        }
        Some(LocalPosition { subdomain, offset })
    }

    /// `GetParticlePosition`: the user position of an integer position, with
    /// the float sums of C++.
    pub fn position(&self, local: LocalPosition) -> Option<[f32; 3]> {
        let owner = self.triplet(local.subdomain)?;
        Some(std::array::from_fn(|k| {
            let l = self.length;
            let mut x = (local.offset[k] as f64 * l) as f32;
            x += (self.frame[k] as f64 * l) as f32;
            x += ((owner[k] as i64 * self.subdomain_size[k] as i64) as f64 * l) as f32;
            x
        }))
    }
}

impl SimulationUnits {
    /// One coordinate of an integer position as the query kernels of
    /// `ChDemSMC.cuh` compute it (`elementalZLocalToGlobal`,
    /// `elementalZAboveValue`, `elementalXAboveValue`): each term is added in
    /// double precision to a float sum. This differs in the last bits from
    /// [SimulationUnits::position], which rounds each term first. Axis 0 is X.
    pub fn coordinate(&self, local: LocalPosition, axis: usize) -> Option<f32> {
        let owner = *self.triplet(local.subdomain)?.get(axis)?;
        let l = self.length;
        let mut x = (local.offset[axis] as f64 * l) as f32;
        x = (x as f64 + self.frame[axis] as f64 * l) as f32;
        x = (x as f64 + (owner as i64 * self.subdomain_size[axis] as i64) as f64 * l) as f32;
        Some(x)
    }

    /// `GetNumParticleAboveZ` (axis 2) and `GetNumParticleAboveX` (axis 0):
    /// the grains whose coordinate is at or above `value`. Returns `None`
    /// without grains, where C++ stops with an error, or for an invalid
    /// position or axis.
    pub fn count_at_or_above(
        &self,
        grains: &[LocalPosition],
        axis: usize,
        value: f32,
    ) -> Option<usize> {
        let mut count = 0;
        for &grain in grains {
            count += usize::from(self.coordinate(grain, axis)? >= value);
        }
        (!grains.is_empty()).then_some(count)
    }

    /// `GetMaxParticleZ(false)` and `GetMaxParticleZ(true)` along any axis:
    /// the smallest and largest coordinate of the grains.
    pub fn range(&self, grains: &[LocalPosition], axis: usize) -> Option<[f32; 2]> {
        let mut range: Option<[f32; 2]> = None;
        for &grain in grains {
            let x = self.coordinate(grain, axis)?;
            let [low, high] = range.unwrap_or([x, x]);
            range = Some([low.min(x), high.max(x)]);
        }
        range
    }

    /// `SDTripletID`: the subdomain of a triplet, or `None` outside the big
    /// domain (`NULL_CHDEM_ID` in C++).
    pub fn subdomain_of(&self, triplet: [i64; 3]) -> Option<u32> {
        subdomain_of(self.subdomains, triplet)
    }

    /// `figureOutTouchedSD` for a grain of these units; see
    /// [touched_subdomains]. Returns `None` for an owner past the last
    /// subdomain.
    pub fn touched_subdomains(
        &self,
        grain: LocalPosition,
    ) -> Option<[Option<u32>; MAX_SUBDOMAINS_PER_SPHERE]> {
        let owner = self.triplet(grain.subdomain)?;
        Some(touched_subdomains(
            self.subdomains,
            self.subdomain_size,
            self.radius,
            owner,
            grain.offset,
        ))
    }

    /// `getNumberOfSpheresTouchingEachSD`: the grains that overlap each
    /// occupied subdomain. Fails, where the CUDA solver aborts with "TOO
    /// MANY SPHERES", when one subdomain holds more than
    /// [MAX_SPHERES_PER_SUBDOMAIN] grains (`MAX_COUNT_OF_SPHERES_PER_SD`),
    /// and for a grain whose owner lies past the last subdomain.
    pub fn subdomain_occupancy(
        &self,
        grains: &[LocalPosition],
    ) -> Result<std::collections::BTreeMap<u32, u32>, OccupancyError> {
        let mut counts = std::collections::BTreeMap::new();
        for (index, &grain) in grains.iter().enumerate() {
            // The used slots name distinct triplets, so distinct subdomains.
            let touched = self
                .touched_subdomains(grain)
                .ok_or(OccupancyError::InvalidGrain(index))?;
            for subdomain in touched.into_iter().flatten() {
                *counts.entry(subdomain).or_insert(0u32) += 1;
            }
        }
        match counts.iter().find(|&(_, &n)| n > MAX_SPHERES_PER_SUBDOMAIN) {
            Some((&subdomain, &count)) => Err(OccupancyError::Crowded { subdomain, count }),
            None => Ok(counts),
        }
    }
}

/// `SDTripletID` on a grid of `subdomains`: `None` outside it.
pub fn subdomain_of(subdomains: [u32; 3], triplet: [i64; 3]) -> Option<u32> {
    let mut id = 0u32;
    for (&count, &index) in subdomains.iter().zip(&triplet) {
        if !(0..i64::from(count)).contains(&index) {
            return None;
        }
        id = id.checked_mul(count)?.checked_add(index as u32)?;
    }
    Some(id)
}

/// `figureOutTouchedSD`: the subdomains that a grain of `radius` (SU) at
/// `offset` (SU) in subdomain `owner` overlaps on a grid of `subdomains`
/// with edges `size` (SU), in the slots of the C++ array: slot
/// `4 i + 2 j + k` holds the `i`-th X, `j`-th Y and `k`-th Z neighbor,
/// lower first. A grain overlaps the lower neighbor when its offset minus
/// the radius is not positive and the upper neighbor when its offset plus
/// the radius reaches the edge; a grain that does both skips its owner, as
/// the compiled kernel does. `None` marks a slot left unused or a neighbor
/// outside the grid.
pub fn touched_subdomains(
    subdomains: [u32; 3],
    size: [u32; 3],
    radius: u32,
    owner: [u32; 3],
    offset: [i32; 3],
) -> [Option<u32>; MAX_SUBDOMAINS_PER_SPHERE] {
    let r = i64::from(radius);
    let steps: [[i64; 2]; 3] = std::array::from_fn(|k| {
        let offset = i64::from(offset[k]);
        let low = if offset - r > 0 { 0 } else { -1 };
        let high = if offset + r < i64::from(size[k]) {
            0
        } else {
            1
        };
        [low, high]
    });
    let span = |k: usize| if steps[k][0] == steps[k][1] { 1 } else { 2 };
    let mut slots = [None; MAX_SUBDOMAINS_PER_SPHERE];
    for i in 0..span(0) {
        for j in 0..span(1) {
            for k in 0..span(2) {
                let triplet = [
                    i64::from(owner[0]) + steps[0][i],
                    i64::from(owner[1]) + steps[1][j],
                    i64::from(owner[2]) + steps[2][k],
                ];
                slots[4 * i + 2 * j + k] = subdomain_of(subdomains, triplet);
            }
        }
    }
    slots
}

/// `MAX_SDs_TOUCHED_BY_SPHERE` of `ChDemDefines.h`.
pub const MAX_SUBDOMAINS_PER_SPHERE: usize = 8;

/// `MAX_COUNT_OF_SPHERES_PER_SD` of `ChDemDefines.h`: the grains that may
/// overlap one subdomain.
pub const MAX_SPHERES_PER_SUBDOMAIN: u32 = 256;

/// Failure of [SimulationUnits::subdomain_occupancy].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OccupancyError {
    /// The grain of this index has an owner past the last subdomain.
    InvalidGrain(usize),
    /// The first subdomain, in ID order, above the limit and its count.
    Crowded { subdomain: u32, count: u32 },
}

impl UnitSettings {
    // Stiffness, damping, attraction, rolling and material inputs that C++
    // only scales must still be finite.
    fn finite_coefficients(&self) -> bool {
        let materials = self
            .materials
            .iter()
            .chain(self.mesh.as_ref().map(|(_, m)| m));
        let mut values = [
            self.normal_stiffness,
            self.tangential,
            self.normal_damping,
            self.tangential_damping,
            self.rolling,
            [self.cohesion, self.adhesion],
        ]
        .into_iter()
        .flatten()
        .chain(self.mesh.map(|(k, _)| k))
        .chain(materials.flat_map(|m| [m.young, m.poisson, m.restitution]));
        values.all(f64::is_finite)
    }

    // get_max_K of ChSystemDem_impl, or of ChSystemDemMesh_impl with a mesh.
    fn max_stiffness(&self, radius: f32) -> Option<f64> {
        let [sphere, wall] = self.materials;
        let k = if self.material_law {
            let valid = |m: &Material| m.young.is_finite() && m.young > 0. && m.poisson.is_finite();
            if !(valid(&sphere) && valid(&wall) && self.mesh.as_ref().is_none_or(|(_, m)| valid(m)))
            {
                return None;
            }
            let sigma = |young: f64, poisson: f64| (1. - poisson.powi(2)) / young;
            let s = sigma(sphere.young, sphere.poisson);
            let wall_poisson = if self.compiled_quirks && self.mesh.is_none() {
                sphere.poisson
            } else {
                wall.poisson
            };
            let mut softest = s.min(sigma(wall.young, wall_poisson));
            if let Some((_, m)) = self.mesh {
                softest = softest.min(sigma(m.young, m.poisson));
            }
            // std::sqrt of the float radius is a float square root.
            4.0 / (3.0 * (s + softest)) * radius.sqrt() as f64
        } else {
            let k = self.normal_stiffness[0].max(self.normal_stiffness[1]);
            self.mesh.map_or(k, |(m, _)| k.max(m))
        };
        (k.is_finite() && k > 0.).then_some(k)
    }
}

// The real cube root of x, within 0.6 ulp, with the same bits on every
// platform: only additions, multiplications and divisions of f64, which IEEE
// 754 rounds alike everywhere, unlike the cbrt of each C library. Write
// |x| = m 2^(3q + r) with m in [1, 2) and r in {0, 1, 2}, so that
// cbrt(|x|) = cbrt(z) 2^q with z = m 2^r in [1, 8). A quadratic minimax fit of
// cbrt(m) on [1, 2] (relative error 6.4e-4) times cbrt(2^r) starts one Halley
// step, y (y^3 + 2z) / (2y^3 + z), which leaves a relative error below 3e-10.
// One Newton step then takes the residual z - y^3 in double-double arithmetic
// and squares that error. Of 3e6 random inputs, 154 lie beyond 0.5 ulp and
// none beyond 0.501 ulp.
fn cube_root(x: f64) -> f64 {
    if x == 0. || !x.is_finite() {
        // Zero keeps its sign, a NaN stays a NaN and an infinity stays.
        return x + x;
    }
    const FIT: [f64; 3] = [
        0.6215135922360733,
        0.43944184809986725,
        -0.060319399838166476,
    ];
    const ROOTS: [f64; 3] = [1., 1.2599210498948732, 1.5874010519681994];
    let mut bits = x.abs().to_bits();
    let mut shift = 0;
    if bits >> 52 == 0 {
        // A subnormal value times 2^54 is normal; its root carries 2^18.
        bits = (x.abs() * f64::from_bits((1023 + 54) << 52)).to_bits();
        shift = -18;
    }
    let exponent = (bits >> 52) as i32 - 1023;
    let m = f64::from_bits(bits & ((1 << 52) - 1) | 1023 << 52);
    let (q, r) = (exponent.div_euclid(3), exponent.rem_euclid(3) as usize);
    let z = m * f64::from(1u8 << r);
    let mut y = (FIT[0] + (FIT[1] + FIT[2] * m) * m) * ROOTS[r];
    let cube = y * y * y;
    y *= (cube + 2. * z) / (2. * cube + z);
    // y^3 = c + c_low + s_low y, and z - c is exact because c is close to z.
    let (s, s_low) = two_product(y, y);
    let (c, c_low) = two_product(s, y);
    y += ((z - c) - c_low - s_low * y) / (3. * s);
    // q + shift lies in [-358, 341], so the power of two is a normal value.
    let root = y * f64::from_bits(((1023 + q + shift) as u64) << 52);
    root.copysign(x)
}

// The product a b as an unevaluated sum of two f64 (Dekker), for a and b far
// from overflow.
fn two_product(a: f64, b: f64) -> (f64, f64) {
    let split = |v: f64| {
        let t = v * 134217729.; // 2^27 + 1
        let high = t - (t - v);
        (high, v - high)
    };
    let p = a * b;
    let ((ah, al), (bh, bl)) = (split(a), split(b));
    (p, ((ah * bh - p) + ah * bl + al * bh) + al * bl)
}

// The next even count (`if (nSDs_X & 1) nSDs_X++;` in partitionBD), if it
// fits. Box edges and radii of f32 cannot give an odd count of u32::MAX, but
// the check costs nothing.
fn even(count: u32) -> Option<u32> {
    count.checked_add(count & 1)
}

// A nonnegative value that C++ converts to `unsigned int`.
fn integer(value: f64) -> Option<u32> {
    (value >= 0. && value < u32::MAX as f64 + 1.).then_some(value as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings() -> UnitSettings {
        UnitSettings {
            radius: 0.5,
            density: 2500.,
            size: Vec3::new(40., 30., 50.),
            gravity: Vec3::new(0., 0., -980.),
            normal_stiffness: [1e7, 2e7],
            ..UnitSettings::default()
        }
    }

    // A positive finite value as an integer times a power of two.
    fn integer_and_exponent(v: f64) -> (u64, i32) {
        let bits = v.to_bits();
        let (fraction, biased) = (bits & ((1 << 52) - 1), (bits >> 52) as i32);
        match biased {
            0 => (fraction, -1074),
            _ => (fraction | 1 << 52, biased - 1075),
        }
    }

    // Unsigned integers of 512 bits, least significant limb first.
    type Big = [u64; 8];

    fn big(v: u64) -> Big {
        let mut b = [0; 8];
        b[0] = v;
        b
    }

    fn times(a: Big, k: u64) -> Big {
        let mut out = [0; 8];
        let mut carry = 0u128;
        for (o, &limb) in out.iter_mut().zip(&a) {
            let t = limb as u128 * k as u128 + carry;
            *o = t as u64;
            carry = t >> 64;
        }
        assert_eq!(carry, 0);
        out
    }

    fn shifted(a: Big, n: u32) -> Big {
        let mut out = a;
        for _ in 0..n {
            assert_eq!(out[7] >> 63, 0);
            for k in (0..8).rev() {
                out[k] = out[k] << 1 | if k > 0 { out[k - 1] >> 63 } else { 0 };
            }
        }
        out
    }

    fn less_or_equal(a: Big, b: Big) -> bool {
        a.iter().rev().cmp(b.iter().rev()) != std::cmp::Ordering::Greater
    }

    // Whether the exact cube root of x > 0 lies within num/den ulp of y > 0:
    // (den M -+ num)^3 2^(3E) <= den^3 X 2^F with y = M 2^E and x = X 2^F, in
    // integers. The ulp of y is 2^E for a normal y.
    fn within(x: f64, y: f64, num: u64, den: u64) -> bool {
        let (mx, ex) = integer_and_exponent(x);
        let (my, ey) = integer_and_exponent(y);
        assert!(my >= 1 << 52, "the root of a finite value is normal");
        let value = times(big(mx), den * den * den);
        let d = 3 * ey - ex;
        let (scale_root, scale_value) = if d >= 0 {
            (d as u32, 0)
        } else {
            (0, (-d) as u32)
        };
        let value = shifted(value, scale_value);
        let cube = |m: u64| shifted(times(times(big(m), m), m), scale_root);
        let scaled = den.checked_mul(my).unwrap();
        less_or_equal(cube(scaled - num), value) && less_or_equal(value, cube(scaled + num))
    }

    #[test]
    fn the_cube_root_handles_special_values_and_exact_cubes() {
        assert_eq!(cube_root(0.).to_bits(), 0f64.to_bits());
        assert_eq!(cube_root(-0.).to_bits(), (-0f64).to_bits());
        assert_eq!(cube_root(f64::INFINITY), f64::INFINITY);
        assert_eq!(cube_root(f64::NEG_INFINITY), f64::NEG_INFINITY);
        assert!(cube_root(f64::NAN).is_nan());
        assert!(cube_root(-f64::NAN).is_nan());
        // Cubes of integers up to 2^17 are exact f64, also when scaled by 8^k.
        for k in 1..=1u64 << 17 {
            let (root, cube) = (k as f64, (k * k * k) as f64);
            assert_eq!(cube_root(cube), root, "{k}");
            assert_eq!(cube_root(-cube), -root, "{k}");
            let p = (k % 600) as i32 - 300;
            let scale = 2f64.powi(p);
            assert_eq!(cube_root(cube * scale * scale * scale), root * scale);
        }
        // Subnormal values: 2^-1074 = (2^-358)^3, and 2^-1071 as 8 2^-1074.
        assert_eq!(cube_root(5e-324), 2f64.powi(-358));
        assert_eq!(cube_root(-4e-323), -2f64.powi(-357));
        assert_eq!(cube_root(f64::MIN_POSITIVE / 2.), 2f64.powi(-341));
        assert!(within(
            f64::MIN_POSITIVE,
            cube_root(f64::MIN_POSITIVE),
            1,
            2
        ));
        assert_eq!(cube_root(27. * 5e-324), 3. * 2f64.powi(-358));
        assert!(within(f64::MAX, cube_root(f64::MAX), 1, 2));
        assert!(within(2., cube_root(2.), 1, 2));
    }

    #[test]
    fn the_cube_root_is_within_0_6_ulp_on_random_inputs() {
        let mut state = 0x9e37_79b9_7f4a_7c15u64;
        let mut next = || {
            // SplitMix64.
            state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = state;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            z ^ (z >> 31)
        };
        let mut tested = 0;
        while tested < 1_000_000 {
            let bits = next();
            // Every third input is a subnormal value or lies in [1, 8).
            let x = match tested % 3 {
                0 => f64::from_bits(bits),
                1 => f64::from_bits(bits >> 12),
                _ => 1. + 7. * (bits >> 11) as f64 / (1u64 << 53) as f64,
            };
            if x == 0. || !x.is_finite() {
                continue;
            }
            let y = cube_root(x);
            assert_eq!(cube_root(-x).to_bits(), (-y).to_bits());
            assert!(within(x.abs(), y.abs(), 3, 5), "{x:e} gives {y:e}");
            tested += 1;
        }
    }

    #[test]
    fn an_odd_count_rounds_up_to_even_unless_it_overflows() {
        assert_eq!(even(0), Some(0));
        assert_eq!(even(3), Some(4));
        assert_eq!(even(4), Some(4));
        assert_eq!(even(u32::MAX - 1), Some(u32::MAX - 1));
        assert_eq!(even(u32::MAX), None);
    }

    #[test]
    fn counts_are_even_and_cover_the_box() {
        let units = SimulationUnits::new(&settings()).unwrap();
        assert_eq!(units.subdomains, [12, 10, 16]);
        for k in 0..3 {
            assert!(units.extent()[k] as f64 * units.length >= [40., 30., 50.][k]);
        }
        assert_eq!(units.subdomain_count(), Some(1920));
    }

    #[test]
    fn local_positions_round_trip_and_reject_the_outside() {
        let units = SimulationUnits::new(&settings()).unwrap();
        let local = units.local(Vec3::new(6.2, -9.3, 19.25)).unwrap();
        let back = units.position(local).unwrap();
        assert!((back[0] - 6.2).abs() < 1e-5 && (back[2] - 19.25).abs() < 1e-5);
        assert_eq!(units.local(Vec3::new(0., 0., 26.)), None);
        assert_eq!(units.local(Vec3::new(f64::NAN, 0., 0.)), None);
        assert_eq!(units.triplet(1920), None);
    }

    #[test]
    fn invalid_settings_are_rejected() {
        let zero_gravity = UnitSettings {
            gravity: Vec3::ZERO,
            ..settings()
        };
        assert_eq!(SimulationUnits::new(&zero_gravity), None);
        for bad in [
            UnitSettings {
                radius: 0.,
                ..settings()
            },
            UnitSettings {
                psi: (0, 16, 1.),
                ..settings()
            },
            UnitSettings {
                step: f64::NAN,
                ..settings()
            },
            UnitSettings {
                size: Vec3::new(1., -1., 1.),
                ..settings()
            },
            UnitSettings {
                cohesion: f64::NAN,
                ..settings()
            },
            UnitSettings {
                normal_damping: [0., f64::INFINITY],
                ..settings()
            },
            UnitSettings {
                rolling: [f64::NAN, 0.],
                ..settings()
            },
        ] {
            assert_eq!(SimulationUnits::new(&bad), None);
        }
    }

    #[test]
    fn wall_compliance_uses_the_wall_ratio_unless_compiled_quirks() {
        let sphere = Material {
            young: 7e10,
            poisson: 0.22,
            restitution: 0.6,
        };
        let wall = Material {
            young: 2e11,
            poisson: 0.45,
            restitution: 0.8,
        };
        let law = |compiled_quirks| UnitSettings {
            materials: [sphere, wall],
            material_law: true,
            compiled_quirks,
            ..settings()
        };
        let sigma = |e: f64, nu: f64| (1. - nu * nu) / e;
        let s = sigma(7e10, 0.22);
        let expected = |nu| 4. / (3. * (s + sigma(2e11, nu))) * 0.5f32.sqrt() as f64;
        assert_eq!(law(false).max_stiffness(0.5), Some(expected(0.45)));
        assert_eq!(law(true).max_stiffness(0.5), Some(expected(0.22)));
        // The mesh override always uses the wall ratio.
        let mesh = UnitSettings {
            mesh: Some((0., wall)),
            ..law(true)
        };
        assert_eq!(mesh.max_stiffness(0.5), Some(expected(0.45)));
        assert_ne!(
            SimulationUnits::new(&law(true)),
            SimulationUnits::new(&law(false))
        );
    }
}
