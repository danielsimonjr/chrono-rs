// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The 3-DOF particles of Chrono::Multicore: `Ch3DOFContainer` with
//! `ChParticleContainer` (ChParticleContainer.cpp) or `ChFluidContainer`
//! (ChFluidContainer.cpp), the pass
//! `ChNarrowphase::ProcessParticles` (ChNarrowphase.cpp:398) with the box of
//! `ChBroadphase::ParticleBoundingBox`, and the rigid-particle rows of
//! ChConstraintUtils (`BuildRigidParticleBoundary`,
//! `CorrectionRigidParticleBoundary`, `ComplianceRigidParticleBoundary`,
//! `ProjectRigidParticleBoundary`). The contacts of the particles with
//! rigid shapes come from
//! [`crate::collision::system::CollisionSystem::rigid_particle`].
//!
//! A particle is a point of mass `mass` (kg) with a velocity in the world
//! frame (m/s). Two particles touch when their distance is below
//! `kernel_radius` (m, the particle diameter); against rigid shapes a
//! particle is a sphere of radius `kernel_radius / 2`. The rows follow the
//! bilateral rows of a step: rigid-particle rows (one normal row per
//! contact, then two tangent rows per contact when `contact_mu` is not
//! zero), then for particles the particle-particle rows (one normal row per
//! pair, then two tangent rows per pair when `mu` is not zero) and for a
//! fluid one density row per particle and, with viscosity, three viscous
//! rows per particle. Velocity columns of the
//! particles follow the six of every body, in the sorted order of the
//! pass; [`ParticleContainer::advance`] maps them back.

use super::constraints::{orthogonalize, Body};
use super::fluid_kernels::poly6;
use super::solver::NodeRows;
use crate::collision::system::ParticleContact;
use crate::math::Vec3;

/// `F_PI` of ChFluidKernels.h.
const F_PI: f64 = std::f64::consts::PI;

/// Most particles of one container.
pub const MAX_PARTICLES: usize = 4096;
/// Most neighbours of one particle, itself included
/// (`ChNarrowphase::max_neighbors`).
pub const MAX_NEIGHBORS: usize = 64;
/// Most cells of the particle grid (`ff_bin_starts` of C++).
pub const MAX_PARTICLE_CELLS: i64 = i32::MAX as i64;
/// Most entries of the rows of a step with a container: nine per
/// rigid-particle row, six per particle-particle row, three per neighbour
/// in a density row and nine per neighbour in the three viscous rows of a
/// particle, counted before these rows are built, and with them the entries
/// of the contact, bilateral and shaft rows. A system keeps the rows of its
/// last step while it builds the next, and at this limit repeated steps stay
/// below 96 MiB in Wasm.
pub const MAX_ROW_ENTRIES: usize = 3 << 18;

/// The public fields of `Ch3DOFContainer` and `ChParticleContainer`, with
/// their C++ defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParticleSettings {
    /// Contact distance of two particles, m (0.04).
    pub kernel_radius: f64,
    /// Extra reach of the neighbour search, m (0).
    pub collision_envelope: f64,
    /// Largest separation speed of the correction, m/s (10).
    pub contact_recovery_speed: f64,
    /// Cohesion impulse of rigid-particle contacts, N·s (0).
    pub contact_cohesion: f64,
    /// Compliance of rigid-particle contacts, m/N (0).
    pub contact_compliance: f64,
    /// Friction of rigid-particle contacts (0), composed in single
    /// precision with the sliding friction of the body.
    pub contact_mu: f64,
    /// Speed limit of `UpdatePosition`, m/s (20).
    pub max_velocity: f64,
    /// Compliance time scale of the container, s (0).
    pub alpha: f64,
    /// Collision family group and mask bits (1, 0x7FFF).
    pub family: (i16, i16),
    /// Mass of one particle, kg (0.037037).
    pub mass: f64,
    /// Friction of particle-particle contacts (0).
    pub mu: f64,
    /// Cohesion impulse of particle-particle contacts, N·s (0).
    pub cohesion: f64,
    /// Compliance of particle-particle contacts, m/N (0).
    pub compliance: f64,
}

impl Default for ParticleSettings {
    fn default() -> Self {
        Self {
            kernel_radius: 0.04,
            collision_envelope: 0.,
            contact_recovery_speed: 10.,
            contact_cohesion: 0.,
            contact_compliance: 0.,
            contact_mu: 0.,
            max_velocity: 20.,
            alpha: 0.,
            family: (1, 0x7FFF),
            mass: 0.037037,
            mu: 0.,
            cohesion: 0.,
            compliance: 0.,
        }
    }
}

impl ParticleSettings {
    /// Positive finite kernel radius, mass and speed limit; the other
    /// values finite and not negative.
    pub fn valid(&self) -> bool {
        let positive = [self.kernel_radius, self.mass, self.max_velocity];
        let others = [
            self.collision_envelope,
            self.contact_recovery_speed,
            self.contact_cohesion,
            self.contact_compliance,
            self.contact_mu,
            self.alpha,
            self.mu,
            self.cohesion,
            self.compliance,
        ];
        positive.iter().all(|v| v.is_finite() && *v > 0.)
            && others.iter().all(|v| v.is_finite() && *v >= 0.)
            && (1. / self.mass).is_finite()
    }
}

/// The fields of `ChFluidContainer` beyond those of [`ParticleSettings`],
/// with their C++ defaults. A fluid reads `mass` of [`ParticleSettings`]
/// as its particle mass (1 kg in the C++ constructor) and none of the
/// particle-particle fields.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FluidSettings {
    /// Rest density, kg/m³ (1000).
    pub rho: f64,
    /// Viscosity of the viscous rows (0).
    pub viscosity: f64,
    /// Compliance of the density rows (1e-3).
    pub epsilon: f64,
    /// Relaxation time of the density rows, s (0.004).
    pub tau: f64,
    /// Add the artificial pressure after the solve (false).
    pub artificial_pressure: bool,
    /// Its scale k (0.01), reference distance dq (m, 0.2 times the
    /// kernel radius at construction: 0.008) and exponent n (4).
    pub artificial_pressure_k: f64,
    pub artificial_pressure_dq: f64,
    pub artificial_pressure_n: f64,
    /// Three viscous rows per particle (false).
    pub enable_viscosity: bool,
}

impl Default for FluidSettings {
    fn default() -> Self {
        Self {
            rho: 1000.,
            viscosity: 0.,
            epsilon: 1e-3,
            tau: 4. * 0.001,
            artificial_pressure: false,
            artificial_pressure_k: 0.01,
            artificial_pressure_dq: 0.2 * 0.04,
            artificial_pressure_n: 4.,
            enable_viscosity: false,
        }
    }
}

impl FluidSettings {
    /// Positive finite density; the other values finite and not negative,
    /// with a positive reference distance.
    pub fn valid(&self) -> bool {
        let others = [
            self.viscosity,
            self.epsilon,
            self.tau,
            self.artificial_pressure_k,
            self.artificial_pressure_n,
        ];
        self.rho.is_finite()
            && self.rho > 0.
            && self.artificial_pressure_dq.is_finite()
            && self.artificial_pressure_dq > 0.
            && others.iter().all(|v| v.is_finite() && *v >= 0.)
    }
}

/// The fields of `ChFluidContainer` and `ChParticleContainer` for an
/// elastoplastic material. Both constructors set them alike and no step
/// reads them: they are stored for the caller, one value apart from the
/// other (changing `youngs_modulus` or `nu` leaves the Lamé parameters).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ElasticSettings {
    /// Yield stress, Pa. Neither constructor sets it, so the compiled value
    /// is indeterminate; it starts at 0 here.
    pub yield_stress: f64,
    /// Poisson ratio (0.2).
    pub nu: f64,
    /// Young's modulus, Pa (1.4e5).
    pub youngs_modulus: f64,
    /// Hardening coefficient (10).
    pub hardening_coefficient: f64,
    /// First Lamé parameter, Pa (E ν / ((1 + ν) (1 − 2 ν)) of the defaults).
    pub lame_lambda: f64,
    /// Second Lamé parameter, Pa (E / (2 (1 + ν)) of the defaults).
    pub lame_mu: f64,
    /// Critical stretch (7.5e-3).
    pub theta_s: f64,
    /// Critical compression (2.5e-2).
    pub theta_c: f64,
    /// Share of the FLIP velocity update (0.95).
    pub alpha_flip: f64,
}

impl Default for ElasticSettings {
    fn default() -> Self {
        let (nu, e) = (0.2, 1.4e5);
        Self {
            yield_stress: 0.,
            nu,
            youngs_modulus: e,
            hardening_coefficient: 10.,
            lame_lambda: e * nu / ((1. + nu) * (1. - 2. * nu)),
            lame_mu: e / (2. * (1. + nu)),
            theta_s: 7.5e-3,
            theta_c: 2.5e-2,
            alpha_flip: 0.95,
        }
    }
}

impl ElasticSettings {
    /// Every value finite.
    pub fn valid(&self) -> bool {
        [
            self.yield_stress,
            self.nu,
            self.youngs_modulus,
            self.hardening_coefficient,
            self.lame_lambda,
            self.lame_mu,
            self.theta_s,
            self.theta_c,
            self.alpha_flip,
        ]
        .iter()
        .all(|v| v.is_finite())
    }
}

/// `Ch3DOFContainer` of one system, with the rows of `ChParticleContainer`
/// or, given [`FluidSettings`], of `ChFluidContainer`: settings, positions
/// (m) and velocities (m/s) in insertion order (`pos_3dof`, `vel_3dof`),
/// and for a fluid the density rows' impulses of the last solve
/// (`gamma_old`) and the densities of the last step (sorted order).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ParticleContainer {
    settings: ParticleSettings,
    fluid: Option<FluidSettings>,
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
    gamma_old: Vec<f64>,
    density: Vec<f64>,
    elastic: ElasticSettings,
    shear_tensor: Vec<[[f64; 3]; 3]>,
    shear_trace: Vec<f64>,
    start_row: u32,
}

/// Result of [`particle_neighbors`]: `particle_indices_3dof` (insertion
/// index of each sorted particle), `sorted_pos_3dof`, the neighbour list of
/// each sorted particle (sorted indices, the particle itself included,
/// `neighbor_3dof_3dof` with `c_counts_3dof_3dof`) and the grid
/// (`part_bins_per_axis`, `part_min_bounding_point`,
/// `part_max_bounding_point`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ParticleNeighbors {
    pub order: Vec<usize>,
    pub sorted: Vec<Vec3>,
    pub lists: Vec<Vec<usize>>,
    pub bins_per_axis: [i64; 3],
    pub min: Vec3,
    pub max: Vec3,
}

impl ParticleNeighbors {
    /// Pairs (a, b) of sorted particles with a < b and b in the list of a,
    /// in list order: the particle-particle constraints.
    pub fn pairs(&self) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        for (a, list) in self.lists.iter().enumerate() {
            out.extend(list.iter().filter(|&&b| a < b).map(|&b| (a, b)));
        }
        out
    }
}

/// The rows of the container in one step: entries of each row of D^T in
/// column order, `b`, `E` and the projection data.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ParticleRows {
    pub rows: Vec<Vec<(usize, f64)>>,
    pub bias: Vec<f64>,
    pub compliance: Vec<f64>,
    pub block: NodeRows,
    /// Fluid: the row of the first density row in the block, and the
    /// normalized density of every sorted particle (`density`).
    pub density_start: usize,
    pub density: Vec<f64>,
}

fn length(v: Vec3) -> f64 {
    // Length of multicore_math: sqrt of the scalar Dot3.
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

// std::max of C++.
fn cmax(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

fn cmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

// std::min<float> of ChContactMaterialCompositionStrategy.
fn fmin(a: f32, b: f32) -> f32 {
    if b < a {
        b
    } else {
        a
    }
}

/// `ChBroadphase::ParticleBoundingBox`: the box of the positions rounded
/// out to multiples of `radius`, grown by six radii on every side. `None`
/// without positions.
pub fn bounding_box(positions: &[Vec3], radius: f64) -> Option<(Vec3, Vec3)> {
    let first = *positions.first()?;
    let (mut lo, mut hi) = (first, first);
    for p in positions {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    let down = |x: f64| radius * (x / radius).floor() - radius * 6.;
    let up = |x: f64| radius * (x / radius).ceil() + radius * 6.;
    Some((
        Vec3::new(down(lo.x), down(lo.y), down(lo.z)),
        Vec3::new(up(hi.x), up(hi.y), up(hi.z)),
    ))
}

/// `ChNarrowphase::ProcessParticles`: particles are binned on a grid of
/// cell edge `2 (r + e)` over [`bounding_box`] with r = `kernel_radius +
/// collision_envelope` and e = `collision_envelope` (the envelope counts
/// twice), sorted by cell (stable), and every particle lists the sorted
/// particles of the 27 cells around its own (z, then y, then x, from the
/// lower side) whose squared distance is below `(r + e)²`, itself
/// included. `None` without particles, with an invalid setting, a grid
/// of more than [`MAX_PARTICLE_CELLS`] cells, or a list that would pass
/// [`MAX_NEIGHBORS`]: C++ cuts the list there, which leaves the lists
/// unpaired and the row count `(contacts - particles) / 2` of
/// `ChParticleContainer` wrong.
pub fn particle_neighbors(
    positions: &[Vec3],
    settings: &ParticleSettings,
) -> Option<ParticleNeighbors> {
    if positions.is_empty() || positions.len() > MAX_PARTICLES || !settings.valid() {
        return None;
    }
    if positions.iter().any(|p| !p.is_finite()) {
        return None;
    }
    let radius = settings.kernel_radius + settings.collision_envelope;
    let reach = radius + settings.collision_envelope;
    let reach2 = reach * reach;
    let (min, max) = bounding_box(positions, radius)?;
    let edge = reach * 2.;
    let diag = [max.x - min.x, max.y - min.y, max.z - min.z];
    let bins = diag.map(|d| (d / edge) as i32 as i64);
    if bins.iter().try_fold(1i64, |p, &b| p.checked_mul(b))? > MAX_PARTICLE_CELLS {
        return None;
    }
    let inv = 1.0 / edge;
    let lows = [min.x, min.y, min.z];
    let coord = |x: f64, axis: usize| ((x - lows[axis]) * inv).round() as i32 as i64;
    let hash = |x: i64, y: i64, z: i64| (z * bins[1]) * bins[0] + y * bins[0] + x;
    let cell = |p: Vec3| [coord(p.x, 0), coord(p.y, 1), coord(p.z, 2)];
    let mut keyed: Vec<(i64, usize)> = positions
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            let c = cell(p);
            (hash(c[0], c[1], c[2]), i)
        })
        .collect();
    keyed.sort_by_key(|e| e.0);
    let order: Vec<usize> = keyed.iter().map(|e| e.1).collect();
    let sorted: Vec<Vec3> = order.iter().map(|&i| positions[i]).collect();
    let mut lists = Vec::with_capacity(sorted.len());
    for &xi in &sorted {
        let [cx, cy, cz] = cell(xi);
        let mut list = Vec::new();
        for k in cz - 1..=cz + 1 {
            for j in cy - 1..=cy + 1 {
                for i in cx - 1..=cx + 1 {
                    let h = hash(i, j, k);
                    let start = keyed.partition_point(|e| e.0 < h);
                    let end = keyed.partition_point(|e| e.0 <= h);
                    for (q, &xj) in sorted.iter().enumerate().take(end).skip(start) {
                        let d = xi - xj;
                        if d.x * d.x + d.y * d.y + d.z * d.z < reach2 {
                            if list.len() == MAX_NEIGHBORS {
                                return None;
                            }
                            list.push(q);
                        }
                    }
                }
            }
        }
        lists.push(list);
    }
    Some(ParticleNeighbors {
        order,
        sorted,
        lists,
        bins_per_axis: bins,
        min,
        max,
    })
}

// The density and viscous rows of a fluid in one build.
struct FluidRows<'a> {
    rows: &'a mut [Vec<(usize, f64)>],
    bias: &'a mut [f64],
    compliance: &'a mut [f64],
}

// `mass * KPOLY6` and `mass * CPOLY6 * H6` of ChFluidContainer.cpp as the
// macros expand them: ((m 315) / (64 π h⁹)) (h² − d²)³, and h⁶ factor by
// factor for the particle itself.
fn mass_poly6(m: f64, dist: Option<f64>, h: f64) -> f64 {
    let den = 64.0 * F_PI * h * h * h * h * h * h * h * h * h;
    let c = m * 315.0 / den;
    match dist {
        Some(d) => c * (h * h - d * d).powf(3.),
        None => c * h * h * h * h * h * h,
    }
}

/// `KGSPIKY * xij` as ChFluidContainer.cpp:229 and :297 expand it:
/// (−45 / (π h⁶)) (h − d)² xij, the spiky gradient times d (the header
/// gradient of [`super::fluid_kernels::grad_spiky`] divides by d) and
/// without its cutoff at h. The density and viscous rows use this compiled
/// form. m⁻³ (1/m⁴ times m).
pub fn container_spiky_gradient(xij: Vec3, dist: f64, h: f64) -> Vec3 {
    let c = -45.0 / (F_PI * h * h * h * h * h * h) * (h - dist).powf(2.);
    Vec3::new(c * xij.x, c * xij.y, c * xij.z)
}

// Density_Fluid, Normalize_Density_Fluid, the viscous rows of Build_D and
// the density parts of Build_b and Build_E, into the rows after the
// boundary rows. Returns the normalized densities (sorted order).
//
// Normalize_Density_Fluid divides each density in place while the sums of
// later particles read the densities of their neighbours, so with one
// thread a neighbour of lower index enters already normalized and with more
// the result depends on the schedule (a race, ChFluidContainer.cpp:242-257).
// The documented sums read the densities of Density_Fluid alone;
// `compiled_quirks` gives the in-place order of one thread.
//
// The poly6 and spiky kernels end at the kernel radius h (the `(dist <= h)`
// factor of `grad_spiky` and the support of `poly6`, ChFluidKernels.h:91),
// but the KPOLY6 and KGSPIKY macros that ChFluidContainer.cpp:227, :229,
// :256 and :297 expand have no cutoff, and with a collision envelope the
// neighbour list reaches h + 2 e: such a neighbour subtracts density and
// enters the density and viscous rows. The documented rows give it zero
// coefficients; `compiled_quirks` gives the compiled values.
fn fluid_rows(
    s: &ParticleSettings,
    f: &FluidSettings,
    neighbors: &ParticleNeighbors,
    offset: usize,
    dt: f64,
    compiled_quirks: bool,
    out: FluidRows,
) -> Option<Vec<f64>> {
    let np = neighbors.sorted.len();
    let h = s.kernel_radius;
    let mass = s.mass;
    let mass_over_density = mass * (1.0 / f.rho);
    let sorted = &neighbors.sorted;
    let past = |dist: f64| !compiled_quirks && dist > h;
    let put = |row: &mut Vec<(usize, f64)>, values: &[(usize, Vec3)]| {
        let mut values = values.to_vec();
        values.sort_by_key(|e| e.0);
        row.reserve_exact(3 * values.len());
        for (b, v) in values {
            let col = offset + 3 * b;
            row.extend([(col, v.x), (col + 1, v.y), (col + 2, v.z)]);
        }
    };
    // Density_Fluid.
    let mut raw = vec![0.; np];
    for (a, list) in neighbors.lists.iter().enumerate() {
        let mut dens = 0.;
        let mut diag = Vec3::ZERO;
        let mut entries = Vec::with_capacity(list.len());
        for &b in list {
            if a == b {
                dens += mass_poly6(mass, None, h);
                continue;
            }
            let xij = sorted[a] - sorted[b];
            let dist = length(xij);
            if past(dist) {
                entries.push((b, Vec3::ZERO));
                continue;
            }
            dens += mass_poly6(mass, Some(dist), h);
            let k = container_spiky_gradient(xij, dist, h);
            let od = Vec3::new(
                mass_over_density * k.x,
                mass_over_density * k.y,
                mass_over_density * k.z,
            );
            diag -= od;
            entries.push((b, od));
        }
        entries.push((a, diag));
        put(&mut out.rows[a], &entries);
        raw[a] = dens;
    }
    // Normalize_Density_Fluid.
    let mut density = raw.clone();
    for (a, list) in neighbors.lists.iter().enumerate() {
        let mut dens = 0.;
        for &b in list {
            let rho_b = if compiled_quirks { density[b] } else { raw[b] };
            if a == b {
                dens += mass_poly6(mass / rho_b, None, h);
                continue;
            }
            let dist = length(sorted[a] - sorted[b]);
            if past(dist) {
                continue;
            }
            dens += mass_poly6(mass / rho_b, Some(dist), h);
        }
        density[a] = raw[a] / dens;
    }
    // Viscous rows.
    if f.enable_viscosity {
        let eta: f64 = 0.01;
        let eta_2 = eta * eta;
        let mass_2 = mass * mass;
        let part_b = f.viscosity + f.viscosity;
        for (a, list) in neighbors.lists.iter().enumerate() {
            let mut diag = [Vec3::ZERO; 3];
            let mut entries: [Vec<(usize, Vec3)>; 3] = Default::default();
            for &b in list.iter().filter(|&&b| b != a) {
                let xij = sorted[a] - sorted[b];
                let dist = length(xij);
                if past(dist) {
                    entries.iter_mut().for_each(|e| e.push((b, Vec3::ZERO)));
                    continue;
                }
                let k = container_spiky_gradient(xij, dist, h);
                let part_a = 8.0 / (density[a] + density[b]);
                let part_c = 1.0 / (h * ((dist * dist / (h * h)) + eta_2));
                let scalar = -mass_2 * part_a * part_b * part_c;
                for (axis, x) in [xij.x, xij.y, xij.z].into_iter().enumerate() {
                    let r = Vec3::new(x * k.x * scalar, x * k.y * scalar, x * k.z * scalar);
                    diag[axis] -= r;
                    entries[axis].push((b, r));
                }
            }
            for axis in 0..3 {
                entries[axis].push((a, diag[axis]));
                put(&mut out.rows[np + 3 * a + axis], &entries[axis]);
            }
        }
    }
    // Build_b and Build_E.
    let zeta = 1.0 / (1.0 + 4.0 * f.tau / dt);
    let f_compliance = 4.0 / (dt * dt) * (f.epsilon * zeta);
    for a in 0..np {
        out.bias[a] = -(density[a] / f.rho - 1.0);
        out.compliance[a] = f_compliance;
    }
    density.iter().all(|d| d.is_finite()).then_some(density)
}

impl ParticleContainer {
    /// An empty particle container. `None` for invalid settings.
    pub fn new(settings: ParticleSettings) -> Option<Self> {
        settings.valid().then(|| Self {
            settings,
            ..Self::default()
        })
    }

    /// An empty fluid container (`ChFluidContainer`). `None` for invalid
    /// settings.
    pub fn fluid(settings: ParticleSettings, fluid: FluidSettings) -> Option<Self> {
        (settings.valid() && fluid.valid()).then(|| Self {
            settings,
            fluid: Some(fluid),
            ..Self::default()
        })
    }

    /// The fluid settings of a fluid container.
    pub fn fluid_settings(&self) -> Option<&FluidSettings> {
        self.fluid.as_ref()
    }

    /// `GetFluidDensity`: the densities of the last step, sorted order
    /// (empty before the first step and for particles).
    pub fn density(&self) -> &[f64] {
        &self.density
    }

    /// `AddBodies`: append particles; missing velocities are zero. False,
    /// with nothing added, for more velocities than positions, a
    /// non-finite value or more than [`MAX_PARTICLES`] particles in all.
    pub fn add(&mut self, positions: &[Vec3], velocities: &[Vec3]) -> bool {
        if velocities.len() > positions.len()
            || self.positions.len() + positions.len() > MAX_PARTICLES
            || positions.iter().chain(velocities).any(|v| !v.is_finite())
        {
            return false;
        }
        self.positions.extend_from_slice(positions);
        self.velocities.extend_from_slice(velocities);
        self.velocities.resize(self.positions.len(), Vec3::ZERO);
        true
    }

    /// The settings.
    pub fn settings(&self) -> &ParticleSettings {
        &self.settings
    }

    /// Replace the settings; false, with nothing changed, if invalid.
    pub fn set_settings(&mut self, settings: ParticleSettings) -> bool {
        if !settings.valid() {
            return false;
        }
        self.settings = settings;
        true
    }

    /// The elastoplastic fields.
    pub fn elastic(&self) -> &ElasticSettings {
        &self.elastic
    }

    /// Replace the elastoplastic fields; false, with nothing changed, for a
    /// value that is not finite.
    pub fn set_elastic(&mut self, elastic: ElasticSettings) -> bool {
        let ok = elastic.valid();
        if ok {
            self.elastic = elastic;
        }
        ok
    }

    /// `shear_tensor` of `ChFluidContainer`, row by row: empty until set.
    /// No step reads or sizes it.
    pub fn shear_tensor(&self) -> &[[[f64; 3]; 3]] {
        &self.shear_tensor
    }

    /// Replace `shear_tensor` by one tensor per particle, or by none.
    /// False, with nothing changed, for another count, a value that is not
    /// finite or tensors on a particle container, which has no such field.
    pub fn set_shear_tensor(&mut self, tensors: &[[[f64; 3]; 3]]) -> bool {
        let ok = self.shear_count(tensors.len())
            && tensors.iter().flatten().flatten().all(|v| v.is_finite());
        if ok {
            self.shear_tensor = tensors.to_vec();
        }
        ok
    }

    /// `shear_trace` of `ChFluidContainer`: empty until set. No step reads
    /// or sizes it.
    pub fn shear_trace(&self) -> &[f64] {
        &self.shear_trace
    }

    /// Replace `shear_trace` by one value per particle, or by none; refused
    /// as [`Self::set_shear_tensor`].
    pub fn set_shear_trace(&mut self, traces: &[f64]) -> bool {
        let ok = self.shear_count(traces.len()) && traces.iter().all(|v| v.is_finite());
        if ok {
            self.shear_trace = traces.to_vec();
        }
        ok
    }

    fn shear_count(&self, count: usize) -> bool {
        count == 0 || (self.fluid.is_some() && count == self.len())
    }

    /// `start_row`: the first row of the container in the constraints of
    /// the last step, after the contact and bilateral rows (`Setup3DOF`).
    /// 0 before the first step, where the compiled value is indeterminate.
    pub fn start_row(&self) -> u32 {
        self.start_row
    }

    /// Set `start_row`. No row depends on it: the next step replaces it.
    pub fn set_start_row(&mut self, row: u32) {
        self.start_row = row;
    }

    /// `ComputeDOF`: empty in `Ch3DOFContainer`, overridden by neither
    /// container and called by no step. Changes nothing.
    pub fn compute_dof(&mut self) {}

    /// `InnerSolve`: empty, as [`Self::compute_dof`].
    pub fn inner_solve(&mut self) {}

    /// `UpdateRhs`: empty, as [`Self::compute_dof`].
    pub fn update_rhs(&mut self) {}

    /// Positions in insertion order, m.
    pub fn positions(&self) -> &[Vec3] {
        &self.positions
    }

    /// Velocities in insertion order, m/s.
    pub fn velocities(&self) -> &[Vec3] {
        &self.velocities
    }

    /// Number of particles.
    pub fn len(&self) -> usize {
        self.positions.len()
    }

    /// Whether the container holds no particle.
    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }

    /// `ComputeMass` of `ChParticleContainer` and `ChFluidContainer`: the
    /// diagonal of M on the particle columns, the particle mass (kg) three
    /// times per particle. M enters the CG and MINRES stabilization of
    /// C++ only.
    pub fn mass_diagonal(&self) -> Vec<f64> {
        vec![self.settings.mass; 3 * self.len()]
    }

    /// `ComputeInvMass`: the diagonal of M⁻¹ on the particle columns,
    /// `1 / mass` (1/kg) three times per particle.
    pub fn inverse_mass_diagonal(&self) -> Vec<f64> {
        vec![1.0 / self.settings.mass; 3 * self.len()]
    }

    /// `SetPos`: move particle `i` (insertion order) to `position` (m).
    /// False, with nothing changed, for an index out of range or a
    /// non-finite position.
    pub fn set_position(&mut self, i: usize, position: Vec3) -> bool {
        match self.positions.get_mut(i) {
            Some(p) if position.is_finite() => {
                *p = position;
                true
            }
            _ => false,
        }
    }

    /// `SetPosDt`: set the velocity of particle `i` (insertion order),
    /// m/s. False, with nothing changed, for an index out of range or a
    /// non-finite velocity.
    pub fn set_velocity(&mut self, i: usize, velocity: Vec3) -> bool {
        match self.velocities.get_mut(i) {
            Some(v) if velocity.is_finite() => {
                *v = velocity;
                true
            }
            _ => false,
        }
    }

    /// The velocities in the sorted order of `neighbors`, three values per
    /// particle (`PostProcess` of ChCollisionSystemChronoMulticore).
    pub fn sorted_velocities(&self, neighbors: &ParticleNeighbors) -> Vec<f64> {
        neighbors
            .order
            .iter()
            .flat_map(|&i| {
                let v = self.velocities[i];
                [v.x, v.y, v.z]
            })
            .collect()
    }

    /// `Update3DOF`: the gravity impulse of the step, `(dt mass) g`, three
    /// values per particle.
    pub fn gravity_impulse(&self, gravity: Vec3, dt: f64) -> Vec<f64> {
        let h = dt * self.settings.mass;
        let g = [h * gravity.x, h * gravity.y, h * gravity.z];
        (0..self.len()).flat_map(|_| g).collect()
    }

    /// The rows of one step (`Build_D`, `Build_b`, `Build_E` and the data
    /// of `Project` of `ChParticleContainer`), with the body velocity
    /// columns first (six per body), then `extra_columns` shaft and motor
    /// columns, then the particle columns (`body_offset`,
    /// ChParticleContainer.cpp:188). `friction[k]` is the sliding friction
    /// and cohesion of the first shape of body k
    /// (`UpdateMaterialSurfaceData`, zero without shapes). `None` for a
    /// body or particle index out of range, a non-finite value or more than
    /// [`MAX_ROW_ENTRIES`] entries (counted before any row is built).
    #[allow(clippy::too_many_arguments)]
    pub fn rows(
        &self,
        neighbors: &ParticleNeighbors,
        contacts: &[ParticleContact],
        bodies: &[Body],
        friction: &[(f32, f32)],
        extra_columns: usize,
        dt: f64,
        compiled_quirks: bool,
    ) -> Option<ParticleRows> {
        let s = &self.settings;
        let np = neighbors.sorted.len();
        if np != self.len() || friction.len() != bodies.len() || !(dt.is_finite() && dt > 0.) {
            return None;
        }
        let offset = 6 * bodies.len() + extra_columns;
        let fluid = self.fluid;
        let pairs = if fluid.is_some() {
            Vec::new()
        } else {
            neighbors.pairs()
        };
        let free = fluid.map_or(0, |f| if f.enable_viscosity { 4 * np } else { np });
        let nfc = contacts.len();
        let boundary_friction = s.contact_mu != 0.;
        let pair_friction = s.mu != 0.;
        let nb_rows = if boundary_friction { 3 * nfc } else { nfc };
        let npp = pairs.len();
        let total = nb_rows + if pair_friction { 3 * npp } else { npp } + free;
        let listed: usize = neighbors.lists.iter().map(Vec::len).sum();
        let fluid_entries =
            fluid.map_or(0, |f| 3 * listed * if f.enable_viscosity { 4 } else { 1 });
        let entries = 9 * nb_rows + 6 * (total - nb_rows - free) + fluid_entries;
        if entries > MAX_ROW_ENTRIES {
            return None;
        }
        let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); total];
        let mut bias = vec![0.; total];
        let mut compliance = vec![0.; total];
        let inv_h = 1. / dt;
        let inv_hpa = 1. / (dt + s.alpha);
        let inv_hhpa = inv_h * inv_hpa;
        let com = |c: f64| if s.alpha != 0. { inv_hhpa * c } else { 0. };
        let conj = |q: crate::math::Quat| crate::math::Quat::new(q.w, -q.x, -q.y, -q.z);
        let put = |row: &mut Vec<(usize, f64)>, col: usize, v: Vec3| {
            row.extend([(col, v.x), (col + 1, v.y), (col + 2, v.z)])
        };
        let neg = |v: Vec3| Vec3::new(-v.x, -v.y, -v.z);
        let mut boundary = Vec::with_capacity(nfc);
        for (i, c) in contacts.iter().enumerate() {
            let body = bodies.get(c.body)?;
            if c.particle >= np
                || !(c.normal.is_finite() && c.point.is_finite() && c.depth.is_finite())
            {
                return None;
            }
            let u = c.normal;
            let (v, w) = orthogonalize(u);
            // Compute_Jacobian.
            let q = conj(body.rotation);
            let sbar = q.rotate(c.point - body.position);
            let t = [u, v, w].map(|d| q.rotate(d).cross(sbar));
            let rigid = 6 * c.body;
            let particle = offset + 3 * c.particle;
            let mut set = |row: usize, d: Vec3, t: Vec3| {
                rows[row].reserve_exact(9);
                put(&mut rows[row], rigid, neg(d));
                put(&mut rows[row], rigid + 3, t);
                put(&mut rows[row], particle, d);
            };
            set(i, u, t[0]);
            if boundary_friction {
                set(nfc + 2 * i, v, t[1]);
                set(nfc + 2 * i + 1, w, t[2]);
            }
            let mut depth = c.depth;
            if s.contact_cohesion != 0. {
                depth = cmin(depth, 0.);
            }
            bias[i] = cmax(inv_hpa * depth, -s.contact_recovery_speed);
            compliance[i] = com(s.contact_compliance);
            let (mu, coh) = friction[c.body];
            boundary.push([
                f64::from(fmin(mu, s.contact_mu as f32)),
                f64::from(fmin(coh, s.contact_cohesion as f32)),
            ]);
        }
        for (i, &(a, b)) in pairs.iter().enumerate() {
            let xij = neighbors.sorted[a] - neighbors.sorted[b];
            let len = length(xij);
            let u = neg(Vec3::new(xij.x / len, xij.y / len, xij.z / len));
            let row = nb_rows + i;
            rows[row].reserve_exact(6);
            put(&mut rows[row], offset + 3 * a, neg(u));
            put(&mut rows[row], offset + 3 * b, u);
            if pair_friction {
                let (v, w) = orthogonalize(u);
                let t = nb_rows + npp + 2 * i;
                rows[t].reserve_exact(6);
                rows[t + 1].reserve_exact(6);
                put(&mut rows[t], offset + 3 * a, neg(v));
                put(&mut rows[t], offset + 3 * b, v);
                put(&mut rows[t + 1], offset + 3 * a, neg(w));
                put(&mut rows[t + 1], offset + 3 * b, w);
            }
            let mut depth = len - s.kernel_radius;
            if s.cohesion != 0. {
                depth = cmin(depth, 0.);
            }
            bias[row] = cmax(inv_hpa * depth, -s.contact_recovery_speed);
            compliance[row] = com(s.compliance);
        }
        let density = match fluid {
            Some(f) => {
                let start = nb_rows;
                let out = FluidRows {
                    rows: &mut rows[start..],
                    bias: &mut bias[start..],
                    compliance: &mut compliance[start..],
                };
                fluid_rows(s, &f, neighbors, offset, dt, compiled_quirks, out)?
            }
            None => Vec::new(),
        };
        let finite = rows.iter().flatten().all(|e| e.1.is_finite())
            && bias.iter().chain(&compliance).all(|v| v.is_finite());
        let pair_rows = if fluid.is_some() {
            (0., 0.)
        } else {
            (s.mu, s.cohesion)
        };
        finite.then_some(ParticleRows {
            rows,
            bias,
            compliance,
            block: NodeRows {
                boundary,
                boundary_friction,
                pairs: npp,
                pair_friction: pair_rows.0,
                pair_cohesion: pair_rows.1,
                free,
                particles: np,
                compiled_quirks,
            },
            density_start: nb_rows,
            density,
        })
    }

    /// `ChFluidContainer::PreSolve`: the impulses of the density (and
    /// viscous) rows of the last solve, times 0.9, as the start of the
    /// rows from `density_start`; nothing for particles or when the row
    /// count changed.
    pub fn warm_start(&self, gamma: &mut [f64], density_start: usize) {
        let Some(f) = self.fluid else {
            return;
        };
        let rows = if f.enable_viscosity {
            4 * self.len()
        } else {
            self.len()
        };
        if self.gamma_old.len() == rows && density_start + rows <= gamma.len() {
            for (g, &old) in gamma[density_start..].iter_mut().zip(&self.gamma_old) {
                *g = old * 0.9;
            }
        }
    }

    /// `ChFluidContainer::PostSolve`: keep the impulses of the density
    /// (and viscous) rows from `density_start` for the next warm start,
    /// then add the artificial pressure `Σ k (W(d) / W(dq))^n` over the
    /// neighbours of every particle to its density row (W the poly6 kernel
    /// of `KERNEL`; past the kernel radius it is zero unless
    /// `compiled_quirks`, see [`super::fluid_kernels::poly6`]). Returns the
    /// container with the kept impulses and `density`; `None` for a
    /// particle container, a size mismatch or a non-finite result.
    pub fn post_solve(
        &self,
        neighbors: &ParticleNeighbors,
        gamma: &mut [f64],
        density_start: usize,
        density: Vec<f64>,
        compiled_quirks: bool,
    ) -> Option<Self> {
        let f = self.fluid?;
        let np = self.len();
        let rows = if f.enable_viscosity { 4 * np } else { np };
        if neighbors.sorted.len() != np || density_start + rows > gamma.len() {
            return None;
        }
        let mut next = self.clone();
        next.gamma_old = gamma[density_start..density_start + rows].to_vec();
        next.density = density;
        if f.artificial_pressure {
            let h = self.settings.kernel_radius;
            let reference = poly6(f.artificial_pressure_dq, h, compiled_quirks)?;
            let mut out = gamma[density_start..density_start + np].to_vec();
            for (a, list) in neighbors.lists.iter().enumerate() {
                let mut corr = 0.;
                for &b in list.iter().filter(|&&b| b != a) {
                    let dist = length(neighbors.sorted[a] - neighbors.sorted[b]);
                    let w = poly6(dist, h, compiled_quirks)?;
                    corr += f.artificial_pressure_k * (w / reference).powf(f.artificial_pressure_n);
                }
                out[a] += corr;
            }
            if !out.iter().all(|v| v.is_finite()) {
                return None;
            }
            gamma[density_start..density_start + np].copy_from_slice(&out);
        }
        Some(next)
    }

    /// `UpdatePosition`: the particle velocities of the solve (three per
    /// sorted particle) limited to `max_velocity` (`v max / |v|`), then the
    /// positions advanced by `v dt`, both back in insertion order. False,
    /// with nothing changed, for a size mismatch or a non-finite result.
    pub fn advance(&mut self, neighbors: &ParticleNeighbors, v: &[f64], dt: f64) -> bool {
        if v.len() != 3 * self.len() || neighbors.order.len() != self.len() {
            return false;
        }
        let max = self.settings.max_velocity;
        let mut positions = self.positions.clone();
        let mut velocities = self.velocities.clone();
        for (i, &index) in neighbors.order.iter().enumerate() {
            let mut vel = Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]);
            let speed = length(vel);
            if speed > max {
                let scaled = Vec3::new(vel.x * max, vel.y * max, vel.z * max);
                vel = Vec3::new(scaled.x / speed, scaled.y / speed, scaled.z / speed);
            }
            velocities[index] = vel;
            positions[index] += Vec3::new(vel.x * dt, vel.y * dt, vel.z * dt);
        }
        if !positions.iter().chain(&velocities).all(|p| p.is_finite()) {
            return false;
        }
        self.positions = positions;
        self.velocities = velocities;
        true
    }
}
