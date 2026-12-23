// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The 3-DOF particles of Chrono::Multicore: `Ch3DOFContainer` with
//! `ChParticleContainer` (ChParticleContainer.cpp), the pass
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
//! zero), then particle-particle rows (one normal row per pair, then two
//! tangent rows per pair when `mu` is not zero). Velocity columns of the
//! particles follow the six of every body, in the sorted order of the
//! pass; [`ParticleContainer::advance`] maps them back.

use super::constraints::{orthogonalize, Body};
use super::solver::NodeRows;
use crate::collision::system::ParticleContact;
use crate::math::Vec3;

/// Most particles of one container.
pub const MAX_PARTICLES: usize = 4096;
/// Most neighbours of one particle, itself included
/// (`ChNarrowphase::max_neighbors`).
pub const MAX_NEIGHBORS: usize = 64;
/// Most cells of the particle grid (`ff_bin_starts` of C++).
pub const MAX_PARTICLE_CELLS: i64 = i32::MAX as i64;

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

/// `ChParticleContainer` of one system: settings, positions (m) and
/// velocities (m/s) in insertion order (`pos_3dof`, `vel_3dof`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ParticleContainer {
    settings: ParticleSettings,
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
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

impl ParticleContainer {
    /// An empty container. `None` for invalid settings.
    pub fn new(settings: ParticleSettings) -> Option<Self> {
        settings.valid().then(|| Self {
            settings,
            ..Self::default()
        })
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
    /// columns first (six per body). `friction[k]` is the sliding friction
    /// and cohesion of the first shape of body k
    /// (`UpdateMaterialSurfaceData`, zero without shapes). `None` for a
    /// body or particle index out of range or a non-finite value.
    pub fn rows(
        &self,
        neighbors: &ParticleNeighbors,
        contacts: &[ParticleContact],
        bodies: &[Body],
        friction: &[(f32, f32)],
        dt: f64,
        compiled_quirks: bool,
    ) -> Option<ParticleRows> {
        let s = &self.settings;
        let np = neighbors.sorted.len();
        if np != self.len() || friction.len() != bodies.len() || !(dt.is_finite() && dt > 0.) {
            return None;
        }
        let offset = 6 * bodies.len();
        let pairs = neighbors.pairs();
        let nfc = contacts.len();
        let boundary_friction = s.contact_mu != 0.;
        let pair_friction = s.mu != 0.;
        let nb_rows = if boundary_friction { 3 * nfc } else { nfc };
        let npp = pairs.len();
        let total = nb_rows + if pair_friction { 3 * npp } else { npp };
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
            put(&mut rows[row], offset + 3 * a, neg(u));
            put(&mut rows[row], offset + 3 * b, u);
            if pair_friction {
                let (v, w) = orthogonalize(u);
                let t = nb_rows + npp + 2 * i;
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
        let finite = rows.iter().flatten().all(|e| e.1.is_finite())
            && bias.iter().chain(&compliance).all(|v| v.is_finite());
        finite.then_some(ParticleRows {
            rows,
            bias,
            compliance,
            block: NodeRows {
                boundary,
                boundary_friction,
                pairs: npp,
                pair_friction: s.mu,
                pair_cohesion: s.cohesion,
                particles: np,
                compiled_quirks,
            },
        })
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
