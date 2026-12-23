//! Discrete element method for equal spheres in a box with optional moving boundaries.
//!
//! The Hertz spring and normal damping terms follow the coefficient-based and material-based
//! contacts in `src/chrono_dem/gpu/ChDemSMC.cuh` and the boundaries in
//! `ChDemBoundaryConditions.cuh`. This CPU path uses SI units and doubles.
//! Wall contacts are compliant. Choose a step small enough to resolve each
//! collision, since a large step can tunnel through neighboring particles.

mod advance;
pub mod boundary;
mod contact;
mod curved;
pub mod decomp;
pub mod device;
pub mod files;
mod integration;
pub mod json;
mod material;
mod mesh;
pub mod output;
mod plane;
mod queries;
pub mod record;
mod sphere;
mod surface;
pub mod units;
pub mod utilities;
pub mod view;
use crate::{math::Vec3, neighbors::NeighborGrid};
pub use advance::MAX_ADVANCE_STEPS;
use boundary::{BoundaryEntry, BoundaryKind, PositionFunction};
use contact::ContactSolver;
pub use curved::{Cone, Cylinder};
use integration::Acceleration;
pub use integration::Integrator;
pub use material::{restitution_beta, Material};
pub use mesh::{orient_by_normals, Mesh, MeshContact};
pub use plane::Plane;
pub use sphere::Sphere;
use std::collections::BTreeMap;
pub use surface::{Surface, SurfaceCoefficients};

// Matches the capacity of the optional WebGPU boundary array.
const MAX_BOUNDARIES: usize = 64;
pub(crate) const MAX_MESH_FACES: usize = 4096;
pub(crate) const MAX_MESH_VERTICES: usize = 3 * MAX_MESH_FACES;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Particle {
    pub position: Vec3,
    pub velocity: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidStep,
    NonFinite,
    /// More than [MAX_FIXED_PER_CELL] fixed grains share one cell of the
    /// neighbor grid.
    Crowded,
    /// A grain has more than [MAX_PARTNERS] contact partners in one step
    /// (`MAX_SPHERES_TOUCHED_BY_SPHERE` of `ChDemDefines.h`).
    TooManyPartners,
    /// A free grain moves faster than [Dem::set_max_safe_velocity] allows.
    UnsafeVelocity,
}

/// `MAX_SPHERES_TOUCHED_BY_SPHERE` of `ChDemDefines.h`: the contact
/// partners of one grain in one step. Every touching grain counts. With
/// friction, the box walls, planes, cylinders and meshes also count when
/// the material-based law or multi-step friction keeps their history, and
/// boundary spheres count with the material-based law, as the history
/// slots of `findContactPairInfo` (`ChDemHelpers.cuh`) are shared. A step
/// with more partners fails with [Error::TooManyPartners] and changes
/// nothing, where the CUDA solver aborts.
pub const MAX_PARTNERS: usize = 12;

/// Fixed grains whose centres may share one cell of a neighbor grid, as
/// `MAX_COUNT_OF_SPHERES_PER_SD` in `ChDemDefines.h` bounds the spheres of
/// one subdomain. Fixed grains never push each other apart, so without the
/// bound N coincident fixed grains cost N^2 pair tests in each step. Free
/// grains need no bound: they separate, and the device fails a grain with
/// more than 12 partners.
pub const MAX_FIXED_PER_CELL: usize = 256;

/// Tangential contact coefficients shared by particle pairs and walls.
/// Select single-step or history-dependent friction with [Dem::set_friction]
/// or [Dem::set_multi_step_friction].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Friction {
    /// Dimensionless Coulomb limit.
    pub coefficient: f64,
    /// Tangential spring stiffness (N/m).
    pub stiffness: f64,
    /// Tangential damping rate (1/s).
    pub damping: f64,
}

// Each pair is evaluated once with i < j. Its stored displacement is
// the motion of i relative to j. A wall index follows wall_forces order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Contact {
    Pair(usize, usize),
    Wall(usize, usize),
    Cylinder(usize, usize),
    Sphere(usize, usize),
    Mesh(usize, usize),
}

struct ContactGeometry {
    normal: Vec3,
    overlap: f64,
    relative: Vec3,
    arm: Vec3,
    // Rotating boundary speed at the projected point contributes to slip
    // only. Including it in normal damping would amplify roundoff.
    surface_rotation: Vec3,
}

#[derive(Clone, Debug)]
pub struct Dem {
    radius: f64,
    mass: f64,
    stiffness: f64,
    damping: f64,
    gravity: Vec3,
    min: Vec3,
    max: Vec3,
    time: f64,
    materials: Option<([Material; 2], f64)>,
    effective: Option<[material::Effective; 2]>,
    friction: Option<Friction>,
    rolling: [f64; 2],
    mesh_rolling: Option<f64>,
    attraction: [f64; 2],
    multi_step: bool,
    history: BTreeMap<Contact, Vec3>,
    fixed: Vec<bool>,
    integrator: Integrator,
    // Chung is the only scheme that needs the previous step's accelerations.
    previous: Vec<Acceleration>,
    trial_accelerations: Vec<Acceleration>,
    spins: Vec<Vec3>,
    // Accumulate contact moments, then replace them with trial angular velocities.
    trial_spins: Vec<Vec3>,
    particles: Vec<Particle>,
    wall_forces: [Vec3; 6],
    planes: Vec<Plane>,
    plane_forces: Vec<Vec3>,
    cylinders: Vec<Cylinder>,
    cylinder_forces: Vec<Vec3>,
    cones: Vec<Cone>,
    cone_forces: Vec<Vec3>,
    spheres: Vec<Sphere>,
    sphere_forces: Vec<Vec3>,
    sphere_torques: Vec<Vec3>,
    trial_spheres: Vec<Sphere>,
    meshes: Vec<Mesh>,
    mesh_normals: Vec<std::sync::Arc<[Vec3]>>,
    mesh_forces: Vec<Vec3>,
    mesh_torques: Vec<Vec3>,
    trial_boundary_forces: Vec<Vec3>,
    grid: NeighborGrid,
    // Touching grain pairs of the last step.
    pair_contacts: usize,
    positions: Vec<Vec3>,
    forces: Vec<Vec3>,
    next: Vec<Particle>,
    // Boundary conditions after the six walls, in the order of their IDs.
    boundaries: Vec<BoundaryEntry>,
    box_fixed: bool,
    box_motion: PositionFunction,
    box_rest: [Vec3; 2],
    box_velocity: Vec3,
    compiled_quirks: bool,
    // Contact information of the last accepted step and its trial copies.
    recording: bool,
    records: Vec<record::ContactRecord>,
    trial_records: Vec<record::ContactRecord>,
    contact_keys: Vec<Contact>,
    trial_keys: Vec<Contact>,
    accelerations: Vec<Vec3>,
    trial_linear: Vec<Vec3>,
    durations: BTreeMap<Contact, f64>,
    // Coefficients of the pair, wall and mesh surfaces when set apart, the
    // mesh material and the mesh adhesion ratio.
    surfaces: Option<[SurfaceCoefficients; 3]>,
    mesh_material: Option<Material>,
    mesh_adhesion: Option<f64>,
    // EnableMeshCollision: false skips every mesh contact.
    mesh_collision: bool,
    // Verbosity, output mode and output flags.
    output: output::OutputSettings,
    // SetFixedStepSize (s), stored as f32.
    fixed_step: f32,
    // SetMaxSafeVelocity (m/s), infinite without a limit.
    max_safe_velocity: f64,
    // GetRTF, not part of a checkpoint.
    rtf: f32,
}

impl Dem {
    /// Radius (m) and mass (kg) are per particle. Both particle and wall
    /// contacts use the supplied stiffness (N/m) and damping rate (1/s).
    /// Box corners are in metres and each side must span at least one diameter.
    pub fn new(
        radius: f64,
        mass: f64,
        stiffness: f64,
        damping: f64,
        gravity: Vec3,
        min: Vec3,
        max: Vec3,
    ) -> Option<Self> {
        let span = max - min;
        let diameter = 2. * radius;
        if ![diameter, mass, stiffness]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.)
            || !damping.is_finite()
            || damping < 0.
            || !gravity.is_finite()
            || !span.is_finite()
            || span.x < diameter
            || span.y < diameter
            || span.z < diameter
        {
            return None;
        }
        Some(Self {
            radius,
            mass,
            stiffness,
            damping,
            gravity,
            min,
            max,
            time: 0.,
            materials: None,
            effective: None,
            friction: None,
            rolling: [0.; 2],
            mesh_rolling: None,
            attraction: [0.; 2],
            multi_step: false,
            history: BTreeMap::new(),
            fixed: Vec::new(),
            integrator: Integrator::default(),
            previous: Vec::new(),
            trial_accelerations: Vec::new(),
            spins: Vec::new(),
            trial_spins: Vec::new(),
            particles: Vec::new(),
            wall_forces: [Vec3::ZERO; 6],
            planes: Vec::new(),
            plane_forces: Vec::new(),
            cylinders: Vec::new(),
            cylinder_forces: Vec::new(),
            cones: Vec::new(),
            cone_forces: Vec::new(),
            spheres: Vec::new(),
            sphere_forces: Vec::new(),
            sphere_torques: Vec::new(),
            trial_spheres: Vec::new(),
            meshes: Vec::new(),
            mesh_normals: Vec::new(),
            mesh_forces: Vec::new(),
            mesh_torques: Vec::new(),
            trial_boundary_forces: Vec::new(),
            grid: NeighborGrid::default(),
            pair_contacts: 0,
            positions: Vec::new(),
            forces: Vec::new(),
            next: Vec::new(),
            boundaries: Vec::new(),
            box_fixed: true,
            box_motion: PositionFunction::Zero,
            box_rest: [min, max],
            box_velocity: Vec3::ZERO,
            compiled_quirks: false,
            recording: false,
            records: Vec::new(),
            trial_records: Vec::new(),
            contact_keys: Vec::new(),
            trial_keys: Vec::new(),
            accelerations: Vec::new(),
            trial_linear: Vec::new(),
            durations: BTreeMap::new(),
            surfaces: None,
            mesh_material: None,
            mesh_adhesion: None,
            mesh_collision: true,
            output: output::OutputSettings::default(),
            fixed_step: 1e-4,
            max_safe_velocity: f64::INFINITY,
            rtf: 0.,
        })
    }

    /// Returns the stable particle index. Initial overlap with a wall or
    /// another particle generates a contact response on the first step.
    pub fn add_particle(&mut self, position: Vec3, velocity: Vec3) -> Option<usize> {
        if !position.is_finite() || !velocity.is_finite() {
            return None;
        }
        let id = self.particles.len();
        self.particles.push(Particle { position, velocity });
        self.spins.push(Vec3::ZERO);
        self.fixed.push(false);
        // A new grain has no acceleration until the next step.
        if !self.accelerations.is_empty() {
            self.accelerations.push(Vec3::ZERO);
        }
        if self.integrator == Integrator::Chung {
            self.previous.push(Acceleration::default());
        }
        Some(id)
    }

    /// Hold a sphere at its current position. Its velocity and spin remain
    /// prescribed inputs to particle and wall contacts. Two fixed particles
    /// ignore each other. Releasing a sphere resumes motion from that state.
    pub fn set_fixed(&mut self, id: usize, fixed: bool) -> bool {
        let Some(current) = self.fixed.get_mut(id) else {
            return false;
        };
        if *current != fixed {
            *current = fixed;
            if let Some(previous) = self.previous.get_mut(id) {
                *previous = Acceleration::default();
            }
            if fixed {
                self.history.retain(|&key, _| match key {
                    Contact::Pair(a, b) => !(self.fixed[a] && self.fixed[b]),
                    Contact::Wall(..)
                    | Contact::Cylinder(..)
                    | Contact::Sphere(..)
                    | Contact::Mesh(..) => true,
                });
            }
        }
        true
    }

    /// The most fixed grains whose centres lie in one cube of the grid of
    /// edge `edge` (m) that starts at `origin`.
    pub(crate) fn densest_fixed_cell(&self, origin: Vec3, edge: f64) -> usize {
        let mut cells = std::collections::HashMap::new();
        let mut densest = 0;
        for (p, _) in self.particles.iter().zip(&self.fixed).filter(|(_, &f)| f) {
            let d = (p.position - origin) / edge;
            // Saturating casts: a far grain only shares a cell with grains
            // that are as far.
            let key = [d.x, d.y, d.z].map(|v| v.floor() as i64);
            let count: &mut usize = cells.entry(key).or_default();
            *count += 1;
            densest = densest.max(*count);
        }
        densest
    }

    pub fn is_fixed(&self, id: usize) -> Option<bool> {
        self.fixed.get(id).copied()
    }

    /// Enable single-step friction for a coefficient-based model.
    /// Material-based models derive their shear law from the materials. A zero coefficient restores free sliding.
    pub fn set_friction(&mut self, friction: Friction) -> bool {
        if self.materials.is_some()
            || [friction.coefficient, friction.stiffness, friction.damping]
                .iter()
                .any(|&x| x < 0. || !x.is_finite())
        {
            return false;
        }
        self.history.clear();
        self.multi_step = false;
        self.friction = Some(friction);
        if let Some(surfaces) = &mut self.surfaces {
            for s in surfaces {
                s.friction = friction.coefficient;
                s.tangential_stiffness = friction.stiffness;
                s.tangential_damping = friction.damping;
            }
        }
        true
    }

    /// Accumulate tangential displacement while particles stay in contact.
    /// Requires positive tangential stiffness. Successfully setting either
    /// friction law clears previous shear history.
    pub fn set_multi_step_friction(&mut self, friction: Friction) -> bool {
        if friction.stiffness <= 0. || !self.set_friction(friction) {
            return false;
        }
        self.multi_step = true;
        true
    }

    /// Set dimensionless Schwartz rolling resistance for sphere pairs and
    /// walls. Both default to zero. As in the C++ kernels, resistance acts
    /// only outside the frictionless mode ([Dem::friction_mode]); a friction
    /// coefficient with zero tangential stiffness and damping gives rolling
    /// resistance without a sliding force. Changing these values preserves
    /// any tangential spring displacement.
    pub fn set_rolling_resistance(&mut self, pair: f64, wall: f64) -> bool {
        if !pair.is_finite() || !wall.is_finite() || pair < 0. || wall < 0. {
            return false;
        }
        self.rolling = [pair, wall];
        true
    }

    /// Override the dimensionless Schwartz coefficient for triangle meshes
    /// (Chrono's SetRollingCoeff_SPH2MESH). None follows wall resistance.
    /// Updating resistance leaves existing shear displacements intact.
    pub fn set_mesh_rolling_resistance(&mut self, coefficient: Option<f64>) -> bool {
        if coefficient.is_some_and(|v| !v.is_finite() || v < 0.) {
            return false;
        }
        self.mesh_rolling = coefficient;
        true
    }

    /// Set dimensionless sphere cohesion and boundary adhesion ratios.
    /// Each overlapping contact attracts with the full particle weight
    /// (mass times gravity magnitude) multiplied by its ratio. Both default
    /// to zero. Mesh contacts use the net load for sliding and rolling.
    /// Other contacts use the load before attraction.
    ///
    /// Pair cohesion follows ChDemSMC.cuh. Plane adhesion extends Chrono's
    /// exposed SetAdhesionRatio_SPH2WALL option, which the upstream plane
    /// kernels currently leave unused.
    pub fn set_attraction(&mut self, cohesion_ratio: f64, adhesion_ratio: f64) -> bool {
        let ratios = [cohesion_ratio, adhesion_ratio];
        if !ratios.iter().all(|&r| r.is_finite() && r >= 0.) {
            return false;
        }
        self.attraction = ratios;
        true
    }

    // Pair cohesion and boundary adhesion of one overlap (N).
    fn attraction_forces(&self) -> [f64; 2] {
        if self.attraction == [0.; 2] {
            return [0.; 2];
        }
        let weight = self.mass * self.gravity.norm();
        self.attraction
            .map(|ratio| if ratio == 0. { 0. } else { ratio * weight })
    }

    /// Set a particle's world-space angular velocity (rad/s).
    pub fn set_angular_velocity(&mut self, id: usize, spin: Vec3) -> bool {
        let Some(value) = self.spins.get_mut(id) else {
            return false;
        };
        if !spin.is_finite() {
            return false;
        }
        *value = spin;
        true
    }

    /// World-space angular velocity (rad/s), initially zero.
    pub fn angular_velocity(&self, id: usize) -> Option<Vec3> {
        self.spins.get(id).copied()
    }

    /// Total grain kinetic energy in user units (joules for SI inputs).
    /// As in ChSystemDem_impl::ComputeTotalKE, include all prescribed
    /// grain velocities but exclude moving boundaries and their inertia.
    /// The rotational inertia is 2/5 m r² for each solid sphere.
    pub fn particles_kinetic_energy(&self) -> Option<f64> {
        let v2: f64 = self
            .particles
            .iter()
            .map(|p| p.velocity.norm_squared())
            .sum();
        let w2: f64 = self.spins.iter().map(|w| w.norm_squared()).sum();
        let ke = 0.5 * self.mass * v2 + 0.2 * self.mass * self.radius * self.radius * w2;
        ke.is_finite().then_some(ke)
    }

    pub fn particle(&self, id: usize) -> Option<&Particle> {
        self.particles.get(id)
    }

    pub fn particles(&self) -> &[Particle] {
        &self.particles
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// `SetSimTime`: the clock (s), finite and not negative. Returns false
    /// with the clock unchanged otherwise. A clock of zero marks a system
    /// that has not stepped, which the checkpoint relies on: once the clock
    /// has moved it cannot return to exactly zero, where the C++ accepts
    /// it. Any positive time is accepted.
    pub fn set_time(&mut self, time: f64) -> bool {
        if !time.is_finite() || time < 0. || (time == 0. && self.time != 0.) {
            return false;
        }
        self.time = time;
        true
    }

    /// `SetGravitationalAcceleration`: gravity (m/s²) for the next steps,
    /// including the weight that scales cohesion and adhesion. Returns false
    /// for a vector that is not finite, with gravity unchanged.
    pub fn set_gravity(&mut self, gravity: Vec3) -> bool {
        if !gravity.is_finite() {
            return false;
        }
        self.gravity = gravity;
        true
    }

    /// Gravity (m/s²).
    pub fn gravity(&self) -> Vec3 {
        self.gravity
    }

    /// `GetParticleRadius`: the radius of every grain (m), as
    /// `SetParticleRadius` gives it to the constructor.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The mass of every grain (kg): `SetParticleDensity` times the volume.
    pub fn mass(&self) -> f64 {
        self.mass
    }

    /// `SetParticlePosition` for one grain (m). Returns false for an
    /// unknown grain or a position that is not finite, with the state
    /// unchanged. Contact history is kept.
    pub fn set_particle_position(&mut self, id: usize, position: Vec3) -> bool {
        match self.particles.get_mut(id) {
            Some(p) if position.is_finite() => {
                p.position = position;
                true
            }
            _ => false,
        }
    }

    /// `SetParticleVelocity` for one grain (m/s), with the same rules as
    /// [Dem::set_particle_position].
    pub fn set_particle_velocity(&mut self, id: usize, velocity: Vec3) -> bool {
        match self.particles.get_mut(id) {
            Some(p) if velocity.is_finite() => {
                p.velocity = velocity;
                true
            }
            _ => false,
        }
    }

    fn boundary_count(&self) -> usize {
        self.planes.len()
            + self.cylinders.len()
            + self.cones.len()
            + self.spheres.len()
            + self.meshes.len()
    }

    /// Forces on the lower and upper X, Y and Z walls, in that order, from
    /// the last successful step. World-space vectors in newtons.
    pub fn wall_forces(&self) -> &[Vec3; 6] {
        &self.wall_forces
    }

    /// Advance free boundary spheres using their pending reactions. Evaluate
    /// contacts against the initial grain positions and integrate grains
    /// using the selected [Integrator]. Failed steps preserve particle states,
    /// contact and acceleration history, boundary positions, time and reactions.
    /// Boundaries with a position function take their place for the step
    /// first (`ChSystemDem_impl::updateBCPositions`).
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::InvalidStep);
        }
        let saved = self.prescribe(dt)?;
        match self.advance(dt) {
            Ok(()) => {
                self.keep_prescribed(&saved);
                Ok(())
            }
            Err(e) => {
                self.restore_prescribed(saved);
                Err(e)
            }
        }
    }

    fn advance(&mut self, dt: f64) -> Result<(), Error> {
        let time = self.time + dt;
        let radius = self.radius;
        let diameter = 2. * radius;
        // The neighbor grid has cells of one diameter.
        if self.densest_fixed_cell(Vec3::ZERO, diameter) > MAX_FIXED_PER_CELL {
            return Err(Error::Crowded);
        }
        self.check_safe_velocity()?;
        let attraction = self.attraction_forces();
        let mask = |kind: fn(usize) -> BoundaryKind, n: usize, f: &dyn Fn(BoundaryKind) -> bool| {
            (0..n).map(|k| f(kind(k))).collect::<Vec<_>>()
        };
        let counts = [
            self.planes.len(),
            self.cylinders.len(),
            self.cones.len(),
            self.spheres.len(),
        ];
        let kinds: [fn(usize) -> BoundaryKind; 4] = [
            BoundaryKind::Plane,
            BoundaryKind::Cylinder,
            BoundaryKind::Cone,
            BoundaryKind::Sphere,
        ];
        let active: [Vec<bool>; 4] =
            std::array::from_fn(|k| mask(kinds[k], counts[k], &|b| self.boundary_active(b)));
        let tracked: [Vec<bool>; 4] =
            std::array::from_fn(|k| mask(kinds[k], counts[k], &|b| self.boundary_tracked(b)));
        let rotations: Vec<_> = (0..self.planes.len())
            .map(|k| self.plane_rotation(k))
            .collect();
        let ids = |kind: fn(usize) -> BoundaryKind, n: usize| -> Vec<usize> {
            (0..n)
                .map(|k| self.boundary_id(kind(k)).unwrap_or(usize::MAX))
                .collect()
        };
        let boundary_ids = [
            ids(BoundaryKind::Plane, self.planes.len()),
            ids(BoundaryKind::Cylinder, self.cylinders.len()),
            ids(BoundaryKind::Sphere, self.spheres.len()),
        ];
        let materials = self.materials.is_some();
        // History slots shared by grains and boundaries (findContactPairInfo).
        let frictional = self.friction_mode() != json::FrictionMode::Frictionless;
        let cone_law = {
            let wall = self.surface_coefficients(Surface::Wall);
            [wall.normal_stiffness, wall.normal_damping]
        };
        let boundary_slots = frictional && (materials || self.multi_step);
        self.trial_spheres.clear();
        for (i, sphere) in self.spheres.iter().enumerate() {
            // An inactive sphere stays where it is (setBCOffset).
            if !self.boundary_active(BoundaryKind::Sphere(i)) {
                self.trial_spheres.push(*sphere);
                continue;
            }
            self.trial_spheres.push(sphere.advance(
                dt,
                self.gravity,
                self.sphere_forces[i],
                self.sphere_torques[i],
            )?);
        }
        self.positions.clear();
        self.positions
            .extend(self.particles.iter().map(|p| p.position));
        let pairs = self
            .grid
            .pairs(&self.positions, diameter)
            .ok_or(Error::NonFinite)?;
        self.forces.clear();
        self.forces.resize(self.particles.len(), Vec3::ZERO);

        self.trial_spins.clear();
        self.trial_spins.resize(self.particles.len(), Vec3::ZERO);
        let inertia = 0.4 * self.mass * radius * radius;
        // Rebuild from active contacts only. Separation drops an entry and
        // a rejected step leaves the previous history intact.
        let mut next_history = BTreeMap::new();
        let mut next_durations = BTreeMap::new();
        self.trial_records.clear();
        self.trial_keys.clear();
        self.trial_linear.clear();
        let recording = self.recording;
        let mut partners = vec![0usize; self.particles.len()];
        let mut solver = ContactSolver {
            radius,
            mass: self.mass,
            stiffness: self.stiffness,
            damping: self.damping,
            friction: self.friction,
            multi_step: self.multi_step,
            rolling: self.rolling,
            mesh_rolling: self.mesh_rolling.unwrap_or(self.rolling[1]),
            frictional,
            attraction,
            mesh_attraction: self
                .mesh_adhesion
                .map(|ratio| ratio * self.mass * self.gravity.norm()),
            mesh_effective: self
                .mesh_material
                .zip(self.materials)
                .and_then(|(mesh, ([sphere, _], _))| sphere.combine(mesh, true)),
            surfaces: self.surfaces,
            materials: self
                .effective
                .zip(self.materials)
                .map(|(laws, (_, mu))| (laws, mu)),
            dt,
            spins: &self.spins,
            cylinders: &self.cylinders,
            spheres: &self.trial_spheres,
            meshes: &self.meshes,
            history: &self.history,
            next_history: &mut next_history,
            durations: &self.durations,
            next_durations: &mut next_durations,
        };
        let mut pair_contacts = 0;
        for &(i, j) in pairs {
            if self.fixed[i] && self.fixed[j] {
                continue;
            }
            let a = self.particles[i];
            let b = self.particles[j];
            let delta = a.position - b.position;
            let distance = delta.norm();
            if distance >= diameter {
                continue;
            }
            pair_contacts += 1;
            for k in [i, j] {
                partners[k] += 1;
                if partners[k] > MAX_PARTNERS {
                    return Err(Error::TooManyPartners);
                }
            }
            // The grid always returns i < j. Break exact coincidence
            // deterministically with equal and opposite forces along X.
            let normal = if distance == 0. {
                -Vec3::X
            } else {
                delta / distance
            };
            // Opposite arms and opposite forces give the same torque on
            // both spheres. Use their common contact point at the midpoint.
            let pair = solver.contact(
                Contact::Pair(i, j),
                ContactGeometry {
                    normal,
                    overlap: diameter - distance,
                    relative: a.velocity - b.velocity,
                    arm: -normal * (0.5 * distance),
                    surface_rotation: Vec3::ZERO,
                },
            )?;
            self.trial_keys.push(Contact::Pair(i, j));
            if recording {
                self.trial_records.push(record::ContactRecord {
                    particle: i,
                    partner: j,
                    boundary: false,
                    normal_force: pair.normal,
                    tangential_force: pair.tangent,
                    tangential_displacement: solver
                        .next_history
                        .get(&Contact::Pair(i, j))
                        .copied()
                        .unwrap_or(Vec3::ZERO),
                    rolling_torque: pair.rolling_torque,
                    rolling_velocity: pair.rolling_velocity,
                    collision_time: pair.collision_time,
                });
            }
            // Rolling resistance is a couple with opposite signs, while
            // shear produces equal moments about the two particle centers.
            self.trial_spins[i] += pair.shear_torque + pair.rolling_torque;
            self.trial_spins[j] += pair.shear_torque - pair.rolling_torque;
            self.forces[i] += pair.force;
            self.forces[j] -= pair.force;
        }
        self.next.clear();
        self.trial_accelerations.clear();
        let mut reactions = [Vec3::ZERO; 6];
        self.trial_boundary_forces.clear();
        self.trial_boundary_forces.resize(
            self.boundary_count() + self.spheres.len() + self.meshes.len(),
            Vec3::ZERO,
        );
        let (planes, curved) = self.trial_boundary_forces.split_at_mut(self.planes.len());
        let (cylinders, rest) = curved.split_at_mut(self.cylinders.len());
        let (cones, loads) = rest.split_at_mut(self.cones.len());
        let (sphere_forces, loads) = loads.split_at_mut(self.spheres.len());
        let (sphere_torques, loads) = loads.split_at_mut(self.spheres.len());
        let (mesh_forces, mesh_torques) = loads.split_at_mut(self.meshes.len());
        for (i, (p, &pair_force)) in self.particles.iter().zip(&self.forces).enumerate() {
            let lower = p.position - self.min;
            let upper = self.max - p.position;
            let faces = [
                (Vec3::X, lower.x),
                (-Vec3::X, upper.x),
                (Vec3::Y, lower.y),
                (-Vec3::Y, upper.y),
                (Vec3::Z, lower.z),
                (-Vec3::Z, upper.z),
            ];
            let mut force = pair_force;
            let mut slots = partners[i];
            let mut claim = |shares: bool| {
                slots += usize::from(shares && boundary_slots);
                if slots > MAX_PARTNERS {
                    Err(Error::TooManyPartners)
                } else {
                    Ok(())
                }
            };
            let mut apply = |key, geometry, reaction: &mut Vec3| -> Result<(), Error> {
                claim(true)?;
                let wall = solver.contact(key, geometry)?;
                self.trial_spins[i] += wall.shear_torque + wall.rolling_torque;
                force += wall.force;
                *reaction -= wall.force;
                self.trial_keys.push(key);
                if recording && materials {
                    let partner = match key {
                        Contact::Wall(_, side) if side < 6 => side,
                        Contact::Wall(_, k) => boundary_ids[0][k - 6],
                        Contact::Cylinder(_, k) => boundary_ids[1][k],
                        _ => unreachable!("apply serves walls, planes and cylinders"),
                    };
                    self.trial_records.push(record::ContactRecord {
                        particle: i,
                        partner,
                        boundary: true,
                        normal_force: wall.normal,
                        tangential_force: wall.tangent,
                        tangential_displacement: solver
                            .next_history
                            .get(&key)
                            .copied()
                            .unwrap_or(Vec3::ZERO),
                        rolling_torque: wall.rolling_torque,
                        rolling_velocity: wall.rolling_velocity,
                        collision_time: wall.collision_time,
                    });
                }
                Ok(())
            };
            for (side, (normal, distance)) in faces.into_iter().enumerate() {
                if distance < radius {
                    apply(
                        Contact::Wall(i, side),
                        ContactGeometry {
                            normal,
                            overlap: radius - distance,
                            relative: p.velocity - self.box_velocity,
                            arm: -normal * distance,
                            surface_rotation: Vec3::ZERO,
                        },
                        &mut reactions[side],
                    )?;
                }
            }
            // Planes follow the six box faces. Cylinders have a distinct key
            // so adding a plane after a step cannot reassign a shear spring.
            for (id, plane) in self.planes.iter().enumerate() {
                if !active[0][id] {
                    continue;
                }
                let offset = p.position - plane.position;
                let gap = offset.dot(plane.normal);
                if !gap.is_finite() {
                    return Err(Error::NonFinite);
                }
                if gap < radius {
                    // SetBCPlaneRotation: omega x (contact point - centre).
                    let surface_rotation = match rotations[id] {
                        Some((center, omega)) => {
                            omega.cross(p.position - plane.normal * radius - center)
                        }
                        None => plane.normal.cross(offset) * plane.spin,
                    };
                    let mut sink = Vec3::ZERO;
                    apply(
                        Contact::Wall(i, faces.len() + id),
                        ContactGeometry {
                            normal: plane.normal,
                            overlap: radius - gap,
                            relative: p.velocity - plane.velocity,
                            arm: -plane.normal * gap,
                            surface_rotation,
                        },
                        if tracked[0][id] {
                            &mut planes[id]
                        } else {
                            &mut sink
                        },
                    )?;
                }
            }
            for (id, cylinder) in self.cylinders.iter().enumerate() {
                if !active[1][id] {
                    continue;
                }
                if let Some(geometry) = cylinder.contact(*p, radius)? {
                    let mut sink = Vec3::ZERO;
                    let reaction = if tracked[1][id] {
                        &mut cylinders[id]
                    } else {
                        &mut sink
                    };
                    apply(Contact::Cylinder(i, id), geometry, reaction)?;
                }
            }
            for (id, (cone, reaction)) in self.cones.iter().zip(cones.iter_mut()).enumerate() {
                if !active[2][id] {
                    continue;
                }
                let load = cone.force(
                    *p,
                    radius,
                    self.mass,
                    self.effective.map(|laws| laws[1]),
                    cone_law,
                    attraction[1],
                )?;
                force += load;
                if tracked[2][id] {
                    *reaction -= load;
                }
            }
            for (id, sphere) in self.trial_spheres.iter().enumerate() {
                if !active[3][id] {
                    continue;
                }
                if let Some((geometry, arm)) = sphere.contact(*p, radius)? {
                    claim(materials)?;
                    let hit = solver.contact(Contact::Sphere(i, id), geometry)?;
                    force += hit.force;
                    self.trial_spins[i] += hit.shear_torque + hit.rolling_torque;
                    self.trial_keys.push(Contact::Sphere(i, id));
                    if recording && materials {
                        self.trial_records.push(record::ContactRecord {
                            particle: i,
                            partner: boundary_ids[2][id],
                            boundary: true,
                            normal_force: hit.normal,
                            tangential_force: hit.tangent,
                            tangential_displacement: solver
                                .next_history
                                .get(&Contact::Sphere(i, id))
                                .copied()
                                .unwrap_or(Vec3::ZERO),
                            rolling_torque: hit.rolling_torque,
                            rolling_velocity: hit.rolling_velocity,
                            collision_time: hit.collision_time,
                        });
                    }
                    if tracked[3][id] {
                        sphere_forces[id] -= hit.force;
                        sphere_torques[id] -= arm.cross(hit.tangent) + hit.rolling_torque;
                    }
                }
            }
            let meshes = if self.mesh_collision {
                &self.meshes[..]
            } else {
                &[]
            };
            for (id, mesh) in meshes.iter().enumerate() {
                // One history slot per mesh, whatever the faces touched.
                let mut touched = false;
                mesh.contacts(
                    &self.mesh_normals[id],
                    *p,
                    radius,
                    |_, geometry, witness| {
                        if !touched {
                            touched = true;
                            claim(true)?;
                        }
                        let hit = solver.contact(Contact::Mesh(i, id), geometry)?;
                        force += hit.force;
                        self.trial_spins[i] += hit.shear_torque + hit.rolling_torque;
                        mesh_forces[id] -= hit.force;
                        mesh_torques[id] -= witness.cross(hit.force);
                        Ok(())
                    },
                )?;
            }
            let torque = self.trial_spins[i];
            if !force.is_finite() || !torque.is_finite() {
                return Err(Error::NonFinite);
            }
            self.trial_linear.push(self.gravity + force / self.mass);
            if self.fixed[i] {
                self.trial_spins[i] = self.spins[i];
                self.next.push(*p);
                if self.integrator == Integrator::Chung {
                    self.trial_accelerations.push(Acceleration::default());
                }
                continue;
            }
            let angular = if torque == Vec3::ZERO {
                Vec3::ZERO
            } else if inertia.is_finite() && inertia > 0. {
                torque / inertia
            } else {
                return Err(Error::NonFinite);
            };
            let acceleration = Acceleration {
                linear: self.gravity + force / self.mass,
                angular,
            };
            let previous = if self.integrator == Integrator::Chung {
                self.trial_accelerations.push(acceleration);
                self.previous[i]
            } else {
                Acceleration::default()
            };
            let (particle, spin) =
                self.integrator
                    .advance(*p, self.spins[i], acceleration, previous, dt)?;
            self.trial_spins[i] = spin;
            self.next.push(particle);
        }
        if reactions
            .iter()
            .chain(planes.iter())
            .chain(cylinders.iter())
            .chain(cones.iter())
            .chain(sphere_forces.iter())
            .chain(sphere_torques.iter())
            .chain(mesh_forces.iter())
            .chain(mesh_torques.iter())
            .any(|r| !r.is_finite())
            || self
                .planes
                .iter()
                .any(|p| !(p.position + dt * p.velocity).is_finite())
            || self
                .cylinders
                .iter()
                .any(|c| !(c.center + dt * c.velocity).is_finite())
            || self.cones.iter().any(|c| !c.translated(dt).valid())
        {
            return Err(Error::NonFinite);
        }
        std::mem::swap(&mut self.spins, &mut self.trial_spins);
        std::mem::swap(&mut self.previous, &mut self.trial_accelerations);
        self.history = next_history;
        self.durations = next_durations;
        std::mem::swap(&mut self.records, &mut self.trial_records);
        std::mem::swap(&mut self.contact_keys, &mut self.trial_keys);
        std::mem::swap(&mut self.accelerations, &mut self.trial_linear);
        self.pair_contacts = pair_contacts;
        self.time = time;
        self.wall_forces = reactions;
        translate(&mut self.planes, &mut self.cylinders, &mut self.cones, dt);
        self.plane_forces.copy_from_slice(planes);
        self.cylinder_forces.copy_from_slice(cylinders);
        self.cone_forces.copy_from_slice(cones);
        self.sphere_forces.copy_from_slice(sphere_forces);
        self.sphere_torques.copy_from_slice(sphere_torques);
        self.mesh_forces.copy_from_slice(mesh_forces);
        self.mesh_torques.copy_from_slice(mesh_torques);
        std::mem::swap(&mut self.spheres, &mut self.trial_spheres);
        std::mem::swap(&mut self.particles, &mut self.next);
        Ok(())
    }
}

// Move the prescribed boundaries through one step.
fn translate(planes: &mut [Plane], cylinders: &mut [Cylinder], cones: &mut [Cone], dt: f64) {
    for plane in planes {
        plane.position += dt * plane.velocity;
    }
    for cylinder in cylinders {
        cylinder.center += dt * cylinder.velocity;
    }
    for cone in cones {
        *cone = cone.translated(dt);
    }
}

mod checkpoint;

#[cfg(test)]
mod tests {
    use super::*;

    const CORNER: Vec3 = Vec3::new(5., 5., 5.);

    fn setup(gravity: Vec3) -> Dem {
        Dem::new(1., 2., 100., 4., gravity, -CORNER, CORNER).unwrap()
    }

    #[test]
    fn gravity_uses_updated_velocity() {
        let mut d = setup(-10. * Vec3::Z);
        d.add_particle(Vec3::ZERO, Vec3::X).unwrap();
        d.step(0.1).unwrap();
        let p = d.particle(0).unwrap();
        assert_eq!(p.velocity, Vec3::X - Vec3::Z);
        assert_eq!(p.position, Vec3::new(0.1, 0., -0.1));
        assert_eq!(d.time(), 0.1);
    }

    #[test]
    fn hertz_pair_uses_reduced_mass_and_preserves_momentum() {
        let mut d = setup(Vec3::ZERO);
        d.add_particle(Vec3::ZERO, Vec3::X + Vec3::Y).unwrap();
        d.add_particle(1.75 * Vec3::X, -Vec3::X).unwrap();
        d.step(0.01).unwrap();
        // delta=1/4, effective mass=1, approach speed=2: |F|=(25+8)/2.
        let a = d.particle(0).unwrap();
        assert!((a.velocity.x - (1. - 0.01 * 16.5 / 2.)).abs() < 1e-12);
        assert_eq!(a.velocity.y, 1.);
        for _ in 0..10 {
            d.step(0.01).unwrap();
            assert!(
                (d.particles()[0].velocity + d.particles()[1].velocity - Vec3::Y).norm() < 1e-12
            );
        }
    }

    #[test]
    fn opposing_walls_use_full_particle_mass_and_record_reactions() {
        let mut d = setup(Vec3::ZERO);
        let p = Vec3::new(-4.25, 4.25, -4.25);
        let v = Vec3::new(-1., 1., -1.);
        d.add_particle(p, v).unwrap();
        d.add_particle(-p, -v).unwrap();
        d.step(0.01).unwrap();
        for (i, n) in [-Vec3::X, Vec3::X, -Vec3::Y, Vec3::Y, -Vec3::Z, Vec3::Z]
            .into_iter()
            .enumerate()
        {
            assert_eq!(d.wall_forces()[i], 16.5 * n);
        }
        assert!((d.particles()[0].velocity - v * (1. - 0.01 * 16.5 / 2.)).norm() < 1e-12);
    }

    #[test]
    fn separating_contact_retains_signed_damping() {
        let mut d = setup(Vec3::ZERO);
        d.add_particle(Vec3::X * 4.25, -4. * Vec3::X).unwrap();
        d.step(0.001).unwrap();
        // The coefficient law gives (25 - 4 * 2 * 4)/2 = -3.5 N.
        assert_eq!(d.wall_forces()[1], -3.5 * Vec3::X);
        assert!(d.particles()[0].velocity.x > -4.);
    }

    #[test]
    fn attraction_scales_with_full_weight_only_during_overlap() {
        let g = Vec3::new(0., 3., -4.);
        let mut d = setup(g);
        assert!(d.set_attraction(2., 3.));
        for x in [-4.25, -0.875, 0.875, 4.25] {
            d.add_particle(Vec3::X * x, Vec3::ZERO).unwrap();
        }
        d.step(0.01).unwrap();
        // With overlap 0.25 the Hertz load is 12.5 N. Each particle
        // weighs 10 N, so the net loads are -7.5 N and -17.5 N.
        for (p, fx) in d.particles().iter().zip([-17.5, 7.5, -7.5, 17.5]) {
            assert!((p.velocity - (g + Vec3::X * (fx / 2.)) * 0.01).norm() < 1e-12);
        }
        assert_eq!(d.wall_forces()[0], 17.5 * Vec3::X);
        assert_eq!(d.wall_forces()[1], -17.5 * Vec3::X);

        // Exact touch, a gap and zero gravity all give zero attraction.
        for (gravity, x, other) in [(g, 4., 2.), (g, 3.9, 1.8), (Vec3::ZERO, 4.25, 2.5)] {
            let mut plain = setup(gravity);
            plain.add_particle(x * Vec3::X, Vec3::ZERO).unwrap();
            plain.add_particle(other * Vec3::X, Vec3::ZERO).unwrap();
            let mut attracted = plain.clone();
            assert!(attracted.set_attraction(2., 3.));
            plain.step(0.01).unwrap();
            attracted.step(0.01).unwrap();
            assert_eq!(plain.particles(), attracted.particles());
            assert_eq!(plain.wall_forces(), attracted.wall_forces());
        }
    }

    #[test]
    fn wall_adhesion_preserves_signed_damping_and_friction_limits() {
        for multi in [false, true] {
            let mut d = setup(-5. * Vec3::Z);
            d.add_particle(4.25 * Vec3::X, Vec3::new(-4., 10., 0.))
                .unwrap();
            let friction = Friction {
                coefficient: 0.5,
                stiffness: 500.,
                damping: 2.,
            };
            assert!(if multi {
                d.set_multi_step_friction(friction)
            } else {
                d.set_friction(friction)
            });
            assert!(d.set_angular_velocity(0, Vec3::Z));
            assert!(d.set_rolling_resistance(0., 0.1));
            let mut plain = d.clone();
            assert!(d.set_attraction(0., 2.));
            d.step(0.001).unwrap();
            plain.step(0.001).unwrap();
            // Damping already makes the wall load -3.5 N. Adhesion
            // subtracts 20 N and the shear cap remains 0.5 * 3.5 N.
            assert!((d.wall_forces()[1] - Vec3::new(-23.5, 1.75, 0.)).norm() < 1e-12);
            assert_eq!(d.spins, plain.spins);
            assert_eq!(d.history, plain.history);
        }
    }

    #[test]
    fn coincident_particles_separate_without_nan() {
        let mut d = setup(Vec3::ZERO);
        for _ in 0..2 {
            d.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
        }
        d.step(0.001).unwrap();
        assert!(d.particles()[0].position.x < 0.);
        assert_eq!(d.particles()[0].position, -d.particles()[1].position);
    }

    #[test]
    fn invalid_setup_and_overflow_preserve_published_state() {
        assert!(Dem::new(1., 1., 1., 0., Vec3::ZERO, Vec3::ZERO, Vec3::X).is_none());
        let mut d = setup(Vec3::ZERO);
        assert!(d.add_particle(Vec3::X, Vec3::X * f64::NAN).is_none());
        d.add_particle(Vec3::X * 4.25, Vec3::X * 10.).unwrap();
        d.step(0.001).unwrap();
        let initial = d.particles().to_vec();
        let reactions = *d.wall_forces();
        assert_eq!(d.step(0.), Err(Error::InvalidStep));
        assert_eq!(d.step(f64::MAX), Err(Error::NonFinite));
        assert_eq!(d.particles(), initial);
        assert_eq!(*d.wall_forces(), reactions);
        assert_eq!(d.time(), 0.001);
    }

    #[test]
    fn a_crowd_of_fixed_grains_in_one_cell_fails_the_step() {
        // Fixed grains do not push each other apart, so a crowd of them
        // costs the square of its count in each step.
        let mut d = setup(Vec3::ZERO);
        for k in 0..=MAX_FIXED_PER_CELL {
            let id = d
                .add_particle(Vec3::new(1e-3 * k as f64, 0., 0.), Vec3::ZERO)
                .unwrap();
            assert!(d.set_fixed(id, true));
        }
        d.add_particle(Vec3::new(1.5, 0., 0.), -Vec3::X).unwrap();
        let initial = d.particles().to_vec();
        assert_eq!(d.step(0.001), Err(Error::Crowded));
        assert_eq!(d.particles(), initial);
        assert_eq!(d.time(), 0.);
        // One grain fewer in the cell is accepted. Releasing a grain of
        // the crowd would give it more than MAX_PARTNERS partners.
        let mut d = setup(Vec3::ZERO);
        for k in 0..MAX_FIXED_PER_CELL {
            let id = d
                .add_particle(Vec3::new(1e-3 * k as f64, 0., 0.), Vec3::ZERO)
                .unwrap();
            assert!(d.set_fixed(id, true));
        }
        // Clear of the crowd, which it would touch from 2.5 m.
        let free = d.add_particle(Vec3::new(2.5, 0., 0.), -Vec3::X).unwrap();
        d.step(0.001).unwrap();
        assert_eq!(d.particles()[free].position.x, 2.5 - 0.001);
    }
}
