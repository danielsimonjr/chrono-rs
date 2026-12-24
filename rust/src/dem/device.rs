//! Host half of the granular solver on a GPU, without any graphics API.
//!
//! `rust/gpu/shaders/dem.wgsl` is the device half. This module checks the f32
//! range, packs a [Dem] into the buffers of the shader and applies a finished
//! batch. The native driver in `rust/gpu/src/dem.rs` and the browser driver in
//! `rust/web/dem-gpu.mjs` only allocate buffers and record commands.
//!
//! For each batch a driver
//!
//! 1. writes the four parts of a [Batch],
//! 2. with multi-step friction, copies the committed history to the other copy,
//! 3. dispatches `updateSpheres` once if there are boundary spheres,
//! 4. for each step dispatches `countCells`, `scanCells` (one workgroup),
//!    `fillCells` and `addContacts`. A scene with planes, cylinders or cones
//!    adds `addBoundaries`, a scene with boundary spheres `addSpheres` and a
//!    scene with meshes `addMeshes`. The last of these kernels integrates.
//!    `updateSpheres` follows if there are boundary spheres,
//! 5. reads the last state, the first [Layout::prefix] bytes of the wall
//!    buffer and the mesh loads, and passes them to [Batch::finish].
//!
//! The shear history stays on the device. A copy becomes the committed one
//! only when [Batch::finish] succeeds.
use super::{
    contact::reduced_mass, integration::Acceleration, translate, Cone, Contact, Cylinder, Dem,
    Mesh, Particle, Plane, Vec3,
};
use crate::math::{Quatf, Vec3f};
use std::{array::from_fn, collections::BTreeMap, fmt};

/// Steps in one batch.
pub const MAX_STEPS: usize = 4096;

// Sizes in f32 elements. Match the structures at the top of dem.wgsl.
const PARTICLE: usize = 24;
const SPHERE: usize = 20;
const BOUNDARIES: usize = 36;
const BOUNDARY: usize = 8;
const MESH_COUNTS: usize = BOUNDARIES + 64 * BOUNDARY;
const MESHES: usize = MESH_COUNTS + 4;
const MESH: usize = 16;
// The corners of the box as cells and offsets, after the meshes.
const CORNERS: usize = MESHES + 64 * MESH;
const PARAMETERS: usize = CORNERS + 16;

// Contact tests in one submission. The operating system resets a GPU that
// works on a submission for some seconds.
const TESTS: usize = 1 << 27;
// Grains that one grain can touch, MAX_SPHERES_TOUCHED_BY_SPHERE in
// ChDemDefines.h. Each grain has one shear slot per partner.
pub const MAX_PARTNERS: usize = 12;
// Candidates per grain in the 27 cells of the broadphase, for the chunk size.
// A cell spans up to two diameters, which holds up to 11 packed grains.
const CANDIDATES: usize = 512;
// A partner index plus one is stored in an f32.
const MAX_GRAINS: usize = 1 << 24;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeviceError {
    /// The named values have no usable f32 approximation.
    Range(&'static str),
    /// The named count or length is wrong.
    Size(&'static str),
    /// Both copies of the shear history need more than 64 MiB.
    History,
    /// The step count or duration is invalid.
    Step,
    /// The state or a load left the finite range during the batch.
    NonFinite,
    /// More than [MAX_PARTNERS] grains touched one grain.
    Crowded,
    /// More than [MAX_FIXED_PER_CELL](super::MAX_FIXED_PER_CELL) fixed grains
    /// share one broadphase cell. Each grain near them would scan them all.
    FixedCrowd,
    /// The named setting has no device counterpart; the CPU solver runs it.
    Unsupported(&'static str),
}

impl fmt::Display for DeviceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Range(what) => write!(f, "Invalid float32 DEM {what}"),
            Self::Size(what) => write!(f, "Invalid DEM {what}"),
            Self::History => f.write_str("WebGPU multi-step DEM history exceeds 64 MiB"),
            Self::Step => f.write_str("Invalid DEM step count or duration"),
            Self::NonFinite => f.write_str("Nonfinite DEM result"),
            Self::Crowded => write!(f, "More than {MAX_PARTNERS} DEM grains touch one grain"),
            Self::Unsupported(what) => write!(f, "The WebGPU DEM does not support {what}"),
            Self::FixedCrowd => write!(
                f,
                "More than {} fixed DEM grains share one cell",
                super::MAX_FIXED_PER_CELL
            ),
        }
    }
}

impl std::error::Error for DeviceError {}

/// Buffer sizes and offsets in bytes. `dem.wgsl` derives the same offsets from
/// the counts in its parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Each of the two state buffers, bindings 0 and 1.
    pub state: usize,
    /// The uniform buffer, binding 2.
    pub parameters: usize,
    /// Each copy of the shear history, binding 3.
    pub history: usize,
    /// Two with multi-step friction, otherwise one that the shader ignores.
    pub histories: usize,
    /// The wall buffer, binding 4.
    pub walls: usize,
    /// Offset of the sphere states in the wall buffer.
    pub spheres: usize,
    /// End of the sphere states. A readback includes the bytes before it.
    pub prefix: usize,
    /// Offset of the loads on the meshes, up to the triangles.
    pub mesh_loads: usize,
    pub triangles: usize,
    /// Offset of the prescribed positions for each step.
    pub samples: usize,
    /// The state, the prefix and the mesh loads.
    pub readback: usize,
    /// Workgroups of every kernel over the grains. `scanCells` and
    /// `updateSpheres` have one.
    pub groups: usize,
    /// The most steps in one submission.
    pub chunk: usize,
    /// The broadphase buffer, binding 5: the counts and starts of a hash
    /// table of [Layout::cells] cells and the sorted grains. A driver zeroes
    /// it once at creation.
    pub grid: usize,
    pub cells: usize,
}

impl Layout {
    /// The fields in order, for a caller outside Rust.
    pub fn values(self) -> [usize; 15] {
        [
            self.state,
            self.parameters,
            self.history,
            self.histories,
            self.walls,
            self.spheres,
            self.prefix,
            self.mesh_loads,
            self.triangles,
            self.samples,
            self.readback,
            self.groups,
            self.chunk,
            self.grid,
            self.cells,
        ]
    }
}

/// Contents that a driver writes once, after a check of the whole scene.
#[derive(Clone, Debug)]
pub struct Setup {
    pub layout: Layout,
    /// Local mesh triangles, at [Layout::triangles] in the wall buffer.
    pub triangles: Vec<f32>,
    /// The committed copy of the shear history. Empty without multi-step
    /// friction.
    pub history: Vec<f32>,
}

/// The input of one batch and the prescribed motion after it.
#[derive(Clone, Debug)]
pub struct Batch {
    pub parameters: Vec<f32>,
    /// Contents of the first state buffer.
    pub state: Vec<f32>,
    /// Sphere states, at [Layout::spheres] in the wall buffer.
    pub spheres: Vec<f32>,
    /// Prescribed positions, at [Layout::samples] in the wall buffer.
    pub samples: Vec<f32>,
    planes: Vec<Plane>,
    cylinders: Vec<Cylinder>,
    cones: Vec<Cone>,
    time: f64,
    origin: Vec3,
    // The device origin and the edge of a cell, for positions.
    cells: (Vec3, f64),
}

/// The largest block, in bytes, that one call of a driver moves between the
/// host and the device for this solver: the setup contents (triangles and
/// shear history), a batch of [MAX_STEPS] steps or a readback. It follows
/// from the counts alone, so a host with little memory can refuse a scene
/// before it packs anything.
pub fn largest_transfer(dem: &Dem) -> usize {
    let count = dem.particles.len();
    let prescribed = dem.planes.len() + dem.cylinders.len() + dem.cones.len();
    let faces: usize = dem.meshes.iter().map(|m| m.surface.faces().len()).sum();
    let history = if dem.keeps_shear() {
        16 * count * dem.history_row()
    } else {
        0
    };
    let setup = 4 * 12 * faces + history;
    let state = 4 * PARTICLE * count;
    let spheres = 4 * SPHERE * dem.spheres.len();
    let batch = 4 * PARAMETERS + state + spheres + 16 * (prescribed + dem.cones.len()) * MAX_STEPS;
    let readback = state + 16 * count * (6 + prescribed) + spheres + 32 * count * dem.meshes.len();
    setup.max(batch).max(readback)
}

impl Setup {
    pub fn new(dem: &Dem) -> Result<Self, DeviceError> {
        let count = dem.particles.len();
        if count == 0 || count > MAX_GRAINS {
            return Err(DeviceError::Size("particle count"));
        }
        let (spheres, meshes) = (dem.spheres.len(), dem.meshes.len());
        let prescribed = dem.planes.len() + dem.cylinders.len() + dem.cones.len();
        let row = dem.history_row();
        let multi = dem.keeps_shear();
        let history = if multi { 16 * count * row } else { 16 };
        if history > 32 << 20 {
            return Err(DeviceError::History);
        }
        dem.device_support()?;
        let densest = dem.fixed_cells()?;
        dem.pack_parameters()?;
        dem.pack_state()?;
        dem.pack_spheres()?;
        let mut triangles = Vec::new();
        for mesh in &dem.meshes {
            let vertices = mesh.surface.vertices();
            for face in mesh.surface.faces() {
                let corners = triangle(face.map(|k| vertices[k]));
                triangles.extend(corners.ok_or(DeviceError::Range("triangle"))?);
            }
        }

        let state = 4 * PARTICLE * count;
        let sphere_offset = 16 * count * (6 + prescribed);
        let prefix = sphere_offset + 4 * SPHERE * spheres;
        let mesh_loads = prefix + 32 * count * spheres;
        let triangle_offset = mesh_loads + 32 * count * meshes;
        let samples = triangle_offset + 4 * triangles.len();
        // A grain beside a crowd of fixed grains scans 27 such cells.
        let tests = count * (CANDIDATES.max(27 * densest) + triangles.len() / 12);
        let cells = (2 * count).next_power_of_two().max(64);
        Ok(Self {
            layout: Layout {
                state,
                parameters: 4 * PARAMETERS,
                history,
                histories: if multi { 2 } else { 1 },
                walls: samples + 16 * (prescribed + dem.cones.len()) * MAX_STEPS,
                spheres: sphere_offset,
                prefix,
                mesh_loads,
                triangles: triangle_offset,
                samples,
                readback: state + prefix + 32 * count * meshes,
                groups: count.div_ceil(64),
                chunk: (TESTS / tests).max(1),
                grid: 4 * (2 * cells + 1 + count),
                cells,
            },
            triangles,
            history: if multi {
                dem.pack_history()?
            } else {
                Vec::new()
            },
        })
    }
}

impl Batch {
    /// Prepare 1 to [MAX_STEPS] steps of `dt` seconds.
    pub fn new(dem: &Dem, dt: f64, steps: usize) -> Result<Self, DeviceError> {
        if !(1..=MAX_STEPS).contains(&steps) {
            return Err(DeviceError::Step);
        }
        let mut time = dem.time;
        for _ in 0..steps {
            let next = time + dt;
            if next <= time || !next.is_finite() {
                return Err(DeviceError::Step);
            }
            time = next;
        }
        dem.device_support()?;
        dem.fixed_cells()?;
        let mut parameters = dem.pack_parameters()?;
        parameters[7] = positive(dt).ok_or(DeviceError::Step)?;
        parameters[35] = steps as f32;
        let mut batch = Self {
            parameters,
            state: dem.pack_state()?,
            spheres: dem.pack_spheres()?,
            samples: Vec::new(),
            planes: dem.planes.clone(),
            cylinders: dem.cylinders.clone(),
            cones: dem.cones.clone(),
            time,
            origin: dem.device_origin().ok_or(DeviceError::Range("box"))?,
            cells: dem.cell_frame().ok_or(DeviceError::Range("box"))?,
        };
        for _ in 0..steps {
            batch.sample()?;
            translate(
                &mut batch.planes,
                &mut batch.cylinders,
                &mut batch.cones,
                dt,
            );
        }
        // Check the positions after the last step, without a record of them.
        let used = batch.samples.len();
        batch.sample()?;
        batch.samples.truncate(used);
        Ok(batch)
    }

    // The origin of each boundary, then the clip heights of each cone. They
    // round to f32 only here, so the grouping of steps cannot change a gap.
    // As on the CPU, motion that leaves the valid range is a failed step.
    fn sample(&mut self) -> Result<(), DeviceError> {
        let origins = (self.planes.iter().map(|p| p.position))
            .chain(self.cylinders.iter().map(|c| c.center))
            .chain(self.cones.iter().map(|c| c.tip));
        for origin in origins {
            let [x, y, z] = vector(origin - self.origin).ok_or(DeviceError::NonFinite)?;
            self.samples.extend([x, y, z, 0.]);
        }
        for cone in &self.cones {
            let [low, high] = clip(*cone, self.origin.z).ok_or(DeviceError::NonFinite)?;
            self.samples.extend([low, high, 0., 0.]);
        }
        Ok(())
    }

    /// Apply the readback, [Layout::readback] bytes, to the solver that made
    /// this batch. An error leaves the solver unchanged.
    pub fn finish(self, dem: &mut Dem, readback: &[f32]) -> Result<(), DeviceError> {
        let walls = 6 + dem.planes.len() + dem.cylinders.len() + dem.cones.len();
        let count = dem.particles.len();
        let (state, spheres) = (PARTICLE * count, SPHERE * dem.spheres.len());
        let reactions = 4 * count * walls;
        let expected = state + reactions + spheres + 8 * count * dem.meshes.len();
        if readback.len() != expected || self.state.len() != state {
            return Err(DeviceError::Size("readback length"));
        }
        let (state, rest) = readback.split_at(state);
        let (reactions, rest) = rest.split_at(reactions);
        let (spheres, mesh_loads) = rest.split_at(spheres);
        let (grains, spheres) = (
            state.as_chunks::<PARTICLE>().0,
            spheres.as_chunks::<SPHERE>().0,
        );
        // The shader marks a failure in a fourth component.
        if grains.iter().any(|p| p[3] == 2.) {
            return Err(DeviceError::Crowded);
        }
        if !readback.iter().all(|v| v.is_finite())
            || grains.iter().any(|p| p[3] != 0.)
            || spheres.iter().any(|s| s[3] != 0. || s[7] != 0.)
        {
            return Err(DeviceError::NonFinite);
        }
        // Add the loads from each grain in f64, in the order of the grains.
        let sum = |rows: &[f32], width: usize| {
            let mut totals = vec![Vec3::ZERO; width];
            for (k, v) in rows.as_chunks::<4>().0.iter().enumerate() {
                totals[k % width] += wide(v);
            }
            totals
        };
        let totals = sum(reactions, walls);
        let (faces, rest) = totals.split_at(6);
        let (planes, rest) = rest.split_at(dem.planes.len());
        let (cylinders, cones) = rest.split_at(dem.cylinders.len());
        dem.wall_forces.copy_from_slice(faces);
        dem.plane_forces.copy_from_slice(planes);
        dem.cylinder_forces.copy_from_slice(cylinders);
        dem.cone_forces.copy_from_slice(cones);
        if !dem.meshes.is_empty() {
            let totals = sum(mesh_loads, 2 * dem.meshes.len());
            for (i, [force, torque]) in totals.as_chunks().0.iter().enumerate() {
                (dem.mesh_forces[i], dem.mesh_torques[i]) = (*force, *torque);
            }
        }
        // Each touching pair appears in the lists of both grains.
        let partners: usize = grains.iter().map(|p| p[19] as usize).sum();
        dem.pair_contacts = partners / 2;
        for (i, p) in grains.iter().enumerate() {
            // A fixed grain keeps its f64 inputs.
            if !dem.fixed[i] {
                let (origin, edge) = self.cells;
                dem.particles[i] = Particle {
                    position: origin + edge * wide(&p[20..]) + wide(p),
                    velocity: wide(&p[4..]),
                };
                dem.spins[i] = wide(&p[8..]);
            }
            // A fixed grain does not integrate: its Chung history stays zero.
            if let Some(previous) = dem.previous.get_mut(i) {
                *previous = if dem.fixed[i] {
                    Acceleration::default()
                } else {
                    Acceleration {
                        linear: wide(&p[12..]),
                        angular: wide(&p[16..]),
                    }
                };
            }
        }
        dem.accelerations.clear();
        dem.accelerations
            .extend(grains.iter().map(|p| wide(&p[12..])));
        // The device keeps no partner lists or contact durations.
        dem.contact_keys.clear();
        dem.durations.clear();
        for (i, s) in spheres.iter().enumerate() {
            let sphere = &mut dem.spheres[i];
            if !sphere.fixed {
                sphere.center = wide(s) + self.origin;
                sphere.velocity = wide(&s[4..]);
                sphere.angular_velocity = wide(&s[8..]);
            }
            dem.sphere_forces[i] = wide(&s[12..]);
            dem.sphere_torques[i] = wide(&s[16..]);
        }
        dem.planes = self.planes;
        dem.cylinders = self.cylinders;
        dem.cones = self.cones;
        dem.time = self.time;
        dem.history.clear(); // current on the device
        Ok(())
    }
}

/// Replace the shear history with a committed copy from the device. After this
/// call the CPU solver can continue the run.
pub fn restore_history(dem: &mut Dem, data: &[f32]) -> Result<(), DeviceError> {
    let (count, row) = (dem.particles.len(), dem.history_row());
    if !dem.keeps_shear() || data.len() != 4 * count * row {
        return Err(DeviceError::Size("history length"));
    }
    if !data.iter().all(|v| v.is_finite()) {
        return Err(DeviceError::NonFinite);
    }
    let keys = dem.history_keys();
    let mut history = BTreeMap::new();
    for (k, v) in data.as_chunks::<4>().0.iter().enumerate() {
        let (i, slot) = (k / row, k % row);
        let key = if slot < MAX_PARTNERS {
            // A pair has a slot of opposite sign in each grain. Keep the one
            // of the lower index.
            let partner = v[3] as usize;
            if v[3] != partner as f32 || partner > count {
                return Err(DeviceError::Size("history partner"));
            }
            (partner > i + 1).then(|| Contact::Pair(i, partner - 1))
        } else {
            keys(i, slot - MAX_PARTNERS)
        };
        if let Some(key) = key.filter(|_| v[..3] != [0.; 3]) {
            history.insert(key, wide(v));
        }
    }
    dem.history = history;
    Ok(())
}

impl Dem {
    // Settings that the kernels of dem.wgsl do not implement. A scene with
    // one of them fails instead of running without it.
    fn device_support(&self) -> Result<(), DeviceError> {
        if self.boundaries.iter().any(|e| !e.active) {
            return Err(DeviceError::Unsupported("disabled boundaries"));
        }
        if self.boundaries.iter().any(|e| !e.tracked) {
            return Err(DeviceError::Unsupported(
                "boundaries without force tracking",
            ));
        }
        if self.boundaries.iter().any(|e| !e.offset.is_zero()) {
            return Err(DeviceError::Unsupported("boundary position functions"));
        }
        if self.boundaries.iter().any(|e| e.rotation.is_some()) {
            return Err(DeviceError::Unsupported("plane rotation about a centre"));
        }
        if self.box_velocity != Vec3::ZERO || (!self.box_fixed && !self.box_motion.is_zero()) {
            return Err(DeviceError::Unsupported("box motion"));
        }
        if self.max_safe_velocity != f64::INFINITY {
            return Err(DeviceError::Unsupported("a largest safe velocity"));
        }
        if self.recording {
            return Err(DeviceError::Unsupported("contact recording"));
        }
        if self.materials.is_some() && self.rolling != [0.; 2] {
            return Err(DeviceError::Unsupported(
                "the rolling delay of the material-based law",
            ));
        }
        if self.surfaces.is_some() {
            return Err(DeviceError::Unsupported(
                "coefficients set apart per surface",
            ));
        }
        if !self.mesh_collision {
            return Err(DeviceError::Unsupported("disabled mesh collision"));
        }
        if self.mesh_material.is_some() || self.mesh_adhesion.is_some() {
            return Err(DeviceError::Unsupported("a mesh material or mesh adhesion"));
        }
        Ok(())
    }

    // Slots of one grain: the partners, then the box faces and planes,
    // cylinders, cones (which have no friction), spheres and meshes.
    fn history_row(&self) -> usize {
        MAX_PARTNERS + 6 + self.boundary_count()
    }

    // The contact that owns a boundary slot, counted after the partners.
    fn history_keys(&self) -> impl Fn(usize, usize) -> Option<Contact> {
        let cylinders = 6 + self.planes.len();
        let cones = cylinders + self.cylinders.len();
        let spheres = cones + self.cones.len();
        let meshes = spheres + self.spheres.len();
        move |i, slot| {
            if slot < cylinders {
                Some(Contact::Wall(i, slot))
            } else if slot < cones {
                Some(Contact::Cylinder(i, slot - cylinders))
            } else if slot < spheres {
                None
            } else if slot < meshes {
                Some(Contact::Sphere(i, slot - spheres))
            } else {
                Some(Contact::Mesh(i, slot - meshes))
            }
        }
    }

    // The device stores positions relative to this point, so that the f32
    // resolution follows the size of the box, not its distance from the
    // world origin. A box that contains the world origin keeps it. Otherwise
    // the point is the centre of the box rounded to f32, which makes the
    // conversion of an f32 position back to f64 exact in most cases.
    fn device_origin(&self) -> Option<Vec3> {
        let inside = (0..3).all(|k| self.min[k] <= 0. && self.max[k] >= 0.);
        if inside {
            return Some(Vec3::ZERO);
        }
        vector(0.5 * self.min + 0.5 * self.max).map(|c| wide(&c))
    }

    // Fixed grains do not move, so the cells at the start of a batch bound
    // the crowd of fixed grains that a grain scans in each step. Returns the
    // most fixed grains in one cell.
    fn fixed_cells(&self) -> Result<usize, DeviceError> {
        let (origin, edge) = self.cell_frame().ok_or(DeviceError::Range("box"))?;
        let densest = self.densest_fixed_cell(origin, edge);
        if densest > super::MAX_FIXED_PER_CELL {
            return Err(DeviceError::FixedCrowd);
        }
        Ok(densest)
    }

    // The device origin and the edge of a broadphase cell.
    fn cell_frame(&self) -> Option<(Vec3, f64)> {
        let origin = self.device_origin()?;
        let (low, high) = (vector(self.min - origin)?, vector(self.max - origin)?);
        Some((origin, cell(narrow(self.radius)?, low, high)? as f64))
    }

    fn coefficient(&self) -> f64 {
        self.materials
            .map_or_else(|| self.friction.map_or(0., |f| f.coefficient), |(_, mu)| mu)
    }

    fn keeps_shear(&self) -> bool {
        self.multi_step && self.coefficient() > 0.
    }

    fn pack_history(&self) -> Result<Vec<f32>, DeviceError> {
        let (count, row) = (self.particles.len(), self.history_row());
        let keys = self.history_keys();
        let mut data = vec![0f32; 4 * count * row];
        let mut partners = vec![0usize; count];
        let shear = |v: Vec3| vector(v).ok_or(DeviceError::Range("shear history"));
        // Pairs in key order fill the slots of each grain by partner index.
        for (&key, &v) in &self.history {
            let Contact::Pair(i, j) = key else { continue };
            let v = shear(v)?;
            for (a, b, sign) in [(i, j, 1f32), (j, i, -1f32)] {
                let slot = partners[a];
                if slot == MAX_PARTNERS {
                    return Err(DeviceError::Crowded);
                }
                partners[a] += 1;
                let k = 4 * (a * row + slot);
                data[k..k + 4].copy_from_slice(&[
                    sign * v[0],
                    sign * v[1],
                    sign * v[2],
                    (b + 1) as f32,
                ]);
            }
        }
        for i in 0..count {
            for slot in 0..row - MAX_PARTNERS {
                let Some(key) = keys(i, slot) else { continue };
                if let Some(&v) = self.history.get(&key) {
                    let k = 4 * (i * row + MAX_PARTNERS + slot);
                    data[k..k + 3].copy_from_slice(&shear(v)?);
                }
            }
        }
        Ok(data)
    }

    // A grain position is a cell of the broadphase and the offset from the
    // lower corner of that cell, so that a pair separation and the gap to a
    // box face lose no precision to the size of the box.
    fn pack_state(&self) -> Result<Vec<f32>, DeviceError> {
        let (origin, edge) = self.cell_frame().ok_or(DeviceError::Range("box"))?;
        let mut data = Vec::with_capacity(PARTICLE * self.particles.len());
        for (i, p) in self.particles.iter().enumerate() {
            let previous = self.previous.get(i).copied().unwrap_or_default();
            let (offset, cell) =
                split(p.position - origin, edge).ok_or(DeviceError::Range("particle"))?;
            for (v, w) in [
                (offset, 0.),
                (p.velocity, f32::from(self.fixed[i])),
                (self.spins[i], 0.),
                (previous.linear, 0.),
                (previous.angular, 0.),
                (cell, 0.),
            ] {
                let [x, y, z] = vector(v).ok_or(DeviceError::Range("particle"))?;
                data.extend([x, y, z, w]);
            }
        }
        Ok(data)
    }

    fn pack_spheres(&self) -> Result<Vec<f32>, DeviceError> {
        let origin = self.device_origin().ok_or(DeviceError::Range("box"))?;
        let mut data = Vec::with_capacity(SPHERE * self.spheres.len());
        for (i, s) in self.spheres.iter().enumerate() {
            for v in [
                s.center - origin,
                s.velocity,
                s.angular_velocity,
                self.sphere_forces[i],
                self.sphere_torques[i],
            ] {
                let [x, y, z] = vector(v).ok_or(DeviceError::Range("boundary sphere"))?;
                data.extend([x, y, z, 0.]);
            }
        }
        Ok(data)
    }

    // The structure Parameters without the step duration and count.
    fn pack_parameters(&self) -> Result<Vec<f32>, DeviceError> {
        let grain = || {
            Some([
                positive(self.radius)?,
                positive(self.mass)?,
                positive(self.stiffness)?,
                narrow(self.damping)?,
            ])
        };
        let grain = grain().ok_or(DeviceError::Range("radius, mass, stiffness or damping"))?;
        let radius = grain[0];
        let bounds = || {
            let origin = self.device_origin()?;
            let (low, high) = (vector(self.min - origin)?, vector(self.max - origin)?);
            let fits = (0..3).all(|i| high[i] - low[i] >= 2. * radius);
            fits.then_some((low, high))
        };
        let (low, high) = bounds().ok_or(DeviceError::Range("box"))?;
        let rolling = || {
            // The frictionless mode has no rolling resistance.
            if self.friction_mode() == super::json::FrictionMode::Frictionless {
                return Some([0.; 3]);
            }
            let mesh = self.mesh_rolling.unwrap_or(self.rolling[1]);
            let [pair, wall] = self.rolling;
            Some([optional(pair)?, optional(wall)?, optional(mesh)?])
        };
        let [pair, wall, mesh_rolling] =
            rolling().ok_or(DeviceError::Range("rolling resistance"))?;
        let friction = || {
            let (stiffness, damping) = self.friction.map_or((0., 0.), |f| (f.stiffness, f.damping));
            let mu = optional(self.coefficient())?;
            Some([mu, optional(stiffness)?, narrow(damping)?])
        };
        let material = || {
            let Some([e, g, beta, wall_e, wall_g, wall_beta]) = self.material_parameters() else {
                return Some([0.; 8]);
            };
            Some([
                positive(e)?,
                positive(g)?,
                narrow(beta)?,
                positive(self.radius / 2.)?,
                positive(wall_e)?,
                positive(wall_g)?,
                narrow(wall_beta)?,
                radius,
            ])
        };
        // A ratio must fit even without gravity.
        let attraction = || {
            let ([a, b], [cohesion, adhesion]) = (self.attraction, self.attraction_forces());
            narrow(a).and(narrow(b))?;
            Some([narrow(cohesion)?, narrow(adhesion)?])
        };

        let mut data = vec![0f32; PARAMETERS];
        data[..4].copy_from_slice(&grain);
        data[4..7].copy_from_slice(&vector(self.gravity).ok_or(DeviceError::Range("gravity"))?);
        data[8..11].copy_from_slice(&low);
        data[11] = pair;
        data[12..15].copy_from_slice(&high);
        data[15] = wall;
        data[16..19].copy_from_slice(&friction().ok_or(DeviceError::Range("friction"))?);
        data[19] = f32::from(self.keeps_shear());
        data[20..28].copy_from_slice(&material().ok_or(DeviceError::Range("material"))?);
        data[28..30].copy_from_slice(&attraction().ok_or(DeviceError::Range("attraction"))?);
        data[30] = f32::from(self.integrator as u8);
        for (k, n) in [
            self.planes.len(),
            self.cylinders.len(),
            self.cones.len(),
            self.spheres.len(),
        ]
        .into_iter()
        .enumerate()
        {
            data[31 + k] = n as f32;
        }
        let shapes = self
            .pack_boundaries()
            .ok_or(DeviceError::Range("boundary"))?;
        data[BOUNDARIES..BOUNDARIES + shapes.len()].copy_from_slice(&shapes);

        let origin = self.device_origin().ok_or(DeviceError::Range("box"))?;
        let mut faces = 0;
        for (i, mesh) in self.meshes.iter().enumerate() {
            let k = MESHES + i * MESH;
            let packed = self.pack_mesh(mesh, faces, origin);
            data[k..k + MESH].copy_from_slice(&packed.ok_or(DeviceError::Range("mesh"))?);
            faces += mesh.surface.faces().len();
        }
        data[MESH_COUNTS] = self.meshes.len() as f32;
        data[MESH_COUNTS + 1] = faces as f32;
        data[MESH_COUNTS + 2] = mesh_rolling;
        let edge = cell(radius, low, high).ok_or(DeviceError::Range("box"))?;
        data[MESH_COUNTS + 3] = edge;
        let corner = |v: Vec3| split(v - origin, edge as f64);
        let (lower, upper) = (corner(self.min), corner(self.max));
        let (lower, upper) = lower.zip(upper).ok_or(DeviceError::Range("box"))?;
        for (k, v) in [lower.1, lower.0, upper.1, upper.0].into_iter().enumerate() {
            let at = CORNERS + 4 * k;
            data[at..at + 3].copy_from_slice(&vector(v).ok_or(DeviceError::Range("box"))?);
        }
        Ok(data)
    }

    fn pack_boundaries(&self) -> Option<Vec<f32>> {
        let origin = self.device_origin()?;
        let mut data = Vec::new();
        let mut put = |shape: [f32; 4], velocity: Vec3| -> Option<()> {
            let [x, y, z] = vector(velocity)?;
            data.extend(shape);
            data.extend([x, y, z, 0.]);
            Some(())
        };
        for p in &self.planes {
            vector(p.position - origin)?;
            let [x, y, z] = vector(p.normal)?;
            put([x, y, z, narrow(p.spin)?], p.velocity)?;
        }
        for c in &self.cylinders {
            vector(c.center - origin)?;
            let sign = if c.outward { 1. } else { -1. };
            put([positive(c.radius)?, sign, 0., narrow(c.spin)?], c.velocity)?;
        }
        for c in &self.cones {
            vector(c.tip - origin)?;
            clip(*c, origin.z)?;
            positive(c.slope.abs())?;
            // Radial and vertical components of the unit normal. The
            // orientation reverses only the spring, never the damping.
            let length = crate::math::hypot(c.slope, 1.);
            let sign = if c.outward { -1. } else { 1. };
            let radial = narrow(-c.slope / length)?;
            let vertical = narrow(1. / length)?;
            put([radial, vertical, sign, narrow(c.slope)?], c.velocity)?;
        }
        for s in &self.spheres {
            narrow(self.radius + s.radius)?;
            // The material law uses the reduced mass of a fixed sphere too.
            let mass = if self.materials.is_some() {
                reduced_mass(self.mass, s.mass)
            } else {
                self.mass
            };
            let inertia = if s.fixed {
                1.
            } else {
                0.4 * s.mass * s.radius * s.radius
            };
            let sign = if s.outward { -1. } else { 1. };
            data.extend([
                positive(s.radius)?,
                positive(s.mass)?,
                sign,
                f32::from(s.fixed),
            ]);
            data.extend([positive(mass)?, positive(inertia)?, 0., 0.]);
        }
        Some(data)
    }

    fn pack_mesh(&self, mesh: &Mesh, start: usize, origin: Vec3) -> Option<[f32; MESH]> {
        let [x, y, z] = vector(mesh.frame.position - origin)?;
        let Quatf([qw, qx, qy, qz]) = mesh.frame.rotation.into();
        let [u, v, w] = vector(mesh.velocity)?;
        let [a, b, c] = vector(mesh.angular_velocity)?;
        let faces = mesh.surface.faces().len();
        let mass = positive(reduced_mass(self.mass, mesh.mass))?;
        Some([
            x,
            y,
            z,
            start as f32,
            qx,
            qy,
            qz,
            qw,
            u,
            v,
            w,
            faces as f32,
            a,
            b,
            c,
            mass,
        ])
    }
}

// Edge of a broadphase cell: the smallest power of two of at least 1.001
// diameters. Two touching grains differ by less than one diameter d along
// each axis. A grain stores its cell index exactly and an offset in [0, h) up
// to the rounding of one f32 subtraction, so touching grains lie in the same
// or adjacent cells. A power of two makes the product of a cell index and
// the edge exact. The cell index is an f32 integer, exact below 2^24; boxes
// wider than 2^23 cells are rejected, which leaves room for grains that
// leave the box.
fn cell(radius: f32, low: [f32; 3], high: [f32; 3]) -> Option<f32> {
    let least = 2. * radius as f64 * (1. + 1e-3);
    let edge = 2f64.powi(least.log2().ceil() as i32);
    let span = (0..3)
        .map(|k| (high[k] as f64).abs().max((low[k] as f64).abs()))
        .fold(0., f64::max);
    let cells = span / edge;
    if !least.is_finite() || cells.is_nan() || cells > (1 << 23) as f64 {
        return None;
    }
    positive(if edge < least { 2. * edge } else { edge })
}

// A position relative to the device origin as the offset from the lower
// corner of its cell and the integer cell index, both in f32.
fn split(position: Vec3, edge: f64) -> Option<(Vec3, Vec3)> {
    let cell = Vec3::new(
        (position.x / edge).floor(),
        (position.y / edge).floor(),
        (position.z / edge).floor(),
    );
    let limit = (1 << 24) as f64;
    let exact = (0..3).all(|k| cell[k].abs() < limit);
    exact.then(|| (position - edge * cell, cell))
}

fn narrow(value: f64) -> Option<f32> {
    let value = value as f32;
    value.is_finite().then_some(value)
}

// WGSL permits a device to flush subnormal numbers to zero.
fn positive(value: f64) -> Option<f32> {
    narrow(value).filter(|&v| v >= f32::MIN_POSITIVE)
}

// Only an explicit zero disables a term.
fn optional(value: f64) -> Option<f32> {
    if value == 0. {
        Some(0.)
    } else {
        positive(value)
    }
}

fn vector(v: Vec3) -> Option<[f32; 3]> {
    let Vec3f(v) = v.into();
    v.iter().all(|x| x.is_finite()).then_some(v)
}

fn wide(v: &[f32]) -> Vec3 {
    Vec3f([v[0], v[1], v[2]]).into()
}

fn clip(cone: Cone, origin: f64) -> Option<[f32; 2]> {
    let (low, high) = (narrow(cone.hmin - origin)?, narrow(cone.hmax - origin)?);
    (low < high).then_some([low, high])
}

// Three corners as vec4. The spare components hold the winding normal of the
// actual f32 corners.
fn triangle(corners: [Vec3; 3]) -> Option<[f32; 12]> {
    let mut data = [0f32; 12];
    for (k, corner) in corners.into_iter().enumerate() {
        data[4 * k..4 * k + 3].copy_from_slice(&vector(corner)?);
    }
    let edge = |k: usize| -> [f32; 3] { from_fn(|j| data[k + j] - data[j]) };
    let (ab, ac) = (edge(4), edge(8));
    let scale = ab.iter().chain(&ac).fold(0f32, |m, v| m.max(v.abs()));
    if !scale.is_finite() || scale == 0. {
        return None;
    }
    let [ax, ay, az] = ab.map(|v| v / scale);
    let [bx, by, bz] = ac.map(|v| v / scale);
    let difference = |a: f32, b: f32, c: f32, d: f32| f64::from(a * b) - f64::from(c * d);
    let normal = Vec3::new(
        difference(ay, bz, az, by),
        difference(az, bx, ax, bz),
        difference(ax, by, ay, bx),
    );
    let length = normal.norm();
    if length == 0. {
        return None;
    }
    let Vec3f(normal) = (normal / length).into();
    for (k, v) in normal.into_iter().enumerate() {
        data[4 * k + 3] = v;
    }
    Some(data)
}

#[cfg(test)]
mod tests {
    use super::super::{Friction, Integrator, Material, Sphere};
    use super::*;

    const CORNER: Vec3 = Vec3::new(5., 5., 5.);

    fn scene() -> Dem {
        let mut d = Dem::new(1., 2., 100., 4., -9. * Vec3::Z, -CORNER, CORNER).unwrap();
        assert!(d.set_multi_step_friction(Friction {
            coefficient: 0.5,
            stiffness: 30.,
            damping: 1.,
        }));
        d.set_integrator(Integrator::Chung);
        // A sliding pair on the floor, next to a plane, a cone and a sphere.
        d.add_particle(Vec3::new(0., 0., -4.25), Vec3::X).unwrap();
        d.add_particle(Vec3::new(0., 1.75, -4.25), -Vec3::X)
            .unwrap();
        d.add_plane(Plane {
            position: Vec3::new(-0.75, 0., 0.),
            normal: Vec3::X,
            velocity: 0.125 * Vec3::X,
            spin: 0.,
        })
        .unwrap();
        d.add_cone(Cone {
            tip: Vec3::ZERO,
            slope: 1.,
            hmin: 1.,
            hmax: 2.,
            outward: false,
            velocity: Vec3::Z,
        })
        .unwrap();
        d.add_sphere(Sphere {
            center: Vec3::new(0., -2.75, -4.25),
            radius: 2.,
            mass: 3.,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::X,
            outward: false,
            fixed: false,
        })
        .unwrap();
        d
    }

    // The packed sizes of a scene, in bytes: setup, a batch of MAX_STEPS
    // steps and a readback.
    fn packed(d: &Dem) -> [usize; 3] {
        let setup = Setup::new(d).unwrap();
        let batch = Batch::new(d, 1e-6, MAX_STEPS).unwrap();
        let parts = [
            &batch.parameters,
            &batch.state,
            &batch.spheres,
            &batch.samples,
        ];
        [
            4 * (setup.triangles.len() + setup.history.len()),
            4 * parts.iter().map(|p| p.len()).sum::<usize>(),
            setup.layout.readback,
        ]
    }

    #[test]
    fn a_crowd_of_fixed_grains_in_one_cell_is_refused() {
        // The cells of the device are 4 m wide for a radius of 1 m.
        let mut d = Dem::new(1., 2., 100., 4., Vec3::ZERO, -CORNER, CORNER).unwrap();
        for k in 0..super::super::MAX_FIXED_PER_CELL {
            let id = d.add_particle(Vec3::new(0.1 + 1e-3 * k as f64, 0.1, 0.1), Vec3::ZERO);
            assert!(d.set_fixed(id.unwrap(), true));
        }
        assert!(Setup::new(&d).is_ok());
        assert!(Batch::new(&d, 1e-3, 1).is_ok());
        let id = d
            .add_particle(Vec3::new(1.9, 1.9, 1.9), Vec3::ZERO)
            .unwrap();
        // A grain beside the crowd scans up to 27 cells of 256 fixed grains,
        // so a submission holds fewer steps.
        let tests = 257 * 27 * super::super::MAX_FIXED_PER_CELL;
        assert_eq!(Setup::new(&d).unwrap().layout.chunk, TESTS / tests);
        assert!(d.set_fixed(id, true));
        assert_eq!(Setup::new(&d).err(), Some(DeviceError::FixedCrowd));
        assert_eq!(Batch::new(&d, 1e-3, 1).err(), Some(DeviceError::FixedCrowd));
    }

    #[test]
    fn the_largest_transfer_follows_from_the_counts() {
        let mut d = scene();
        let vertices = vec![
            Vec3::new(-4., -4., 4.),
            Vec3::new(4., -4., 4.),
            Vec3::new(-4., 4., 4.),
        ];
        let surface = crate::surface::TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap();
        d.add_mesh(super::super::Mesh {
            surface: std::sync::Arc::new(surface),
            frame: crate::math::Frame::IDENTITY,
            mass: 6.,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        })
        .unwrap();
        for _ in 0..1000 {
            d.add_particle(Vec3::new(0., 0., 2.), Vec3::ZERO).unwrap();
        }
        // With multi-step friction the shear history is the largest block;
        // with a few grains, the samples of the batch; else the readback.
        let sizes = packed(&d);
        assert!(sizes[0] > sizes[1].max(sizes[2]), "{sizes:?}");
        assert_eq!(largest_transfer(&d), sizes[0]);
        let few = scene();
        let sizes = packed(&few);
        assert!(sizes[1] > sizes[0].max(sizes[2]), "{sizes:?}");
        assert_eq!(largest_transfer(&few), sizes[1]);
        let mut plain = Dem::new(1., 2., 100., 4., -9. * Vec3::Z, -CORNER, CORNER).unwrap();
        for _ in 0..200 {
            plain.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
        }
        let sizes = packed(&plain);
        assert!(sizes[2] > sizes[0].max(sizes[1]), "{sizes:?}");
        assert_eq!(largest_transfer(&plain), sizes[2]);
    }

    #[test]
    fn a_readback_of_the_input_keeps_the_motion() {
        let mut d = scene();
        d.step(0.001).unwrap();
        assert!(d.set_fixed(1, true));
        let setup = Setup::new(&d).unwrap();
        let before = d.clone();
        let batch = Batch::new(&d, 0.25, 2).unwrap();
        let layout = setup.layout;
        assert_eq!(4 * batch.state.len(), layout.state);
        assert_eq!(4 * batch.parameters.len(), layout.parameters);
        assert_eq!(4 * batch.spheres.len(), layout.prefix - layout.spheres);
        // Two origins and one clip per step.
        assert_eq!(batch.samples.len(), 2 * 3 * 4);
        assert_eq!(batch.samples[12], (d.planes[0].position.x + 0.03125) as f32);
        assert_eq!(batch.samples[20..22], [1.25 + 0.001, 2.25 + 0.001]);

        // The six faces, the plane and the cone for each of the two grains.
        let reactions: Vec<f32> = (0..16)
            .flat_map(|k| [(k % 8) as f32, (k / 8) as f32, 1., 0.])
            .collect();
        assert_eq!(4 * reactions.len(), layout.spheres);
        let readback = [&batch.state[..], &reactions, &batch.spheres].concat();
        assert_eq!(4 * readback.len(), layout.readback);
        // A failure mark, a nonfinite load and a wrong size change nothing.
        let mut marked = readback.clone();
        marked[3] = 1.;
        let mut infinite = readback.clone();
        infinite[layout.state / 4] = f32::INFINITY;
        for (data, error) in [
            (&marked[..], DeviceError::NonFinite),
            (&infinite, DeviceError::NonFinite),
            (&readback[1..], DeviceError::Size("readback length")),
        ] {
            assert_eq!(batch.clone().finish(&mut d, data), Err(error));
            assert_eq!((d.particles(), d.time), (before.particles(), before.time));
            assert_eq!(d.history, before.history);
        }

        batch.finish(&mut d, &readback).unwrap();
        assert_eq!(d.time, before.time + 0.25 + 0.25);
        let load = |wall: usize| Vec3::new(2. * wall as f64, 1., 2.);
        assert_eq!(d.wall_forces, from_fn(load));
        assert_eq!((d.plane_forces[0], d.cone_forces[0]), (load(6), load(7)));
        // A fixed grain keeps the bits that f32 cannot hold.
        let (kept, exact) = (d.particles[1], before.particles[1]);
        assert_eq!(
            (kept.position, kept.velocity),
            (exact.position, exact.velocity)
        );
        assert_ne!(Vec3::from(Vec3f::from(exact.velocity)), exact.velocity);
        assert_eq!(d.planes[0].position.x, before.planes[0].position.x + 0.0625);
        for (a, b) in d.particles.iter().zip(&before.particles) {
            assert!((a.position - b.position).norm() < 1e-6);
            assert!((a.velocity - b.velocity).norm() < 1e-6);
        }
        // Values that came from f32 pack to the same bits again.
        let again = Batch::new(&d, 0.25, 2).unwrap();
        assert_eq!(again.state, readback[..again.state.len()]);
        assert!((d.previous[0].linear - before.previous[0].linear).norm() < 1e-4);
    }

    #[test]
    fn broadphase_cells_are_powers_of_two_and_have_a_limit() {
        let low = [0f32; 3];
        let size = |span: f32| cell(0.5, low, [span, 1., 1.]);
        assert_eq!(size(10.), Some(2.));
        assert_eq!(cell(0.4995, low, [1.; 3]), Some(1.));
        assert_eq!(cell(0.4996, low, [1.; 3]), Some(2.));
        assert_eq!(size(1e6), size(10.));
        assert!(size((1 << 24) as f32).is_some());
        assert_eq!(size((1 << 25) as f32), None);
        assert_eq!(size(f32::INFINITY), None);
        // An offset stays below one edge and the cell index is exact.
        let (offset, index) = split(Vec3::new(65536.3, 0.2, -0.2), 2.).unwrap();
        assert_eq!(index, Vec3::new(32768., 0., -1.));
        assert!((0..3).all(|k| (0. ..2.).contains(&offset[k])));
        assert_eq!(split(Vec3::new(1e30, 0., 0.), 1.), None);
    }

    #[test]
    fn shear_history_survives_a_round_trip() {
        let mut d = scene();
        for _ in 0..3 {
            d.step(0.001).unwrap();
        }
        let before = d.history.clone();
        // One pair and the floor, plane and sphere contacts.
        for key in [
            Contact::Pair(0, 1),
            Contact::Wall(0, 4),
            Contact::Wall(1, 4),
            Contact::Wall(0, 6),
            Contact::Sphere(0, 0),
        ] {
            assert!(before.contains_key(&key), "{key:?}");
        }
        let data = Setup::new(&d).unwrap().history;
        // Each grain of a pair holds the spring in its first partner slot,
        // with opposite signs and the partner index plus one.
        let (pair, opposite) = (0, 4 * d.history_row());
        assert_ne!(data[pair..pair + 3], [0.; 3]);
        assert_eq!([data[pair + 3], data[opposite + 3]], [2., 1.]);
        for k in 0..3 {
            assert_eq!(data[pair + k], -data[opposite + k]);
        }
        d.history.clear();
        restore_history(&mut d, &data).unwrap();
        assert!(before.keys().eq(d.history.keys()));
        for (a, b) in before.values().zip(d.history.values()) {
            assert!((*a - *b).norm() < 1e-9);
        }
        assert!(restore_history(&mut d, &data[4..]).is_err());
    }

    #[test]
    fn unusable_f32_scenes_and_steps_are_rejected() {
        let good = scene();
        type Change<'a> = &'a dyn Fn(&mut Dem);
        let rejected = |change: Change| {
            let mut d = good.clone();
            change(&mut d);
            Setup::new(&d).err().map(|e| e.to_string())
        };
        assert_eq!(rejected(&|_| {}), None);
        let cases: [(Change, &str); 9] = [
            (&|d| d.particles[0].position.x = 1e40, "particle"),
            (&|d| d.spins[1].y = 1e40, "particle"),
            (&|d| assert!(d.set_attraction(1e40, 0.)), "attraction"),
            (
                &|d| assert!(d.set_rolling_resistance(0., 1e-40)),
                "rolling resistance",
            ),
            (&|d| d.cones[0].hmax = 1. + 1e-12, "boundary"),
            (&|d| d.spheres[0].mass = 1e-41, "boundary"),
            (&|d| d.gravity.x = 1e40, "gravity"),
            (&|d| d.friction.as_mut().unwrap().damping = 1e40, "friction"),
            (&|d| d.max.z = d.min.z + 2. - 1e-6, "box"),
        ];
        for (change, what) in cases {
            let expected = format!("Invalid float32 DEM {what}");
            assert_eq!(rejected(change), Some(expected));
        }
        let empty = Dem::new(1., 2., 100., 4., Vec3::Z, -CORNER, CORNER).unwrap();
        assert!(Setup::new(&empty).is_err());
        // The history grows linearly: 100,000 grains need more than 32 MiB.
        let mut crowd = good.clone();
        for _ in 0..100_000 {
            crowd.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
        }
        assert_eq!(Setup::new(&crowd).unwrap_err(), DeviceError::History);
        // A CPU history with more partners than slots cannot move.
        let mut busy = good.clone();
        for j in 0..13 {
            busy.add_particle(Vec3::new(0.01 * j as f64, 0., 0.), Vec3::ZERO)
                .unwrap();
            let partner = busy.particles.len() - 1;
            busy.history.insert(Contact::Pair(0, partner), Vec3::X);
        }
        assert_eq!(Setup::new(&busy).unwrap_err(), DeviceError::Crowded);
        // A material law without friction needs no history.
        let hard = Material {
            young: 1e6,
            poisson: 0.3,
            restitution: 0.5,
        };
        assert!(crowd.set_materials(hard, hard, 0.));
        assert_eq!(Setup::new(&crowd).unwrap().layout.histories, 1);

        let error = |dt: f64, steps: usize| Batch::new(&good, dt, steps).unwrap_err();
        for (dt, steps) in [
            (0., 1),
            (-1., 1),
            (f64::NAN, 1),
            (1e-80, 1),
            (1., 0),
            (1., 4097),
        ] {
            assert_eq!(error(dt, steps), DeviceError::Step);
        }
        // The cone leaves the f32 range.
        assert_eq!(error(1e38, 4), DeviceError::NonFinite);
    }
}
