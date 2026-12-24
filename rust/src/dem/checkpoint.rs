//! Restart the DEM solver from the last published state. The spatial grid,
//! force accumulators and trial particles are rebuilt on the next step.

use super::boundary::{BoundaryEntry, BoundaryKind, PositionFunction, MAX_POSITION_SAMPLES};
use super::record::ContactRecord;
use super::{
    Acceleration, Cone, Contact, Cylinder, Dem, Friction, Integrator, Material, Mesh, Plane,
    Sphere, Surface, SurfaceCoefficients, MAX_BOUNDARIES, MAX_MESH_FACES, MAX_MESH_VERTICES,
};
use crate::archive::{Reader, Writer};
use crate::math::{Frame, Vec3};
use crate::surface::TriangleMesh;
use std::sync::Arc;

const TAG: [u8; 4] = *b"DEMS";
// Optional extensions in wire order. Boundary IDs must be known before DF01
// decodes contact history. Legacy records end immediately after the particles.
const PLANE_TAG: [u8; 4] = *b"DP01";
const PLANE_BYTES: usize = 13 * size_of::<f64>();
const CYLINDER_TAG: [u8; 4] = *b"DY01";
const CYLINDER_BYTES: usize = 11 * size_of::<f64>() + 1;
const CONE_TAG: [u8; 4] = *b"DC01";
const CONE_BYTES: usize = 12 * size_of::<f64>() + 1;
const SPHERE_TAG: [u8; 4] = *b"DS01";
const SPHERE_BYTES: usize = 17 * size_of::<f64>() + 2;
const MESH_TAG: [u8; 4] = *b"DM01";
const VERTEX_BYTES: usize = 3 * size_of::<f64>();
const FACE_BYTES: usize = 3 * size_of::<u32>();
// Mass, frame, velocity, spin, reaction force and torque, three u32
// counts and the smallest possible valid surface (one triangle).
const MIN_MESH_BYTES: usize =
    20 * size_of::<f64>() + 3 * size_of::<u32>() + 3 * VERTEX_BYTES + FACE_BYTES;
const MESH_ROLLING_TAG: [u8; 4] = *b"DR01";
const FRICTION_TAG: [u8; 4] = *b"DF01";
// Boundary IDs, switches, position functions and the motion of the box.
const BOUNDARY_TAG: [u8; 4] = *b"DB01";
// Kind, index, three flags and the origin, heights and rotation.
const ENTRY_BYTES: usize = 1 + 4 + 3 + 11 * size_of::<f64>() + 4;
const SAMPLE_BYTES: usize = 4 * size_of::<f64>();
// Recording flag, durations, accelerations, partner keys and records.
const CONTACT_STATE_TAG: [u8; 4] = *b"DK01";
// Coefficients set apart per surface, the mesh material and mesh adhesion.
const SURFACE_TAG: [u8; 4] = *b"DQ01";
const KEY_BYTES: usize = 1 + 2 * 4;
const RECORD_BYTES: usize = 2 * 4 + 1 + 15 * size_of::<f64>() + size_of::<f64>();
const FRICTION: u8 = 1;
const SPINS: u8 = 2;
const HISTORY: u8 = 4;
const ROLLING: u8 = 8;
const MATERIALS: u8 = 16;
const ATTRACTION: u8 = 32;
const INTEGRATOR: u8 = 64;
const FIXED: u8 = 128;
// Contact kind, two u32 indices and the world-space tangential displacement.
const CONTACT_BYTES: usize = 1 + 2 * 4 + 3 * 8;
const PARTICLE_BYTES: usize = 6 * size_of::<f64>();

fn next_tag(r: &mut Reader<'_>) -> Option<Option<[u8; 4]>> {
    if r.done() {
        return Some(None);
    }
    Some(Some([r.u8()?, r.u8()?, r.u8()?, r.u8()?]))
}

// Track cumulative limits independently of add_mesh so untrusted counts
// cannot drive allocations. The limits also bound this arithmetic on wasm32.
#[derive(Default)]
struct MeshBudget {
    vertices: usize,
    faces: usize,
}

impl MeshBudget {
    fn reserve(&mut self, vertices: usize, faces: usize) -> Option<usize> {
        if !(3..=MAX_MESH_VERTICES - self.vertices).contains(&vertices)
            || !(1..=MAX_MESH_FACES - self.faces).contains(&faces)
        {
            return None;
        }
        self.vertices += vertices;
        self.faces += faces;
        Some(vertices * VERTEX_BYTES + faces * FACE_BYTES)
    }
}

impl Dem {
    /// Save parameters, time, wall reactions and particles in stable ID order.
    /// Multi-step friction also preserves the previous contact displacements.
    /// Rolling resistance and attraction ratios are stored only when enabled.
    /// Material mode stores sphere and wall properties independently.
    /// Chung integration stores each particle's previous linear and angular
    /// acceleration. Fixed particles are listed in ascending order by ID.
    /// Each boundary stores geometry, motion and last reaction in ID order.
    /// Spheres retain both force and torque for the start of the next step.
    /// Meshes include their local geometry and prescribed world frames.
    /// Omitting boundaries, fixed particles and nondefault integrators
    /// preserves earlier formats.
    pub fn checkpoint(&self) -> Option<Vec<u8>> {
        let mut w = Writer::new(TAG);
        w.f64(self.radius)?;
        w.f64(self.mass)?;
        w.f64(self.stiffness)?;
        w.f64(self.damping)?;
        w.vec3(self.gravity)?;
        w.vec3(self.min)?;
        w.vec3(self.max)?;
        w.f64(self.time)?;
        for force in self.wall_forces {
            w.vec3(force)?;
        }
        w.usize(self.particles.len())?;
        for p in &self.particles {
            w.vec3(p.position)?;
            w.vec3(p.velocity)?;
        }
        self.write_boundaries(&mut w)?;
        if let Some(coefficient) = self.mesh_rolling {
            for byte in MESH_ROLLING_TAG {
                w.u8(byte)?;
            }
            w.f64(coefficient)?;
        }
        if !self.valid_motion_history()
            || self.spins.len() != self.particles.len()
            || (self.multi_step && self.friction.is_none() && self.materials.is_none())
            || (!self.multi_step && !self.history.is_empty())
        {
            return None;
        }
        let mut flags = 0;
        if self.friction.is_some() {
            flags |= FRICTION;
        }
        if let Some((_, coefficient)) = self.materials {
            if self.friction.is_some() || self.multi_step != (coefficient > 0.) {
                return None;
            }
            flags |= MATERIALS;
        }
        if self.spins.iter().any(|&spin| spin != Vec3::ZERO) {
            flags |= SPINS;
        }
        if self.multi_step {
            flags |= HISTORY;
        }
        if self.rolling != [0.; 2] {
            flags |= ROLLING;
        }
        if self.attraction != [0.; 2] {
            flags |= ATTRACTION;
        }
        if self.integrator != Integrator::CenteredDifference {
            flags |= INTEGRATOR;
        }
        let fixed_count = self.fixed.iter().filter(|&&fixed| fixed).count();
        if fixed_count != 0 {
            flags |= FIXED;
        }
        if flags != 0 {
            for byte in FRICTION_TAG {
                w.u8(byte)?;
            }
            w.u8(flags)?;
            if let Some(friction) = self.friction {
                w.f64(friction.coefficient)?;
                w.f64(friction.stiffness)?;
                w.f64(friction.damping)?;
            } else if let Some((materials, coefficient)) = self.materials {
                for material in materials {
                    w.f64(material.young)?;
                    w.f64(material.poisson)?;
                    w.f64(material.restitution)?;
                }
                w.f64(coefficient)?;
            }
            if flags & SPINS != 0 {
                for &spin in &self.spins {
                    w.vec3(spin)?;
                }
            }
            if self.multi_step {
                w.usize(self.history.len())?;
                for (&contact, &displacement) in &self.history {
                    write_key(&mut w, contact)?;
                    w.vec3(displacement)?;
                }
            }
            if flags & ROLLING != 0 {
                w.f64(self.rolling[0])?;
                w.f64(self.rolling[1])?;
            }
            if flags & ATTRACTION != 0 {
                w.f64(self.attraction[0])?;
                w.f64(self.attraction[1])?;
            }
            if flags & INTEGRATOR != 0 {
                w.u8(self.integrator as u8)?;
                for acceleration in &self.previous {
                    w.vec3(acceleration.linear)?;
                    w.vec3(acceleration.angular)?;
                }
            }
            if flags & FIXED != 0 {
                w.usize(fixed_count)?;
                for (id, &fixed) in self.fixed.iter().enumerate() {
                    if fixed {
                        w.usize(id)?;
                    }
                }
            }
        }
        self.write_surfaces(&mut w)?;
        self.write_boundary_state(&mut w)?;
        self.write_contact_state(&mut w)?;
        Some(w.finish())
    }

    /// Restore a complete DEM checkpoint. Particle overlap is legal, including
    /// overlap with a wall. Signed damping or adhesion can reverse wall reactions.
    pub fn from_checkpoint(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, TAG)?;
        let mut dem = Self::new(
            r.f64()?,
            r.f64()?,
            r.f64()?,
            r.f64()?,
            r.vec3()?,
            r.vec3()?,
            r.vec3()?,
        )?;
        dem.time = r.f64()?;
        if dem.time < 0.0 {
            return None;
        }
        for force in &mut dem.wall_forces {
            *force = r.vec3()?;
        }
        let count = r.count(PARTICLE_BYTES)?;
        if (count == 0 || dem.time == 0.0) && dem.wall_forces.iter().any(|&f| f != Vec3::ZERO) {
            return None;
        }
        dem.particles.try_reserve_exact(count).ok()?;
        dem.spins.try_reserve_exact(count).ok()?;
        dem.fixed.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            dem.add_particle(r.vec3()?, r.vec3()?)?;
        }
        let mut tag = next_tag(&mut r)?;
        if tag == Some(PLANE_TAG) {
            dem.read_planes(&mut r)?;
            tag = next_tag(&mut r)?;
        }
        if tag == Some(CYLINDER_TAG) {
            dem.read_cylinders(&mut r)?;
            tag = next_tag(&mut r)?;
        }
        if tag == Some(CONE_TAG) {
            dem.read_cones(&mut r)?;
            tag = next_tag(&mut r)?;
        }
        if tag == Some(SPHERE_TAG) {
            dem.read_spheres(&mut r)?;
            tag = next_tag(&mut r)?;
        }
        if tag == Some(MESH_TAG) {
            dem.read_meshes(&mut r)?;
            tag = next_tag(&mut r)?;
        }
        if tag == Some(MESH_ROLLING_TAG) {
            if !dem.set_mesh_rolling_resistance(Some(r.f64()?)) {
                return None;
            }
            tag = next_tag(&mut r)?;
        }
        if tag == Some(FRICTION_TAG) {
            let flags = r.u8()?;
            let multi_step = flags & HISTORY != 0;
            if flags == 0
                || (multi_step && flags & (FRICTION | MATERIALS) == 0)
                || (flags & FRICTION != 0 && flags & MATERIALS != 0)
            {
                return None;
            }
            if flags & FRICTION != 0 {
                let friction = Friction {
                    coefficient: r.f64()?,
                    stiffness: r.f64()?,
                    damping: r.f64()?,
                };
                let valid = if multi_step {
                    dem.set_multi_step_friction(friction)
                } else {
                    dem.set_friction(friction)
                };
                if !valid {
                    return None;
                }
            } else if flags & MATERIALS != 0 {
                let mut material = || {
                    Some(Material {
                        young: r.f64()?,
                        poisson: r.f64()?,
                        restitution: r.f64()?,
                    })
                };
                let sphere = material()?;
                let wall = material()?;
                let coefficient = r.f64()?;
                // Selecting a contact model resets shear history. Restore it
                // only after validating and applying the material parameters.
                if (coefficient > 0.) != multi_step || !dem.set_materials(sphere, wall, coefficient)
                {
                    return None;
                }
            }
            if flags & SPINS != 0 {
                let mut nonzero = false;
                for id in 0..count {
                    let spin = r.vec3()?;
                    nonzero |= spin != Vec3::ZERO;
                    if !dem.set_angular_velocity(id, spin) {
                        return None;
                    }
                }
                if !nonzero {
                    return None;
                }
            }
            if multi_step {
                dem.read_history(&mut r)?;
            }
            if flags & ROLLING != 0 {
                let pair = r.f64()?;
                let wall = r.f64()?;
                if (pair == 0. && wall == 0.) || !dem.set_rolling_resistance(pair, wall) {
                    return None;
                }
            }
            if flags & ATTRACTION != 0 {
                let pair = r.f64()?;
                let wall = r.f64()?;
                if (pair == 0. && wall == 0.) || !dem.set_attraction(pair, wall) {
                    return None;
                }
            }
            dem.read_motion(&mut r, flags)?;
            tag = next_tag(&mut r)?;
        }
        if tag == Some(SURFACE_TAG) {
            dem.read_surfaces(&mut r)?;
            tag = next_tag(&mut r)?;
        }
        if tag == Some(BOUNDARY_TAG) {
            dem.read_boundary_state(&mut r)?;
            tag = next_tag(&mut r)?;
        }
        if tag == Some(CONTACT_STATE_TAG) {
            dem.read_contact_state(&mut r)?;
            tag = next_tag(&mut r)?;
        }
        if tag.is_some() {
            return None;
        }
        // Before the first step only a contact history file gives shear
        // springs (Dem::read_contact_history), and it lists their contacts.
        if dem.time == 0. && !dem.history.is_empty() {
            let known: std::collections::BTreeSet<_> = dem.contact_keys.iter().collect();
            if dem.history.keys().any(|k| !known.contains(k)) {
                return None;
            }
        }
        // Reactions are accumulated across contacts with signed normal
        // damping. Opposing normal terms can cancel while shear remains.
        if dem.friction.is_none() && dem.materials.is_none() {
            for (i, force) in dem.wall_forces.iter().enumerate() {
                let axis = [Vec3::X, Vec3::Y, Vec3::Z][i / 2];
                if force.cross(axis) != Vec3::ZERO {
                    return None;
                }
            }
        }
        r.done().then_some(dem)
    }

    fn valid_reaction(&self, force: Vec3) -> bool {
        // Reader and Writer require every scalar to be finite. A summed
        // reaction on an oblique plane can round differently per component.
        force == Vec3::ZERO || (self.time > 0. && !self.particles.is_empty())
    }

    fn write_boundaries(&self, w: &mut Writer) -> Option<()> {
        if self.boundary_count() > MAX_BOUNDARIES {
            return None;
        }
        self.write_section(
            w,
            PLANE_TAG,
            &self.planes,
            &self.plane_forces,
            None,
            |w, p| {
                if (p.normal.norm() - 1.).abs() > 1e-12 {
                    return None;
                }
                w.vec3(p.position)?;
                w.vec3(p.normal)?;
                w.vec3(p.velocity)?;
                w.f64(p.spin)
            },
        )?;
        self.write_section(
            w,
            CYLINDER_TAG,
            &self.cylinders,
            &self.cylinder_forces,
            None,
            |w, c| {
                if c.radius <= 0. {
                    return None;
                }
                w.vec3(c.center)?;
                w.f64(c.radius)?;
                w.bool(c.outward)?;
                w.vec3(c.velocity)?;
                w.f64(c.spin)
            },
        )?;
        self.write_section(w, CONE_TAG, &self.cones, &self.cone_forces, None, |w, c| {
            if c.slope == 0. || c.hmin >= c.hmax {
                return None;
            }
            w.vec3(c.tip)?;
            w.f64(c.slope)?;
            w.f64(c.hmin)?;
            w.f64(c.hmax)?;
            w.bool(c.outward)?;
            w.vec3(c.velocity)
        })?;
        self.write_section(
            w,
            SPHERE_TAG,
            &self.spheres,
            &self.sphere_forces,
            Some(&self.sphere_torques),
            |w, s| {
                if s.radius <= 0. || s.mass <= 0. {
                    return None;
                }
                w.vec3(s.center)?;
                w.f64(s.radius)?;
                w.f64(s.mass)?;
                w.vec3(s.velocity)?;
                w.vec3(s.angular_velocity)?;
                w.bool(s.outward)?;
                w.bool(s.fixed)
            },
        )?;
        let mut budget = MeshBudget::default();
        self.write_section(
            w,
            MESH_TAG,
            &self.meshes,
            &self.mesh_forces,
            Some(&self.mesh_torques),
            |w, mesh| {
                if mesh.mass <= 0. || (mesh.frame.rotation.norm() - 1.).abs() > 1e-14 {
                    return None;
                }
                let vertices = mesh.surface.vertices();
                let faces = mesh.surface.faces();
                let bytes = budget.reserve(vertices.len(), faces.len())?;
                w.f64(mesh.mass)?;
                w.vec3(mesh.frame.position)?;
                w.quat(mesh.frame.rotation)?;
                w.vec3(mesh.velocity)?;
                w.vec3(mesh.angular_velocity)?;
                w.usize(vertices.len())?;
                w.usize(faces.len())?;
                w.usize(bytes)?;
                for &vertex in vertices {
                    w.vec3(vertex)?;
                }
                for face in faces {
                    for &index in face {
                        w.usize(index)?;
                    }
                }
                Some(())
            },
        )
    }

    fn write_section<T>(
        &self,
        w: &mut Writer,
        tag: [u8; 4],
        shapes: &[T],
        forces: &[Vec3],
        torques: Option<&[Vec3]>,
        mut write: impl FnMut(&mut Writer, &T) -> Option<()>,
    ) -> Option<()> {
        if shapes.len() != forces.len() || torques.is_some_and(|t| t.len() != shapes.len()) {
            return None;
        }
        if shapes.is_empty() {
            return Some(());
        }
        for byte in tag {
            w.u8(byte)?;
        }
        w.usize(shapes.len())?;
        for (id, (shape, &force)) in shapes.iter().zip(forces).enumerate() {
            if !self.valid_reaction(force) {
                return None;
            }
            write(w, shape)?;
            w.vec3(force)?;
            if let Some(torques) = torques {
                if !self.valid_reaction(torques[id]) {
                    return None;
                }
                w.vec3(torques[id])?;
            }
        }
        Some(())
    }

    fn read_planes(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let count = r.count(PLANE_BYTES)?;
        if !(1..=MAX_BOUNDARIES).contains(&count) {
            return None;
        }
        for _ in 0..count {
            let plane = Plane {
                position: r.vec3()?,
                normal: r.vec3()?,
                velocity: r.vec3()?,
                spin: r.f64()?,
            };
            let force = r.vec3()?;
            if (plane.normal.norm() - 1.).abs() > 1e-12 || !self.valid_reaction(force) {
                return None;
            }
            // Re-normalizing would perturb an exact restart.
            self.planes.push(plane);
            self.plane_forces.push(force);
            self.register_boundary(BoundaryKind::Plane(self.planes.len() - 1));
        }
        Some(())
    }

    fn read_cylinders(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let count = r.count(CYLINDER_BYTES)?;
        if !(1..=MAX_BOUNDARIES - self.planes.len()).contains(&count) {
            return None;
        }
        for _ in 0..count {
            let id = self.add_cylinder(Cylinder {
                center: r.vec3()?,
                radius: r.f64()?,
                outward: r.bool()?,
                velocity: r.vec3()?,
                spin: r.f64()?,
            })?;
            let force = r.vec3()?;
            if !self.valid_reaction(force) {
                return None;
            }
            self.cylinder_forces[id] = force;
        }
        Some(())
    }

    fn read_cones(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let count = r.count(CONE_BYTES)?;
        let remaining = MAX_BOUNDARIES - self.planes.len() - self.cylinders.len();
        if !(1..=remaining).contains(&count) {
            return None;
        }
        for _ in 0..count {
            let id = self.add_cone(Cone {
                tip: r.vec3()?,
                slope: r.f64()?,
                hmin: r.f64()?,
                hmax: r.f64()?,
                outward: r.bool()?,
                velocity: r.vec3()?,
            })?;
            let force = r.vec3()?;
            if !self.valid_reaction(force) {
                return None;
            }
            self.cone_forces[id] = force;
        }
        Some(())
    }

    fn read_spheres(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let count = r.count(SPHERE_BYTES)?;
        if !(1..=MAX_BOUNDARIES - self.boundary_count()).contains(&count) {
            return None;
        }
        for _ in 0..count {
            let id = self.add_sphere(Sphere {
                center: r.vec3()?,
                radius: r.f64()?,
                mass: r.f64()?,
                velocity: r.vec3()?,
                angular_velocity: r.vec3()?,
                outward: r.bool()?,
                fixed: r.bool()?,
            })?;
            let force = r.vec3()?;
            let torque = r.vec3()?;
            if !self.valid_reaction(force) || !self.valid_reaction(torque) {
                return None;
            }
            self.sphere_forces[id] = force;
            self.sphere_torques[id] = torque;
        }
        Some(())
    }

    fn read_meshes(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let count = r.count(MIN_MESH_BYTES)?;
        if !(1..=MAX_BOUNDARIES - self.boundary_count()).contains(&count) {
            return None;
        }
        let mut budget = MeshBudget::default();
        for _ in 0..count {
            let mass = r.f64()?;
            // Reject corrupt rotations before add_mesh can normalize them.
            let frame = Frame {
                position: r.vec3()?,
                rotation: r.quat()?,
            };
            if mass <= 0. || (frame.rotation.norm() - 1.).abs() > 1e-14 {
                return None;
            }
            let velocity = r.vec3()?;
            let angular_velocity = r.vec3()?;
            let nv = r.usize()?;
            let nf = r.usize()?;
            let bytes = budget.reserve(nv, nf)?;
            if r.count(1)? != bytes {
                return None;
            }
            let mut vertices = Vec::new();
            vertices.try_reserve_exact(nv).ok()?;
            for _ in 0..nv {
                vertices.push(r.vec3()?);
            }
            let mut faces = Vec::new();
            faces.try_reserve_exact(nf).ok()?;
            for _ in 0..nf {
                faces.push([r.usize()?, r.usize()?, r.usize()?]);
            }
            let force = r.vec3()?;
            let torque = r.vec3()?;
            if !self.valid_reaction(force) || !self.valid_reaction(torque) {
                return None;
            }
            let surface = Arc::new(TriangleMesh::new(vertices, faces).ok()?);
            let id = self.add_mesh(Mesh {
                surface,
                mass,
                frame,
                velocity,
                angular_velocity,
            })?;
            self.mesh_forces[id] = force;
            self.mesh_torques[id] = torque;
        }
        Some(())
    }

    fn valid_motion_history(&self) -> bool {
        if self.fixed.len() != self.particles.len() {
            return false;
        }
        // A fixed pair is excluded from the solver, so it cannot retain
        // a tangential displacement. Check after decoding the fixed IDs.
        for &contact in self.history.keys() {
            match contact {
                Contact::Pair(a, b)
                    if a < b && b < self.fixed.len() && !(self.fixed[a] && self.fixed[b]) => {}
                Contact::Wall(i, w)
                    if i < self.fixed.len() && w < self.wall_forces.len() + self.planes.len() => {}
                Contact::Cylinder(i, id) if i < self.fixed.len() && id < self.cylinders.len() => {}
                Contact::Sphere(i, id) if i < self.fixed.len() && id < self.spheres.len() => {}
                Contact::Mesh(i, id) if i < self.fixed.len() && id < self.meshes.len() => {}
                _ => return false,
            }
        }
        if self.integrator != Integrator::Chung {
            return self.previous.is_empty();
        }
        self.previous.len() == self.particles.len()
            && self
                .previous
                .iter()
                .zip(&self.fixed)
                .all(|(a, &fixed)| (!fixed && self.time > 0.) || *a == Acceleration::default())
    }

    fn read_motion(&mut self, r: &mut Reader<'_>, flags: u8) -> Option<()> {
        let n = self.particles.len();
        if flags & INTEGRATOR != 0 {
            let integrator = Integrator::try_from(r.u8()?).ok()?;
            if integrator == Integrator::CenteredDifference {
                return None; // Default mode is encoded by omitting the flag.
            }
            if integrator == Integrator::Chung {
                self.previous.try_reserve_exact(n).ok()?;
                for _ in 0..n {
                    self.previous.push(Acceleration {
                        linear: r.vec3()?,
                        angular: r.vec3()?,
                    });
                }
            }
            self.integrator = integrator;
        }
        if flags & FIXED != 0 {
            let count = r.count(size_of::<u32>())?;
            if count == 0 || count > n {
                return None;
            }
            // Restore directly so changing mobility cannot reset the saved
            // contact displacements or mask a nonzero fixed acceleration.
            let mut last = None;
            for _ in 0..count {
                let id = r.usize()?;
                if id >= n || last.is_some_and(|prev| prev >= id) {
                    return None;
                }
                self.fixed[id] = true;
                last = Some(id);
            }
        }
        self.valid_motion_history().then_some(())
    }

    // The state of [super::boundary], written only when it differs from that
    // of a system rebuilt from the boundary sections.
    fn write_boundary_state(&self, w: &mut Writer) -> Option<()> {
        let kinds = (0..self.planes.len())
            .map(BoundaryKind::Plane)
            .chain((0..self.cylinders.len()).map(BoundaryKind::Cylinder))
            .chain((0..self.cones.len()).map(BoundaryKind::Cone))
            .chain((0..self.spheres.len()).map(BoundaryKind::Sphere));
        let canonical: Vec<_> = kinds.filter_map(|k| self.new_entry(k)).collect();
        let same = |a: &BoundaryEntry, b: &BoundaryEntry| {
            a.kind == b.kind
                && a.active == b.active
                && a.tracked == b.tracked
                && a.offset.is_zero()
                && a.rotation.is_none()
        };
        let plain = self.boundaries.len() == canonical.len()
            && self
                .boundaries
                .iter()
                .zip(&canonical)
                .all(|(a, b)| same(a, b))
            && self.box_fixed
            && self.box_motion.is_zero()
            && self.box_velocity == Vec3::ZERO
            && self.box_rest == [self.min, self.max]
            && !self.compiled_quirks;
        if plain {
            return Some(());
        }
        for byte in BOUNDARY_TAG {
            w.u8(byte)?;
        }
        let samples = |w: &mut Writer, f: &PositionFunction| -> Option<()> {
            let list = f.samples()?;
            w.usize(list.len())?;
            for (t, p) in list {
                w.f64(t)?;
                w.vec3(p)?;
            }
            Some(())
        };
        w.usize(self.boundaries.len())?;
        for e in &self.boundaries {
            let (kind, index) = match e.kind {
                BoundaryKind::Plane(k) => (0, k),
                BoundaryKind::Cylinder(k) => (1, k),
                BoundaryKind::Cone(k) => (2, k),
                BoundaryKind::Sphere(k) => (3, k),
                BoundaryKind::Wall(_) => return None,
            };
            w.u8(kind)?;
            w.usize(index)?;
            w.bool(e.active)?;
            w.bool(e.tracked)?;
            w.bool(e.rotation.is_some())?;
            w.vec3(e.origin)?;
            w.f64(e.heights[0])?;
            w.f64(e.heights[1])?;
            let (center, omega) = e.rotation.unwrap_or((Vec3::ZERO, Vec3::ZERO));
            w.vec3(center)?;
            w.vec3(omega)?;
            samples(w, &e.offset)?;
        }
        w.bool(self.box_fixed)?;
        w.bool(self.compiled_quirks)?;
        w.vec3(self.box_rest[0])?;
        w.vec3(self.box_rest[1])?;
        w.vec3(self.box_velocity)?;
        samples(w, &self.box_motion)
    }

    fn read_boundary_state(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let samples = |r: &mut Reader<'_>| -> Option<PositionFunction> {
            let count = r.count(SAMPLE_BYTES)?;
            if count == 0 {
                return Some(PositionFunction::Zero);
            }
            if count > MAX_POSITION_SAMPLES {
                return None;
            }
            let mut list = Vec::new();
            list.try_reserve_exact(count).ok()?;
            for _ in 0..count {
                list.push((r.f64()?, r.vec3()?));
            }
            PositionFunction::table(&list)
        };
        let count = r.count(ENTRY_BYTES)?;
        if count != self.boundaries.len() {
            return None;
        }
        let mut entries = Vec::with_capacity(count);
        for _ in 0..count {
            let kind = r.u8()?;
            let index = r.usize()?;
            let kind = match kind {
                0 if index < self.planes.len() => BoundaryKind::Plane(index),
                1 if index < self.cylinders.len() => BoundaryKind::Cylinder(index),
                2 if index < self.cones.len() => BoundaryKind::Cone(index),
                3 if index < self.spheres.len() => BoundaryKind::Sphere(index),
                _ => return None,
            };
            let mut e = BoundaryEntry::new(kind, Vec3::ZERO, [0.; 2]);
            e.active = r.bool()?;
            e.tracked = r.bool()?;
            let rotation = r.bool()?;
            e.origin = r.vec3()?;
            e.heights = [r.f64()?, r.f64()?];
            let (center, omega) = (r.vec3()?, r.vec3()?);
            if !e.origin.is_finite()
                || !e.heights.iter().all(|h| h.is_finite())
                || !center.is_finite()
                || !omega.is_finite()
                || (!rotation && (center != Vec3::ZERO || omega != Vec3::ZERO))
                || (rotation && !matches!(kind, BoundaryKind::Plane(_)))
                || entries.iter().any(|x: &BoundaryEntry| x.kind == kind)
            {
                return None;
            }
            e.rotation = rotation.then_some((center, omega));
            e.offset = samples(r)?;
            entries.push(e);
        }
        let fixed = r.bool()?;
        let quirks = r.bool()?;
        let rest = [r.vec3()?, r.vec3()?];
        let velocity = r.vec3()?;
        let motion = samples(r)?;
        if !rest.iter().all(|v| v.is_finite()) || !velocity.is_finite() {
            return None;
        }
        self.boundaries = entries;
        self.box_fixed = fixed;
        self.compiled_quirks = quirks;
        self.box_rest = rest;
        self.box_velocity = velocity;
        self.box_motion = motion;
        Some(())
    }

    // A contact key of this system: kind, two indices.
    fn read_key(&self, r: &mut Reader<'_>) -> Option<Contact> {
        let n = self.particles.len();
        let walls = self.wall_forces.len() + self.planes.len();
        let kind = r.u8()?;
        let a = r.usize()?;
        let b = r.usize()?;
        Some(match kind {
            0 if a < b && b < n => Contact::Pair(a, b),
            1 if a < n && b < walls => Contact::Wall(a, b),
            2 if a < n && b < self.cylinders.len() => Contact::Cylinder(a, b),
            3 if a < n && b < self.spheres.len() => Contact::Sphere(a, b),
            4 if a < n && b < self.meshes.len() => Contact::Mesh(a, b),
            _ => return None,
        })
    }

    // Flags 1: three surfaces of six coefficients; 2: the mesh material;
    // 4: the mesh adhesion ratio; 8: mesh collision off; 16: verbosity,
    // mesh verbosity, output mode and output flags; 32: the fixed step size;
    // 64: the largest safe velocity.
    // Written only when one differs from the default.
    fn write_surfaces(&self, w: &mut Writer) -> Option<()> {
        let flags = u8::from(self.surfaces.is_some())
            | u8::from(self.mesh_material.is_some()) << 1
            | u8::from(self.mesh_adhesion.is_some()) << 2
            | u8::from(!self.mesh_collision) << 3
            | u8::from(self.output != super::output::OutputSettings::default()) << 4
            | u8::from(self.fixed_step != 1e-4) << 5
            | u8::from(self.max_safe_velocity != f64::INFINITY) << 6;
        if flags == 0 {
            return Some(());
        }
        for byte in SURFACE_TAG {
            w.u8(byte)?;
        }
        w.u8(flags)?;
        for c in self.surfaces.iter().flatten() {
            for v in [
                c.normal_stiffness,
                c.normal_damping,
                c.friction,
                c.tangential_stiffness,
                c.tangential_damping,
                c.spinning,
            ] {
                w.f64(v)?;
            }
        }
        if let Some(m) = self.mesh_material {
            for v in [m.young, m.poisson, m.restitution] {
                w.f64(v)?;
            }
        }
        if let Some(ratio) = self.mesh_adhesion {
            w.f64(ratio)?;
        }
        if flags & 16 != 0 {
            let o = &self.output;
            for v in [o.verbosity as u8, o.mesh_verbosity as u8, o.mode as u8] {
                w.u8(v)?;
            }
            w.usize(o.flags as usize)?;
        }
        if flags & 32 != 0 {
            w.f64(self.fixed_step_size())?;
        }
        if flags & 64 != 0 {
            w.f64(self.max_safe_velocity)?;
        }
        Some(())
    }

    fn read_surfaces(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let flags = r.u8()?;
        if flags == 0 || flags > 127 {
            return None;
        }
        self.mesh_collision = flags & 8 == 0;
        if flags & 1 != 0 {
            for surface in [Surface::Pair, Surface::Wall, Surface::Mesh] {
                let c = SurfaceCoefficients {
                    normal_stiffness: r.f64()?,
                    normal_damping: r.f64()?,
                    friction: r.f64()?,
                    tangential_stiffness: r.f64()?,
                    tangential_damping: r.f64()?,
                    spinning: r.f64()?,
                };
                if !self.set_surface_coefficients(surface, c) {
                    return None;
                }
            }
        }
        if flags & 2 != 0 {
            let material = Material {
                young: r.f64()?,
                poisson: r.f64()?,
                restitution: r.f64()?,
            };
            if !self.set_mesh_material(Some(material)) {
                return None;
            }
        }
        if flags & 4 != 0 && !self.set_mesh_adhesion(Some(r.f64()?)) {
            return None;
        }
        if flags & 16 != 0 {
            use super::output::{MeshVerbosity, OutputMode, Verbosity};
            let verbosity = [Verbosity::Quiet, Verbosity::Info, Verbosity::Metrics];
            let mesh = [MeshVerbosity::Quiet, MeshVerbosity::Info];
            let modes = [
                OutputMode::Csv,
                OutputMode::Binary,
                OutputMode::Hdf5,
                OutputMode::None,
            ];
            self.set_verbosity(*verbosity.get(usize::from(r.u8()?))?);
            self.set_mesh_verbosity(*mesh.get(usize::from(r.u8()?))?);
            self.set_output_mode(*modes.get(usize::from(r.u8()?))?);
            if !self.set_output_flags(u32::try_from(r.usize()?).ok()?) {
                return None;
            }
        }
        if flags & 32 != 0 && !self.set_fixed_step_size(r.f64()?) {
            return None;
        }
        if flags & 64 != 0 && !self.set_max_safe_velocity(r.f64()?) {
            return None;
        }
        Some(())
    }

    // The contact state of the last step: recording flag, durations of the
    // material-based law, accelerations, partner keys and records.
    fn write_contact_state(&self, w: &mut Writer) -> Option<()> {
        if !self.recording
            && self.durations.is_empty()
            && self.accelerations.is_empty()
            && self.contact_keys.is_empty()
            && self.records.is_empty()
        {
            return Some(());
        }
        for byte in CONTACT_STATE_TAG {
            w.u8(byte)?;
        }
        w.bool(self.recording)?;
        w.usize(self.durations.len())?;
        for (&key, &duration) in &self.durations {
            write_key(w, key)?;
            w.f64(duration)?;
        }
        w.usize(self.accelerations.len())?;
        for &a in &self.accelerations {
            w.vec3(a)?;
        }
        w.usize(self.contact_keys.len())?;
        for &key in &self.contact_keys {
            write_key(w, key)?;
        }
        w.usize(self.records.len())?;
        for r in &self.records {
            w.usize(r.particle)?;
            w.usize(r.partner)?;
            w.bool(r.boundary)?;
            for v in [
                r.normal_force,
                r.tangential_force,
                r.tangential_displacement,
                r.rolling_torque,
                r.rolling_velocity,
            ] {
                w.vec3(v)?;
            }
            w.f64(r.collision_time)?;
        }
        Some(())
    }

    fn read_contact_state(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let n = self.particles.len();
        self.recording = r.bool()?;
        let count = r.count(KEY_BYTES + 8)?;
        for _ in 0..count {
            let key = self.read_key(r)?;
            let duration = r.f64()?;
            if !duration.is_finite()
                || duration <= 0.
                || self.durations.insert(key, duration).is_some()
            {
                return None;
            }
        }
        let count = r.count(24)?;
        if count != 0 && count != n {
            return None;
        }
        self.accelerations.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            let a = r.vec3()?;
            if !a.is_finite() {
                return None;
            }
            self.accelerations.push(a);
        }
        let count = r.count(KEY_BYTES)?;
        self.contact_keys.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            let key = self.read_key(r)?;
            self.contact_keys.push(key);
        }
        let count = r.count(RECORD_BYTES)?;
        self.records.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            let particle = r.usize()?;
            let partner = r.usize()?;
            let boundary = r.bool()?;
            let mut v = [Vec3::ZERO; 5];
            for x in &mut v {
                *x = r.vec3()?;
            }
            let collision_time = r.f64()?;
            if particle >= n
                || (!boundary && partner >= n)
                || (boundary && partner >= self.boundary_id_count())
                || !v.iter().all(|x| x.is_finite())
                || !collision_time.is_finite()
            {
                return None;
            }
            self.records.push(ContactRecord {
                particle,
                partner,
                boundary,
                normal_force: v[0],
                tangential_force: v[1],
                tangential_displacement: v[2],
                rolling_torque: v[3],
                rolling_velocity: v[4],
                collision_time,
            });
        }
        Some(())
    }

    fn read_history(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let count = r.count(CONTACT_BYTES)?;
        let n = self.particles.len();
        // One shear slot per grain and boundary, except cones which store none.
        let walls = self.wall_forces.len() + self.planes.len();
        // Archive counts are u32. Widen before multiplying on wasm32.
        let particles = n as u64;
        let limit = particles * particles.saturating_sub(1) / 2
            + (walls + self.cylinders.len() + self.spheres.len() + self.meshes.len()) as u64
                * particles;
        if count as u64 > limit {
            return None;
        }
        for _ in 0..count {
            let contact = self.read_key(r)?;
            // Require the writer's strict BTreeMap order, including across
            // contact kinds. Geometry may already have separated this step.
            if self
                .history
                .last_key_value()
                .is_some_and(|(last, _)| last >= &contact)
            {
                return None;
            }
            self.history.insert(contact, r.vec3()?);
        }
        Some(())
    }
}

fn write_key(w: &mut Writer, contact: Contact) -> Option<()> {
    let (kind, a, b) = match contact {
        Contact::Pair(i, j) => (0, i, j),
        Contact::Wall(i, wall) => (1, i, wall),
        Contact::Cylinder(i, id) => (2, i, id),
        Contact::Sphere(i, id) => (3, i, id),
        Contact::Mesh(i, id) => (4, i, id),
    };
    w.u8(kind)?;
    w.usize(a)?;
    w.usize(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    const CORNER: Vec3 = Vec3::new(5., 5., 5.);

    fn setup() -> Dem {
        Dem::new(1., 2., 100., 4., -Vec3::Z, -CORNER, CORNER).unwrap()
    }

    const CONTACT: Friction = Friction {
        coefficient: 0.5,
        stiffness: 50.,
        damping: 5.,
    };

    fn legacy_particle() -> Writer {
        legacy(1, 0.)
    }

    fn legacy(count: usize, time: f64) -> Writer {
        let mut w = Writer::new(TAG);
        for value in [1., 2., 100., 4.] {
            w.f64(value).unwrap();
        }
        w.vec3(-Vec3::Z).unwrap();
        w.vec3(-CORNER).unwrap();
        w.vec3(CORNER).unwrap();
        w.f64(time).unwrap();
        for _ in 0..6 {
            w.vec3(Vec3::ZERO).unwrap();
        }
        w.usize(count).unwrap();
        for i in 0..count {
            w.vec3(Vec3::X * (1. - 3. * i as f64)).unwrap();
            w.vec3(Vec3::Y).unwrap();
        }
        w
    }

    #[test]
    fn legacy_bytes_and_independent_friction_or_spin_records() {
        let legacy = legacy_particle().finish();
        let dem = Dem::from_checkpoint(&legacy).unwrap();
        assert_eq!(dem.spins, [Vec3::ZERO]);
        assert!(dem.friction.is_none());
        assert_eq!(dem.checkpoint().unwrap(), legacy);

        for friction in [false, true] {
            let mut dem = setup();
            dem.add_particle(Vec3::X, Vec3::Y).unwrap();
            if friction {
                assert!(dem.set_friction(CONTACT));
            } else {
                assert!(dem.set_angular_velocity(0, -Vec3::Z));
            }
            let bytes = dem.checkpoint().unwrap();
            assert_eq!(&bytes[..legacy.len() - 4], &legacy[..legacy.len() - 4]);
            let restored = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.spins, dem.spins);
            assert_eq!(restored.friction.is_some(), friction);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
        }
    }

    #[test]
    fn frictional_wall_reaction_and_rotating_particles_replay() {
        let mut dem = setup();
        assert!(dem.set_friction(CONTACT));
        dem.add_particle(Vec3::X * 4.25, Vec3::Y).unwrap();
        dem.add_particle(Vec3::X * 2.5, Vec3::ZERO).unwrap();
        assert!(dem.set_angular_velocity(1, Vec3::Z * 2.));
        dem.step(0.001).unwrap();
        assert_ne!(dem.wall_forces[1].y, 0.);
        let saved = dem.checkpoint().unwrap();
        let mut restored = Dem::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.wall_forces, dem.wall_forces);
        assert_eq!(restored.spins, dem.spins);
        for _ in 0..10 {
            dem.step(0.001).unwrap();
            restored.step(0.001).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    const SPHERE: Material = Material {
        young: 1e5,
        poisson: 0.25,
        restitution: 0.8,
    };
    const WALL: Material = Material {
        young: 2e5,
        poisson: 0.3,
        restitution: 0.9,
    };

    #[test]
    fn material_mode_replays_with_and_without_friction() {
        for coefficient in [0., 0.45] {
            let mut dem = setup();
            assert!(dem.set_materials(SPHERE, WALL, coefficient));
            assert!(dem.set_rolling_resistance(0.02, 0.03));
            dem.add_particle(Vec3::X * 4.05, Vec3::Y).unwrap();
            dem.add_particle(Vec3::X * 2.1, Vec3::ZERO).unwrap();
            dem.step(1e-5).unwrap();
            let bytes = dem.checkpoint().unwrap();
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert!(restored.friction.is_none());
            let ([sphere, wall], mu) = restored.materials.unwrap();
            assert_eq!(
                (sphere.young, wall.young, mu),
                (SPHERE.young, WALL.young, coefficient)
            );
            assert_eq!(restored.multi_step, coefficient > 0.);
            assert_eq!(restored.history, dem.history);
            assert_eq!(restored.history.is_empty(), coefficient == 0.);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            for _ in 0..4 {
                dem.step(1e-5).unwrap();
                restored.step(1e-5).unwrap();
                assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
            }
        }
    }

    #[test]
    fn changing_to_frictionless_material_preserves_last_shear_reaction() {
        let mut dem = setup();
        assert!(dem.set_friction(CONTACT));
        dem.add_particle(Vec3::X * 4.25, Vec3::Y).unwrap();
        dem.step(0.001).unwrap();
        assert_ne!(dem.wall_forces[1].y, 0.);
        assert!(dem.set_materials(SPHERE, WALL, 0.));
        let restored = Dem::from_checkpoint(&dem.checkpoint().unwrap()).unwrap();
        assert_eq!(restored.wall_forces, dem.wall_forces);
    }

    #[test]
    fn rejects_conflicting_material_flags_and_invalid_values() {
        let record = |flags, young, poisson, mu| {
            let mut w = legacy_particle();
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(flags).unwrap();
            for x in [young, 0.25, 0.8, 2e5, poisson, 0.9, mu] {
                w.f64(x).unwrap();
            }
            if flags & HISTORY != 0 {
                w.usize(0).unwrap();
            }
            w.finish()
        };
        let valid = record(MATERIALS, 1e5, 0.3, 0.);
        assert_eq!(
            Dem::from_checkpoint(&valid).unwrap().checkpoint().unwrap(),
            valid
        );
        for bytes in [
            record(MATERIALS | FRICTION, 1e5, 0.3, 0.),
            record(MATERIALS | HISTORY, 1e5, 0.3, 0.),
            record(MATERIALS, 1e5, 0.3, 0.5),
            record(MATERIALS, 1e5, 0.3, -1.),
            record(MATERIALS, 0., 0.3, 0.),
            record(MATERIALS, 1e5, 2., 0.),
        ] {
            assert!(Dem::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn explicit_mesh_rolling_survives_wall_changes_and_legacy_round_trips() {
        let legacy = legacy_particle().finish();
        for coefficient in [0., 0.125, f64::MIN_POSITIVE] {
            let mut dem = Dem::from_checkpoint(&legacy).unwrap();
            assert_eq!(dem.mesh_rolling, None);
            assert!(dem.set_mesh_rolling_resistance(Some(coefficient)));
            // Identical values must remain independently configurable.
            assert!(dem.set_rolling_resistance(0., coefficient));
            let bytes = dem.checkpoint().unwrap();
            let start = legacy.len() - 4;
            assert_eq!(&bytes[start..start + 4], b"DR01");
            assert_eq!(&bytes[start + 4..start + 12], &coefficient.to_le_bytes());
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert!(restored.set_rolling_resistance(0., 0.25));
            assert_eq!(restored.mesh_rolling, Some(coefficient));
            assert!(restored.set_mesh_rolling_resistance(None));
            assert!(restored.set_rolling_resistance(0., 0.));
            assert_eq!(restored.checkpoint().unwrap(), legacy);
        }
    }

    #[test]
    fn malformed_mesh_rolling_records_fail_with_valid_checksums() {
        let record = |coefficients: &[f64]| {
            let mut w = legacy_particle();
            for &x in coefficients {
                for byte in *b"DR01" {
                    w.u8(byte).unwrap();
                }
                for byte in x.to_le_bytes() {
                    w.u8(byte).unwrap();
                }
            }
            w.finish()
        };
        for invalid in [f64::NAN, f64::INFINITY, -0.1] {
            assert!(Dem::from_checkpoint(&record(&[invalid])).is_none());
        }
        assert!(Dem::from_checkpoint(&record(&[0., 0.1])).is_none());
        let mut truncated = legacy_particle();
        for byte in *b"DR01" {
            truncated.u8(byte).unwrap();
        }
        assert!(Dem::from_checkpoint(&truncated.finish()).is_none());
    }

    #[test]
    fn rolling_only_extension_can_be_removed_without_changing_legacy_bytes() {
        let legacy = legacy_particle().finish();
        for [pair, wall] in [[0.12, 0.], [0., 0.34]] {
            let mut dem = Dem::from_checkpoint(&legacy).unwrap();
            assert!(dem.set_rolling_resistance(pair, wall));
            let bytes = dem.checkpoint().unwrap();
            assert_eq!(&bytes[legacy.len() - 4..legacy.len() + 1], b"DF01\x08");
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert!(restored.friction.is_none());
            assert_eq!(restored.rolling, [pair, wall]);
            assert!(restored.set_rolling_resistance(0., 0.));
            assert_eq!(restored.checkpoint().unwrap(), legacy);
        }
    }

    #[test]
    fn attraction_extension_is_optional_and_changes_are_atomic() {
        let legacy = legacy_particle().finish();
        for [pair, wall] in [[2., 0.], [0., 3.], [2., 3.]] {
            let mut dem = Dem::from_checkpoint(&legacy).unwrap();
            assert!(dem.set_attraction(pair, wall));
            let bytes = dem.checkpoint().unwrap();
            assert_eq!(&bytes[legacy.len() - 4..legacy.len() + 1], b"DF01\x20");
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.attraction, [pair, wall]);
            for invalid in [-1., f64::INFINITY, f64::NAN] {
                assert!(!restored.set_attraction(invalid, 0.));
                assert!(!restored.set_attraction(0., invalid));
            }
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            assert!(restored.set_attraction(0., 0.));
            assert_eq!(restored.checkpoint().unwrap(), legacy);
        }
    }

    #[test]
    fn attraction_replays_with_material_friction_and_rolling() {
        let mut dem = setup();
        assert!(dem.set_materials(SPHERE, WALL, 0.4));
        assert!(dem.set_rolling_resistance(0.02, 0.03));
        dem.add_particle(Vec3::X * 4.05, Vec3::Y).unwrap();
        dem.add_particle(Vec3::X * 2.1, Vec3::ZERO).unwrap();
        assert!(dem.set_angular_velocity(0, Vec3::Z));
        let mut plain = dem.clone();
        assert!(dem.set_attraction(2., 3.));
        let dt = 1e-5;
        dem.step(dt).unwrap();
        plain.step(dt).unwrap();
        // Particle 1 is pulled towards particle 0. The upper wall
        // reaction drops by three weights. Neither changes contact torque.
        let change = dem.particles()[1].velocity - plain.particles()[1].velocity;
        assert!((change - 2. * dt * Vec3::X).norm() < 1e-12);
        assert!((dem.wall_forces()[1] - plain.wall_forces()[1] + 6. * Vec3::X).norm() < 1e-12);
        assert_eq!(dem.spins, plain.spins);
        assert_eq!(dem.history, plain.history);
        let saved = dem.checkpoint().unwrap();
        let mut copy = Dem::from_checkpoint(&saved).unwrap();
        for _ in 0..5 {
            dem.step(dt).unwrap();
            copy.step(dt).unwrap();
            assert_eq!(copy.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    #[test]
    fn rolling_replays_with_and_without_tangential_history() {
        for history in [false, true] {
            let mut dem = setup();
            if history {
                assert!(dem.set_multi_step_friction(CONTACT));
            }
            assert!(dem.set_rolling_resistance(0.02, 0.03));
            dem.add_particle(Vec3::X * 4.25, Vec3::Y).unwrap();
            dem.add_particle(Vec3::X * 2.5, Vec3::ZERO).unwrap();
            assert!(dem.set_angular_velocity(0, Vec3::Z));
            dem.step(0.001).unwrap();
            let bytes = dem.checkpoint().unwrap();
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.rolling, [0.02, 0.03]);
            assert_eq!(restored.multi_step, history);
            assert_eq!(!restored.history.is_empty(), history);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            for _ in 0..5 {
                dem.step(0.001).unwrap();
                restored.step(0.001).unwrap();
                assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
            }
        }
    }

    #[test]
    fn multi_step_replays_particle_and_wall_contacts() {
        let mut dem = setup();
        assert!(dem.set_multi_step_friction(CONTACT));
        let initial = dem.checkpoint().unwrap();
        let mut dem = Dem::from_checkpoint(&initial).unwrap();
        assert!(dem.multi_step);
        assert!(dem.history.is_empty());
        dem.add_particle(Vec3::X * 4.25, Vec3::Y * 0.1).unwrap();
        dem.add_particle(Vec3::X * 2.5, Vec3::ZERO).unwrap();
        dem.step(0.001).unwrap();
        assert_ne!(dem.history[&Contact::Pair(0, 1)], Vec3::ZERO);
        assert_ne!(dem.history[&Contact::Wall(0, 1)], Vec3::ZERO);
        let saved = dem.checkpoint().unwrap();
        let mut restored = Dem::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.history, dem.history);
        assert_eq!(restored.checkpoint().unwrap(), saved);
        for _ in 0..10 {
            dem.step(0.001).unwrap();
            restored.step(0.001).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    #[test]
    fn history_accepts_separated_contacts_and_rejects_invalid_records() {
        let archive = |stiffness, count, keys: &[(u8, usize, usize)]| {
            let mut w = legacy(2, 1.);
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(FRICTION | HISTORY).unwrap();
            for value in [0., stiffness, 1.] {
                w.f64(value).unwrap();
            }
            w.usize(count).unwrap();
            for &(kind, a, b) in keys {
                w.u8(kind).unwrap();
                w.usize(a).unwrap();
                w.usize(b).unwrap();
                w.vec3(Vec3::ZERO).unwrap();
            }
            w.finish()
        };
        let pair = (0, 0, 1);
        let wall = (1, 1, 5);
        let bytes = archive(1., 2, &[pair, wall]);
        let restored = Dem::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.history.len(), 2);
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        for bytes in [
            archive(0., 0, &[]),
            archive(1., u32::MAX as usize, &[]),
            archive(1., 1, &[]),
            archive(1., 1, &[(0, 0, 0)]),
            archive(1., 1, &[(0, 1, 0)]),
            archive(1., 1, &[(0, 0, 2)]),
            archive(1., 1, &[(1, 2, 0)]),
            archive(1., 1, &[(1, 0, 6)]),
            archive(1., 1, &[(2, 0, 1)]),
            archive(1., 2, &[pair, pair]),
            archive(1., 2, &[wall, pair]),
        ] {
            assert!(Dem::from_checkpoint(&bytes).is_none());
        }
    }

    fn plane_record(n: usize, time: f64, count: usize, normal: Vec3, force: Vec3) -> Writer {
        let mut w = legacy(n, time);
        for byte in PLANE_TAG {
            w.u8(byte).unwrap();
        }
        w.usize(count).unwrap();
        for _ in 0..count {
            w.vec3(Vec3::X).unwrap();
            w.vec3(normal).unwrap();
            w.vec3(-Vec3::Y).unwrap();
            w.f64(0.75).unwrap();
            w.vec3(force).unwrap();
        }
        w
    }

    #[test]
    fn plane_records_preserve_exact_normals_and_reactions() {
        // Within normalization tolerance. Normalizing again changes the bytes.
        let normal = Vec3::new(0.6, 0.8, 0.) * (1. + 2e-13);
        let force = Vec3::new(-1.2, -1.6000000000000003, 0.);
        for count in [1, MAX_BOUNDARIES] {
            let bytes = plane_record(1, 1., count, normal, force).finish();
            let dem = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(dem.planes.len(), count);
            assert_eq!(dem.planes[0].normal, normal);
            assert_eq!(dem.planes[0].velocity, -Vec3::Y);
            assert_eq!(dem.planes[0].position, Vec3::X);
            assert_eq!(dem.planes[0].spin, 0.75);
            assert_eq!(dem.plane_forces, vec![force; count]);
            assert_eq!(dem.checkpoint().unwrap(), bytes);
        }
    }

    #[test]
    fn plane_history_uses_wall_indices_after_the_six_box_faces() {
        let mut dem = setup();
        dem.set_integrator(Integrator::Chung);
        assert!(dem.set_multi_step_friction(CONTACT));
        dem.add_particle(Vec3::ZERO, Vec3::Y).unwrap();
        dem.planes.push(Plane {
            position: -0.75 * Vec3::Z,
            normal: Vec3::Z,
            velocity: Vec3::X,
            spin: 0.1,
        });
        dem.plane_forces.push(Vec3::ZERO);
        dem.register_boundary(BoundaryKind::Plane(0));
        dem.step(0.001).unwrap();
        assert!(dem.history.contains_key(&Contact::Wall(0, 6)));
        assert_ne!(dem.plane_forces[0], Vec3::ZERO);
        let saved = dem.checkpoint().unwrap();
        let mut copy = Dem::from_checkpoint(&saved).unwrap();
        assert_eq!(copy.history, dem.history);
        assert_eq!(copy.checkpoint().unwrap(), saved);
        for _ in 0..5 {
            dem.step(0.001).unwrap();
            copy.step(0.001).unwrap();
            assert_eq!(copy.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    #[test]
    fn rejects_malformed_plane_records_and_out_of_range_history() {
        for w in [
            plane_record(1, 1., 0, Vec3::Z, Vec3::ZERO),
            plane_record(1, 1., MAX_BOUNDARIES + 1, Vec3::Z, Vec3::ZERO),
            plane_record(1, 1., 1, Vec3::ZERO, Vec3::ZERO),
            plane_record(1, 1., 1, Vec3::Z * (1. + 2e-12), Vec3::ZERO),
            plane_record(0, 1., 1, Vec3::Z, Vec3::Z),
            plane_record(1, 0., 1, Vec3::Z, Vec3::Z),
        ] {
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
        let mut truncated = legacy_particle();
        for byte in PLANE_TAG {
            truncated.u8(byte).unwrap();
        }
        truncated.usize(1).unwrap();
        truncated.vec3(Vec3::ZERO).unwrap();
        assert!(Dem::from_checkpoint(&truncated.finish()).is_none());

        // One particle has seven possible wall slots. Index 7 is invalid
        // even when the number of stored entries is within the bound.
        for last in [6, 7] {
            let mut w = plane_record(1, 1., 1, Vec3::Z, Vec3::ZERO);
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(FRICTION | HISTORY).unwrap();
            for value in [0.5, 1., 1.] {
                w.f64(value).unwrap();
            }
            w.usize(7).unwrap();
            for wall in [0, 1, 2, 3, 4, 5, last] {
                w.u8(1).unwrap();
                w.usize(0).unwrap();
                w.usize(wall).unwrap();
                w.vec3(Vec3::Y).unwrap();
            }
            let bytes = w.finish();
            let copy = Dem::from_checkpoint(&bytes);
            if last == 6 {
                assert_eq!(copy.unwrap().checkpoint().unwrap(), bytes);
            } else {
                assert!(copy.is_none());
            }
        }
    }

    fn boundary_header(w: &mut Writer, tag: [u8; 4], count: usize) {
        for byte in tag {
            w.u8(byte).unwrap();
        }
        w.usize(count).unwrap();
    }

    fn cylinder_record(w: &mut Writer, radius: f64, outward: u8, force: Vec3) {
        boundary_header(w, CYLINDER_TAG, 1);
        w.vec3(Vec3::ZERO).unwrap();
        w.f64(radius).unwrap();
        w.u8(outward).unwrap();
        w.vec3(Vec3::Y).unwrap();
        w.f64(-0.75).unwrap();
        w.vec3(force).unwrap();
    }

    fn cone_record(w: &mut Writer, slope: f64, heights: [f64; 2], force: Vec3) {
        boundary_header(w, CONE_TAG, 1);
        w.vec3(-Vec3::Z).unwrap();
        w.f64(slope).unwrap();
        w.f64(heights[0]).unwrap();
        w.f64(heights[1]).unwrap();
        w.bool(true).unwrap();
        w.vec3(Vec3::X).unwrap();
        w.vec3(force).unwrap();
    }

    #[test]
    fn mixed_boundaries_preserve_exact_shapes_forces_and_cylinder_history() {
        for slope in [-2., 2.] {
            let mut w = plane_record(1, 1., 1, Vec3::Z, Vec3::ZERO);
            cylinder_record(&mut w, 1.75, 0, Vec3::Y);
            cone_record(&mut w, slope, [0., 3.], Vec3::Z);
            let bytes = w.finish();
            let mut dem = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(dem.checkpoint().unwrap(), bytes);
            assert_eq!(dem.cylinder_forces, [Vec3::Y]);
            assert_eq!(dem.cone_forces, [Vec3::Z]);
            assert_eq!(dem.cones[0].slope, slope);
            assert_eq!(dem.cylinders[0].spin, -0.75);
            assert!(dem.set_multi_step_friction(CONTACT));
            // The grain at x=1 overlaps the inside of the cylinder by 0.25.
            dem.step(0.001).unwrap();
            assert!(dem.history.contains_key(&Contact::Cylinder(0, 0)));
            let saved = dem.checkpoint().unwrap();
            let mut copy = Dem::from_checkpoint(&saved).unwrap();
            assert_eq!(copy.history, dem.history);
            assert_eq!(copy.checkpoint().unwrap(), saved);
            dem.step(0.001).unwrap();
            copy.step(0.001).unwrap();
            assert_eq!(copy.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    #[test]
    fn rejects_invalid_curved_boundaries_and_noncanonical_sections() {
        for tag in [CYLINDER_TAG, CONE_TAG, SPHERE_TAG, MESH_TAG] {
            for count in [0, 1] {
                let mut w = legacy_particle();
                boundary_header(&mut w, tag, count);
                assert!(Dem::from_checkpoint(&w.finish()).is_none());
            }
        }
        for (radius, outward, force) in [
            (0., 1, Vec3::ZERO),
            (-1., 0, Vec3::ZERO),
            (2., 2, Vec3::ZERO),
            (2., 1, Vec3::X),
        ] {
            let mut w = legacy_particle();
            cylinder_record(&mut w, radius, outward, force);
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
        for (slope, heights, force) in [
            (0., [0., 1.], Vec3::ZERO),
            (1., [2., 1.], Vec3::ZERO),
            (1., [1., 1.], Vec3::ZERO),
            (1., [0., 1.], Vec3::Y),
        ] {
            let mut w = legacy(0, 1.);
            cone_record(&mut w, slope, heights, force);
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
        for planes in [MAX_BOUNDARIES - 2, MAX_BOUNDARIES - 1, MAX_BOUNDARIES] {
            let mut w = plane_record(1, 1., planes, Vec3::Z, Vec3::ZERO);
            cylinder_record(&mut w, 2., 1, Vec3::ZERO);
            cone_record(&mut w, 1., [0., 1.], Vec3::ZERO);
            let bytes = w.finish();
            assert_eq!(
                Dem::from_checkpoint(&bytes).is_some(),
                planes == MAX_BOUNDARIES - 2
            );
        }
        for duplicate in [false, true] {
            let mut w = legacy_particle();
            if duplicate {
                cylinder_record(&mut w, 1., 1, Vec3::ZERO);
            } else {
                cone_record(&mut w, 1., [0., 1.], Vec3::ZERO);
            }
            cylinder_record(&mut w, 1., 1, Vec3::ZERO);
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
    }

    #[test]
    fn cylinder_history_ids_are_independent_of_wall_and_cone_ids() {
        for (kind, id, valid) in [(2, 0, true), (2, 1, false), (1, 6, false), (3, 0, false)] {
            let mut w = legacy(1, 1.);
            cylinder_record(&mut w, 2., 0, Vec3::ZERO);
            cone_record(&mut w, 1., [0., 1.], Vec3::ZERO);
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(FRICTION | HISTORY).unwrap();
            for value in [0.5, 1., 1.] {
                w.f64(value).unwrap();
            }
            // Six box faces plus the cylinder saturate the history bound.
            w.usize(7).unwrap();
            for (k, b) in (0..6).map(|wall| (1, wall)).chain([(kind, id)]) {
                w.u8(k).unwrap();
                w.usize(0).unwrap();
                w.usize(b).unwrap();
                w.vec3(Vec3::Y).unwrap();
            }
            assert_eq!(Dem::from_checkpoint(&w.finish()).is_some(), valid);
        }
    }

    #[test]
    fn sphere_replay_preserves_pending_reactions_and_history() {
        for fixed in [false, true] {
            let mut dem = setup();
            assert!(dem.set_multi_step_friction(CONTACT));
            dem.add_particle(Vec3::X * 1.75, Vec3::Y).unwrap();
            dem.add_sphere(Sphere {
                center: Vec3::ZERO,
                radius: 1.,
                mass: 5.,
                velocity: Vec3::ZERO,
                angular_velocity: Vec3::ZERO,
                outward: false,
                fixed,
            })
            .unwrap();
            dem.step(0.001).unwrap();
            assert_ne!(dem.history[&Contact::Sphere(0, 0)], Vec3::ZERO);
            assert_ne!(dem.sphere_forces[0], Vec3::ZERO);
            assert_ne!(dem.sphere_torques[0], Vec3::ZERO);
            let bytes = dem.checkpoint().unwrap();
            let mut copy = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(copy.sphere_forces, dem.sphere_forces);
            assert_eq!(copy.sphere_torques, dem.sphere_torques);
            assert_eq!(copy.history, dem.history);
            assert_eq!(copy.checkpoint().unwrap(), bytes);
            for _ in 0..3 {
                dem.step(0.001).unwrap();
                copy.step(0.001).unwrap();
                assert_eq!(copy.checkpoint().unwrap(), dem.checkpoint().unwrap());
            }
        }
    }

    #[test]
    fn rejects_invalid_sphere_geometry_flags_and_pending_reactions() {
        let record = |w: &mut Writer, radius, mass, outward, fixed, force, torque| {
            boundary_header(w, SPHERE_TAG, 1);
            w.vec3(Vec3::ZERO).unwrap();
            w.f64(radius).unwrap();
            w.f64(mass).unwrap();
            w.vec3(Vec3::Y).unwrap();
            w.vec3(Vec3::Z).unwrap();
            w.u8(outward).unwrap();
            w.u8(fixed).unwrap();
            w.vec3(force).unwrap();
            w.vec3(torque).unwrap();
        };
        let zero = Vec3::ZERO;
        for (radius, mass, outward, fixed, force, torque) in [
            (0., 1., 0, 0, zero, zero),
            (1., -1., 1, 0, zero, zero),
            (1., 0., 1, 1, zero, zero),
            (1., 1., 2, 0, zero, zero),
            (1., 1., 0, 2, zero, zero),
            (1., 1., 0, 0, Vec3::X, zero),
            (1., 1., 1, 0, zero, Vec3::Y),
        ] {
            let mut w = legacy(1, 0.);
            record(&mut w, radius, mass, outward, fixed, force, torque);
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
        for planes in [MAX_BOUNDARIES - 2, MAX_BOUNDARIES - 1] {
            let mut w = plane_record(1, 1., planes, Vec3::Z, zero);
            cone_record(&mut w, 1., [0., 1.], zero);
            record(&mut w, 2., 1., 1, 1, Vec3::X, Vec3::Y);
            let bytes = w.finish();
            let restored = Dem::from_checkpoint(&bytes);
            if planes == MAX_BOUNDARIES - 2 {
                let dem = restored.unwrap();
                assert_eq!(dem.sphere_forces, [Vec3::X]);
                assert_eq!(dem.sphere_torques, [Vec3::Y]);
                assert_eq!(dem.checkpoint().unwrap(), bytes);
            } else {
                assert!(restored.is_none());
            }
        }
    }

    fn mesh_record(w: &mut Writer, mass: f64, qw: f64, counts: [usize; 3], face: [usize; 3]) {
        boundary_header(w, MESH_TAG, 1);
        w.f64(mass).unwrap();
        w.vec3(-Vec3::Z).unwrap();
        w.quat(crate::math::Quat::new(qw, 0., 0., 0.)).unwrap();
        w.vec3(Vec3::Y).unwrap();
        w.vec3(Vec3::Z).unwrap();
        for count in counts {
            w.usize(count).unwrap();
        }
        for vertex in [Vec3::ZERO, Vec3::X, Vec3::Y] {
            w.vec3(vertex).unwrap();
        }
        for index in face {
            w.usize(index).unwrap();
        }
        w.vec3(-Vec3::Y).unwrap();
        w.vec3(Vec3::X).unwrap();
    }

    const TRIANGLE: [usize; 3] = [3, 1, 3 * VERTEX_BYTES + FACE_BYTES];

    #[test]
    fn mesh_geometry_reactions_and_shear_history_round_trip_exactly() {
        // Re-normalizing this representative would change the stored bytes.
        let qw = -1. - 4e-15;
        for id in [0, 1] {
            let mut w = legacy(1, 1.);
            mesh_record(&mut w, 2., qw, TRIANGLE, [0, 1, 2]);
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(FRICTION | HISTORY).unwrap();
            for value in [0.5, 1., 1.] {
                w.f64(value).unwrap();
            }
            // Six wall contacts and one mesh saturate this grain's limit.
            w.usize(7).unwrap();
            for (kind, index) in (0..6).map(|side| (1, side)).chain([(4, id)]) {
                w.u8(kind).unwrap();
                w.usize(0).unwrap();
                w.usize(index).unwrap();
                w.vec3(Vec3::X).unwrap();
            }
            let bytes = w.finish();
            let restored = Dem::from_checkpoint(&bytes);
            if id != 0 {
                assert!(restored.is_none());
                continue;
            }
            let dem = restored.unwrap();
            let mesh = &dem.meshes[0];
            assert_eq!(mesh.frame.rotation.w, qw);
            assert_eq!(mesh.frame.position, -Vec3::Z);
            assert_eq!(mesh.surface.vertices(), &[Vec3::ZERO, Vec3::X, Vec3::Y]);
            assert_eq!(mesh.surface.faces(), &[[0, 1, 2]]);
            assert_eq!(dem.mesh_forces, [-Vec3::Y]);
            assert_eq!(dem.mesh_torques, [Vec3::X]);
            assert_eq!(dem.history[&Contact::Mesh(0, 0)], Vec3::X);
            assert_eq!(dem.checkpoint().unwrap(), bytes);
        }
    }

    #[test]
    fn rejects_corrupt_mesh_geometry_counts_and_initial_loads() {
        let face = [0, 1, 2];
        for (mass, qw, counts, indices) in [
            (0., 1., TRIANGLE, face),
            (1., 1. + 1e-12, TRIANGLE, face),
            (1., 0., TRIANGLE, face),
            (1., 1., TRIANGLE, [0, 1, 3]),
            (1., 1., TRIANGLE, [0, 1, 1]),
            (1., 1., [3, 1, 83], face),
            (1., 1., [6, 1, 156], face), // complete header, truncated geometry
            (1., 1., [u32::MAX as usize, 1, 84], face),
            (1., 1., [3, u32::MAX as usize, 84], face),
        ] {
            let mut w = legacy(1, 1.);
            mesh_record(&mut w, mass, qw, counts, indices);
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
        for mut w in [
            legacy(1, 0.),
            legacy(0, 1.),
            plane_record(1, 1., MAX_BOUNDARIES, Vec3::Z, Vec3::ZERO),
        ] {
            mesh_record(&mut w, 1., 1., TRIANGLE, face);
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
    }

    #[test]
    fn mesh_geometry_limits_are_cumulative() {
        for (vertices, faces, valid) in [
            (MAX_MESH_VERTICES - 3, MAX_MESH_FACES - 1, true),
            (MAX_MESH_VERTICES - 2, 1, false),
            (3, MAX_MESH_FACES, false),
        ] {
            let mut budget = MeshBudget::default();
            assert_eq!(budget.reserve(3, 1), Some(TRIANGLE[2]));
            assert_eq!(budget.reserve(vertices, faces).is_some(), valid);
        }
    }

    #[test]
    fn motion_extensions_restore_legacy_bytes_when_disabled() {
        let old = legacy_particle().finish();
        for integrator in [
            Integrator::CenteredDifference,
            Integrator::ForwardEuler,
            Integrator::ExtendedTaylor,
            Integrator::Chung,
        ] {
            let mut dem = Dem::from_checkpoint(&old).unwrap();
            assert_eq!(dem.integrator, Integrator::CenteredDifference);
            assert_eq!(dem.fixed, [false]);
            dem.set_integrator(integrator);
            for fixed in [false, true] {
                assert!(dem.set_fixed(0, fixed));
                let bytes = dem.checkpoint().unwrap();
                let mut restored = Dem::from_checkpoint(&bytes).unwrap();
                assert_eq!(restored.integrator, integrator);
                assert_eq!(restored.fixed, [fixed]);
                assert_eq!(restored.previous, dem.previous);
                assert_eq!(restored.checkpoint().unwrap(), bytes);
                restored.set_integrator(Integrator::CenteredDifference);
                assert!(restored.set_fixed(0, false));
                assert_eq!(restored.checkpoint().unwrap(), old);
            }
        }
    }

    #[test]
    fn chung_replays_fixed_grains_and_contact_history() {
        let mut dem = setup();
        dem.set_integrator(Integrator::Chung);
        assert!(dem.set_multi_step_friction(CONTACT));
        assert!(dem.set_attraction(0.3, 0.1));
        assert!(dem.set_rolling_resistance(0.02, 0.03));
        dem.add_particle(2.5 * Vec3::X, Vec3::Y).unwrap();
        dem.add_particle(4.25 * Vec3::X, Vec3::ZERO).unwrap();
        dem.add_particle(-3. * Vec3::X, -Vec3::Y).unwrap();
        assert!(dem.set_angular_velocity(0, Vec3::Z));
        assert!(dem.set_fixed(0, true));
        assert!(dem.set_fixed(2, true));
        dem.step(0.001).unwrap();
        assert!(!dem.history.is_empty());
        assert_ne!(dem.previous[1].linear, Vec3::ZERO);
        assert_ne!(dem.previous[1].angular, Vec3::ZERO);
        let bytes = dem.checkpoint().unwrap();
        let mut restored = Dem::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.integrator, Integrator::Chung);
        assert_eq!(restored.fixed, [true, false, true]);
        assert_eq!(restored.previous, dem.previous);
        assert_eq!(restored.previous[0], Acceleration::default());
        assert_eq!(restored.previous[2], Acceleration::default());
        assert_eq!(restored.particles()[0].velocity, Vec3::Y);
        assert_eq!(restored.spins[0], Vec3::Z);
        assert_eq!(restored.history, dem.history);
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        for _ in 0..5 {
            dem.step(0.001).unwrap();
            restored.step(0.001).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    #[test]
    fn rejects_noncanonical_motion_extensions_with_valid_checksums() {
        fn record(flags: u8, time: f64) -> Writer {
            let mut w = legacy(2, time);
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(flags).unwrap();
            w
        }
        let mut w = record(FRICTION | HISTORY | FIXED, 1.);
        for value in [0.5, 1., 1.] {
            w.f64(value).unwrap();
        }
        w.usize(1).unwrap(); // Single contact between grains 0 and 1.
        w.u8(0).unwrap();
        w.usize(0).unwrap();
        w.usize(1).unwrap();
        w.vec3(Vec3::Y).unwrap();
        w.usize(2).unwrap(); // Both fixed.
        w.usize(0).unwrap();
        w.usize(1).unwrap();
        assert!(Dem::from_checkpoint(&w.finish()).is_none());

        for code in [0, 4, 255] {
            let mut w = record(INTEGRATOR, 1.);
            w.u8(code).unwrap();
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
        // Count followed by stable particle IDs.
        for ids in [
            &[0][..],
            &[1],
            &[1, 2],
            &[2, 1, 0],
            &[2, 0, 0],
            &[3, 0, 1, 2],
        ] {
            let mut w = record(FIXED, 1.);
            for &id in ids {
                w.usize(id).unwrap();
            }
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
        for (mode, values) in [
            (Integrator::Chung, 11),
            (Integrator::Chung, 13),
            (Integrator::ForwardEuler, 12),
        ] {
            let mut w = record(INTEGRATOR, 1.);
            w.u8(mode as u8).unwrap();
            for _ in 0..values {
                w.f64(0.).unwrap();
            }
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
        // Prior acceleration cannot exist at startup or on a fixed grain.
        for (time, flags) in [(0., INTEGRATOR), (1., INTEGRATOR | FIXED)] {
            for nonzero in [6, 9] {
                let mut w = record(flags, time);
                w.u8(Integrator::Chung as u8).unwrap();
                for i in 0..12 {
                    w.f64(if i == nonzero { 1. } else { 0. }).unwrap();
                }
                if flags & FIXED != 0 {
                    w.usize(1).unwrap();
                    w.usize(1).unwrap();
                }
                assert!(Dem::from_checkpoint(&w.finish()).is_none());
            }
        }
    }

    #[test]
    fn rejects_empty_partial_and_invalid_extensions() {
        for (flags, data) in [
            (0, &[][..]),
            (HISTORY, &[]),
            (INTEGRATOR, &[]),
            (FIXED, &[]),
            (ATTRACTION, &[]),
            (ATTRACTION, &[1.]),
            (ATTRACTION, &[0., 0.]),
            (ATTRACTION, &[-1., 0.]),
            (ATTRACTION, &[0., -1.]),
            (ATTRACTION, &[0., 1., 2.]),
            (MATERIALS, &[]),
            (ROLLING, &[]),
            (ROLLING, &[0.1]),
            (ROLLING, &[0., 0.]),
            (ROLLING, &[-0.1, 0.]),
            (ROLLING, &[0., -0.1]),
            (FRICTION, &[-1., 1., 1.]),
            (FRICTION, &[1., 1.]),
            (SPINS, &[1., 1.]),
            (SPINS, &[0., 0., 0.]),
            (SPINS, &[1., 2., 3., 4.]),
            (FRICTION | SPINS, &[1., 2., 3.]),
        ] {
            let mut w = legacy_particle();
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(flags).unwrap();
            for &value in data {
                w.f64(value).unwrap();
            }
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
    }

    #[test]
    fn resumes_particle_contacts_and_signed_wall_reactions() {
        let mut original = setup();
        original
            .add_particle(Vec3::X * 4.25, -4. * Vec3::X)
            .unwrap();
        original.add_particle(Vec3::X * 2.5, Vec3::Y).unwrap();
        original
            .add_particle(Vec3::new(-4.25, 4.25, -4.25), Vec3::ZERO)
            .unwrap();
        original.step(0.001).unwrap();
        assert_eq!(original.wall_forces()[1], -3.5 * Vec3::X);

        let bytes = original.checkpoint().unwrap();
        let mut restored = Dem::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.time(), original.time());
        assert_eq!(restored.wall_forces(), original.wall_forces());
        assert_eq!(restored.particles(), original.particles());
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        for _ in 0..20 {
            original.step(0.001).unwrap();
            restored.step(0.001).unwrap();
        }
        assert_eq!(restored.checkpoint(), original.checkpoint());
    }

    #[test]
    fn empty_and_failed_steps_have_no_trial_state() {
        let mut dem = setup();
        let empty = dem.checkpoint().unwrap();
        assert_eq!(Dem::from_checkpoint(&empty).unwrap().particles().len(), 0);
        dem.add_particle(Vec3::ZERO, Vec3::X * 10.).unwrap();
        let before = dem.checkpoint().unwrap();
        assert!(dem.step(f64::MAX).is_err());
        assert_eq!(dem.checkpoint().unwrap(), before);
    }

    #[test]
    fn rejects_corrupt_records_and_invalid_parameters() {
        let mut dem = setup();
        dem.add_particle(Vec3::ZERO, Vec3::X).unwrap();
        let mut bytes = dem.checkpoint().unwrap();
        for end in 0..bytes.len() {
            assert!(Dem::from_checkpoint(&bytes[..end]).is_none());
        }
        bytes.push(0);
        assert!(Dem::from_checkpoint(&bytes).is_none());
        bytes.pop();
        bytes[0] ^= 1;
        assert!(Dem::from_checkpoint(&bytes).is_none());

        // Write syntactically complete records with impossible physical states.
        dem.time = -1.;
        assert!(Dem::from_checkpoint(&dem.checkpoint().unwrap()).is_none());
        dem.time = 0.;
        dem.wall_forces[0] = Vec3::X;
        assert!(Dem::from_checkpoint(&dem.checkpoint().unwrap()).is_none());
        dem.time = 1.;
        dem.wall_forces[0] = Vec3::Z;
        assert!(Dem::from_checkpoint(&dem.checkpoint().unwrap()).is_none());
        dem.wall_forces[0] = Vec3::ZERO;
        dem.radius = 0.;
        assert!(Dem::from_checkpoint(&dem.checkpoint().unwrap()).is_none());
    }
}
