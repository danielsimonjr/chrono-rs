//! Two-way smooth contact between deformable triangles and rigid primitives or triangle meshes.
use super::{smc, CollisionFilter, CollisionMesh, Error, Mesh, SelfContact, ShellContact, Vec3};
use crate::geometry::Primitive;
use crate::physics::{MeshContactMode, System};

/// A contact between shell face A and rigid primitive B, in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphereContact {
    pub face: usize,
    pub body: usize,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub normal: Vec3,
    /// Signed separation in metres, negative for penetration.
    pub depth: f64,
    pub effective_radius: f64,
    /// Force on the rigid body in newtons at point_b.
    pub force: Vec3,
}

/// Capsule contacts have the same world-space fields as sphere contacts.
pub type CapsuleContact = SphereContact;

/// Box contacts report the same world-space fields as sphere contacts.
pub type BoxContact = SphereContact;

/// Cylinder contacts report the same world-space fields as sphere contacts.
pub type CylinderContact = SphereContact;

/// One shell–rigid mesh contact. Face IDs are local to the shell and
/// rigid collision mesh respectively. The force acts on the rigid body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidMeshContact {
    pub body: usize,
    pub contact: ShellContact,
}

#[derive(Clone, Copy)]
pub(super) enum Shapes {
    Spheres,
    Meshes,
    Capsules,
    Boxes,
    Cylinders,
    AllSupported,
}

impl Mesh {
    /// Couple this shell to spheres, capsules, boxes, cylinders and triangle meshes in one world step.
    /// All shapes use the same initial state and SMC law. The returned
    /// count includes enabled self-contact and excludes rigid-only contacts.
    pub fn step_with_rigid_bodies(
        &mut self,
        world: &mut System,
        dt: f64,
        settings: SelfContact,
        self_contact: bool,
    ) -> Result<usize, Error> {
        Self::step_group_with_rigid_bodies(
            std::slice::from_mut(self),
            world,
            dt,
            &[settings],
            &[self_contact],
        )
    }

    /// Evaluate only rigid triangle meshes without advancing either clock.
    pub fn rigid_mesh_contacts(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
    ) -> Result<Vec<RigidMeshContact>, Error> {
        let mut remaining = 1 << 24;
        self.rigid_contacts(world, dt, settings, &mut remaining, Shapes::Meshes, |hit| {
            hit
        })
    }

    /// Step the shell and rigid world together, coupling only rigid triangle
    /// meshes to this shell. Include shell self-contact when requested.
    pub fn step_with_rigid_meshes(
        &mut self,
        world: &mut System,
        dt: f64,
        settings: SelfContact,
        self_contact: bool,
    ) -> Result<usize, Error> {
        self.step_rigid_contacts(world, dt, settings, self_contact, Shapes::Meshes)
    }

    /// Evaluate sphere contacts without stepping. Only spherical rigid shapes
    /// participate in shell contact. Both systems must use the same SMC law.
    /// Scalar mode retains sphere rotation when refreshing each witness.
    pub fn sphere_contacts(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
    ) -> Result<Vec<SphereContact>, Error> {
        self.primitive_contacts(world, dt, settings, Shapes::Spheres)
    }

    /// Report only shell–capsule contacts, with one face ID per witness.
    /// [MeshContactMode::Scalar] uses Bullet-compatible support points for
    /// nearly parallel capsules. Other modes use analytical closest features.
    /// Use [Self::step_with_rigid_bodies] to apply these loads.
    pub fn capsule_contacts(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
    ) -> Result<Vec<CapsuleContact>, Error> {
        self.primitive_contacts(world, dt, settings, Shapes::Capsules)
    }

    /// Report penetrating shell–box contacts without stepping. A positive
    /// mesh box margin selects Bullet's rounded core and scalar witnesses.
    /// Sharp boxes use a per-face geometric query.
    pub fn box_contacts(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
    ) -> Result<Vec<BoxContact>, Error> {
        self.primitive_contacts(world, dt, settings, Shapes::Boxes)
    }

    /// Report penetrating shell–cylinder contacts without stepping. A positive
    /// mesh cylinder margin selects Bullet's rounded core and scalar witnesses.
    /// Sharp cylinders use a per-face geometric query.
    pub fn cylinder_contacts(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
    ) -> Result<Vec<CylinderContact>, Error> {
        self.primitive_contacts(world, dt, settings, Shapes::Cylinders)
    }

    fn primitive_contacts(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
        shapes: Shapes,
    ) -> Result<Vec<SphereContact>, Error> {
        let mut remaining = 1 << 24;
        self.rigid_contacts(world, dt, settings, &mut remaining, shapes, |hit| {
            let c = hit.contact;
            SphereContact {
                face: c.faces[0],
                body: hit.body,
                point_a: c.point_a,
                point_b: c.point_b,
                normal: c.normal,
                depth: c.depth,
                effective_radius: c.effective_radius,
                force: c.force,
            }
        })
    }

    pub(super) fn rigid_contacts<T>(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
        budget: &mut usize,
        shape: Shapes,
        record: impl Fn(RigidMeshContact) -> T,
    ) -> Result<Vec<T>, Error> {
        if self.time != world.time() || !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidStep);
        }
        if world.smc() != Some(settings.smc) {
            return Err(Error::InvalidMaterial);
        }
        let shell = settings.surface()?;
        if self.nodes.len() > CollisionMesh::MAX_ELEMENTS
            || self.triangles.len() > CollisionMesh::MAX_ELEMENTS
        {
            return Err(Error::ContactLimit);
        }
        let mut contacts = Vec::new();
        if self.triangles.is_empty() {
            return Ok(contacts);
        }
        let mesh = self.collision_surface()?;
        for (id, body) in world.bodies().iter().enumerate() {
            body.validate().map_err(Error::Rigid)?;
            if !self.filter.allows(CollisionFilter {
                family: body.family,
                mask: body.partners(),
            }) {
                continue;
            }
            // The queries of this module take one shape.
            if body.shapes.is_some() {
                return Err(Error::Rigid(crate::physics::Error::InvalidBody));
            }
            let hits = if let Some(other) = &body.mesh {
                if !matches!(shape, Shapes::Meshes | Shapes::AllSupported) {
                    continue;
                }
                mesh.indexed_query_at(
                    Some(other),
                    Some(body.collision_frame()),
                    settings.sweep_radius,
                    body.mesh_sweep_radius,
                    world.mesh_contact_mode == MeshContactMode::Scalar,
                    budget,
                )
                .ok_or(Error::ContactLimit)?
            } else {
                let Some((primitive, frame)) = body.primitive() else {
                    continue;
                };
                match (shape, primitive) {
                    (Shapes::Capsules | Shapes::AllSupported, Primitive::Capsule(_))
                    | (Shapes::Spheres | Shapes::AllSupported, Primitive::Sphere(_))
                    | (Shapes::Cylinders | Shapes::AllSupported, Primitive::Cylinder(_))
                    | (Shapes::Boxes | Shapes::AllSupported, Primitive::Cuboid(_)) => {}
                    _ => continue,
                }
                *budget = budget
                    .checked_sub(self.triangles.len())
                    .ok_or(Error::ContactLimit)?;
                let sweep = settings.sweep_radius;
                let hits = match primitive {
                    Primitive::Sphere(s) if world.mesh_contact_mode != MeshContactMode::Scalar => {
                        mesh.indexed_sphere_contacts(frame.position, s.radius(), sweep)
                    }
                    Primitive::Capsule(c) if world.mesh_contact_mode != MeshContactMode::Scalar => {
                        mesh.indexed_capsule_contacts(frame, c, sweep)
                    }
                    // Zero rounding gives Bullet a zero breaking threshold.
                    // Use geometric witnesses so tiny round-trip errors cannot
                    // discard a penetrating corner or rim.
                    Primitive::Cuboid(c) if body.mesh_box_margin == 0. => {
                        mesh.indexed_box_contacts(frame, c, sweep)
                    }
                    Primitive::Cylinder(c) if body.mesh_cylinder_margin == 0. => {
                        mesh.indexed_cylinder_contacts(frame, c, sweep)
                    }
                    // primitive() skips centered sphere rotation. Bullet needs it
                    // to convert each contact point to local coordinates and back.
                    _ => mesh.scalar_shell_primitive(
                        body.collision_frame(),
                        primitive,
                        sweep,
                        body.scalar_margin(),
                        budget,
                    ),
                }
                .ok_or(Error::NonFinite)?;
                hits.into_iter()
                    .map(|(face, hit)| ([face, 0], hit))
                    .collect()
            };
            if contacts.len() + hits.len() > CollisionMesh::MAX_ELEMENTS {
                return Err(Error::ContactLimit);
            }
            let rigid = smc::Surface::from(body);
            let (linear, angular) = if body.fixed {
                (Vec3::ZERO, Vec3::ZERO)
            } else {
                body.limited_velocities()
            };
            for (faces, hit) in hits {
                let va = self.contact_velocity(faces[0], hit.point_a)?;
                let vb = linear + angular.cross(hit.point_b - body.position);
                let force = smc::surface_force(settings.smc, &shell, &rigid, hit, vb - va, dt)
                    .ok_or(Error::NonFinite)?;
                contacts.push(record(RigidMeshContact {
                    body: id,
                    contact: ShellContact {
                        faces,
                        point_a: hit.point_a,
                        point_b: hit.point_b,
                        normal: hit.normal,
                        depth: hit.depth,
                        effective_radius: hit.effective_radius,
                        force,
                    },
                }));
            }
        }
        Ok(contacts)
    }

    /// Advance the shell and rigid system together. The rigid system retains
    /// its own interactions. This step excludes shell self-contact.
    pub fn step_with_spheres(
        &mut self,
        world: &mut System,
        dt: f64,
        settings: SelfContact,
    ) -> Result<usize, Error> {
        self.step_rigid_contacts(world, dt, settings, false, Shapes::Spheres)
    }

    /// Evaluate shell self-contact and sphere contact from the same initial
    /// state. Return the combined count, including zero-force witnesses.
    /// Rigid-only contacts are handled by the world and excluded from the count.
    pub fn step_with_spheres_and_self_contact(
        &mut self,
        world: &mut System,
        dt: f64,
        settings: SelfContact,
    ) -> Result<usize, Error> {
        self.step_rigid_contacts(world, dt, settings, true, Shapes::Spheres)
    }

    fn step_rigid_contacts(
        &mut self,
        world: &mut System,
        dt: f64,
        settings: SelfContact,
        self_contact: bool,
        shape: Shapes,
    ) -> Result<usize, Error> {
        let mut remaining = 1 << 24;
        let hits = self.rigid_contacts(world, dt, settings, &mut remaining, shape, |hit| hit)?;
        let mut count = hits.len();
        let mut loads: Vec<_> = hits
            .iter()
            .map(|hit| {
                (
                    hit.contact.faces[0],
                    hit.contact.point_a,
                    -hit.contact.force,
                )
            })
            .collect();
        if self_contact {
            let local = self.self_contacts(dt, settings)?;
            count += local.len();
            super::append_self_loads(&mut loads, &local);
        }
        let time = self.prepare_step(dt, &[], &loads)?;
        advance_world(
            world,
            dt,
            hits.iter()
                .map(|h| (h.body, h.contact.force, h.contact.point_b)),
        )?;
        self.commit_step(time);
        Ok(count)
    }
}

pub(super) fn advance_world(
    world: &mut System,
    dt: f64,
    hits: impl Iterator<Item = (usize, Vec3, Vec3)>,
) -> Result<(), Error> {
    world
        .step_with_loads(dt, |bodies| {
            for (body, force, point) in hits {
                bodies[body].apply_force_at(force, point);
            }
        })
        .map_err(Error::Rigid)
}
