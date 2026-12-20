//! Two-way smooth contact between deformable triangles and rigid spheres.
use super::{smc, CollisionFilter, CollisionMesh, Error, Mesh, SelfContact, Vec3};
use crate::physics::System;

/// A contact between shell face A and rigid sphere B, in world coordinates.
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
    /// Force on the sphere in newtons at point_b.
    pub force: Vec3,
}

impl Mesh {
    /// Evaluate sphere contacts without stepping. Only spherical rigid shapes
    /// participate in shell contact. Both systems must use the same SMC law.
    pub fn sphere_contacts(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
    ) -> Result<Vec<SphereContact>, Error> {
        let mut remaining = 1 << 24;
        self.sphere_contacts_with_budget(world, dt, settings, &mut remaining)
    }

    pub(super) fn sphere_contacts_with_budget(
        &self,
        world: &System,
        dt: f64,
        settings: SelfContact,
        budget: &mut usize,
    ) -> Result<Vec<SphereContact>, Error> {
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
            if body.radius == 0.
                || !self.filter.allows(CollisionFilter {
                    family: body.family,
                    mask: body.mask,
                })
            {
                continue;
            }
            *budget = budget
                .checked_sub(self.triangles.len())
                .ok_or(Error::ContactLimit)?;
            let center = body.position
                + body
                    .orientation
                    .normalized()
                    .rotate(body.reference_to_com.position);
            let hits = mesh
                .indexed_sphere_contacts(center, body.radius, settings.sweep_radius)
                .ok_or(Error::NonFinite)?;
            if contacts.len() + hits.len() > CollisionMesh::MAX_ELEMENTS {
                return Err(Error::ContactLimit);
            }
            let sphere = smc::Surface::from(body);
            let (linear, angular) = if body.fixed {
                (Vec3::ZERO, Vec3::ZERO)
            } else {
                body.limited_velocities()
            };
            for (face, hit) in hits {
                let va = self.contact_velocity(face, hit.point_a)?;
                let vb = linear + angular.cross(hit.point_b - body.position);
                let force = smc::surface_force(settings.smc, &shell, &sphere, hit, vb - va, dt)
                    .ok_or(Error::NonFinite)?;
                contacts.push(SphereContact {
                    face,
                    body: id,
                    point_a: hit.point_a,
                    point_b: hit.point_b,
                    normal: hit.normal,
                    depth: hit.depth,
                    effective_radius: hit.effective_radius,
                    force,
                });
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
        self.step_sphere_contacts(world, dt, settings, false)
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
        self.step_sphere_contacts(world, dt, settings, true)
    }

    fn step_sphere_contacts(
        &mut self,
        world: &mut System,
        dt: f64,
        settings: SelfContact,
        self_contact: bool,
    ) -> Result<usize, Error> {
        let hits = self.sphere_contacts(world, dt, settings)?;
        let mut count = hits.len();
        let mut loads: Vec<_> = hits
            .iter()
            .map(|hit| (hit.face, hit.point_a, -hit.force))
            .collect();
        if self_contact {
            let local = self.self_contacts(dt, settings)?;
            count += local.len();
            super::append_self_loads(&mut loads, &local);
        }
        let time = self.prepare_step(dt, &[], &loads)?;
        advance_world(world, dt, &hits)?;
        self.commit_step(time);
        Ok(count)
    }
}

pub(super) fn advance_world(
    world: &mut System,
    dt: f64,
    hits: &[SphereContact],
) -> Result<(), Error> {
    world
        .step_with_loads(dt, |bodies| {
            for hit in hits {
                bodies[hit.body].apply_force_at(hit.force, hit.point_b);
            }
        })
        .map_err(Error::Rigid)
}
