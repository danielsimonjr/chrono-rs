//! Frictional smooth contact between nonadjacent shell triangles.
use super::{Error, Mesh};
use crate::{
    geometry::CollisionMesh,
    math::Vec3,
    physics::{smc, HertzMaterial, Material, Smc, SmcMaterial},
};

/// Uniform contact properties for both sides of the shell. Set a positive
/// sweep radius in metres before stepping. The default law is Hertz.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SelfContact {
    pub sweep_radius: f64,
    pub friction: f64,
    pub restitution: f64,
    pub smc: Smc,
    pub coefficients: SmcMaterial,
    pub elasticity: HertzMaterial,
}

impl Default for SelfContact {
    fn default() -> Self {
        Self {
            sweep_radius: 0.,
            friction: 0.6,
            restitution: 0.4,
            smc: Smc::default(),
            coefficients: SmcMaterial::default(),
            elasticity: HertzMaterial::default(),
        }
    }
}

impl SelfContact {
    fn surface(self) -> Result<smc::Surface, Error> {
        if self.sweep_radius <= 0.
            || !(2. * self.sweep_radius).is_finite()
            || self.friction < 0.
            || !(self.friction as f32).is_finite()
            || !(0.0..=1.0).contains(&self.restitution)
            || !self.smc.valid()
            || !self.coefficients.valid()
            || !self.elasticity.valid()
        {
            return Err(Error::InvalidMaterial);
        }
        Ok(smc::Surface {
            // ChContactTriangleXYZ::GetContactableMass returns one even
            // when the triangle has fixed nodes or a different actual mass.
            mass: 1.,
            material: Material {
                friction: Some(self.friction),
                restitution: Some(self.restitution),
                ..Material::default()
            },
            smc_material: self.coefficients,
            hertz_material: self.elasticity,
        })
    }
}

/// One swept contact at the current configuration, in world coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShellContact {
    /// Triangle IDs in A, B order.
    pub faces: [usize; 2],
    /// Witness on A in metres.
    pub point_a: Vec3,
    /// Witness on B in metres.
    pub point_b: Vec3,
    /// Force on B in newtons. A receives its negative at point_a.
    pub force: Vec3,
}

impl Mesh {
    /// Detect self-contacts at the current configuration, apply opposing
    /// smooth forces for one step and return the geometric contact count.
    /// Shared node IDs exclude a face pair. The solver uses the current
    /// witness velocities, without carrying tangential displacement between
    /// steps. Choose a step that resolves contact and shell stiffness.
    pub fn step_with_self_contact(
        &mut self,
        dt: f64,
        settings: SelfContact,
    ) -> Result<usize, Error> {
        let contacts = self.self_contacts(dt, settings)?;
        let mut loads = Vec::with_capacity(contacts.len() * 2);
        for hit in &contacts {
            loads.push((hit.faces[0], hit.point_a, -hit.force));
            loads.push((hit.faces[1], hit.point_b, hit.force));
        }
        self.step_with_contacts(dt, &loads)?;
        Ok(contacts.len())
    }

    /// Evaluate the same contacts as step_with_self_contact without advancing.
    /// The proposed timestep determines the one-step tangential displacement.
    /// Geometric contacts with zero force are retained.
    pub fn self_contacts(
        &self,
        dt: f64,
        settings: SelfContact,
    ) -> Result<Vec<ShellContact>, Error> {
        let surface = settings.surface()?;
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidStep);
        }
        if self.nodes.len() > CollisionMesh::MAX_ELEMENTS
            || self.triangles.len() > CollisionMesh::MAX_ELEMENTS
        {
            return Err(Error::ContactLimit);
        }
        if self.triangles.len() < 2 {
            return Ok(Vec::new());
        }
        let mesh = CollisionMesh::from_nodes(
            self.nodes.iter().map(|node| node.position).collect(),
            self.triangles.iter().map(|face| face.ids).collect(),
        )
        .ok_or(Error::InvalidFace)?;
        let hits = mesh
            .self_contacts(settings.sweep_radius)
            .ok_or(Error::ContactLimit)?;
        let mut contacts = Vec::with_capacity(hits.len());
        for ([a, b], hit) in hits {
            let va = self.contact_velocity(a, hit.point_a)?;
            let vb = self.contact_velocity(b, hit.point_b)?;
            let force = smc::surface_force(settings.smc, &surface, &surface, hit, vb - va, dt)
                .ok_or(Error::NonFinite)?;
            contacts.push(ShellContact {
                faces: [a, b],
                point_a: hit.point_a,
                point_b: hit.point_b,
                force,
            });
        }
        Ok(contacts)
    }
}
