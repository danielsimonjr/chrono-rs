//! Frictional smooth contact between nonadjacent shell triangles.
use super::{Error, Mesh};
use crate::{
    geometry::CollisionMesh,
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
            return self.step(dt).map(|()| 0);
        }
        let mesh = CollisionMesh::from_nodes(
            self.nodes.iter().map(|node| node.position).collect(),
            self.triangles.iter().map(|face| face.ids).collect(),
        )
        .ok_or(Error::InvalidFace)?;
        let hits = mesh
            .self_contacts(settings.sweep_radius)
            .ok_or(Error::ContactLimit)?;
        let count = hits.len();
        let mut loads = Vec::with_capacity(count * 2);
        for ([a, b], hit) in hits {
            let va = self.contact_velocity(a, hit.point_a)?;
            let vb = self.contact_velocity(b, hit.point_b)?;
            let force = smc::surface_force(settings.smc, &surface, &surface, hit, vb - va, dt)
                .ok_or(Error::NonFinite)?;
            loads.push((a, hit.point_a, -force));
            loads.push((b, hit.point_b, force));
        }
        self.step_with_contacts(dt, &loads)?;
        Ok(count)
    }
}
