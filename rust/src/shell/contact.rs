//! Frictional smooth contact within a shell or between two shells.
use super::{Error, Mesh};
use crate::{
    geometry::CollisionMesh,
    math::Vec3,
    physics::{smc, HertzMaterial, Material, Smc, SmcMaterial},
};

/// Contact properties of one shell surface. Set a positive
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

fn append_self_loads(loads: &mut Vec<(usize, Vec3, Vec3)>, contacts: &[ShellContact]) {
    loads.reserve(contacts.len() * 2);
    for hit in contacts {
        loads.push((hit.faces[0], hit.point_a, -hit.force));
        loads.push((hit.faces[1], hit.point_b, hit.force));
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
        let contacts = self.self_contacts(dt, settings)?;
        let mut loads = Vec::new();
        append_self_loads(&mut loads, &contacts);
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
        self.evaluate_contacts(None, dt, settings)
    }

    /// Query only contacts between two synchronized shells. Face IDs are
    /// local to each mesh. Both surfaces use the same contact material.
    pub fn contacts_with(
        &self,
        other: &Self,
        dt: f64,
        settings: SelfContact,
        other_radius: f64,
    ) -> Result<Vec<ShellContact>, Error> {
        self.contacts_with_materials(
            other,
            dt,
            settings,
            SelfContact {
                sweep_radius: other_radius,
                ..settings
            },
        )
    }

    /// Query two synchronized shells with independent surface properties.
    /// Both surfaces must specify the same system-wide SMC force law.
    pub fn contacts_with_materials(
        &self,
        other: &Self,
        dt: f64,
        settings: SelfContact,
        second: SelfContact,
    ) -> Result<Vec<ShellContact>, Error> {
        if self.time != other.time {
            return Err(Error::InvalidStep);
        }
        if settings.smc != second.smc {
            return Err(Error::InvalidMaterial);
        }
        self.evaluate_contacts(Some((other, second)), dt, settings)
    }

    /// Apply cross-mesh forces and advance both shells atomically. This
    /// excludes self-contact within each shell. Returns the contact count.
    pub fn step_with_mesh(
        &mut self,
        other: &mut Self,
        dt: f64,
        settings: SelfContact,
        other_radius: f64,
    ) -> Result<usize, Error> {
        self.step_with_materials(
            other,
            dt,
            settings,
            SelfContact {
                sweep_radius: other_radius,
                ..settings
            },
        )
    }

    /// Advance both shells atomically with the same material composition
    /// as [Self::contacts_with_materials]. Excludes self-contact.
    pub fn step_with_materials(
        &mut self,
        other: &mut Self,
        dt: f64,
        settings: SelfContact,
        second: SelfContact,
    ) -> Result<usize, Error> {
        self.step_with_combined_contacts(other, dt, settings, second, [false, false])
    }

    /// Advance both shells once with cross-mesh contact and optional
    /// self-contact on each side, in [self, other] order. All forces use
    /// the same pre-step states. Returns the total geometric contact count.
    /// Neither mesh advances if any search or either proposed step fails.
    pub fn step_with_combined_contacts(
        &mut self,
        other: &mut Self,
        dt: f64,
        settings: SelfContact,
        second: SelfContact,
        self_contact: [bool; 2],
    ) -> Result<usize, Error> {
        let hits = self.contacts_with_materials(other, dt, settings, second)?;
        let mut count = hits.len();
        let mut loads = Vec::with_capacity(hits.len());
        loads.extend(hits.iter().map(|c| (c.faces[0], c.point_a, -c.force)));
        if self_contact[0] {
            let local = self.self_contacts(dt, settings)?;
            count += local.len();
            append_self_loads(&mut loads, &local);
        }
        let time = self.prepare_step(dt, &[], &loads)?;
        loads.clear();
        loads.extend(hits.iter().map(|c| (c.faces[1], c.point_b, c.force)));
        if self_contact[1] {
            let local = other.self_contacts(dt, second)?;
            count += local.len();
            append_self_loads(&mut loads, &local);
        }
        let other_time = other.prepare_step(dt, &[], &loads)?;
        self.commit_step(time);
        other.commit_step(other_time);
        Ok(count)
    }

    fn collision_surface(&self) -> Result<CollisionMesh, Error> {
        CollisionMesh::from_nodes(
            self.nodes.iter().map(|node| node.position).collect(),
            self.triangles.iter().map(|face| face.ids).collect(),
        )
        .ok_or(Error::InvalidFace)
    }

    fn evaluate_contacts(
        &self,
        pair: Option<(&Self, SelfContact)>,
        dt: f64,
        settings: SelfContact,
    ) -> Result<Vec<ShellContact>, Error> {
        let surface = settings.surface()?;
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidStep);
        }
        let other = pair.map_or(self, |(mesh, _)| mesh);
        let second_surface = pair.map(|(_, second)| second.surface()).transpose()?;
        let partner = second_surface.as_ref().unwrap_or(&surface);
        for mesh in [self, other] {
            if mesh.nodes.len() > CollisionMesh::MAX_ELEMENTS
                || mesh.triangles.len() > CollisionMesh::MAX_ELEMENTS
            {
                return Err(Error::ContactLimit);
            }
        }
        if self.triangles.is_empty()
            || other.triangles.is_empty()
            || (pair.is_none() && self.triangles.len() < 2)
        {
            return Ok(Vec::new());
        }
        let mesh = self.collision_surface()?;
        let hits = match pair {
            Some((second, material)) => mesh.indexed_contacts(
                &second.collision_surface()?,
                settings.sweep_radius,
                material.sweep_radius,
            ),
            None => mesh.self_contacts(settings.sweep_radius),
        }
        .ok_or(Error::ContactLimit)?;
        let mut contacts = Vec::with_capacity(hits.len());
        for ([a, b], hit) in hits {
            let va = self.contact_velocity(a, hit.point_a)?;
            let vb = other.contact_velocity(b, hit.point_b)?;
            let force = smc::surface_force(settings.smc, &surface, partner, hit, vb - va, dt)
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
