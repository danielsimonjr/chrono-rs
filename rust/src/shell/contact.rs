//! Frictional smooth contact within a shell or between two shells.
mod rigid;
use super::{Error, Mesh};
use crate::{
    geometry::{CollisionMesh, Contact},
    math::{Frame, Vec3},
    physics::{smc, HertzMaterial, Material, Smc, SmcMaterial, System},
};
pub use rigid::{BoxContact, CapsuleContact, CylinderContact, RigidMeshContact, SphereContact};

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
    /// Unit normal from A toward B in world coordinates.
    pub normal: Vec3,
    /// Signed separation in metres. Negative values indicate penetration.
    pub depth: f64,
    /// Geometric effective radius in metres, before any SMC law override.
    pub effective_radius: f64,
    /// Force on B in newtons. A receives its negative at point_a.
    pub force: Vec3,
}

/// A group contact with mesh IDs in A, B order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroupContact {
    /// Equal IDs denote self-contact.
    pub meshes: [usize; 2],
    /// Face IDs are local to their respective meshes. Force acts on B.
    pub contact: ShellContact,
}

fn append_self_loads(loads: &mut Vec<(usize, Vec3, Vec3)>, contacts: &[ShellContact]) {
    loads.reserve(contacts.len() * 2);
    for hit in contacts {
        loads.push((hit.faces[0], hit.point_a, -hit.force));
        loads.push((hit.faces[1], hit.point_b, hit.force));
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct CollisionFilter {
    family: u8,
    mask: u16,
}

impl Default for CollisionFilter {
    fn default() -> Self {
        Self {
            family: 0,
            mask: u16::MAX,
        }
    }
}

impl CollisionFilter {
    fn allows(self, other: Self) -> bool {
        self.mask & (1 << other.family) != 0 && other.mask & (1 << self.family) != 0
    }
}

impl Mesh {
    /// Assign the family (0 through 15) and allowed partner bits for this
    /// shell. Both masks must admit a pair. Self-contact requires the shell's
    /// own bit. Explicitly supplied nodal and contact loads are unaffected.
    pub fn set_collision_filter(&mut self, family: u8, mask: u16) -> Result<(), Error> {
        if family >= 16 {
            return Err(Error::InvalidFamily);
        }
        self.filter = CollisionFilter { family, mask };
        Ok(())
    }

    /// Current family and allowed partner mask. Defaults to (0, 0xffff).
    pub fn collision_filter(&self) -> (u8, u16) {
        (self.filter.family, self.filter.mask)
    }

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
        if !self.filter.allows(other.filter)
            || self.triangles.is_empty()
            || other.triangles.is_empty()
            || (pair.is_none() && self.triangles.len() < 2)
        {
            return Ok(Vec::new());
        }
        let mesh = self.collision_surface()?;
        let second = pair.map(|(mesh, _)| mesh.collision_surface()).transpose()?;
        let hits = mesh
            .indexed_contacts(
                second.as_ref(),
                settings.sweep_radius,
                pair.map_or(settings.sweep_radius, |(_, material)| material.sweep_radius),
                self.scalar_contacts && other.scalar_contacts,
            )
            .ok_or(Error::ContactLimit)?;
        hits.into_iter()
            .map(|hit| contact_force([self, other], [&surface, partner], settings.smc, dt, hit))
            .collect()
    }

    /// Maximum number of shells in one synchronized group.
    pub const MAX_GROUP_SIZE: usize = 256;

    /// Advance all shells once, including every cross-mesh pair and selected
    /// self-contacts. Settings and flags follow mesh order. All meshes must
    /// share a time and SMC law. Returns the total number of contact points.
    /// Limits apply across the group (65,536 nodes, faces and contacts each).
    pub fn step_group(
        meshes: &mut [Self],
        dt: f64,
        settings: &[SelfContact],
        self_contact: &[bool],
    ) -> Result<usize, Error> {
        Self::advance_group(meshes, None, dt, settings, self_contact)
    }

    /// Advance a group and one shared rigid world from the same starting state.
    /// Includes sphere contacts on every shell and the shell contacts selected
    /// by [Self::step_group]. The count excludes rigid-only contacts. All shells
    /// must share the world's clock and SMC law. Failure advances no participant.
    pub fn step_group_with_spheres(
        meshes: &mut [Self],
        world: &mut System,
        dt: f64,
        settings: &[SelfContact],
        self_contact: &[bool],
    ) -> Result<usize, Error> {
        Self::advance_group(
            meshes,
            Some((world, rigid::Shapes::Spheres)),
            dt,
            settings,
            self_contact,
        )
    }

    /// Advance every shell and the rigid world once, including rigid
    /// spheres, capsules, boxes and triangle meshes. Cross-shell, self and rigid contacts
    /// share the group limits. Rigid-only contacts do not enter the count.
    pub fn step_group_with_rigid_bodies(
        meshes: &mut [Self],
        world: &mut System,
        dt: f64,
        settings: &[SelfContact],
        self_contact: &[bool],
    ) -> Result<usize, Error> {
        Self::advance_group(
            meshes,
            Some((world, rigid::Shapes::AllSupported)),
            dt,
            settings,
            self_contact,
        )
    }

    fn advance_group(
        meshes: &mut [Self],
        world: Option<(&mut System, rigid::Shapes)>,
        dt: f64,
        settings: &[SelfContact],
        self_contact: &[bool],
    ) -> Result<usize, Error> {
        let mut remaining = 1 << 24;
        let mut loads = vec![Vec::new(); meshes.len().min(Self::MAX_GROUP_SIZE)];
        let mut count =
            Self::visit_group(meshes, dt, settings, self_contact, &mut remaining, |hit| {
                let [i, j] = hit.meshes;
                let c = hit.contact;
                loads[i].push((c.faces[0], c.point_a, -c.force));
                loads[j].push((c.faces[1], c.point_b, c.force));
            })?;
        let mut rigid_loads = Vec::new();
        if let Some((system, shapes)) = &world {
            for (i, mesh) in meshes.iter().enumerate() {
                let hits =
                    mesh.rigid_contacts(system, dt, settings[i], &mut remaining, *shapes, |hit| {
                        hit
                    })?;
                count += hits.len();
                if count > CollisionMesh::MAX_ELEMENTS {
                    return Err(Error::ContactLimit);
                }
                for hit in hits {
                    let c = hit.contact;
                    loads[i].push((c.faces[0], c.point_a, -c.force));
                    rigid_loads.push((hit.body, c.force, c.point_b));
                }
            }
        }
        let time = meshes[0].time;
        for (mesh, contacts) in meshes.iter_mut().zip(&loads) {
            mesh.prepare_step(dt, &[], contacts)?;
        }
        if let Some((system, _)) = world {
            rigid::advance_world(system, dt, rigid_loads.into_iter())?;
        }
        for mesh in meshes {
            mesh.commit_step(time + dt);
        }
        Ok(count)
    }

    /// Report contacts for [Self::step_group] without advancing any shell.
    /// The timestep is used for one-step friction. Records are ordered by
    /// mesh pair, with self-contact and collision filters applied.
    pub fn group_contacts(
        meshes: &[Self],
        dt: f64,
        settings: &[SelfContact],
        self_contact: &[bool],
    ) -> Result<Vec<GroupContact>, Error> {
        let mut contacts = Vec::new();
        let mut remaining = 1 << 24;
        Self::visit_group(meshes, dt, settings, self_contact, &mut remaining, |hit| {
            contacts.push(hit)
        })?;
        Ok(contacts)
    }

    fn visit_group(
        meshes: &[Self],
        dt: f64,
        settings: &[SelfContact],
        self_contact: &[bool],
        remaining: &mut usize,
        mut visit: impl FnMut(GroupContact),
    ) -> Result<usize, Error> {
        let n = meshes.len();
        if n == 0 || settings.len() != n || self_contact.len() != n {
            return Err(Error::InvalidTopology);
        }
        if n > Self::MAX_GROUP_SIZE
            || meshes.iter().map(|m| m.nodes.len()).sum::<usize>() > CollisionMesh::MAX_ELEMENTS
            || meshes.iter().map(|m| m.triangles.len()).sum::<usize>() > CollisionMesh::MAX_ELEMENTS
        {
            return Err(Error::ContactLimit);
        }
        let time = meshes[0].time;
        if !dt.is_finite() || dt <= 0. || meshes.iter().any(|m| m.time != time) {
            return Err(Error::InvalidStep);
        }
        let law = settings[0].smc;
        let mut prepared = Vec::with_capacity(n);
        for (mesh, &material) in meshes.iter().zip(settings) {
            if material.smc != law {
                return Err(Error::InvalidMaterial);
            }
            let surface = material.surface()?;
            let geometry = mesh.collision_surface()?;
            let radius = material.sweep_radius;
            let bounds = geometry
                .bounds(Frame::IDENTITY)
                .ok_or(Error::NonFinite)?
                .inflate(Vec3::new(radius, radius, radius));
            prepared.push((geometry, bounds, surface));
        }
        let mut count = 0;
        for i in 0..n {
            let (first, bounds, a) = &prepared[i];
            if first.faces().is_empty() {
                continue;
            }
            for j in i..n {
                let (second, other_bounds, b) = &prepared[j];
                if (i == j && !self_contact[i])
                    || !meshes[i].filter.allows(meshes[j].filter)
                    || second.faces().is_empty()
                    || !bounds.overlaps(*other_bounds)
                {
                    continue;
                }
                let hits = first
                    .indexed_query_at(
                        (i != j).then_some(second),
                        None,
                        settings[i].sweep_radius,
                        settings[j].sweep_radius,
                        meshes[i].scalar_contacts && meshes[j].scalar_contacts,
                        remaining,
                    )
                    .ok_or(Error::ContactLimit)?;
                count += hits.len();
                if count > CollisionMesh::MAX_ELEMENTS {
                    return Err(Error::ContactLimit);
                }
                for hit in hits {
                    let c = contact_force([&meshes[i], &meshes[j]], [a, b], law, dt, hit)?;
                    visit(GroupContact {
                        meshes: [i, j],
                        contact: c,
                    });
                }
            }
        }
        Ok(count)
    }
}

fn contact_force(
    meshes: [&Mesh; 2],
    surfaces: [&smc::Surface; 2],
    law: Smc,
    dt: f64,
    (faces, hit): ([usize; 2], Contact),
) -> Result<ShellContact, Error> {
    let va = meshes[0].contact_velocity(faces[0], hit.point_a)?;
    let vb = meshes[1].contact_velocity(faces[1], hit.point_b)?;
    let force = smc::surface_force(law, surfaces[0], surfaces[1], hit, vb - va, dt)
        .ok_or(Error::NonFinite)?;
    Ok(ShellContact {
        faces,
        point_a: hit.point_a,
        point_b: hit.point_b,
        normal: hit.normal,
        depth: hit.depth,
        effective_radius: hit.effective_radius,
        force,
    })
}
