//! One velocity solve for independent rigid meshes contacting the same mesh.
use super::{
    bullet, validate_surface, CollisionMesh, ConstraintPair, Error, ExplicitMethod, Frame, Mesh,
    Motion, Projection, RigidContact, RigidMesh, RigidTriangle, SurfaceMaterial, TriangleContact,
    Vec3, NO_EDGES,
};
use crate::geometry;
use std::collections::BTreeSet;

/// Joint projection results in callback order within each family.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MultipleContacts {
    /// Body index and reaction on the deformable surface.
    pub rigid: Vec<(usize, RigidContact)>,
    /// Internal contact and world force on its second face.
    pub internal: Vec<(TriangleContact, Vec3)>,
}

/// Proxy order for a fixed sequence of rigid meshes and deformable faces.
/// Keep the same body indices across steps, including during free flight.
#[derive(Clone, Debug, Default)]
pub struct RigidTriangleHistory {
    meshes: Vec<CollisionMesh>,
    faces: Vec<[usize; 3]>,
    radii: [f64; 2],
    envelopes: [f64; 2],
    proxies: geometry::RigidTriangleHistory,
}

impl RigidTriangleHistory {
    /// Start a new trajectory or reassign body identities.
    pub fn clear(&mut self) {
        *self = Self::default();
    }
}

impl Mesh {
    /// Project up to 256 moving triangles against a common XYZ surface.
    /// Each contact carries its body index and the world force on the mesh.
    /// Only rigid-to-mesh contacts participate. All bodies share the same
    /// contact law, but mass, principal moments and pose are independent.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_triangles(
        &mut self,
        dt: f64,
        bodies: &mut [RigidTriangle],
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
        restitution: f64,
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<Vec<(usize, RigidContact)>, Error> {
        if !(1..=256).contains(&bodies.len()) {
            return Err(Error::InvalidProjection);
        }
        let mut meshes: Vec<_> = bodies.iter().copied().map(RigidMesh::from).collect();
        let hits = self.step_rigid_meshes(
            dt,
            &mut meshes,
            faces,
            radii,
            envelopes,
            friction,
            restitution,
            bounce_threshold,
            settings,
            history,
        )?;
        for (body, mesh) in bodies.iter_mut().zip(meshes) {
            body.position = mesh.position;
            body.rotation = mesh.rotation;
            body.velocity = mesh.velocity;
            body.angular_velocity = mesh.angular_velocity;
        }
        Ok(hits)
    }

    /// Advance up to 256 free indexed meshes against the same XYZ surface.
    /// All triangles on one body share a single velocity and spin. A result
    /// identifies both the body index and the face index within that body.
    /// The rigid bodies exclude one another. Self-contact is also excluded.
    /// Rigid vertices and faces are each limited to 65,536 across the batch.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_meshes(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
        restitution: f64,
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<Vec<(usize, RigidContact)>, Error> {
        let material = SurfaceMaterial {
            friction,
            restitution,
        };
        Ok(self
            .step_rigid_batch(
                dt,
                bodies,
                faces,
                radii,
                envelopes,
                material,
                |_| material,
                bounce_threshold,
                settings,
                history,
                false,
            )?
            .rigid)
    }

    /// Solve body-to-surface contacts together with internal surface contacts.
    /// Rigid bodies exclude one another. All contacts share one material.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_meshes_with_self_contact(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
        restitution: f64,
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<MultipleContacts, Error> {
        let material = SurfaceMaterial {
            friction,
            restitution,
        };
        self.step_rigid_batch(
            dt,
            bodies,
            faces,
            radii,
            envelopes,
            material,
            |_| material,
            bounce_threshold,
            settings,
            history,
            true,
        )
    }

    /// Supply one material per rigid mesh in body order, then the deformable material.
    /// Each interface uses the smaller friction and restitution independently.
    /// Self-contact uses the deformable material. Rigid bodies exclude one another.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_meshes_with_materials(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        materials: &[SurfaceMaterial],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<MultipleContacts, Error> {
        let (skin, rigid) = materials.split_last().ok_or(Error::InvalidProjection)?;
        if rigid.len() != bodies.len() || !(1..=256).contains(&bodies.len()) {
            return Err(Error::InvalidProjection);
        }
        let skin = skin.chrono()?;
        let interfaces = rigid
            .iter()
            .map(|m| Ok(m.chrono()?.compose(skin)))
            .collect::<Result<Vec<_>, Error>>()?;
        self.step_rigid_batch(
            dt,
            bodies,
            faces,
            radii,
            envelopes,
            skin,
            |i| interfaces[i],
            bounce_threshold,
            settings,
            history,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn step_rigid_batch(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        material: SurfaceMaterial,
        interface: impl Fn(usize) -> SurfaceMaterial,
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
        include_self: bool,
    ) -> Result<MultipleContacts, Error> {
        if !(1..=256).contains(&bodies.len()) {
            return Err(Error::InvalidProjection);
        }
        let mut vertex_budget = CollisionMesh::MAX_ELEMENTS;
        let mut face_budget = CollisionMesh::MAX_ELEMENTS;
        for body in bodies.iter() {
            vertex_budget = vertex_budget
                .checked_sub(body.vertices.len())
                .ok_or(Error::InvalidProjection)?;
            face_budget = face_budget
                .checked_sub(body.faces.len())
                .ok_or(Error::InvalidProjection)?;
        }
        validate_surface(radii, envelopes, material.friction)?;
        super::super::validate_impact(material.restitution, bounce_threshold)?;
        let skin = bullet::surface(self, faces, &mut BTreeSet::new())?;
        let mut rigid = Vec::with_capacity(bodies.len());
        let mut next = Vec::with_capacity(bodies.len());
        let mut same_geometry = bodies.len() == history.meshes.len();
        for (index, body) in bodies.iter().enumerate() {
            let mut motion = Motion {
                mass: body.mass,
                inertia: body.inertia,
                position: body.position,
                rotation: body.rotation,
                velocity: body.velocity,
                angular_velocity: body.angular_velocity,
            };
            motion.validate()?;
            let mesh = match history.meshes.get(index) {
                Some(mesh) if mesh.vertices() == body.vertices && mesh.faces() == body.faces => {
                    mesh.clone()
                }
                _ => {
                    same_geometry = false;
                    body.collision_mesh()?
                }
            };
            rigid.push((
                mesh,
                Frame {
                    position: body.position,
                    rotation: body.rotation,
                },
            ));
            motion.predict(dt, self.gravity)?;
            next.push(motion);
        }
        let empty = geometry::RigidTriangleHistory::default();
        let prior = if history.faces == faces
            && history.radii == radii
            && history.envelopes == envelopes
            && same_geometry
        {
            &history.proxies
        } else {
            &empty
        };
        let [ea, eb] = envelopes.map(|e| f64::from(e as f32));
        let (hits, proxies) = skin
            .multiple_xyz_contacts(&rigid, radii, [ea, eb], prior)
            .ok_or(Error::InvalidProjection)?;
        let pairs = self.surface_constraints(
            &skin,
            faces,
            radii[1],
            [ea, eb],
            interface,
            include_self.then_some(material),
            bounce_threshold,
            &proxies,
            hits,
            rigid.len(),
            |i| rigid[i].1,
        )?;
        let forces = self.project_coupled(
            dt,
            ExplicitMethod::SemiImplicit,
            &[],
            (&pairs, NO_EDGES),
            settings,
            &mut next,
        )?;
        // No visible changes to the caller's bodies or history until the mesh commits.
        for (body, state) in bodies.iter_mut().zip(next) {
            body.position = state.position;
            body.rotation = state.rotation;
            body.velocity = state.velocity;
            body.angular_velocity = state.angular_velocity;
        }
        if !same_geometry {
            history.meshes = rigid.into_iter().map(|(mesh, _)| mesh).collect();
        }
        faces.clone_into(&mut history.faces);
        history.radii = radii;
        history.envelopes = envelopes;
        history.proxies = proxies;
        let mut result = MultipleContacts::default();
        for (pair, force) in pairs.into_iter().zip(forces) {
            match pair {
                ConstraintPair::Rigid(pair) => result
                    .rigid
                    .push((pair.body_index, RigidContact { force, ..pair.hit })),
                ConstraintPair::Internal(pair) => result.internal.push((pair.contact, force)),
            }
        }
        Ok(result)
    }
}
