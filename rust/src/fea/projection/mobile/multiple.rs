//! One velocity solve for moving rigid meshes contacting the same mesh.
use super::{
    bullet, CollisionMesh, ConstraintPair, Error, ExplicitMethod, Frame, Mesh, Motion, Projection,
    RigidContact, RigidMesh, RigidTriangle, StackLaws, SurfaceCompliance, SurfaceMaterial,
    SurfaceProperties, SurfaceResistance, TriangleContact, Vec3, NO_EDGES,
};
use crate::{geometry, rotation_spline::from_rot_vec};
use std::collections::BTreeSet;

/// Joint projection results in callback order within each family.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MultipleContacts {
    /// Body index and reaction on the deformable surface.
    pub rigid: Vec<(usize, RigidContact)>,
    /// Internal contact and world force on its second face.
    pub internal: Vec<(TriangleContact, Vec3)>,
}

/// A rigid pair in body registration order. The normal points from A to B.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidPairContact {
    pub bodies: [usize; 2],
    pub faces: [usize; 2],
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub normal: Vec3,
    pub distance: f64,
    /// World force on B at point_b. A receives the opposite force at point_a.
    pub force: Vec3,
    /// Direct world torque on B, excluding the moment of the contact force.
    pub torque: Vec3,
}

/// Contacts from one simultaneous rigid and deformable solve.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StackContacts {
    pub surface: MultipleContacts,
    pub pairs: Vec<RigidPairContact>,
}

/// Proxy order and NSC constraint slots for a sequence of meshes and faces.
/// Slots retain scaled compliance in callback order across material and filter
/// changes. Clear the history to start with fresh constraints.
/// Keep the same body indices across steps, including during free flight.
#[derive(Clone, Debug, Default)]
pub struct RigidTriangleHistory {
    meshes: Vec<CollisionMesh>,
    faces: Vec<[usize; 3]>,
    margins: Vec<[f64; 2]>,
    proxies: geometry::RigidTriangleHistory,
    stack: bool,
    slots: super::super::ConstraintSlots,
}

impl RigidTriangleHistory {
    /// Start a new trajectory or reassign body identities.
    pub fn clear(&mut self) {
        *self = Self::default();
    }
}

// Validate every input before any minimum can mask an invalid coefficient.
fn batch_materials(
    materials: &[SurfaceMaterial],
    count: usize,
) -> Result<(Vec<SurfaceMaterial>, SurfaceMaterial), Error> {
    let (skin, rigid) = materials.split_last().ok_or(Error::InvalidProjection)?;
    if rigid.len() != count || !(1..=256).contains(&count) {
        return Err(Error::InvalidProjection);
    }
    Ok((
        rigid
            .iter()
            .copied()
            .map(SurfaceMaterial::chrono)
            .collect::<Result<_, _>>()?,
        skin.chrono()?,
    ))
}

fn shared_margins(
    count: usize,
    radii: [f64; 2],
    envelopes: [f64; 2],
) -> Result<Vec<[f64; 2]>, Error> {
    if !(1..=256).contains(&count) {
        return Err(Error::InvalidProjection);
    }
    let mut margins = vec![[radii[0], envelopes[0]]; count + 1];
    margins[count] = [radii[1], envelopes[1]];
    Ok(margins)
}

const DEFAULT_FILTERS: [(u8, u16); 257] = [(0, 0x7fff); 257];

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
        let margins = shared_margins(bodies.len(), radii, envelopes)?;
        let material = SurfaceMaterial {
            friction,
            restitution,
        };
        Ok(self
            .step_rigid_batch(
                dt,
                bodies,
                faces,
                &[],
                &margins,
                material,
                |_| material,
                bounce_threshold,
                settings,
                history,
                false,
                None,
                &[],
                &[],
            )?
            .0
            .surface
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
        let margins = shared_margins(bodies.len(), radii, envelopes)?;
        let material = SurfaceMaterial {
            friction,
            restitution,
        };
        self.step_rigid_batch(
            dt,
            bodies,
            faces,
            &[],
            &margins,
            material,
            |_| material,
            bounce_threshold,
            settings,
            history,
            true,
            None,
            &[],
            &[],
        )
        .map(|(result, _)| result.surface)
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
        let margins = shared_margins(bodies.len(), radii, envelopes)?;
        let (rigid, skin) = batch_materials(materials, bodies.len())?;
        self.step_rigid_batch(
            dt,
            bodies,
            faces,
            &[],
            &margins,
            skin,
            |i| rigid[i].compose(skin),
            bounce_threshold,
            settings,
            history,
            true,
            None,
            &[],
            &[],
        )
        .map(|(result, _)| result.surface)
    }

    /// Couple 1–256 rigid bodies with an XYZ surface and each other.
    /// With one body, rigid pairs are empty and skin contacts remain active.
    /// Each indexed body can have one or more faces. Contacts between faces
    /// on the same rigid body are excluded.
    /// Supply materials in body order followed by the deformable material.
    /// All rigid bodies use the first radius and envelope.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack(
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
    ) -> Result<StackContacts, Error> {
        self.step_rigid_stack_linked(
            dt,
            bodies,
            faces,
            &[],
            radii,
            envelopes,
            materials,
            bounce_threshold,
            settings,
            history,
        )
        .map(|(contacts, _)| contacts)
    }

    /// As in [Self::step_rigid_stack], with bilateral XYZ node ties solved
    /// before the contacts in every sweep. Each `[a, b]` ties the positions
    /// of two distinct nodes, at least one of which must be free.
    /// Returns contacts and the world force on node a in link input order.
    /// Node b receives the opposite force.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_linked(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        links: &[[usize; 2]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        materials: &[SurfaceMaterial],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<(StackContacts, Vec<Vec3>), Error> {
        let margins = shared_margins(bodies.len(), radii, envelopes)?;
        let filters = &DEFAULT_FILTERS[..margins.len()];
        if materials.len() != margins.len() {
            return Err(Error::InvalidProjection);
        }
        self.filtered_batch(
            SurfaceProperties::default(),
            dt,
            bodies,
            faces,
            links,
            &margins,
            materials,
            filters,
            bounce_threshold,
            settings,
            history,
            &[],
        )
    }

    /// Couple a stack with one [sweep radius, collision envelope] in metres
    /// per body in registration order and one final pair for the XYZ surface.
    /// Envelopes expand the search only. Changing any margin resets contact history.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_with_margins(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        if !(1..=256).contains(&bodies.len()) {
            return Err(Error::InvalidProjection);
        }
        let filters = &DEFAULT_FILTERS[..=bodies.len()];
        self.step_rigid_stack_filtered(
            dt,
            bodies,
            faces,
            margins,
            materials,
            filters,
            bounce_threshold,
            settings,
            history,
        )
    }

    /// Filter collisions using one (family, mask) per rigid body, then one
    /// for all deformable faces. Families range from 0 through 14. A pair
    /// requires both masks to admit the other family. Changing filters
    /// rebinds only the affected proxies on the next successful step.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_filtered(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        filters: &[(u8, u16)],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        if margins.len() != bodies.len() + 1
            || materials.len() != bodies.len() + 1
            || filters.len() != bodies.len() + 1
        {
            return Err(Error::InvalidProjection);
        }
        self.filtered_batch(
            SurfaceProperties::default(),
            dt,
            bodies,
            faces,
            &[],
            margins,
            materials,
            filters,
            bounce_threshold,
            settings,
            history,
            &[],
        )
        .map(|(contacts, _)| contacts)
    }

    /// As in [Self::step_rigid_stack_filtered], with one filter for each
    /// rigid body followed by one for each XYZ face in input order. The
    /// surface still shares a single material and margin. Changing a face
    /// filter rebinds only that face and preserves unrelated contacts.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_face_filtered(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        filters: &[(u8, u16)],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        if margins.len() != bodies.len() + 1
            || materials.len() != bodies.len() + 1
            || faces.len() > CollisionMesh::MAX_ELEMENTS
            || filters.len() != bodies.len() + faces.len()
        {
            return Err(Error::InvalidProjection);
        }
        self.filtered_batch(
            SurfaceProperties::default(),
            dt,
            bodies,
            faces,
            &[],
            margins,
            materials,
            filters,
            bounce_threshold,
            settings,
            history,
            &[],
        )
        .map(|(contacts, _)| contacts)
    }

    /// Supply one material and filter per rigid mesh, then one per XYZ
    /// triangle in face order. Each contact uses the smaller friction and
    /// restitution independently, including between two deformable faces.
    /// Margins still have one shared entry for the entire XYZ surface.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_face_materials(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        filters: &[(u8, u16)],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        if margins.len() != bodies.len() + 1
            || materials.len() != filters.len()
            || faces.len() > CollisionMesh::MAX_ELEMENTS
            || filters.len() != bodies.len() + faces.len()
        {
            return Err(Error::InvalidProjection);
        }
        self.filtered_batch(
            SurfaceProperties::default(),
            dt,
            bodies,
            faces,
            &[],
            margins,
            materials,
            filters,
            bounce_threshold,
            settings,
            history,
            &[],
        )
        .map(|(contacts, _)| contacts)
    }

    /// Supply one [sweep radius, envelope] in metres, material and filter
    /// for each rigid body followed by each deformable face in input order.
    /// Every rigid and deformable pair requires a positive combined sweep.
    /// Two unswept deformable faces produce no internal contacts.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_face_margins(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        filters: &[(u8, u16)],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        if margins.len() != filters.len()
            || materials.len() != filters.len()
            || faces.len() > CollisionMesh::MAX_ELEMENTS
            || filters.len() != bodies.len() + faces.len()
        {
            return Err(Error::InvalidProjection);
        }
        self.filtered_batch(
            SurfaceProperties::default(),
            dt,
            bodies,
            faces,
            &[],
            margins,
            materials,
            filters,
            bounce_threshold,
            settings,
            history,
            &[],
        )
        .map(|(contacts, _)| contacts)
    }

    /// As in [Self::step_rigid_stack_face_margins], with one fixed flag per
    /// rigid body. Fixed bodies require zero linear and angular velocity.
    /// They retain their pose and report reactions without participating
    /// in the velocity solve. Two fixed bodies produce no constraint.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_fixed(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        filters: &[(u8, u16)],
        fixed: &[bool],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        if bodies.iter().zip(fixed).any(|(body, &locked)| {
            locked && (body.velocity != Vec3::ZERO || body.angular_velocity != Vec3::ZERO)
        }) {
            return Err(Error::InvalidProjection);
        }
        self.step_rigid_stack_kinematic(
            dt,
            bodies,
            faces,
            margins,
            materials,
            filters,
            fixed,
            bounce_threshold,
            settings,
            history,
        )
    }

    /// Prescribe the motion of selected rigid meshes. A true entry holds
    /// world linear velocity and body-local angular velocity constant over
    /// the step. Gravity and impulses only change the unconstrained bodies.
    /// Contacts use the prescribed velocity at the incoming witness.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_kinematic(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        filters: &[(u8, u16)],
        kinematic: &[bool],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        self.step_prescribed(
            dt,
            bodies,
            faces,
            &[],
            margins,
            materials,
            SurfaceProperties::default(),
            filters,
            kinematic,
            bounce_threshold,
            settings,
            history,
        )
        .map(|(contacts, _)| contacts)
    }

    /// Like [Self::step_rigid_stack_kinematic] with one compliance record per
    /// body followed by one per XYZ face. Both surfaces contribute in series.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_compliant(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        compliance: &[SurfaceCompliance],
        filters: &[(u8, u16)],
        kinematic: &[bool],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        self.step_prescribed(
            dt,
            bodies,
            faces,
            &[],
            margins,
            materials,
            SurfaceProperties {
                compliance: Some(compliance),
                cohesion: None,
                resistance: None,
            },
            filters,
            kinematic,
            bounce_threshold,
            settings,
            history,
        )
        .map(|(contacts, _)| contacts)
    }

    /// Like [Self::step_rigid_stack_compliant] with a cohesion impulse
    /// (N s) per body and face. Each pair uses the smaller value.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_cohesive(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        compliance: &[SurfaceCompliance],
        cohesion: &[f64],
        filters: &[(u8, u16)],
        kinematic: &[bool],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        self.step_prescribed(
            dt,
            bodies,
            faces,
            &[],
            margins,
            materials,
            SurfaceProperties {
                compliance: Some(compliance),
                cohesion: Some(cohesion),
                resistance: None,
            },
            filters,
            kinematic,
            bounce_threshold,
            settings,
            history,
        )
        .map(|(contacts, _)| contacts)
    }

    /// Like [Self::step_rigid_stack_cohesive] with one resistance per body
    /// and face. Only rigid pairs use angular constraints. Chrono processes
    /// these pairs after all contacts with sliding constraints alone.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_resistance(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        compliance: &[SurfaceCompliance],
        cohesion: &[f64],
        resistance: &[SurfaceResistance],
        filters: &[(u8, u16)],
        kinematic: &[bool],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<StackContacts, Error> {
        self.step_rigid_stack_resistance_linked(
            dt,
            bodies,
            faces,
            &[],
            margins,
            materials,
            compliance,
            cohesion,
            resistance,
            filters,
            kinematic,
            bounce_threshold,
            settings,
            history,
        )
        .map(|(contacts, _)| contacts)
    }

    /// As in [Self::step_rigid_stack_resistance], with bilateral XYZ ties
    /// solved before the contact rows in each sweep. The second result gives
    /// the world force on the first node of each link in input order, as in
    /// [Self::step_rigid_stack_linked].
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_stack_resistance_linked(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        links: &[[usize; 2]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        compliance: &[SurfaceCompliance],
        cohesion: &[f64],
        resistance: &[SurfaceResistance],
        filters: &[(u8, u16)],
        kinematic: &[bool],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<(StackContacts, Vec<Vec3>), Error> {
        self.step_prescribed(
            dt,
            bodies,
            faces,
            links,
            margins,
            materials,
            SurfaceProperties {
                compliance: Some(compliance),
                cohesion: Some(cohesion),
                resistance: Some(resistance),
            },
            filters,
            kinematic,
            bounce_threshold,
            settings,
            history,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn step_prescribed(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        links: &[[usize; 2]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        properties: SurfaceProperties<'_>,
        filters: &[(u8, u16)],
        kinematic: &[bool],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
    ) -> Result<(StackContacts, Vec<Vec3>), Error> {
        if !properties.valid(materials.len()) {
            return Err(Error::InvalidProjection);
        }
        if !(1..=256).contains(&bodies.len())
            || kinematic.len() != bodies.len()
            || margins.len() != filters.len()
            || materials.len() != filters.len()
            || faces.len() > CollisionMesh::MAX_ELEMENTS
            || filters.len() != bodies.len() + faces.len()
        {
            return Err(Error::InvalidProjection);
        }
        // Stage the end poses before solving. The solver needs the original
        // centers and rotations for the prescribed contact velocities.
        let mut poses = Vec::new();
        for (i, (body, &driven)) in bodies.iter().zip(kinematic).enumerate() {
            if driven && (body.velocity != Vec3::ZERO || body.angular_velocity != Vec3::ZERO) {
                let position = body.position + body.velocity * dt;
                let rotation = body.rotation * from_rot_vec(body.angular_velocity * dt);
                if !position.is_finite()
                    || !rotation.is_finite()
                    || (rotation.norm() - 1.).abs() > 1e-10
                {
                    return Err(Error::InvalidProjection);
                }
                poses.push((i, position, rotation));
            }
        }
        let result = self.filtered_batch(
            properties,
            dt,
            bodies,
            faces,
            links,
            margins,
            materials,
            filters,
            bounce_threshold,
            settings,
            history,
            kinematic,
        )?;
        for (i, position, rotation) in poses {
            bodies[i].position = position;
            bodies[i].rotation = rotation;
        }
        Ok(result)
    }

    #[allow(clippy::too_many_arguments)]
    fn filtered_batch(
        &mut self,
        properties: SurfaceProperties<'_>,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        links: &[[usize; 2]],
        margins: &[[f64; 2]],
        materials: &[SurfaceMaterial],
        filters: &[(u8, u16)],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
        fixed: &[bool],
    ) -> Result<(StackContacts, Vec<Vec3>), Error> {
        if !(1..=256).contains(&bodies.len())
            || filters
                .iter()
                .any(|&(family, mask)| family >= 15 || mask > 0x7fff)
        {
            return Err(Error::InvalidProjection);
        }
        let materials = materials
            .iter()
            .copied()
            .map(SurfaceMaterial::chrono)
            .collect::<Result<Vec<_>, _>>()?;
        let (rigid, triangles) = materials.split_at(bodies.len());
        // Empty surfaces still pass through the common margin validation.
        let skin = triangles.first().copied().unwrap_or(rigid[0]);
        // Different XYZ families may allow each other while vetoing
        // their own family. The dispatcher checks both masks per pair.
        let include_self = match &filters[bodies.len()..] {
            &[(family, mask)] => mask & (1 << family) != 0,
            _ => true,
        };
        // Preserve history across the default and explicit all-colliding APIs.
        let filters = if filters.iter().all(|&f| f == (0, 0x7fff)) {
            &[][..]
        } else {
            filters
        };
        self.step_rigid_batch(
            dt,
            bodies,
            faces,
            links,
            margins,
            skin,
            |i| rigid[i],
            bounce_threshold,
            settings,
            history,
            include_self,
            Some(StackLaws {
                materials: &materials,
                properties,
            }),
            filters,
            fixed,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn step_rigid_batch(
        &mut self,
        dt: f64,
        bodies: &mut [RigidMesh],
        faces: &[[usize; 3]],
        links: &[[usize; 2]],
        margins: &[[f64; 2]],
        material: SurfaceMaterial,
        interface: impl Fn(usize) -> SurfaceMaterial,
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidTriangleHistory,
        include_self: bool,
        stack_materials: Option<StackLaws<'_>>,
        filters: &[(u8, u16)],
        fixed: &[bool],
    ) -> Result<(StackContacts, Vec<Vec3>), Error> {
        if !(1..=256).contains(&bodies.len())
            || (margins.len() != bodies.len() + 1 && margins.len() != bodies.len() + faces.len())
        {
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
        let (rigid_margins, skin_margins) = margins.split_at(bodies.len());
        // Check every cross-surface combination in linear time. A zero
        // sweep on both sides is invalid even when filtered out.
        if margins
            .iter()
            .flatten()
            .any(|&x| x < 0. || !(x as f32).is_finite())
            || (rigid_margins.iter().any(|m| m[0] == 0.) && skin_margins.iter().any(|m| m[0] == 0.))
            || !material.friction.is_finite()
            || material.friction < 0.
        {
            return Err(Error::InvalidProjection);
        }
        // Equivalent shared and per-face margins keep the same history.
        let margins = if skin_margins.len() > 1 && skin_margins.windows(2).all(|w| w[0] == w[1]) {
            &margins[..=bodies.len()]
        } else {
            margins
        };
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
            if fixed.get(index) != Some(&true) {
                motion.predict(dt, self.gravity)?;
            }
            next.push(motion);
        }
        let empty = geometry::RigidTriangleHistory::default();
        let reuse = history.faces == faces
            && history.margins == margins
            && same_geometry
            && history.stack == stack_materials.is_some();
        let prior = if reuse { &history.proxies } else { &empty };

        let (hits, proxies, body_hits) = if !filters.is_empty() {
            skin.multiple_xyz_stack_filtered(&rigid, margins, filters, prior)
                .ok_or(Error::InvalidProjection)?
        } else if stack_materials.is_some() {
            skin.multiple_xyz_stack_margins(&rigid, margins, prior)
                .ok_or(Error::InvalidProjection)?
        } else {
            let [radius, envelope] = skin_margins[0];
            let eb = f64::from(envelope as f32);
            let (hits, proxies) = skin
                .multiple_xyz_contacts(&rigid, [margins[0][0], radius], [margins[0][1], eb], prior)
                .ok_or(Error::InvalidProjection)?;
            (hits, proxies, Vec::new())
        };
        let mut pairs = self.surface_constraints(
            settings.solver.max_iterations,
            links.len(),
            &skin,
            faces,
            skin_margins,
            |i| (interface(i), f64::from(margins[i][1] as f32)),
            include_self.then_some(material),
            bounce_threshold,
            &proxies,
            hits,
            rigid.len(),
            |i| rigid[i].1,
            body_hits,
            stack_materials,
            fixed,
        )?;
        // ChContactContainerNSC has separate sliding and rolling lists.
        // Preserve callback order within each list.
        if stack_materials.is_some_and(|laws| laws.properties.resistance.is_some()) {
            pairs.sort_by_key(|pair| matches!(pair, ConstraintPair::Bodies(_, _, _, _, law) if law.resistance.active()));
        }
        let mut fresh_slots = Default::default();
        let (forces, torques) = self.project_coupled_fixed(
            dt,
            ExplicitMethod::SemiImplicit,
            links,
            (&pairs, NO_EDGES),
            settings,
            &mut next,
            fixed,
            if reuse {
                &mut history.slots
            } else {
                &mut fresh_slots
            },
        )?;
        if !reuse {
            history.slots = fresh_slots;
        }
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
        margins.clone_into(&mut history.margins);
        history.proxies = proxies;
        history.stack = stack_materials.is_some();
        let mut result = StackContacts::default();
        // Link forces precede contact forces. Torques only index contacts.
        let (link_forces, contact_forces) = forces.split_at(links.len());
        for (index, (pair, &force)) in pairs.into_iter().zip(contact_forces).enumerate() {
            match pair {
                ConstraintPair::Bodies(hit, ..) => result.pairs.push(RigidPairContact {
                    force,
                    torque: torques.get(index).copied().unwrap_or(Vec3::ZERO),
                    ..hit
                }),
                ConstraintPair::Rigid(pair, _) => result
                    .surface
                    .rigid
                    .push((pair.body_index, RigidContact { force, ..pair.hit })),
                ConstraintPair::Internal(pair, _) => {
                    result.surface.internal.push((pair.contact, force))
                }
            }
        }
        Ok((result, link_forces.to_vec()))
    }
}
