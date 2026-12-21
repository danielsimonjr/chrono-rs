//! Joint velocity projection of a free rigid mesh and an XYZ surface.
use super::{
    bullet, face_weights, Error, ExplicitMethod, Hit, Interface, Mesh, Participants, Projection,
    Target, TriangleContact, TriangleImpact, Vec3, NO_EDGES,
};
use crate::{
    geometry::{CollisionMesh, RigidXyzHistory, SurfacePair},
    math::{Frame, Quat},
};
use std::collections::BTreeSet;

mod multiple;
pub use multiple::{MultipleContacts, RigidPairContact, RigidTriangleHistory, StackContacts};

/// The body frame is at the center of mass and aligned with the principal axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidTriangle {
    /// Body-local coordinates, in outward winding order.
    pub vertices: [Vec3; 3],
    pub mass: f64,
    pub inertia: Vec3,
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    /// Body-local radians per second.
    pub angular_velocity: Vec3,
}

/// Indexed rigid surface. All faces share the same six velocity components.
#[derive(Clone, Debug, PartialEq)]
pub struct RigidMesh {
    /// Body-local coordinates in the principal frame at the center of mass.
    pub vertices: Vec<Vec3>,
    /// Outward-wound triangles. Share vertex indices along connected edges.
    pub faces: Vec<[usize; 3]>,
    pub mass: f64,
    pub inertia: Vec3,
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    /// Body-local radians per second.
    pub angular_velocity: Vec3,
}

impl RigidMesh {
    fn collision_mesh(&self) -> Result<CollisionMesh, Error> {
        if self.faces.is_empty()
            || self.faces.len() > CollisionMesh::MAX_ELEMENTS
            || self.vertices.len() > CollisionMesh::MAX_ELEMENTS
            || self.vertices.iter().any(|v| !v.is_finite())
        {
            return Err(Error::InvalidProjection);
        }
        let mut unique = BTreeSet::new();
        for &face in &self.faces {
            let mut key = face;
            key.sort_unstable();
            if !unique.insert(key) || face.iter().any(|&id| id >= self.vertices.len()) {
                return Err(Error::InvalidProjection);
            }
            let vertices = face.map(|id| self.vertices[id]);
            face_weights(vertices, vertices[0])?;
        }
        CollisionMesh::from_nodes(self.vertices.clone(), self.faces.clone())
            .ok_or(Error::InvalidProjection)
    }
}

/// Cached rigid geometry and child contacts for one rigid and deformable pair.
/// Use a separate history for each pair, including during separation.
#[derive(Clone, Debug, Default)]
pub struct RigidHistory {
    rigid: Option<CollisionMesh>,
    faces: Vec<[usize; 3]>,
    radii: [f64; 2],
    envelopes: [f64; 2],
    children: RigidXyzHistory,
}

impl RigidHistory {
    /// Drop all cached geometry and contacts before restarting a trajectory.
    pub fn clear(&mut self) {
        *self = Self::default();
    }
}

impl From<RigidTriangle> for RigidMesh {
    fn from(t: RigidTriangle) -> Self {
        Self {
            vertices: t.vertices.to_vec(),
            faces: vec![[0, 1, 2]],
            mass: t.mass,
            inertia: t.inertia,
            position: t.position,
            rotation: t.rotation,
            velocity: t.velocity,
            angular_velocity: t.angular_velocity,
        }
    }
}

// Keep the predicted state separate so failed steps never mutate either
// participant and do not require a second copy of the rigid topology.
pub(super) struct Motion {
    pub(super) mass: f64,
    pub(super) inertia: Vec3,
    pub(super) position: Vec3,
    pub(super) rotation: Quat,
    pub(super) velocity: Vec3,
    /// Body-local radians per second.
    pub(super) angular_velocity: Vec3,
}

/// Incoming swept witnesses and the projected world force on the XYZ face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidContact {
    /// Index into the rigid face list, zero for a single triangle.
    pub rigid_face: usize,
    pub face: [usize; 3],
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub normal: Vec3,
    pub distance: f64,
    pub force: Vec3,
}

/// Non-smooth contact coefficients for a rigid or deformable surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceMaterial {
    /// Nonnegative Coulomb friction coefficient.
    pub friction: f64,
    /// Newton restitution coefficient in [0, 1].
    pub restitution: f64,
}

impl SurfaceMaterial {
    fn compose(self, other: Self) -> Self {
        Self {
            friction: self.friction.min(other.friction),
            restitution: self.restitution.min(other.restitution),
        }
    }

    // ChContactMaterial stores coefficients as floats. Validate both inputs
    // before composition so a smaller coefficient cannot mask invalid data.
    fn chrono(self) -> Result<Self, Error> {
        if self.friction < 0.
            || !(self.friction as f32).is_finite()
            || !(0.0..=1.0).contains(&self.restitution)
        {
            return Err(Error::InvalidProjection);
        }
        Ok(Self {
            friction: f64::from(self.friction as f32),
            restitution: f64::from(self.restitution as f32),
        })
    }
}

/// Reactions from a joint solve. Entries within each family retain callback order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CoupledContacts {
    /// Forces on the deformable surface from the rigid body.
    pub rigid: Vec<RigidContact>,
    /// Internal contact and world force on its second face.
    pub internal: Vec<(TriangleContact, Vec3)>,
}

use crate::physics::ContactCompliance;

/// Per-surface compliance for sliding contact in a coupled mesh stack.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SurfaceCompliance {
    /// Normal displacement per unit force (m/N).
    pub normal: f64,
    /// Tangential displacement per unit force (m/N), active with normal compliance.
    pub tangent: f64,
    /// Damping time constant in seconds.
    pub damping: f64,
}

impl From<SurfaceCompliance> for ContactCompliance {
    fn from(value: SurfaceCompliance) -> Self {
        Self {
            normal: value.normal,
            tangential: value.tangent,
            damping: value.damping,
            ..Self::default()
        }
    }
}

/// Direct torque resistance between rigid surfaces. XYZ faces have no spin DOFs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SurfaceResistance {
    /// Rolling torque limit divided by normal force, in metres.
    pub rolling: f64,
    /// Spinning torque limit divided by normal force, in metres.
    pub spinning: f64,
    /// Tangential angular displacement per unit torque, rad/(N m).
    pub rolling_compliance: f64,
    /// Normal angular displacement per unit torque, rad/(N m).
    pub spinning_compliance: f64,
}

impl SurfaceResistance {
    pub(super) fn active(self) -> bool {
        self.rolling > 0. || self.spinning > 0.
    }

    fn valid(self) -> bool {
        [
            self.rolling,
            self.spinning,
            self.rolling_compliance,
            self.spinning_compliance,
        ]
        .into_iter()
        .all(crate::physics::valid_nsc_coefficient)
    }

    fn combine(self, other: Self) -> Result<Self, Error> {
        let sum = |a: f64, b: f64| f64::from(a as f32 + b as f32);
        let law = Self {
            rolling: f64::from(self.rolling.min(other.rolling) as f32),
            spinning: f64::from(self.spinning.min(other.spinning) as f32),
            rolling_compliance: sum(self.rolling_compliance, other.rolling_compliance),
            spinning_compliance: sum(self.spinning_compliance, other.spinning_compliance),
        };
        law.valid().then_some(law).ok_or(Error::InvalidProjection)
    }
}

#[derive(Clone, Copy, Default)]
struct SurfaceProperties<'a> {
    compliance: Option<&'a [SurfaceCompliance]>,
    cohesion: Option<&'a [f64]>,
    resistance: Option<&'a [SurfaceResistance]>,
}

impl SurfaceProperties<'_> {
    fn valid(self, count: usize) -> bool {
        self.compliance.is_none_or(|c| {
            c.len() == count && c.iter().all(|&law| ContactCompliance::from(law).valid())
        }) && self
            .resistance
            .is_none_or(|r| r.len() == count && r.iter().copied().all(SurfaceResistance::valid))
            && self.cohesion.is_none_or(|c| {
                c.len() == count && c.iter().copied().all(crate::physics::valid_nsc_coefficient)
            })
    }

    fn combine(self, a: usize, b: usize) -> Result<Interface, Error> {
        let compliance = match self.compliance {
            Some(c) => ContactCompliance::from(c[a])
                .combine(c[b].into())
                .ok_or(Error::InvalidProjection)?,
            None => ContactCompliance::default(),
        };
        let cohesion = self
            .cohesion
            .map_or(0., |c| f64::from(c[a].min(c[b]) as f32));
        Ok(Interface {
            resistance: SurfaceResistance::default(),
            compliance,
            cohesion,
        })
    }
}

#[derive(Clone, Copy)]
struct StackLaws<'a> {
    materials: &'a [SurfaceMaterial],
    properties: SurfaceProperties<'a>,
}

enum ConstraintPair {
    Bodies(
        RigidPairContact,
        [Frame; 2],
        SurfaceMaterial,
        f64,
        Interface,
    ),
    Rigid(Pair, Interface),
    Internal(TriangleImpact, Interface),
}

impl Target for ConstraintPair {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        match self {
            Self::Bodies(hit, frames, law, threshold, interface) => Ok(Some(Hit {
                interface: *interface,
                participants: Participants::Bodies {
                    bodies: hit.bodies,
                    witnesses: [hit.point_a, hit.point_b],
                    frames: *frames,
                },
                axes: crate::math::contact_axes(hit.normal),
                gap: hit.distance,
                velocity: Vec3::ZERO,
                friction: law.friction,
                restitution: law.restitution,
                bounce_threshold: *threshold,
            })),
            Self::Rigid(pair, interface) => Ok(pair.contact(mesh)?.map(|hit| Hit {
                interface: *interface,
                ..hit
            })),
            Self::Internal(pair, interface) => Ok(pair.contact(mesh)?.map(|hit| Hit {
                interface: *interface,
                ..hit
            })),
        }
    }
}

struct Pair {
    body_index: usize,
    hit: RigidContact,
    frame: Frame,
    friction: f64,
    restitution: f64,
    bounce_threshold: f64,
}

impl Target for Pair {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        let h = self.hit;
        let weights = face_weights(h.face.map(|id| mesh.nodes[id].position), h.point_b)?;
        let [a, b, c] = h.face;
        let [x, y, z] = weights;
        Ok(Some(Hit {
            interface: Default::default(),
            participants: Participants::Rigid {
                body_index: self.body_index,
                witnesses: [h.point_a, h.point_b],
                face: [(a, x), (b, y), (c, z)],
                arm: self
                    .frame
                    .rotation
                    .conjugate()
                    .rotate(h.point_a - self.frame.position),
                rotation: self.frame.rotation,
            },
            axes: crate::math::contact_axes(h.normal),
            gap: h.distance,
            velocity: Vec3::ZERO,
            friction: self.friction,
            restitution: self.restitution,
            bounce_threshold: self.bounce_threshold,
        }))
    }
}

// Match ChBody::IntStateIncrement, including the small-angle branch.
fn increment(v: Vec3) -> Quat {
    let theta2 = v.norm_squared();
    let (w, k) = if theta2 > 1e-30 {
        let theta = theta2.sqrt();
        let (s, c) = (0.5 * theta).sin_cos();
        (c, s / theta)
    } else {
        (1., 0.5)
    };
    Quat::new(w, v.x * k, v.y * k, v.z * k)
}

fn validate_surface(radii: [f64; 2], envelopes: [f64; 2], friction: f64) -> Result<(), Error> {
    if radii
        .iter()
        .chain(&envelopes)
        .any(|&r| r < 0. || !(r as f32).is_finite())
        || radii[0] + radii[1] <= 0.
        || !friction.is_finite()
        || friction < 0.
    {
        return Err(Error::InvalidProjection);
    }
    Ok(())
}

impl Motion {
    fn validate(&self) -> Result<(), Error> {
        let i = self.inertia;
        if [self.mass, i.x, i.y, i.z]
            .iter()
            .any(|&m| !m.is_finite() || m <= 0.)
            || !self.rotation.is_finite()
            || (self.rotation.norm() - 1.).abs() > 1e-10
            || !self.position.is_finite()
            || !self.velocity.is_finite()
            || !self.angular_velocity.is_finite()
        {
            return Err(Error::InvalidProjection);
        }
        Ok(())
    }

    fn predict(&mut self, dt: f64, gravity: Vec3) -> Result<(), Error> {
        let i = self.inertia;
        let w = self.angular_velocity;
        let gyro = w.cross(Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z));
        self.angular_velocity -= Vec3::new(gyro.x / i.x, gyro.y / i.y, gyro.z / i.z) * dt;
        self.velocity += gravity * dt;
        self.position += self.velocity * dt;
        self.rotation = self.rotation * increment(self.angular_velocity * dt);
        self.validate()
    }

    pub(super) fn pack(&self, mass: &mut Vec<f64>, rhs: &mut Vec<f64>) {
        let i = self.inertia;
        let w = self.angular_velocity;
        let p = self.velocity * self.mass;
        mass.extend([self.mass, self.mass, self.mass, i.x, i.y, i.z]);
        rhs.extend([p.x, p.y, p.z, i.x * w.x, i.y * w.y, i.z * w.z]);
    }

    pub(super) fn correct(&mut self, dt: f64, values: &[f64]) -> Result<(), Error> {
        let v = Vec3::new(values[0], values[1], values[2]);
        let w = Vec3::new(values[3], values[4], values[5]);
        self.position += (v - self.velocity) * dt;
        self.rotation = self.rotation * increment((w - self.angular_velocity) * dt);
        self.velocity = v;
        self.angular_velocity = w;
        self.validate()
    }
}

impl Mesh {
    /// Advance both systems with semi-implicit Euler and one coupled
    /// projected solve. Sweep radii are in rigid, deformable order.
    /// The body experiences mesh gravity and contact, with zero restitution.
    pub fn step_rigid_triangle(
        &mut self,
        dt: f64,
        body: &mut RigidTriangle,
        faces: &[[usize; 3]],
        radii: [f64; 2],
        friction: f64,
        settings: Projection,
    ) -> Result<Vec<RigidContact>, Error> {
        self.step_rigid_triangle_with_envelopes(dt, body, faces, radii, [0.; 2], friction, settings)
    }

    /// Expand the contact search by nonnegative envelopes in metres, rigid
    /// first. Witnesses and signed gaps refer to the physical swept surfaces.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_triangle_with_envelopes(
        &mut self,
        dt: f64,
        body: &mut RigidTriangle,
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
        settings: Projection,
    ) -> Result<Vec<RigidContact>, Error> {
        self.step_rigid_triangle_impact(
            dt, body, faces, radii, envelopes, friction, 0., 0.1, settings,
        )
    }

    /// Couple a rigid triangle and XYZ surface with Newton restitution.
    /// The coefficient must be in [0, 1]. The minimum rebound speed is in m/s.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_triangle_impact(
        &mut self,
        dt: f64,
        body: &mut RigidTriangle,
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
        restitution: f64,
        bounce_threshold: f64,
        settings: Projection,
    ) -> Result<Vec<RigidContact>, Error> {
        let mut mesh = RigidMesh::from(*body);
        let contacts = self.step_rigid_mesh(
            dt,
            &mut mesh,
            faces,
            radii,
            envelopes,
            friction,
            restitution,
            bounce_threshold,
            settings,
        )?;
        body.position = mesh.position;
        body.rotation = mesh.rotation;
        body.velocity = mesh.velocity;
        body.angular_velocity = mesh.angular_velocity;
        Ok(contacts)
    }

    /// Advance a free rigid mesh and a deformable surface in one projected solve.
    /// Radii and envelopes are in metres, rigid first. The contact face index
    /// refers to the original order of the rigid triangles.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_mesh(
        &mut self,
        dt: f64,
        body: &mut RigidMesh,
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
        restitution: f64,
        bounce_threshold: f64,
        settings: Projection,
    ) -> Result<Vec<RigidContact>, Error> {
        self.step_rigid_surface(
            dt,
            body,
            faces,
            radii,
            envelopes,
            SurfaceMaterial {
                friction,
                restitution,
            },
            bounce_threshold,
            settings,
            None,
            None,
        )
        .map(|result| result.rigid)
    }

    /// Advance both participants while retaining Bullet compound child contacts.
    /// Changes to rigid vertices, face lists, radii or envelopes start a fresh
    /// query. Failed steps preserve the history and both participants.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_mesh_tracked(
        &mut self,
        dt: f64,
        body: &mut RigidMesh,
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
        restitution: f64,
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidHistory,
    ) -> Result<Vec<RigidContact>, Error> {
        self.step_rigid_surface(
            dt,
            body,
            faces,
            radii,
            envelopes,
            SurfaceMaterial {
                friction,
                restitution,
            },
            bounce_threshold,
            settings,
            Some(history),
            None,
        )
        .map(|result| result.rigid)
    }

    /// Project rigid contacts and self-contact between disjoint deformable
    /// triangles together. Both use the same friction and rebound settings.
    /// The deformable radius and envelope apply to both sides of self-contact.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_mesh_with_self_contact(
        &mut self,
        dt: f64,
        body: &mut RigidMesh,
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
        restitution: f64,
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidHistory,
    ) -> Result<CoupledContacts, Error> {
        let material = SurfaceMaterial {
            friction,
            restitution,
        };
        self.step_rigid_surface(
            dt,
            body,
            faces,
            radii,
            envelopes,
            material,
            bounce_threshold,
            settings,
            Some(history),
            Some(material),
        )
    }

    /// Solve rigid contact and self-contact with separate surface materials.
    /// Pass the rigid material first. Chrono takes the lesser coefficient
    /// independently for friction and restitution at the rigid interface.
    /// Internal contacts use the deformable material on both sides.
    #[allow(clippy::too_many_arguments)]
    pub fn step_rigid_mesh_with_materials(
        &mut self,
        dt: f64,
        body: &mut RigidMesh,
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        materials: [SurfaceMaterial; 2],
        bounce_threshold: f64,
        settings: Projection,
        history: &mut RigidHistory,
    ) -> Result<CoupledContacts, Error> {
        let [rigid, skin] = materials;
        let rigid = rigid.chrono()?;
        let skin = skin.chrono()?;
        let interface = rigid.compose(skin);
        self.step_rigid_surface(
            dt,
            body,
            faces,
            radii,
            envelopes,
            interface,
            bounce_threshold,
            settings,
            Some(history),
            Some(skin),
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn step_rigid_surface(
        &mut self,
        dt: f64,
        body: &mut RigidMesh,
        faces: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        interface: SurfaceMaterial,
        bounce_threshold: f64,
        settings: Projection,
        history: Option<&mut RigidHistory>,
        skin_material: Option<SurfaceMaterial>,
    ) -> Result<CoupledContacts, Error> {
        let SurfaceMaterial {
            friction,
            restitution,
        } = interface;
        super::validate_impact(restitution, bounce_threshold)?;
        let mut next = Motion {
            mass: body.mass,
            inertia: body.inertia,
            position: body.position,
            rotation: body.rotation,
            velocity: body.velocity,
            angular_velocity: body.angular_velocity,
        };
        next.validate()?;
        validate_surface(radii, envelopes, friction)?;
        let cached = history
            .as_deref()
            .and_then(|h| h.rigid.as_ref())
            .filter(|m| m.vertices() == body.vertices && m.faces() == body.faces);
        let rigid = match cached {
            Some(mesh) => mesh.clone(),
            None => body.collision_mesh()?,
        };
        let skin = bullet::surface(self, faces, &mut BTreeSet::new())?;
        let frame = Frame {
            position: body.position,
            rotation: body.rotation,
        };
        // ChCollisionModel stores the search envelopes as single precision.
        // Remove them before computing the moment arm and face weights.
        let [ea, eb] = envelopes.map(|e| f64::from(e as f32));
        // Stage child updates until projection accepts both states.
        let (hits, children) = if let Some(h) = history.as_deref() {
            let empty = RigidXyzHistory::default();
            let previous = if cached.is_some()
                && h.faces == faces
                && h.radii == radii
                && h.envelopes == envelopes
            {
                &h.children
            } else {
                &empty
            };
            rigid
                .rigid_xyz_contacts_tracked(&skin, frame, radii, [ea, eb], previous)
                .ok_or(Error::InvalidProjection)?
        } else {
            let hits = rigid
                .rigid_xyz_contacts(&skin, frame, radii, [ea, eb])
                .ok_or(Error::InvalidProjection)?;
            (hits, RigidXyzHistory::default())
        };
        let hits = hits
            .into_iter()
            .map(|([i, j], hit)| ([0, i, j], hit))
            .collect();
        let pairs = self.surface_constraints(
            settings.solver.max_iterations,
            0,
            &skin,
            faces,
            &[[radii[1], eb]],
            |_| (interface, ea),
            skin_material,
            bounce_threshold,
            &children,
            hits,
            1,
            |_| frame,
            Vec::new(),
            None,
            &[],
        )?;
        next.predict(dt, self.gravity)?;
        let forces = self.project_coupled(
            dt,
            ExplicitMethod::SemiImplicit,
            &[],
            (&pairs, NO_EDGES),
            settings,
            std::slice::from_mut(&mut next),
        )?;
        if let Some(h) = history {
            h.rigid = Some(rigid);
            faces.clone_into(&mut h.faces);
            h.radii = radii;
            h.envelopes = envelopes;
            h.children = children;
        }
        body.position = next.position;
        body.rotation = next.rotation;
        body.velocity = next.velocity;
        body.angular_velocity = next.angular_velocity;

        let mut result = CoupledContacts::default();
        for (pair, force) in pairs.into_iter().zip(forces) {
            match pair {
                ConstraintPair::Bodies(..) => unreachable!("one rigid body"),
                ConstraintPair::Rigid(pair, _) => {
                    result.rigid.push(RigidContact { force, ..pair.hit })
                }
                ConstraintPair::Internal(pair, _) => result.internal.push((pair.contact, force)),
            }
        }
        Ok(result)
    }

    // Both APIs project in dispatcher order, including interleaved self contacts.
    #[allow(clippy::too_many_arguments)]
    fn surface_constraints(
        &self,
        _max_iterations: usize,
        link_count: usize,
        skin: &CollisionMesh,
        faces: &[[usize; 3]],
        skin_margins: &[[f64; 2]],
        interface: impl Fn(usize) -> (SurfaceMaterial, f64),
        skin_material: Option<SurfaceMaterial>,
        bounce_threshold: f64,
        children: &RigidXyzHistory,
        hits: Vec<([usize; 3], crate::geometry::Contact)>,
        split: usize,
        frame: impl Fn(usize) -> Frame,
        body_hits: Vec<([usize; 4], crate::geometry::Contact)>,
        stack_materials: Option<StackLaws<'_>>,
        fixed: &[bool],
    ) -> Result<Vec<ConstraintPair>, Error> {
        // A stack stores rigid materials first, followed by one shared
        // surface material or a material per face. Other APIs supply
        // their own precomposed rigid interface.
        let face_material = |id: usize| -> Result<SurfaceMaterial, Error> {
            if let Some(materials) = stack_materials {
                let skin = &materials.materials[split..];
                return skin
                    .get(if skin.len() == 1 { 0 } else { id })
                    .copied()
                    .ok_or(Error::InvalidProjection);
            }
            skin_material.ok_or(Error::InvalidProjection)
        };
        let envelope = |id: usize| {
            let index = if skin_margins.len() == 1 { 0 } else { id };
            f64::from(skin_margins[index][1] as f32)
        };
        let internal =
            if skin_material.is_some() && skin_margins.iter().any(|m| m[0] > 0.) && faces.len() > 1
            {
                if stack_materials.is_some() {
                    skin.stack_self_contacts(children, split, skin_margins)
                } else {
                    let [radius, eb] = skin_margins[0];
                    skin.indexed_xyz_contacts(None, [eb; 2], [radius; 2], None)
                }
                .ok_or(Error::InvalidProjection)?
            } else {
                Vec::new()
            };
        let properties = stack_materials.map(|s| s.properties).unwrap_or_default();
        #[cfg(target_arch = "wasm32")]
        let limit =
            crate::wasm::projection_limit(_max_iterations).ok_or(Error::InvalidProjection)?;
        #[cfg(not(target_arch = "wasm32"))]
        let limit = usize::MAX;
        let mut remaining = limit
            .checked_sub(link_count)
            .ok_or(Error::InvalidProjection)?;
        let mut pairs =
            Vec::with_capacity((hits.len() + internal.len() + body_hits.len()).min(remaining));
        // Charge only active contacts, after filtering and fixed-body checks.
        let mut add = |pair| {
            let angular =
                matches!(&pair, ConstraintPair::Bodies(_, _, _, _, law) if law.resistance.active());
            remaining = remaining
                .checked_sub(1 + usize::from(angular))
                .ok_or(Error::InvalidProjection)?;
            pairs.push(pair);
            Ok::<_, Error>(())
        };
        for (pair, hit) in children.ordered_contacts(hits, internal, split, body_hits) {
            match pair {
                SurfacePair::Bodies(a, b, i, j) => {
                    if !fixed.is_empty() && fixed[a] && fixed[b] {
                        continue;
                    }
                    let materials = stack_materials.ok_or(Error::InvalidProjection)?;
                    let mut law = properties.combine(a, b)?;
                    if let Some(r) = properties.resistance {
                        law.resistance = r[a].combine(r[b])?;
                    }
                    add(ConstraintPair::Bodies(
                        RigidPairContact {
                            bodies: [a, b],
                            faces: [i, j],
                            point_a: hit.point_a,
                            point_b: hit.point_b,
                            normal: hit.normal,
                            distance: hit.depth,
                            torque: Vec3::ZERO,
                            force: Vec3::ZERO,
                        },
                        [frame(a), frame(b)],
                        materials.materials[a].compose(materials.materials[b]),
                        bounce_threshold,
                        law,
                    ))?;
                }
                SurfacePair::Rigid(body_index, rigid_face, id) => {
                    let (base, ea) = interface(body_index);
                    let eb = envelope(id);
                    let SurfaceMaterial {
                        friction,
                        restitution,
                    } = match stack_materials {
                        Some(_) => base.compose(face_material(id)?),
                        None => base,
                    };
                    // A stationary support against fixed nodes has no
                    // participating DOFs, even if a free corner has zero weight.
                    if fixed.get(body_index) == Some(&true) {
                        let face = faces[id];
                        let weights = face_weights(
                            face.map(|n| self.nodes[n].position),
                            hit.point_b + hit.normal * eb,
                        )?;
                        if face
                            .into_iter()
                            .zip(weights)
                            .all(|(n, w)| self.nodes[n].fixed || w == 0.)
                        {
                            continue;
                        }
                    }
                    add(ConstraintPair::Rigid(
                        Pair {
                            body_index,
                            frame: frame(body_index),
                            friction,
                            restitution,
                            bounce_threshold,
                            hit: RigidContact {
                                rigid_face,
                                face: faces[id],
                                point_a: hit.point_a - hit.normal * ea,
                                point_b: hit.point_b + hit.normal * eb,
                                normal: hit.normal,
                                distance: hit.depth + ea + eb,
                                force: Vec3::ZERO,
                            },
                        },
                        properties.combine(body_index, split + id)?,
                    ))?
                }
                SurfacePair::Internal(i, j) => {
                    let SurfaceMaterial {
                        friction,
                        restitution,
                    } = face_material(i)?.compose(face_material(j)?);
                    let (ea, eb) = (envelope(i), envelope(j));
                    let contact = TriangleContact {
                        first: faces[i],
                        second: faces[j],
                        point_a: hit.point_a - hit.normal * ea,
                        point_b: hit.point_b + hit.normal * eb,
                        normal: hit.normal,
                        distance: hit.depth + ea + eb,
                        friction,
                    };
                    if contact.contact(self)?.is_some() {
                        add(ConstraintPair::Internal(
                            TriangleImpact {
                                contact,
                                restitution,
                                bounce_threshold,
                            },
                            properties.combine(split + i, split + j)?,
                        ))?;
                    }
                }
            }
        }
        Ok(pairs)
    }
}
