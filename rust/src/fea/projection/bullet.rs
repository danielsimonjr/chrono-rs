//! Scalar triangle manifolds for deformable XYZ contact surfaces.
use super::{
    face_weights, Error, ExplicitMethod, Hit, Mesh, Participants, Projection, Target, Vec3,
    NO_EDGES,
};
use crate::geometry::CollisionMesh;
use std::collections::{BTreeMap, BTreeSet};

/// A single constraint between two XYZ triangles on the incoming mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TriangleContact {
    pub first: [usize; 3],
    pub second: [usize; 3],
    /// World contact point on the first triangle, including its sweep.
    pub point_a: Vec3,
    /// World contact point on the second triangle, including its sweep.
    pub point_b: Vec3,
    /// Unit vector from the first surface toward the second.
    pub normal: Vec3,
    /// Signed gap in metres. Penetration is negative. An envelope may yield a positive gap.
    pub distance: f64,
    pub friction: f64,
}

/// A swept triangle contact with Newton restitution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TriangleImpact {
    pub contact: TriangleContact,
    /// Coefficient in [0, 1].
    pub restitution: f64,
    /// Minimum rebound speed in metres per second.
    pub bounce_threshold: f64,
}

impl From<TriangleContact> for TriangleImpact {
    fn from(contact: TriangleContact) -> Self {
        Self {
            contact,
            restitution: 0.,
            bounce_threshold: 0.1,
        }
    }
}

impl Target for TriangleImpact {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        super::impact(
            || self.contact.contact(mesh),
            self.restitution,
            self.bounce_threshold,
        )
    }
}

impl Target for TriangleContact {
    fn contact(&self, mesh: &Mesh) -> Result<Option<Hit>, Error> {
        if !self.point_a.is_finite()
            || !self.point_b.is_finite()
            || !self.normal.is_finite()
            || (self.normal.norm_squared() - 1.).abs() > 1e-10
            || !self.distance.is_finite()
            || !self.friction.is_finite()
            || self.friction < 0.
            || self.first.iter().any(|i| self.second.contains(i))
        {
            return Err(Error::InvalidProjection);
        }
        // ChContactTriangleXYZ::ComputeUVfromP projects both swept
        // witnesses onto their own planes without clamping barycentrics.
        let weights = |ids: [usize; 3], point| {
            let [a, b, c] = ids.map(|id| {
                mesh.node(id)
                    .map(|node| node.position)
                    .ok_or(Error::InvalidNode)
            });
            face_weights([a?, b?, c?], point)
        };
        let [a, b, c] = weights(self.first, self.point_a)?;
        let [d, e, f] = weights(self.second, self.point_b)?;
        let [i, j, k] = self.first;
        let [l, m, n] = self.second;
        let nodes = [(i, -a), (j, -b), (k, -c), (l, d), (m, e), (n, f)];
        if nodes.iter().all(|&(id, w)| mesh.nodes[id].fixed || w == 0.) {
            return Ok(None);
        }
        Ok(Some(Hit {
            participants: Participants::Triangles {
                nodes,
                witnesses: [self.point_a, self.point_b],
            },
            axes: crate::math::contact_axes(self.normal),
            gap: self.distance,
            friction: self.friction,
            velocity: Vec3::ZERO,
            restitution: 0.,
            bounce_threshold: 0.,
        }))
    }
}

// Compact by node identity, preserving distinct coincident vertices.
fn surface(
    mesh: &Mesh,
    faces: &[[usize; 3]],
    used: &mut BTreeSet<usize>,
) -> Result<CollisionMesh, Error> {
    if faces.len() > CollisionMesh::MAX_ELEMENTS {
        return Err(Error::InvalidProjection);
    }
    let mut ids = BTreeMap::new();
    let mut vertices = Vec::new();
    let mut triangles = Vec::with_capacity(faces.len());
    let mut unique = BTreeSet::new();
    for &face in faces {
        let mut key = face;
        key.sort_unstable();
        if !unique.insert(key) {
            return Err(Error::InvalidProjection);
        }
        let mut local = [0; 3];
        for (slot, id) in local.iter_mut().zip(face) {
            if used.contains(&id) {
                return Err(Error::InvalidProjection);
            }
            let p = mesh.node(id).ok_or(Error::InvalidNode)?.position;
            *slot = *ids.entry(id).or_insert_with(|| {
                vertices.push(p);
                vertices.len() - 1
            });
        }
        let [a, b, c] = local.map(|i| vertices[i]);
        if super::super::chrono_length((b - a).cross(c - a)) < 1e-10 {
            return Err(Error::InvalidProjection);
        }
        triangles.push(local);
    }
    used.extend(ids.into_keys());
    CollisionMesh::from_nodes(vertices, triangles).ok_or(Error::InvalidProjection)
}

impl Mesh {
    /// Compute penetrating triangle contacts using the scalar Bullet mesh
    /// algorithm with identity transforms and zero envelope. Recompute on
    /// the current configuration before every projected step.
    pub fn bullet_surface_contacts(
        &self,
        first: &[[usize; 3]],
        second: &[[usize; 3]],
        radii: [f64; 2],
        friction: f64,
    ) -> Result<Vec<TriangleContact>, Error> {
        self.bullet_surface_contacts_with_envelopes(first, second, radii, [0.; 2], friction)
    }

    /// Expand the search by each surface's nonnegative envelope in metres.
    /// Returned points and signed distances refer to the physical sweeps.
    pub fn bullet_surface_contacts_with_envelopes(
        &self,
        first: &[[usize; 3]],
        second: &[[usize; 3]],
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
    ) -> Result<Vec<TriangleContact>, Error> {
        self.triangle_contacts(first, Some(second), radii, envelopes, friction)
    }

    /// Query one deforming surface using the same scalar geometry as
    /// [Self::bullet_surface_contacts]. Return each pair once in face index
    /// order, excluding triangles with any shared node ID.
    pub fn bullet_self_contacts(
        &self,
        faces: &[[usize; 3]],
        radius: f64,
        friction: f64,
    ) -> Result<Vec<TriangleContact>, Error> {
        self.bullet_self_contacts_with_envelope(faces, radius, 0., friction)
    }

    /// Use one common envelope on both sides of each self-contact pair.
    pub fn bullet_self_contacts_with_envelope(
        &self,
        faces: &[[usize; 3]],
        radius: f64,
        envelope: f64,
        friction: f64,
    ) -> Result<Vec<TriangleContact>, Error> {
        self.triangle_contacts(faces, None, [radius; 2], [envelope; 2], friction)
    }

    fn triangle_contacts(
        &self,
        first: &[[usize; 3]],
        other: Option<&[[usize; 3]]>,
        radii: [f64; 2],
        envelopes: [f64; 2],
        friction: f64,
    ) -> Result<Vec<TriangleContact>, Error> {
        let sum = radii[0] + radii[1];
        if envelopes
            .iter()
            .chain(&radii)
            .any(|&r| r < 0. || !(r as f32).is_finite())
            || !sum.is_finite()
            || sum <= 0.
            || !friction.is_finite()
            || friction < 0.
        {
            return Err(Error::InvalidProjection);
        }
        // ChCollisionModel stores envelopes as floats. Bullet expands the
        // sweeps before narrowing and refreshing each pair of witnesses.
        let [ea, eb] = envelopes.map(|e| f64::from(e as f32));
        let offsets = [radii[0] + ea, radii[1] + eb];
        let mut used = BTreeSet::new();
        let a = surface(self, first, &mut used)?;
        let b = other
            .map(|faces| surface(self, faces, &mut used))
            .transpose()?;
        let second = other.unwrap_or(first);
        if first.is_empty() || second.is_empty() {
            return Ok(Vec::new());
        }
        let hits = a
            .indexed_xyz_contacts(b.as_ref(), offsets, radii)
            .ok_or(Error::InvalidProjection)?;
        let mut result = Vec::with_capacity(hits.len());
        for ([i, j], hit) in hits {
            let pair = TriangleContact {
                first: first[i],
                second: second[j],
                point_a: hit.point_a - hit.normal * ea,
                point_b: hit.point_b + hit.normal * eb,
                normal: hit.normal,
                distance: hit.depth + ea + eb,
                friction,
            };
            if pair.contact(self)?.is_some() {
                result.push(pair);
            }
        }
        Ok(result)
    }

    /// Project triangle contacts with per-contact restitution. Return link
    /// forces followed by the world reaction on each second triangle.
    pub fn step_projected_mesh_impacts(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        contacts: &[TriangleImpact],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, contacts, NO_EDGES, settings)
    }

    /// Project supplied triangle contacts with zero restitution. Return link
    /// forces followed by the world reaction on each second triangle.
    pub fn step_projected_mesh_contacts(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        contacts: &[TriangleContact],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        self.project(dt, method, links, contacts, NO_EDGES, settings)
    }
}
