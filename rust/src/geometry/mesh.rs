//! Indexed triangle surfaces for rigid contact.
use super::{Aabb, Contact, Cuboid, Primitive};
use crate::{
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::{collections::BTreeMap, sync::Arc};

mod capsule;
mod cuboid;
mod cylinder;
mod mesh_pair;
mod patch;
mod sphere;

#[derive(Debug, PartialEq)]
struct Data {
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
    vertex_faces: Vec<Vec<usize>>,
}

/// A rigid, zero-thickness triangle surface in body coordinates. Copies
/// share immutable geometry and connectivity. Primitive tests are two-sided.
/// Swept mesh pairs use the winding to define each outward normal.
/// Use explicit mass and principal moments for a moving body.
#[derive(Clone, Debug, PartialEq)]
pub struct CollisionMesh(Arc<Data>);

fn checked_frame(frame: Frame) -> Option<Frame> {
    if !frame.position.is_finite()
        || !frame.rotation.is_finite()
        || frame.rotation.norm() < f64::MIN_POSITIVE
    {
        return None;
    }
    Some(Frame::new(frame.position, frame.rotation))
}

impl CollisionMesh {
    /// Common narrow phase for rigid bodies and URDF collision instances.
    /// The mesh is always first. Callers handle bounds and work limits.
    pub(crate) fn primitive_contacts(
        &self,
        frame: Frame,
        primitive: Primitive,
        other: Frame,
    ) -> Option<Vec<Contact>> {
        match primitive {
            Primitive::Sphere(s) => self.sphere_contacts(frame, other.position, s.radius()),
            Primitive::Cuboid(s) => self.box_contacts(frame, other, s),
            Primitive::Capsule(s) => self.capsule_contacts(frame, other, s),
            Primitive::Cylinder(s) => self.cylinder_contacts(frame, other, s),
        }
    }

    /// Maximum input vertices and faces per collider, counted separately.
    pub const MAX_ELEMENTS: usize = 1 << 16;

    /// Weld vertices at identical positions, including signed zeros. This
    /// connects neighboring triangles exported with distinct normal or UV
    /// indices. No distance tolerance is applied to nearby thin features.
    pub fn new(surface: TriangleMesh) -> Option<Self> {
        if surface.vertices().len() > Self::MAX_ELEMENTS
            || surface.faces().len() > Self::MAX_ELEMENTS
        {
            return None;
        }
        let mut vertices = Vec::with_capacity(surface.vertices().len());
        let mut ids = BTreeMap::new();
        let mut remap = Vec::with_capacity(surface.vertices().len());
        for &v in surface.vertices() {
            let key = [v.x, v.y, v.z].map(|x| if x == 0. { 0 } else { x.to_bits() });
            let id = *ids.entry(key).or_insert_with(|| {
                vertices.push(v);
                vertices.len() - 1
            });
            remap.push(id);
        }
        let mut faces = Vec::with_capacity(surface.faces().len());
        let mut vertex_faces = vec![Vec::new(); vertices.len()];
        for &face in surface.faces() {
            let [a, b, c] = face.map(|v| remap[v]);
            // TriangleMesh has already checked the indices and 3D area.
            let normal = (vertices[b] - vertices[a]).cross(vertices[c] - vertices[a]);
            if !normal.norm().is_finite() {
                return None;
            }
            for i in [a, b, c] {
                vertex_faces[i].push(faces.len());
            }
            faces.push([a, b, c]);
        }
        Some(Self(Arc::new(Data {
            vertices,
            faces,
            vertex_faces,
        })))
    }

    pub fn vertices(&self) -> &[Vec3] {
        &self.0.vertices
    }

    pub fn faces(&self) -> &[[usize; 3]] {
        &self.0.faces
    }

    fn vertex_faces(&self, vertex: usize) -> &[usize] {
        &self.0.vertex_faces[vertex]
    }

    /// Tight world-space bounds of the triangles. Unreferenced positions
    /// do not enlarge the broad-phase collision region.
    pub fn bounds(&self, frame: Frame) -> Option<Aabb> {
        let frame = checked_frame(frame)?;
        let mut bounds = Aabb::default();
        for (i, &vertex) in self.vertices().iter().enumerate() {
            if self.vertex_faces(i).is_empty() {
                continue;
            }
            let point = frame.transform_point(vertex);
            if !point.is_finite() {
                return None;
            }
            bounds.include(point);
        }
        Some(bounds)
    }
}
