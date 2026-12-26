//! Indexed triangle surfaces for rigid contact.
use super::{Aabb, Contact, Cuboid};
use crate::{
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::{
    collections::BTreeMap,
    sync::{Arc, OnceLock},
};

mod capsule;
mod capsule_box;
mod cuboid;
mod cylinder;
pub(super) mod epa;
mod gjk;
mod mesh_pair;
mod patch;
mod rounded;
mod scalar_query;
pub(super) use scalar_query::primitive_core;
pub(crate) mod shape_list;
mod sphere;

pub(crate) enum TriangleProjection {
    Face(f64),
    Boundary([usize; 2], Vec3),
}

/// Signed height for an interior projection, otherwise displacement from
/// the nearest edge or vertex. The caller supplies the unit face normal.
pub(crate) fn triangle_projection(
    vertices: &[Vec3; 3],
    center: Vec3,
    normal: Vec3,
) -> Option<TriangleProjection> {
    let (feature, delta) = sphere::projection(vertices, [0, 1, 2], center, normal)?;
    if let Some(key) = feature {
        return Some(TriangleProjection::Boundary(key, delta));
    }
    // Match ChUtilsGeometry::PointTrianglePlaneDistance. Check the sign
    // before normalization too, so cancellation cannot flip coplanar hits.
    let [a, b, c] = *vertices;
    let area = (b - a).cross(c - a);
    let volume = area.dot(center - a);
    let height = normal.dot(center - a);
    let signed = if volume == 0. {
        0.
    } else if volume.is_normal() && (height == 0. || height.signum() != volume.signum()) {
        volume / area.norm()
    } else {
        height
    };
    Some(TriangleProjection::Face(signed))
}

#[derive(Debug)]
struct Data {
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
    vertex_faces: Vec<Vec<usize>>,
    ray_index: OnceLock<mesh_pair::RayIndex>,
}

impl PartialEq for Data {
    fn eq(&self, other: &Self) -> bool {
        // Connectivity and the optional ray tree are derived data.
        self.vertices == other.vertices && self.faces == other.faces
    }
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
        let faces = surface
            .faces()
            .iter()
            .map(|face| face.map(|i| remap[i]))
            .collect();
        Self::from_nodes(vertices, faces)
    }

    // A deformable shell has persistent node identities. Unlike imported
    // rigid surfaces, two nodes touching at an instant must not be welded.
    pub(crate) fn from_nodes(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> Option<Self> {
        if vertices.len() > Self::MAX_ELEMENTS || faces.len() > Self::MAX_ELEMENTS {
            return None;
        }
        let mut vertex_faces = vec![Vec::new(); vertices.len()];
        for (id, &[a, b, c]) in faces.iter().enumerate() {
            let origin = *vertices.get(a)?;
            let normal = (*vertices.get(b)? - origin).cross(*vertices.get(c)? - origin);
            let area = normal.norm();
            if !area.is_finite() || area < f64::MIN_POSITIVE {
                return None;
            }
            for i in [a, b, c] {
                vertex_faces[i].push(id);
            }
        }
        Some(Self(Arc::new(Data {
            vertices,
            faces,
            vertex_faces,
            ray_index: OnceLock::new(),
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
