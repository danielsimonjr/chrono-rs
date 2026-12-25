//! Two-sided indexed triangle hits with their own hierarchy in the local frame.
use super::tree::{coord, longest, Slabs, Tree};
use crate::{
    assets::VisualChannels,
    geometry::{Aabb, CollisionMesh},
    math::Vec3,
    surface::TriangleMesh,
};

const LEAF: usize = 4;

/// An immutable triangle surface with the shading data of `MeshParameters` in
/// `ChOptixDefinitions.h`. Scenes share one mesh between many objects.
#[derive(Clone, Debug)]
pub struct Mesh {
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
    channels: VisualChannels,
    materials: Vec<usize>,
    pub(crate) tree: Tree,
}

/// The nearest face on a ray. The weights belong to the three vertices and
/// have the sum of one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FaceHit {
    pub(crate) range: f64,
    pub(crate) face: usize,
    pub(crate) weights: [f64; 3],
    /// Cross product of the edges, with the winding of the face.
    pub(crate) normal: Vec3,
}

impl Mesh {
    pub(crate) fn new(mesh: &CollisionMesh) -> Option<Self> {
        Self::build(
            mesh.vertices().to_vec(),
            mesh.faces().to_vec(),
            VisualChannels::default(),
            Vec::new(),
        )
    }

    /// A surface with optional normals, texture coordinates and materials.
    /// `materials` holds an offset for each face that is added to the material
    /// of the object. An empty list means an offset of zero. Returns `None` for
    /// an index out of range or a value that is not finite.
    pub fn with_channels(
        surface: &TriangleMesh,
        channels: VisualChannels,
        materials: Vec<usize>,
    ) -> Option<Self> {
        let faces = surface.faces();
        // An empty index list selects the vertex indices.
        let stream = |data: usize, indices: &[[usize; 3]]| {
            if data == 0 {
                indices.is_empty()
            } else if indices.is_empty() {
                data == surface.vertices().len()
            } else {
                indices.len() == faces.len() && indices.iter().flatten().all(|&i| i < data)
            }
        };
        if faces.is_empty()
            || !stream(channels.uv.len(), &channels.uv_indices)
            || !stream(channels.normals.len(), &channels.normal_indices)
            || !(materials.is_empty() || materials.len() == faces.len())
            || !channels.normals.iter().all(|n| n.is_finite())
            || !channels.uv.iter().flatten().all(|v| v.is_finite())
        {
            return None;
        }
        Self::build(
            surface.vertices().to_vec(),
            faces.to_vec(),
            channels,
            materials,
        )
    }

    fn build(
        vertices: Vec<Vec3>,
        faces: Vec<[usize; 3]>,
        channels: VisualChannels,
        materials: Vec<usize>,
    ) -> Option<Self> {
        let mut boxes = Vec::new();
        boxes.try_reserve_exact(faces.len()).ok()?;
        for &face in &faces {
            let mut bounds = Aabb::default();
            for i in face {
                bounds.include(vertices[i]);
            }
            boxes.push(bounds);
        }
        Some(Self {
            tree: Tree::new(&boxes, LEAF)?,
            vertices,
            faces,
            channels,
            materials,
        })
    }

    /// This surface with other vertices, in metres of the local frame, and
    /// other vertex normals, as `ChOptixPipeline::UpdateDeformableMeshes`
    /// copies them. Without normals the old ones stay. Returns `None` for a
    /// changed count or a value that is not finite.
    pub fn deformed(&self, vertices: Vec<Vec3>, normals: Vec<Vec3>) -> Option<Self> {
        let mut channels = self.channels.clone();
        if vertices.len() != self.vertices.len()
            || !(normals.is_empty() || normals.len() == channels.normals.len())
            || !vertices.iter().chain(&normals).all(|v| v.is_finite())
        {
            return None;
        }
        if !normals.is_empty() {
            channels.normals = normals;
        }
        Self::build(
            vertices,
            self.faces.clone(),
            channels,
            self.materials.clone(),
        )
    }

    pub fn vertices(&self) -> &[Vec3] {
        &self.vertices
    }

    pub fn faces(&self) -> &[[usize; 3]] {
        &self.faces
    }

    pub(crate) fn corners(&self, face: usize) -> [Vec3; 3] {
        self.faces[face].map(|i| self.vertices[i])
    }

    /// Vertex normals of a face, unless the mesh uses face normals.
    pub(crate) fn normals(&self, face: usize) -> Option<[Vec3; 3]> {
        let c = &self.channels;
        let ids = c.normal_indices.get(face).unwrap_or(&self.faces[face]);
        (!c.normals.is_empty()).then(|| ids.map(|i| c.normals[i]))
    }

    pub(crate) fn uvs(&self, face: usize) -> Option<[[f64; 2]; 3]> {
        let c = &self.channels;
        let ids = c.uv_indices.get(face).unwrap_or(&self.faces[face]);
        (!c.uv.is_empty()).then(|| ids.map(|i| c.uv[i]))
    }

    /// Material offset of a face.
    pub(crate) fn material(&self, face: usize) -> usize {
        self.materials.get(face).copied().unwrap_or(0)
    }

    /// Range and unit face normal of the nearest hit.
    pub(crate) fn trace(
        &self,
        origin: Vec3,
        direction: Vec3,
        near: f64,
        far: f64,
    ) -> Option<(f64, Vec3)> {
        let hit = self.nearest(origin, direction, near, far)?;
        Some((hit.range, hit.normal.normalized()))
    }

    /// The nearest face between exclusive limits. The lower index wins a tie.
    pub(crate) fn nearest(
        &self,
        origin: Vec3,
        direction: Vec3,
        near: f64,
        far: f64,
    ) -> Option<FaceHit> {
        let ray = Ray::new(origin, direction);
        let mut best: Option<FaceHit> = None;
        let mut limit = far;
        self.tree.visit(
            &Slabs::new(origin, direction, near),
            &mut limit,
            &mut |id, limit| {
                let [a, b, c] = self.corners(id);
                if let Some((range, normal, weights)) = ray.triangle(a, b, c) {
                    let tie = best.is_some_and(|hit| range == hit.range && id < hit.face);
                    if range > near && (range < *limit || tie) {
                        *limit = range;
                        best = Some(FaceHit {
                            range,
                            face: id,
                            weights,
                            normal,
                        });
                    }
                }
                false
            },
        );
        best
    }
}

struct Ray {
    origin: Vec3,
    direction: Vec3,
    axis: usize,
    shear: [f64; 2],
}

impl Ray {
    fn new(origin: Vec3, direction: Vec3) -> Self {
        let d = direction;
        let axis = longest(Vec3::new(d.x.abs(), d.y.abs(), d.z.abs()));
        let z = coord(d, axis);
        let shear = [coord(d, (axis + 1) % 3) / z, coord(d, (axis + 2) % 3) / z];
        Self {
            origin,
            direction,
            axis,
            shear,
        }
    }

    // Shear into ray space and project along the dominant axis. Both faces
    // sharing an edge evaluate exactly the same products in opposite order.
    // Accept either winding, including points on an edge or vertex.
    #[inline]
    fn triangle(&self, a: Vec3, b: Vec3, c: Vec3) -> Option<(f64, Vec3, [f64; 3])> {
        let project = |vertex: Vec3| {
            let p = vertex - self.origin;
            let (x, y, z) = match self.axis {
                0 => (p.y, p.z, p.x),
                1 => (p.z, p.x, p.y),
                _ => (p.x, p.y, p.z),
            };
            [x - self.shear[0] * z, y - self.shear[1] * z]
        };
        let edge = |u: [f64; 2], v: [f64; 2]| u[0] * v[1] - u[1] * v[0];
        let (p, q, r) = (project(a), project(b), project(c));
        let (u, v, w) = (edge(p, q), edge(q, r), edge(r, p));
        if (u < 0. || v < 0. || w < 0.) && (u > 0. || v > 0. || w > 0.) {
            return None;
        }
        if !u.is_finite() || !v.is_finite() || !w.is_finite() || (u == 0. && v == 0. && w == 0.) {
            return None;
        }
        // Preserve the face winding for camera normals, like GetTriangleData
        // in Chrono's shader_utils.cuh. Incidence is absolute for both sides.
        let normal = (b - a).cross(c - a);
        let denom = normal.dot(self.direction);
        if denom == 0. {
            return None;
        }
        // Each edge function is the weight of the vertex opposite to the edge.
        let sum = u + v + w;
        Some((
            normal.dot(a - self.origin) / denom,
            normal,
            [v / sum, w / sum, u / sum],
        ))
    }
}
