// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Geometry-only editing and export for ChTriangleMeshConnected.
use super::{TriangleMesh, Vec3};
use crate::{geometry::Aabb, mbd_matrix::Matrix33};
use std::fmt::Write;

/// Result of a conforming bisection of a boundary or shared edge.
#[derive(Clone, Debug)]
pub struct EdgeSplit {
    pub mesh: TriangleMesh,
    /// Old endpoint IDs in ascending order.
    pub edge: [usize; 2],
    pub vertex: usize,
    /// Children of the chosen face: original slot followed by new slot.
    pub first: [usize; 2],
    /// Analogous pair on the other side of an interior edge.
    pub second: Option<[usize; 2]>,
}

/// ChTriangleMeshConnected auxiliary vertex-field interpolation.
pub trait SplitValue: Copy {
    fn midpoint(a: Self, b: Self) -> Option<Self>;
}

impl SplitValue for f64 {
    fn midpoint(a: Self, b: Self) -> Option<Self> {
        let x = (a + b) * 0.5;
        x.is_finite().then_some(x)
    }
}
impl SplitValue for Vec3 {
    fn midpoint(a: Self, b: Self) -> Option<Self> {
        let x = (a + b) * 0.5;
        x.is_finite().then_some(x)
    }
}
impl SplitValue for i32 {
    fn midpoint(a: Self, b: Self) -> Option<Self> {
        Some(a.max(b))
    }
}
impl SplitValue for bool {
    fn midpoint(a: Self, b: Self) -> Option<Self> {
        Some(a || b)
    }
}

impl EdgeSplit {
    /// Append a single value for the new vertex. Scalars and vectors
    /// average; integer tags take the maximum; flags use logical OR.
    pub fn interpolate<T: SplitValue>(&self, values: &mut Vec<T>) -> Option<()> {
        if values.len() != self.vertex {
            return None;
        }
        let value = T::midpoint(*values.get(self.edge[0])?, *values.get(self.edge[1])?)?;
        values.try_reserve(1).ok()?;
        values.push(value);
        Some(())
    }
}

impl TriangleMesh {
    /// Add triangles as disconnected triples, without inferring shared IDs.
    pub fn from_triangles(triangles: &[[Vec3; 3]]) -> Option<Self> {
        let vertices = triangles.as_flattened().to_vec();
        let faces = (0..triangles.len())
            .map(|i| [3 * i, 3 * i + 1, 3 * i + 2])
            .collect();
        Self::new(vertices, faces).ok()
    }

    pub fn triangle(&self, face: usize) -> Option<[Vec3; 3]> {
        Some(self.faces.get(face)?.map(|i| self.vertices[i]))
    }

    pub fn face_vertices(&self) -> impl ExactSizeIterator<Item = [Vec3; 3]> + '_ {
        self.faces.iter().map(|f| f.map(|i| self.vertices[i]))
    }

    /// Directed edges AB, BC, CA, or their canonical ascending ID pairs.
    pub fn edge_indices(&self, face: usize, edge: usize, canonical: bool) -> Option<[usize; 2]> {
        let f = self.faces.get(face)?;
        let mut ids = [*f.get(edge)?, f[(edge + 1) % 3]];
        if canonical {
            ids.sort_unstable();
        }
        Some(ids)
    }

    /// Includes unreferenced vertices.
    pub fn bounds(&self) -> Aabb {
        Self::bounds_of(&self.vertices)
    }

    /// Bounding box of a nonempty finite point cloud, even without triangles.
    pub fn point_bounds(points: &[Vec3]) -> Option<Aabb> {
        (!points.is_empty() && points.iter().all(|p| p.is_finite()))
            .then(|| Self::bounds_of(points))
    }

    fn bounds_of(points: &[Vec3]) -> Aabb {
        let mut bounds = Aabb::default();
        for &p in points {
            bounds.include(p);
        }
        bounds
    }

    /// Apply the full linear map before translation. Reflections preserve
    /// vertex order, so the winding and the derived normals reflect too.
    pub fn transformed(&self, displacement: Vec3, matrix: Matrix33) -> Option<Self> {
        let vertices = self
            .vertices
            .iter()
            .map(|&p| matrix * p + displacement)
            .collect();
        Self::new(vertices, self.faces.clone()).ok()
    }

    /// Concatenate in input order. Coincident positions remain independent.
    pub fn merge(meshes: &[Self]) -> Option<Self> {
        Self::merge_refs(meshes.iter())
    }

    pub(super) fn merge_refs<'a>(meshes: impl Iterator<Item = &'a Self>) -> Option<Self> {
        let mut vertices = Vec::new();
        let mut faces = Vec::new();
        for mesh in meshes {
            let base = vertices.len();
            vertices.try_reserve(mesh.vertices.len()).ok()?;
            faces.try_reserve(mesh.faces.len()).ok()?;
            vertices.extend_from_slice(&mesh.vertices);
            faces.extend(mesh.faces.iter().map(|f| f.map(|i| i + base)));
        }
        Self::new(vertices, faces).ok()
    }

    /// Bisect a local edge and its adjacent triangle, if present. Reject
    /// nonmanifold selected edges or collapsed children. Rebuild adjacency
    /// from the returned mesh via [Self::connectivity].
    pub fn split_edge(&self, face: usize, edge: usize) -> Option<EdgeSplit> {
        let [a, b] = self.edge_indices(face, edge, true)?;
        let mut other = None;
        for (i, f) in self.faces.iter().enumerate() {
            if i != face && f.contains(&a) && f.contains(&b) && other.replace(i).is_some() {
                return None;
            }
        }
        let mut mesh = self.clone();
        let vertex = self.vertices.len();
        let (first, second) = mesh.bisect([a, b], face, other)?;
        Some(EdgeSplit {
            mesh,
            edge: [a, b],
            vertex,
            first,
            second,
        })
    }

    // Both callers edit a private copy and discard the result on failure.
    pub(super) fn bisect(
        &mut self,
        [a, b]: [usize; 2],
        face: usize,
        other: Option<usize>,
    ) -> Option<([usize; 2], Option<[usize; 2]>)> {
        let vertex = self.vertices.len();
        self.vertices
            .push(Vec3::midpoint(self.vertices[a], self.vertices[b])?);
        let mut bisect = |i: usize| {
            let old = self.faces[i];
            let replace = |id| old.map(|v| if v == id { vertex } else { v });
            self.faces[i] = replace(a);
            self.faces.push(replace(b));
            [i, self.faces.len() - 1]
        };
        let first = bisect(face);
        let second = other.map(bisect);
        for &child in first.iter().chain(second.iter().flatten()) {
            let normal = self.cross(self.faces[child]);
            if !normal.is_finite() || normal.norm() < f64::MIN_POSITIVE {
                return None;
            }
        }
        Some((first, second))
    }

    /// Wavefront OBJ geometry. Write full round-trip precision rather
    /// than reducing coordinates to six significant digits.
    pub fn to_obj(&self) -> String {
        let mut text = String::new();
        for v in &self.vertices {
            writeln!(text, "v {} {} {}", v.x, v.y, v.z).unwrap();
        }
        for &[a, b, c] in &self.faces {
            writeln!(text, "f {} {} {}", a + 1, b + 1, c + 1).unwrap();
        }
        text
    }

    /// Little-endian binary STL with zero header, recomputed unit normals
    /// and zero attributes. Reject f32 overflow or collapsed rounded faces.
    pub fn to_stl(&self) -> Option<Vec<u8>> {
        let count = u32::try_from(self.faces.len()).ok()?;
        let mut bytes = Vec::new();
        bytes
            .try_reserve_exact(self.faces.len().checked_mul(50)?.checked_add(84)?)
            .ok()?;
        bytes.resize(80, 0);
        bytes.extend(count.to_le_bytes());
        for tri in self.face_vertices() {
            let [a, b, c] =
                tri.map(|p| Vec3::new(p.x as f32 as f64, p.y as f32 as f64, p.z as f32 as f64));
            let normal = (b - a).cross(c - a);
            if !normal.is_finite() || normal == Vec3::ZERO {
                return None;
            }
            let [a, b, c] = tri;
            let n = (b - a).cross(c - a).normalized();
            for p in [n, a, b, c] {
                for x in [p.x, p.y, p.z] {
                    bytes.extend((x as f32).to_le_bytes());
                }
            }
            bytes.extend([0, 0]);
        }
        Some(bytes)
    }
}
