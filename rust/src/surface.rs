//! Indexed triangle geometry based on `src/chrono/geometry/ChTriangleMeshConnected.cpp`.
//! Connectivity follows vertex indices. STL import welds coincident positions.
mod archive;
mod channels;
mod display;
pub(crate) mod property_archive;
pub use display::{IrrlichtMesh, IrrlichtVertex};
mod repair;
pub use repair::{MeshRepair, RepairOptions};
mod subdivision;
pub use channels::{MeshProperty, PropertyKind};
pub use subdivision::RefinedAsset;
mod collada;
mod connected;
mod delaunay;
pub use connected::{Connectivity, MeshMassProperties, WeldedMesh, WingedEdge};
pub use delaunay::{bowyer_watson, DelaunayError, MAX_DELAUNAY_POINTS};
mod edit;
pub(crate) mod planar;
pub use edit::{EdgeSplit, SplitValue};
pub(crate) mod refine;
pub use refine::RefinedMesh;
mod hull;
pub use hull::{ConvexHull, HullPoints};
mod import;
pub use import::{ConnectedAsset, ObjReport, ObjSurface};
mod soup;
pub use soup::TriangleSoup;
mod stl;
mod triangle;
mod wavefront;
pub use triangle::{
    ClosestPoint, FacePoint, PlaneProjection, SurfaceIndex, Triangle, TriangleQuery,
};
pub use wavefront::ConnectedMeshBuilder;

use crate::math::Vec3;
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Empty,
    InvalidVertex(usize),
    InvalidFace(usize),
    /// One-based line number in a Wavefront OBJ file.
    ObjLine(usize),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Empty => write!(f, "mesh contains no triangles"),
            Self::InvalidVertex(i) => write!(f, "nonfinite vertex {i}"),
            Self::InvalidFace(i) => write!(f, "invalid indices or degenerate triangle at face {i}"),
            Self::ObjLine(line) => write!(f, "invalid or unsupported OBJ geometry at line {line}"),
        }
    }
}

impl std::error::Error for Error {}

/// Positions and counterclockwise vertex triples with zero-based indices.
#[derive(Clone, Debug)]
pub struct TriangleMesh {
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
}

/// Vertex references may use v, v/vt, v//vn, or v/vt/vn. Chrono's
/// test_terrain_irregular.obj also uses v// with both attributes omitted.
/// Texture and normal indices are checked for syntax only.
fn vertex_index(token: &str, count: usize) -> Option<usize> {
    let mut fields = token.split('/');
    let index = fields.next()?.parse::<isize>().ok()?;
    // tinyobj (parseTriple, fixIndex) rejects an empty or zero index in every field it reads. The port keeps one
    // documented exception, `i//`, which Chrono's own terrain asset uses and C++ fails to load.
    let valid = |s: &str| s.parse::<isize>().is_ok_and(|v| v != 0);
    match (fields.next(), fields.next(), fields.next()) {
        (None, None, None) | (Some(""), Some(""), None) => (),
        (Some(t), None, None) if valid(t) => (),
        (Some(t), Some(n), None) if (t.is_empty() || valid(t)) && valid(n) => (),
        _ => return None,
    }
    resolve(index, count)
}

fn resolve(index: isize, count: usize) -> Option<usize> {
    if index < 0 {
        count.checked_sub(index.unsigned_abs())
    } else {
        (index as usize).checked_sub(1).filter(|&i| i < count)
    }
}

/// Canonical edges `[min, max]` of the triangles mapped to their incident face indices,
/// in face order (`ChTriangleMeshConnected::ComputeWingedEdges` keeps the first two).
/// The keys in order are the winged edges of `ComputeWingedEdges(edges, true)`. The
/// indices are not checked against a vertex count, and degenerate faces count too.
pub fn edge_faces(faces: &[[usize; 3]]) -> BTreeMap<[usize; 2], Vec<usize>> {
    let mut edges = BTreeMap::new();
    for (i, &[a, b, c]) in faces.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            edges
                .entry([u.min(v), u.max(v)])
                .or_insert_with(Vec::new)
                .push(i);
        }
    }
    edges
}

impl TriangleMesh {
    pub fn new(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> Result<Self, Error> {
        let mesh = Self { vertices, faces };
        mesh.validate()?;
        Ok(mesh)
    }

    /// Exchange positions without copying the topology. Return previous
    /// positions on success and leave the mesh unchanged on failure.
    pub fn replace_vertices(&mut self, vertices: Vec<Vec3>) -> Result<Vec<Vec3>, Error> {
        let previous = std::mem::replace(&mut self.vertices, vertices);
        if let Err(err) = self.validate() {
            self.vertices = previous;
            return Err(err);
        }
        Ok(previous)
    }

    /// Replace zero-based triangle indices atomically, returning the old faces.
    pub fn replace_faces(&mut self, faces: Vec<[usize; 3]>) -> Result<Vec<[usize; 3]>, Error> {
        let previous = std::mem::replace(&mut self.faces, faces);
        if let Err(err) = self.validate() {
            self.faces = previous;
            return Err(err);
        }
        Ok(previous)
    }

    fn validate(&self) -> Result<(), Error> {
        if self.faces.is_empty() {
            return Err(Error::Empty);
        }
        if let Some(i) = self.vertices.iter().position(|p| !p.is_finite()) {
            return Err(Error::InvalidVertex(i));
        }
        for (i, &face) in self.faces.iter().enumerate() {
            if face.iter().any(|&v| v >= self.vertices.len()) {
                return Err(Error::InvalidFace(i));
            }
            let cross = self.cross(face);
            if !cross.is_finite() || cross.norm() < f64::MIN_POSITIVE {
                return Err(Error::InvalidFace(i));
            }
        }
        Ok(())
    }

    /// Parse positions and triangles or convex polygons (fan triangulation).
    /// Negative indices are relative to the current vertex list. Materials,
    /// UVs, groups and authored normals are ignored.
    pub fn from_obj(text: &str) -> Result<Self, Error> {
        let mut vertices = Vec::new();
        let mut faces = Vec::new();
        for (i, line) in text.lines().enumerate() {
            let err = Error::ObjLine(i + 1);
            let mut fields = line
                .split('#')
                .next()
                .unwrap_or_default()
                .split_whitespace();
            match fields.next() {
                Some("v") => {
                    let mut number = || {
                        fields
                            .next()
                            .and_then(|v| v.parse::<f64>().ok())
                            .filter(|v| v.is_finite())
                            .ok_or(err)
                    };
                    vertices.push(Vec3::new(number()?, number()?, number()?));
                }
                Some("f") => {
                    let ids = fields
                        .map(|s| vertex_index(s, vertices.len()).ok_or(err))
                        .collect::<Result<Vec<_>, _>>()?;
                    if ids.len() < 3 {
                        return Err(err);
                    }
                    let first = vertices[ids[0]];
                    let normal = (vertices[ids[1]] - first)
                        .cross(vertices[ids[2]] - first)
                        .normalized();
                    // Reject concave or collinear turns instead of silently
                    // emitting overlapping triangles from a triangle fan.
                    if ids.len() > 3 {
                        for j in 0..ids.len() {
                            let point = |k: usize| vertices[ids[k % ids.len()]];
                            let turn = (point(j + 1) - point(j)).cross(point(j + 2) - point(j + 1));
                            if turn.dot(normal) <= 0.0 {
                                return Err(err);
                            }
                        }
                    }
                    for edge in ids[1..].windows(2) {
                        faces.push([ids[0], edge[0], edge[1]]);
                    }
                }
                _ => (),
            }
        }
        Self::new(vertices, faces)
    }

    pub fn vertices(&self) -> &[Vec3] {
        &self.vertices
    }
    pub fn faces(&self) -> &[[usize; 3]] {
        &self.faces
    }

    fn cross(&self, [a, b, c]: [usize; 3]) -> Vec3 {
        (self.vertices[b] - self.vertices[a]).cross(self.vertices[c] - self.vertices[a])
    }

    /// One unit vector per triangle, pointing along its right-hand normal.
    pub fn face_normals(&self) -> Vec<Vec3> {
        self.faces
            .iter()
            .map(|&face| self.cross(face).normalized())
            .collect()
    }

    /// Chrono's GetAverageNormals averages adjacent unit face normals with
    /// equal weight. The result need not have unit length. Unused vertices
    /// receive the zero vector.
    pub fn vertex_normals(&self) -> Vec<Vec3> {
        let mut sums = vec![Vec3::ZERO; self.vertices.len()];
        let mut counts = vec![0usize; self.vertices.len()];
        for &face in &self.faces {
            let normal = self.cross(face).normalized();
            for v in face {
                sums[v] += normal;
                counts[v] += 1;
            }
        }
        for (sum, count) in sums.iter_mut().zip(counts) {
            if count > 0 {
                *sum /= count as f64;
            }
        }
        sums
    }

    /// Map canonical edges to all incident face indices, preserving open
    /// boundaries (one face) and nonmanifold edges (more than two).
    pub fn edge_faces(&self) -> BTreeMap<[usize; 2], Vec<usize>> {
        edge_faces(&self.faces)
    }

    /// Unique undirected edges, sorted lexicographically.
    pub fn edges(&self) -> Vec<[usize; 2]> {
        self.edge_faces().into_keys().collect()
    }

    /// Each edge must occur twice, with opposite traversal directions.
    /// This does not detect intersecting surfaces.
    pub fn is_closed(&self) -> bool {
        self.edge_faces().into_iter().all(|([u, v], faces)| {
            let forward = |i: usize| {
                let [a, b, c] = self.faces[i];
                [(a, b), (b, c), (c, a)].contains(&(u, v))
            };
            faces.len() == 2 && forward(faces[0]) != forward(faces[1])
        })
    }

    pub fn area(&self) -> f64 {
        self.faces
            .iter()
            .map(|&face| self.cross(face).norm() * 0.5)
            .sum()
    }

    /// Oriented tetrahedral sum about a mesh vertex. A closed surface with
    /// outward winding has positive volume. Check `is_closed` before treating
    /// the result as an enclosed volume.
    pub fn signed_volume(&self) -> f64 {
        let origin = self.vertices[self.faces[0][0]];
        self.faces
            .iter()
            .map(|&face| (self.vertices[face[0]] - origin).dot(self.cross(face)))
            .sum::<f64>()
            / 6.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chrono_cube_and_reversed_translated_copy() {
        let mesh = TriangleMesh::from_obj(include_str!("../../data/models/cube.obj")).unwrap();
        assert_eq!(mesh.vertices().len(), 8);
        assert_eq!(mesh.faces().len(), 12);
        assert_eq!(mesh.edges().len(), 18);
        assert!(mesh.is_closed());
        assert_eq!(mesh.area(), 24.0);
        assert_eq!(mesh.signed_volume(), 8.0);
        let shift = Vec3::new(1e10, -1e10, 1e10);
        let vertices = mesh.vertices().iter().map(|&p| p + shift).collect();
        let faces = mesh.faces().iter().map(|&[a, b, c]| [c, b, a]).collect();
        let reversed = TriangleMesh::new(vertices, faces).unwrap();
        assert_eq!(reversed.signed_volume(), -8.0);
    }

    #[test]
    fn equal_weight_normals_and_open_edges() {
        let mesh = TriangleMesh::from_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 4\nf 1//1 2//1 3//1\nf -4 -1 -3 # unequal area\nv 8 9 10").unwrap();
        assert_eq!(mesh.face_normals(), [Vec3::Z, Vec3::Y]);
        assert_eq!(mesh.vertex_normals()[0], (Vec3::Z + Vec3::Y) * 0.5);
        assert_eq!(mesh.vertex_normals()[4], Vec3::ZERO);
        assert_eq!(mesh.edge_faces()[&[0, 1]], [0, 1]);
        assert_eq!(mesh.edges(), [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3]]);
        assert!(!mesh.is_closed());
    }

    #[test]
    fn rejects_malformed_geometry() {
        let vertices = "v 0 0 0\nv 1 0 0\nv 0 1 0\n";
        for face in [
            "f 1 2",
            "f 0 2 3",
            "f 1 -4 3",
            "f 1 2 4",
            "f 1 2/ 3",
            "f 1 2/// 3",
            "f 1 2//0 3",
            "f 1 2 2",
            "f 1//2/3 2 3",
        ] {
            assert!(TriangleMesh::from_obj(&format!("{vertices}{face}")).is_err());
        }
        // tinyobj rejects an empty or zero index in every field it reads; the importers share the check.
        for face in ["f 1/1/ 2 3", "f 1/ 2 3", "f 1/0 2 3"] {
            let text = format!("{vertices}vt 0 0\nvn 0 0 1\n{face}");
            assert!(TriangleMesh::from_obj(&text).is_err(), "{face}");
            assert!(
                ConnectedAsset::from_obj(&text, true, true).is_err(),
                "{face}"
            );
            assert!(ObjReport::from_obj(&text, true, true).is_err(), "{face}");
        }
        // The texture field of i//k may be empty, as in tinyobj; `i//` is the port's documented exception.
        for face in ["f 1//1 2/1/1 3/1", "f 1// 2 3", "f 1 2 3//"] {
            let text = format!("{vertices}vt 0 0\nvn 0 0 1\n{face}");
            assert!(TriangleMesh::from_obj(&text).is_ok(), "{face}");
            assert!(
                ConnectedAsset::from_obj(&text, true, true).is_ok(),
                "{face}"
            );
        }
        assert_eq!(
            TriangleMesh::from_obj("v NaN 1 2").unwrap_err(),
            Error::ObjLine(1)
        );
        assert_eq!(
            TriangleMesh::new(vec![Vec3::ZERO], vec![[0, 1, 2]]).unwrap_err(),
            Error::InvalidFace(0)
        );
    }

    #[test]
    fn nonmanifold_and_inconsistent_winding() {
        let mesh = TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            vec![[0, 1, 2], [0, 1, 2]],
        )
        .unwrap();
        assert!(!mesh.is_closed());
        let mesh = TriangleMesh::new(mesh.vertices, vec![[0, 1, 2], [0, 1, 2], [0, 2, 1]]).unwrap();
        assert_eq!(mesh.edge_faces()[&[0, 1]], [0, 1, 2]);
        assert!(!mesh.is_closed());
    }
}
