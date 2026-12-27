//! The mesh of each face of a STEP shape and its OBJ text: `ChCascadeMeshTools::FillTriangleMeshFromCascadeFace` and
//! `FillObjFileFromCascade` (`src/chrono_cascade/ChCascadeMeshTools.cpp`).
use crate::math::{Frame, Quat, Vec3};
use crate::surface::TriangleMesh;
use std::collections::BTreeMap;
use std::ops::Range;

/// Most bytes of the text of [FaceMeshes::wavefront]: 16 MiB.
pub const MAX_WAVEFRONT: usize = 16 << 20;

/// The mesh of a shape and the triangles of each of its faces, from [super::tessellate_faces].
#[derive(Clone, Debug)]
pub struct FaceMeshes {
    /// The closed mesh of the shape, as [super::tessellate].
    pub mesh: TriangleMesh,
    /// The triangles of each face, and the rotation of its solid in the axes of the mesh.
    pub(super) parts: Vec<(Range<usize>, Quat)>,
}

/// The mesh of one face with vertices of its own, as every face has in the C++.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceMesh {
    /// Vertices in m.
    pub vertices: Vec<Vec3>,
    /// The unit normal of each vertex, out of the solid: the sum of the area vectors of its triangles in this face.
    pub normals: Vec<Vec3>,
    pub triangles: Vec<[usize; 3]>,
}

impl FaceMeshes {
    /// The number of faces.
    pub fn len(&self) -> usize {
        self.parts.len()
    }

    /// Whether the shape has no face.
    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    /// The same meshes with the vertices placed by `frame`, as for a shape with a location.
    pub fn placed(mut self, frame: Frame) -> Option<Self> {
        let vertices = self.mesh.vertices().iter();
        let vertices = vertices.map(|&p| frame.transform_point(p)).collect();
        self.mesh = TriangleMesh::new(vertices, self.mesh.faces().to_vec()).ok()?;
        for (_, rotation) in &mut self.parts {
            *rotation = frame.rotation * *rotation;
        }
        Some(self)
    }

    /// `FillTriangleMeshFromCascadeFace`: the mesh of one face, counted from 0 in the order of the file. The C++ places
    /// the vertices by the location of the face, but not the normals (ChCascadeMeshTools.cpp:56): `compiled_quirks` gives
    /// those normals, in the axes of the solid. None for a face that does not exist.
    pub fn face(&self, face: usize, compiled_quirks: bool) -> Option<FaceMesh> {
        let (range, rotation) = self.parts.get(face)?;
        let mut out = FaceMesh::default();
        let mut own = BTreeMap::new();
        for t in &self.mesh.faces()[range.clone()] {
            let p = t.map(|i| self.mesh.vertices()[i]);
            let area = (p[1] - p[0]).cross(p[2] - p[0]);
            out.triangles.push([0, 1, 2].map(|k| {
                let i = *own.entry(t[k]).or_insert_with(|| {
                    out.vertices.push(p[k]);
                    out.normals.push(Vec3::ZERO);
                    out.vertices.len() - 1
                });
                out.normals[i] += area;
                i
            }));
        }
        for n in &mut out.normals {
            *n = n.normalized();
            if compiled_quirks {
                *n = rotation.conjugate().rotate(*n);
            }
        }
        Some(out)
    }

    /// `FillObjFileFromCascade`: the OBJ text with the vertices and normals of each face in turn, nine decimals and
    /// `\r\n` line ends after the header. None above [MAX_WAVEFRONT]. For `compiled_quirks` see [FaceMeshes::face].
    pub fn wavefront(&self, compiled_quirks: bool) -> Option<String> {
        use std::fmt::Write;
        let mut out = String::from("# Wavefront .obj file created from Chrono\n\n");
        let mut first = 1;
        for k in 0..self.len() {
            let face = self.face(k, compiled_quirks)?;
            for (p, n) in face.vertices.iter().zip(&face.normals) {
                write!(out, "v {:.9} {:.9} {:.9}\r\n", p.x, p.y, p.z).ok()?;
                write!(out, "vn {:.9} {:.9} {:.9}\r\n", n.x, n.y, n.z).ok()?;
            }
            for t in &face.triangles {
                let [a, b, c] = t.map(|i| i + first);
                write!(out, "f {a}//{a} {b}//{b} {c}//{c}\r\n").ok()?;
            }
            if out.len() > MAX_WAVEFRONT {
                return None;
            }
            first += face.vertices.len();
        }
        Some(out)
    }
}
