//! Incremental connected geometry and ChTriangleMeshConnected::WriteWavefront.
use super::{ConnectedAsset, Triangle, TriangleMesh, Vec3};
use crate::default_float::general;
use std::fmt::Write;

const LIMIT: usize = 1 << 16;

/// Incrementally collect indexed positions, normals and triangle corners.
/// Empty or partially populated buffers never escape as a `TriangleMesh`.
#[derive(Clone, Debug, Default)]
pub struct ConnectedMeshBuilder {
    vertices: Vec<Vec3>,
    normals: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
    normal_indices: Vec<[Option<usize>; 3]>,
}

impl ConnectedMeshBuilder {
    /// Counts of vertices, normals and faces, in that order.
    pub fn counts(&self) -> [usize; 3] {
        [self.vertices.len(), self.normals.len(), self.faces.len()]
    }

    pub fn clear(&mut self) {
        self.vertices.clear();
        self.normals.clear();
        self.faces.clear();
        self.normal_indices.clear();
    }

    fn push(points: &mut Vec<Vec3>, point: Vec3) -> Option<usize> {
        let index = points.len();
        if index == LIMIT || !point.is_finite() {
            return None;
        }
        points.push(point);
        Some(index)
    }

    pub fn add_vertex(&mut self, point: Vec3) -> Option<usize> {
        Self::push(&mut self.vertices, point)
    }

    pub fn add_normal(&mut self, normal: Vec3) -> Option<usize> {
        Self::push(&mut self.normals, normal)
    }

    /// Append one face using existing vertex and optional normal IDs.
    /// Unspecified normals stay absent even when later faces have normals.
    pub fn add_face(&mut self, vertices: [usize; 3], normals: Option<[usize; 3]>) -> Option<usize> {
        if self.faces.len() == LIMIT
            || vertices.iter().any(|&i| i >= self.vertices.len())
            || normals.is_some_and(|ids| ids.iter().any(|&i| i >= self.normals.len()))
        {
            return None;
        }
        let index = self.faces.len();
        self.faces.push(vertices);
        self.normal_indices
            .push(normals.map_or([None; 3], |ids| ids.map(Some)));
        Some(index)
    }

    /// Append three new vertices and a face, even for coincident corners.
    /// As in Chrono, no implicit lookup, welding or normal generation occurs.
    pub fn add_triangle(&mut self, triangle: Triangle) -> Option<usize> {
        let base = self.vertices.len();
        if base + 3 > LIMIT
            || self.faces.len() == LIMIT
            || !triangle.0.iter().all(|p| p.is_finite())
        {
            return None;
        }
        self.vertices.extend(triangle.0);
        self.add_face([base, base + 1, base + 2], None)
    }

    /// Take an independent snapshot after checking for empty or collapsed faces.
    pub fn build(&self) -> Option<ConnectedAsset> {
        let mut asset =
            ConnectedAsset::new(TriangleMesh::new(self.vertices.clone(), self.faces.clone()).ok()?);
        if !self.normals.is_empty() {
            asset.normals.clone_from(&self.normals);
            asset.normal_indices.clone_from(&self.normal_indices);
        }
        Some(asset)
    }
}

impl ConnectedAsset {
    /// ChGeometry archive type name.
    pub const TYPE_NAME: &'static str = "TRIANGLEMESH_CONNECTED";

    /// Write one Wavefront object with six significant digits, independent
    /// offsets for position and normal indices, and no other channels.
    /// Missing normal IDs omit the corresponding suffix to avoid invalid
    /// references. With per-vertex normals, use the associated vertex IDs.
    /// Like C++ this format can collapse close points when rounding.
    pub fn write_wavefront(parts: &[Self]) -> Option<String> {
        if !(1..=256).contains(&parts.len()) {
            return None;
        }
        let mut totals = [0usize; 3];
        for part in parts {
            for (total, n) in totals.iter_mut().zip([
                part.mesh.vertices.len(),
                part.normals.len(),
                part.mesh.faces.len(),
            ]) {
                *total = total.checked_add(n)?;
                if *total > LIMIT {
                    return None;
                }
            }
            if !part.is_valid() {
                return None;
            }
        }
        let mut out = String::new();
        for tag in ["v", "vn"] {
            for part in parts {
                let points = if tag == "v" {
                    &part.mesh.vertices
                } else {
                    &part.normals
                };
                for p in points {
                    writeln!(
                        out,
                        "{tag} {} {} {}",
                        general(p.x),
                        general(p.y),
                        general(p.z)
                    )
                    .ok()?;
                }
            }
        }
        let (mut v_offset, mut n_offset) = (1, 1);
        for part in parts {
            for (i, vertices) in part.mesh.faces.iter().enumerate() {
                out.push('f');
                for (j, &v) in vertices.iter().enumerate() {
                    write!(out, " {}", v_offset + v).ok()?;
                    if !part.normals.is_empty() {
                        let normal = part.normal_indices.get(i).map_or(Some(v), |row| row[j]);
                        if let Some(n) = normal {
                            write!(out, "//{}", n_offset + n).ok()?;
                        }
                    }
                }
                out.push('\n');
            }
            v_offset += part.mesh.vertices.len();
            n_offset += part.normals.len();
        }
        Some(out)
    }
}
