/*
The MIT License (MIT)

Copyright (c) 2012-2018 Syoyo Fujita and many contributors.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
*/
//! Connected mesh import matching Chrono's vendored tinyobjloader corner
//! order and its STL facet-normal convention. No implicit filesystem access.
use super::{resolve, vertex_index, Error, TriangleMesh, Vec3};

/// Geometry ready for collision queries, plus independently indexed attributes.
/// A channel with no values has no index rows. A missing corner in a populated
/// channel is None. Callers editing the mesh must remap its attributes.
#[derive(Clone, Debug)]
pub struct ConnectedAsset {
    pub mesh: TriangleMesh,
    /// Archive provenance only. Reading an archive never opens this path.
    pub filename: String,
    pub normals: Vec<Vec3>,
    pub normal_indices: Vec<[Option<usize>; 3]>,
    pub uv: Vec<[f64; 2]>,
    pub uv_indices: Vec<[Option<usize>; 3]>,
    pub colors: Vec<[f32; 3]>,
    pub color_indices: Vec<[Option<usize>; 3]>,
    /// A shared material namespace. -1 represents an unassigned face.
    pub material_indices: Vec<i32>,
    pub vertex_properties: Vec<super::MeshProperty>,
    pub face_properties: Vec<super::MeshProperty>,
}

#[derive(Clone, Copy)]
struct Corner {
    vertex: usize,
    normal: Option<usize>,
    uv: Option<usize>,
}

impl ConnectedAsset {
    /// A mesh without names, attributes or materials.
    pub fn from_mesh(mesh: TriangleMesh) -> Self {
        Self {
            mesh,
            filename: String::new(),
            normals: Vec::new(),
            normal_indices: Vec::new(),
            uv: Vec::new(),
            uv_indices: Vec::new(),
            colors: Vec::new(),
            color_indices: Vec::new(),
            material_indices: Vec::new(),
            vertex_properties: Vec::new(),
            face_properties: Vec::new(),
        }
    }
    /// OBJ geometry in original single precision, including optional authored
    /// normals and texture coordinates. Simple polygon faces use projected
    /// ear clipping. Groups share the file's index space. Material libraries,
    /// colors and smoothing groups are ignored. Invalid references, including
    /// forward references, are rejected even for unrequested channels.
    pub fn from_obj(text: &str, load_normals: bool, load_uv: bool) -> Result<Self, Error> {
        Self::read_obj(text, load_normals, load_uv, usize::MAX)
    }

    pub(crate) fn read_obj(
        text: &str,
        load_normals: bool,
        load_uv: bool,
        limit: usize,
    ) -> Result<Self, Error> {
        let report = ObjReport::read(text, load_normals, load_uv, limit, true)?;
        Ok(Self {
            normals: report.normals,
            normal_indices: report.normal_indices,
            uv: report.uv,
            uv_indices: report.uv_indices,
            ..Self::new(TriangleMesh::new(report.vertices, report.indices)?)
        })
    }
}

#[derive(Debug, Clone)]
/// Raw Wavefront data for comparing assets with Chrono's reader before
/// collision validation. This can contain degenerate or intersecting faces.
/// Use [ConnectedAsset::from_obj] to obtain a validated triangle mesh.
pub struct ObjReport {
    pub vertices: Vec<Vec3>,
    pub indices: Vec<[usize; 3]>,
    pub normals: Vec<Vec3>,
    pub normal_indices: Vec<[Option<usize>; 3]>,
    pub uv: Vec<[f64; 2]>,
    pub uv_indices: Vec<[Option<usize>; 3]>,
    /// First output triangle of each `g` or `o` section with triangles; the
    /// faces before the first keyword are a section.
    pub groups: Vec<usize>,
    /// Zero-based output triangles with no area.
    pub degenerate_faces: Vec<usize>,
    /// One-based source lines with non-adjacent boundary edges touching or crossing.
    pub crossing_lines: Vec<usize>,
    /// One-based source lines where Chrono's ear clipping stopped early.
    pub incomplete_lines: Vec<usize>,
}

impl ObjReport {
    /// Keep all emitted triangles and report problematic geometry. Invalid
    /// references, non-finite input and work limits are still errors.
    pub fn from_obj(text: &str, load_normals: bool, load_uv: bool) -> Result<Self, Error> {
        Self::read(text, load_normals, load_uv, usize::MAX, false)
    }

    /// The vertices of each section of [Self::groups], in the order in which its triangles first use them, as
    /// `utils::LoadConvexHulls` gives them to a hull. Triangles without area count too.
    pub fn convex_hulls(&self) -> Vec<Vec<Vec3>> {
        // The last group that used each vertex.
        let mut seen = vec![usize::MAX; self.vertices.len()];
        let ends = self.groups.iter().skip(1).copied();
        let ends = ends.chain([self.indices.len()]);
        let sections = self.groups.iter().zip(ends).enumerate();
        sections
            .map(|(g, (&start, end))| {
                let mut hull = Vec::new();
                for &id in self.indices[start..end].iter().flatten() {
                    if seen[id] != g {
                        seen[id] = g;
                        hull.push(self.vertices[id]);
                    }
                }
                hull
            })
            .collect()
    }

    pub(crate) fn read(
        text: &str,
        load_normals: bool,
        load_uv: bool,
        limit: usize,
        strict: bool,
    ) -> Result<Self, Error> {
        let mut crossing_lines = Vec::new();
        let mut incomplete_lines = Vec::new();
        let mut vertices = Vec::new();
        let mut normals = Vec::new();
        let mut uv = Vec::new();
        let mut faces = Vec::new();
        let mut groups = vec![0];
        let mut budget = 1usize << 24;
        for (i, line) in text.lines().enumerate() {
            let err = Error::ObjLine(i + 1);
            let mut tokens = line
                .split('#')
                .next()
                .unwrap_or_default()
                .split_whitespace();
            let Some(keyword) = tokens.next() else {
                continue;
            };
            let scalar = |s: &str| {
                s.parse::<f64>()
                    .ok()
                    .map(|x| x as f32)
                    .filter(|x| x.is_finite())
                    .map(f64::from)
                    .ok_or(err)
            };
            match keyword {
                "v" | "vn" => {
                    let mut next = || scalar(tokens.next().ok_or(err)?);
                    let p = Vec3::new(next()?, next()?, next()?);
                    if keyword == "v" {
                        vertices.push(p);
                    } else {
                        normals.push(p);
                    }
                }
                "vt" => {
                    uv.push([
                        scalar(tokens.next().ok_or(err)?)?,
                        scalar(tokens.next().unwrap_or("0"))?,
                    ]);
                }
                "f" => {
                    let mut polygon = Vec::new();
                    for token in tokens {
                        if polygon.len() == 4096 {
                            return Err(err);
                        }
                        let vertex = vertex_index(token, vertices.len()).ok_or(err)?;
                        let mut attributes = token.split('/').skip(1);
                        let mut attribute = |n| match attributes.next() {
                            None | Some("") => Ok(None),
                            Some(id) => resolve(id.parse().map_err(|_| err)?, n)
                                .map(Some)
                                .ok_or(err),
                        };
                        polygon.push(Corner {
                            vertex,
                            uv: attribute(uv.len())?,
                            normal: attribute(normals.len())?,
                        });
                    }
                    let outcome = triangulate(polygon, &vertices, &mut faces, &mut budget, strict)
                        .ok_or(err)?;
                    if outcome.crossing {
                        crossing_lines.push(i + 1);
                    }
                    if outcome.incomplete {
                        incomplete_lines.push(i + 1);
                    }
                }
                "g" | "o" if groups.last() != Some(&faces.len()) => groups.push(faces.len()),
                _ => (),
            }
            if vertices.len() > limit
                || faces.len() > limit
                || normals.len() > limit
                || uv.len() > limit
            {
                return Err(err);
            }
        }
        if !load_normals {
            normals.clear();
        }
        if !load_uv {
            uv.clear();
        }
        let mut indices = Vec::with_capacity(faces.len());
        let mut normal_indices = Vec::new();
        let mut uv_indices = Vec::new();
        for face in faces {
            indices.push(face.map(|c| c.vertex));
            if !normals.is_empty() {
                normal_indices.push(face.map(|c| c.normal));
            }
            if !uv.is_empty() {
                uv_indices.push(face.map(|c| c.uv));
            }
        }
        if indices.is_empty() && incomplete_lines.is_empty() {
            return Err(Error::Empty);
        }
        if groups.last() == Some(&indices.len()) {
            groups.pop();
        }
        let mut degenerate_faces = Vec::new();
        if !strict {
            for (i, &face) in indices.iter().enumerate() {
                let [a, b, c] = face.map(|id| vertices[id]);
                if (b - a).cross(c - a).norm() < f64::MIN_POSITIVE {
                    degenerate_faces.push(i);
                }
            }
        }
        Ok(Self {
            vertices,
            indices,
            normals,
            normal_indices,
            uv,
            uv_indices,
            groups,
            degenerate_faces,
            crossing_lines,
            incomplete_lines,
        })
    }
}

impl ConnectedAsset {
    /// STL facets share exact vertex positions. Normals, if requested, are
    /// recomputed from winding and each face references one normal three times.
    pub fn from_stl(bytes: &[u8], load_normals: bool) -> Result<Self, String> {
        let mesh = TriangleMesh::from_stl(bytes)?;
        let normals = if load_normals {
            mesh.face_normals()
        } else {
            Vec::new()
        };
        let normal_indices = (0..normals.len()).map(|i| [Some(i); 3]).collect();
        Ok(Self {
            normals,
            normal_indices,
            ..Self::new(mesh)
        })
    }
}

type Point = [f32; 2];

fn project(polygon: &[Corner], v: &[Vec3]) -> Option<Vec<Point>> {
    let xyz = |c: Corner| {
        let p = v[c.vertex];
        [p.x as f32, p.y as f32, p.z as f32]
    };
    let mut axes = [1, 2];
    for i in 0..polygon.len() {
        let [a, b, c] = [0, 1, 2].map(|k| xyz(polygon[(i + k) % polygon.len()]));
        let [x, y, z] = [0, 1, 2].map(|j| {
            let k = (j + 1) % 3;
            let l = (j + 2) % 3;
            ((b[k] - a[k]) * (c[l] - b[l]) - (b[l] - a[l]) * (c[k] - b[k])).abs()
        });
        if ![x, y, z].iter().all(|x| x.is_finite()) {
            return None;
        }
        if x.max(y).max(z) > f32::EPSILON {
            axes = if x > y && x > z {
                [1, 2]
            } else if z > x && z > y {
                [0, 1]
            } else {
                [0, 2]
            };
            break;
        }
    }
    Some(polygon.iter().map(|&c| axes.map(|j| xyz(c)[j])).collect())
}

fn turn(a: Point, b: Point, c: Point) -> f32 {
    (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
}

// Check boundary crossings in 3D. Nonplanar vehicle panels can have
// intersecting projections even when their actual edges pass at a distance.
fn crosses(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> bool {
    for [x, y, z, w] in [
        [a.x, b.x, c.x, d.x],
        [a.y, b.y, c.y, d.y],
        [a.z, b.z, c.z, d.z],
    ] {
        if x.max(y) < z.min(w) || z.max(w) < x.min(y) {
            return false;
        }
    }
    let u = b - a;
    let v = d - c;
    let r = c - a;
    let n = u.cross(v);
    let length = n.norm_squared();
    if length == 0. {
        return r.cross(u).norm_squared() == 0.;
    }
    if r.dot(n).abs() > 32. * f64::EPSILON * r.norm() * u.norm() * v.norm() {
        return false;
    }
    let contains = |w: Vec3| (0.0..=length).contains(&r.cross(w).dot(n));
    contains(v) && contains(u)
}

fn inside(p: Point, t: [Point; 3]) -> bool {
    let mut hit = false;
    for k in 0..3 {
        let [x, y] = t[k];
        let [u, v] = t[(k + 2) % 3];
        if (y > p[1]) != (v > p[1]) && p[0] < (u - x) * (p[1] - y) / (v - y) + x {
            hit = !hit;
        }
    }
    hit
}

#[derive(Default)]
struct PolygonStatus {
    crossing: bool,
    incomplete: bool,
}

fn triangulate(
    mut polygon: Vec<Corner>,
    vertices: &[Vec3],
    faces: &mut Vec<[Corner; 3]>,
    budget: &mut usize,
    strict: bool,
) -> Option<PolygonStatus> {
    let mut status = PolygonStatus::default();
    let n = polygon.len();
    if n < 3 {
        return None;
    }
    if n > 3 {
        *budget = budget.checked_sub(n * n / 2)?;
        let mut p = project(&polygon, vertices)?;
        let mut area = 0.;
        let xyz = |i: usize| vertices[polygon[i % n].vertex];
        for i in 0..n {
            let a = p[i];
            let b = p[(i + 1) % n];
            area += (a[0] * b[1] - a[1] * b[0]) * 0.5;
            for j in i + 2..n {
                if (j + 1) % n != i && crosses(xyz(i), xyz(i + 1), xyz(j), xyz(j + 1)) {
                    if strict {
                        return None;
                    }
                    status.crossing = true;
                }
            }
        }
        // A folded panel can have zero projected area. Chrono then relies
        // on the overlap check and the resulting 3D triangles still need
        // to pass TriangleMesh::new.
        if !area.is_finite() {
            return None;
        }
        // Chrono tries the next corner only on rejection and otherwise keeps
        // the same starting index after removing the middle of the ear.
        let mut start = 0;
        let mut rejected = 0;
        while p.len() > 3 {
            let m = p.len();
            *budget = budget.checked_sub(m)?;
            start %= m;
            let idx = [0, 1, 2].map(|k| (start + k) % m);
            let t = idx.map(|k| p[k]);
            let cross = turn(t[0], t[1], t[2]);
            if !cross.is_finite() {
                return None;
            }
            if cross * area < 0. || (3..m).any(|k| inside(p[(start + k) % m], t)) {
                rejected += 1;
                if rejected >= m {
                    if strict {
                        return None;
                    }
                    // Chrono keeps the ears emitted so far. The remaining
                    // polygon does not produce a final triangle.
                    status.incomplete = true;
                    return Some(status);
                }
                start += 1;
                continue;
            }
            faces.push(idx.map(|k| polygon[k]));
            p.remove(idx[1]);
            polygon.remove(idx[1]);
            rejected = 0;
        }
    }
    faces.push(polygon.try_into().ok()?);
    Some(status)
}

/// Chrono's emitted OBJ surface with zero-area triangles removed. Indices
/// refer to the raw triangle list before filtering, not source polygon IDs.
/// Inspect both line diagnostics before using this geometry for collision.
/// This operation does not fix crossing polygons or fill gaps.
#[derive(Debug, Clone)]
pub struct ObjSurface {
    pub asset: ConnectedAsset,
    /// Original triangle for each face in the filtered asset.
    pub source_faces: Vec<usize>,
    /// Discarded zero-area triangles, in original order.
    pub degenerate_faces: Vec<usize>,
    /// One-based source lines with crossing or touching boundaries.
    pub crossing_lines: Vec<usize>,
    /// One-based source lines on which triangulation stopped early.
    pub incomplete_lines: Vec<usize>,
}

impl ObjSurface {
    /// Follow the original triangulation even on problematic polygons, then
    /// keep only nonzero-area triangles and their matching corner attributes.
    /// Invalid references, nonfinite values and an empty result are errors.
    /// For strict input validation use [ConnectedAsset::from_obj].
    pub fn from_obj(text: &str, load_normals: bool, load_uv: bool) -> Result<Self, Error> {
        Self::read(text, load_normals, load_uv, usize::MAX)
    }

    pub(crate) fn read(
        text: &str,
        load_normals: bool,
        load_uv: bool,
        limit: usize,
    ) -> Result<Self, Error> {
        let ObjReport {
            vertices,
            indices,
            normals,
            normal_indices,
            uv,
            uv_indices,
            degenerate_faces,
            crossing_lines,
            incomplete_lines,
            ..
        } = ObjReport::read(text, load_normals, load_uv, limit, false)?;
        // Both streams are sorted by source face, allowing linear compaction.
        let mut dropped = degenerate_faces.iter().copied().peekable();
        let source_faces: Vec<_> = (0..indices.len())
            .filter(|&i| dropped.next_if_eq(&i).is_none())
            .collect();
        fn select<T: Copy>(items: &[T], ids: &[usize]) -> Vec<T> {
            if items.is_empty() {
                return Vec::new();
            }
            ids.iter().map(|&i| items[i]).collect()
        }
        let mesh = TriangleMesh::new(vertices, select(&indices, &source_faces))?;
        let asset = ConnectedAsset {
            normals,
            normal_indices: select(&normal_indices, &source_faces),
            uv,
            uv_indices: select(&uv_indices, &source_faces),
            ..ConnectedAsset::new(mesh)
        };
        Ok(Self {
            asset,
            source_faces,
            degenerate_faces,
            crossing_lines,
            incomplete_lines,
        })
    }
}
