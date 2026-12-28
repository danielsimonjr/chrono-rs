// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Connected mesh attributes, based on ChProperty and ChTriangleMeshConnected.
use super::{ConnectedAsset, TriangleMesh, Vec3};
use crate::mbd_matrix::Matrix33;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PropertyKind {
    Scalar,
    Vector,
    Quaternion,
    Color,
}

impl PropertyKind {
    pub fn width(self) -> usize {
        match self {
            Self::Scalar => 1,
            Self::Vector | Self::Color => 3,
            Self::Quaternion => 4,
        }
    }
}

/// Named postprocessing values. Vector, quaternion and color use flat XYZ,
/// WXYZ and RGB order. The display scale does not clamp the data.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshProperty {
    pub name: String,
    pub kind: PropertyKind,
    pub min: f64,
    pub max: f64,
    pub data: Vec<f64>,
}

impl MeshProperty {
    /// `GetSize`: the number of items.
    pub fn len(&self) -> usize {
        self.data.len() / self.kind.width()
    }

    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    /// `SetSize`: `count` items of the default value, zero or, for a color,
    /// white. As documented in ChProperty.h, all previous data is reset. With
    /// `compiled_quirks` the first items keep their values, because
    /// ChPropertyT::SetSize only resizes the array (ChProperty.h:77). False,
    /// unchanged, above 2^20 items.
    pub fn set_size(&mut self, count: usize, compiled_quirks: bool) -> bool {
        if count > 1 << 20 {
            return false;
        }
        if !compiled_quirks {
            self.data.clear();
        }
        let fill = if self.kind == PropertyKind::Color {
            1.
        } else {
            0.
        };
        self.data.resize(count * self.kind.width(), fill);
        true
    }

    pub(crate) fn valid(&self, count: usize) -> bool {
        self.min.is_finite()
            && self.max.is_finite()
            && self.min <= self.max
            && count.checked_mul(self.kind.width()) == Some(self.data.len())
            && self.data.iter().all(|x| {
                x.is_finite() && (self.kind != PropertyKind::Color || (0.0..=1.).contains(x))
            })
    }
}

type Row = [Option<usize>; 3];

fn indices(mesh: &TriangleMesh, count: usize, rows: &[Row]) -> bool {
    if rows.is_empty() {
        return count == 0 || count == mesh.vertices.len();
    }
    count > 0
        && rows.len() == mesh.faces.len()
        && rows.iter().flatten().flatten().all(|&i| i < count)
}

// Unindexed channels follow the vertices. Promote them to explicit rows
// only when another input uses separate indices or lacks that channel.
fn combine<T: Copy>(
    parts: &[ConnectedAsset],
    channel: impl Fn(&ConnectedAsset) -> (&[T], &[Row]),
) -> (Vec<T>, Vec<Row>) {
    let implicit = parts.iter().all(|p| {
        let (values, rows) = channel(p);
        rows.is_empty() && !values.is_empty()
    });
    let mut values = Vec::new();
    let mut rows = Vec::new();
    for p in parts {
        let (v, r) = channel(p);
        let base = values.len();
        values.extend_from_slice(v);
        if implicit {
            continue;
        }
        if v.is_empty() {
            rows.resize(rows.len() + p.mesh.faces.len(), [None; 3]);
        } else if r.is_empty() {
            rows.extend(p.mesh.faces.iter().map(|face| face.map(|i| Some(i + base))));
        } else {
            rows.extend(r.iter().map(|face| face.map(|i| i.map(|id| id + base))));
        }
    }
    if values.is_empty() {
        rows.clear();
    }
    (values, rows)
}

fn properties(
    parts: &[ConnectedAsset],
    channel: impl Fn(&ConnectedAsset) -> &[MeshProperty],
) -> Option<Vec<MeshProperty>> {
    let mut result = channel(parts.first()?).to_vec();
    for p in &parts[1..] {
        let fields = channel(p);
        if result.len() != fields.len() {
            return None;
        }
        for (out, field) in result.iter_mut().zip(fields) {
            if out.kind != field.kind
                || out.name != field.name
                || out.min != field.min
                || out.max != field.max
            {
                return None;
            }
            out.data.extend_from_slice(&field.data);
        }
    }
    Some(result)
}

impl ConnectedAsset {
    pub fn new(mesh: TriangleMesh) -> Self {
        Self {
            mesh,
            filename: String::new(),
            normals: vec![],
            normal_indices: vec![],
            uv: vec![],
            uv_indices: vec![],
            colors: vec![],
            color_indices: vec![],
            material_indices: vec![],
            vertex_properties: vec![],
            face_properties: vec![],
        }
    }

    /// Check edited public channels before using them. With no index rows
    /// a populated channel has exactly one value per geometric vertex.
    pub fn is_valid(&self) -> bool {
        let nv = self.mesh.vertices.len();
        let nf = self.mesh.faces.len();
        indices(&self.mesh, self.normals.len(), &self.normal_indices)
            && indices(&self.mesh, self.uv.len(), &self.uv_indices)
            && indices(&self.mesh, self.colors.len(), &self.color_indices)
            && self.normals.iter().all(|v| v.is_finite())
            && self.uv.iter().flatten().all(|v| v.is_finite())
            && self.colors.iter().flatten().all(|v| (0.0..=1.).contains(v))
            && (self.material_indices.is_empty() || self.material_indices.len() == nf)
            && self.material_indices.iter().all(|&id| id >= -1)
            && self.vertex_properties.iter().all(|p| p.valid(nv))
            && self.face_properties.iter().all(|p| p.valid(nf))
    }

    /// Copy a well-sized field into this asset. Later edits remain independent.
    pub fn add_vertex_property(&mut self, property: &MeshProperty) -> bool {
        if !property.valid(self.mesh.vertices.len()) {
            return false;
        }
        self.vertex_properties.push(property.clone());
        true
    }

    pub fn add_face_property(&mut self, property: &MeshProperty) -> bool {
        if !property.valid(self.mesh.faces.len()) {
            return false;
        }
        self.face_properties.push(property.clone());
        true
    }

    /// Expand independently indexed or per-vertex RGB to a value per corner.
    /// Use Chrono's default gray for unassigned corners.
    pub fn face_colors(&self) -> Option<Vec<[f32; 3]>> {
        if !self.is_valid() {
            return None;
        }
        Some(
            self.mesh
                .faces
                .iter()
                .enumerate()
                .flat_map(|(i, f)| {
                    self.color_indices
                        .get(i)
                        .copied()
                        .unwrap_or_else(|| f.map(Some))
                        .map(|j| {
                            j.and_then(|id| self.colors.get(id))
                                .copied()
                                .unwrap_or([0.4; 3])
                        })
                })
                .collect(),
        )
    }

    /// Transform authored normals by the inverse transpose. At rank two, use the
    /// surviving area normal. A collapsed or zero normal falls back to +X.
    /// Postprocessing properties stay in their input frame.
    pub fn transformed(&self, displacement: Vec3, matrix: Matrix33) -> Option<Self> {
        if !self.is_valid() {
            return None;
        }
        let mut result = self.clone();
        result.mesh = self.mesh.transformed(displacement, matrix)?;
        // Normalize the map first so a large uniform scale cannot overflow its minors.
        let scale = matrix
            .0
            .as_flattened()
            .iter()
            .fold(0_f64, |s, x| s.max(x.abs()));
        let [x, y, z] = matrix
            .columns()
            .map(|v| if scale > 0. { v / scale } else { v });
        let cofactor = Matrix33::from_columns(y.cross(z), z.cross(x), x.cross(y));
        let sign = if x.dot(y.cross(z)) < 0. { -1. } else { 1. };
        for normal in &mut result.normals {
            let value = (cofactor * *normal) * sign;
            if !value.is_finite() {
                return None;
            }
            *normal = value.normalized();
        }
        Some(result)
    }

    /// Concatenate without welding. Preserve missing corners, a shared
    /// material ID space and matching property schemas (same order, kind,
    /// name and scale). C++ Merge drops material and custom property data.
    pub fn merge(parts: &[Self]) -> Option<Self> {
        if !parts.iter().all(Self::is_valid) {
            return None;
        }
        let mesh = TriangleMesh::merge_refs(parts.iter().map(|p| &p.mesh))?;
        let vertex_properties = properties(parts, |p| &p.vertex_properties)?;
        let face_properties = properties(parts, |p| &p.face_properties)?;
        let mut material_indices = Vec::new();
        if parts.iter().any(|p| !p.material_indices.is_empty()) {
            for p in parts {
                if p.material_indices.is_empty() {
                    material_indices.resize(material_indices.len() + p.mesh.faces.len(), -1);
                } else {
                    material_indices.extend_from_slice(&p.material_indices);
                }
            }
        }
        let (normals, normal_indices) = combine(parts, |p| (&p.normals, &p.normal_indices));
        let (uv, uv_indices) = combine(parts, |p| (&p.uv, &p.uv_indices));
        let (colors, color_indices) = combine(parts, |p| (&p.colors, &p.color_indices));
        Some(Self {
            mesh,
            filename: if parts.len() == 1 {
                parts[0].filename.clone()
            } else {
                String::new()
            },
            normals,
            normal_indices,
            uv,
            uv_indices,
            colors,
            color_indices,
            material_indices,
            vertex_properties,
            face_properties,
        })
    }
}
