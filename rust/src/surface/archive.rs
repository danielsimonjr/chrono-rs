// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Standalone ChArchiveJSON value record (GCC type names, version 0).
//! No class instantiation or file resolution. Properties are owned values.
mod write;
use super::{ConnectedAsset, MeshProperty, PropertyKind, TriangleMesh, Vec3};
use crate::vehicle_json::Object;
use std::collections::BTreeSet;

const MAX_BYTES: usize = 4 << 20;
const LIMIT: usize = 1 << 16;
const TYPES: [&str; 3] = [
    "_version_ChTriangleMeshConnected",
    "_version_N6chrono14ChTriangleMeshE",
    "_version_N6chrono10ChGeometryE",
];
const VERTEX: &str = "_version_N6chrono9ChVector3IdEE";
const UV: &str = "_version_N6chrono9ChVector2IdEE";
const COLOR: &str = "_version_ChColor";
const QUAT: &str = "_version_N6chrono12ChQuaternionIdEE";
const XYZ: [&str; 3] = ["x", "y", "z"];
const XY: [&str; 2] = ["x", "y"];
const RGB: [&str; 3] = ["R", "G", "B"];
const WXYZ: [&str; 4] = ["e0", "e1", "e2", "e3"];
const FIELDS: [&str; 13] = [
    "ChGeometry__Type",
    "m_vertices",
    "m_normals",
    "m_UV",
    "m_colors",
    "m_face_v_indices",
    "m_face_n_indices",
    "m_face_uv_indices",
    "m_face_col_indices",
    "m_face_mat_indices",
    "m_filename",
    "m_properties_per_vertex",
    "m_properties_per_face",
];

fn check(condition: bool) -> Option<()> {
    condition.then_some(())
}

// The C++ output stream encloses text in quotes without escaping it.
fn safe(text: &str) -> bool {
    text.len() <= 1024 && !text.chars().any(|c| c < ' ' || matches!(c, '"' | '\\'))
}

// Only the first occurrence of each value type has a version field.
fn record(o: &Object, names: &[&str], tag: Option<&str>) -> Option<()> {
    if let Some(key) = tag {
        check(o.id(key)? == 0)?;
    }
    check(o.keys().all(|k| names.contains(&k) || Some(k) == tag))
}

fn rows<'a>(o: &'a Object, key: &str) -> Option<&'a [Object]> {
    o.objects(key).filter(|v| v.len() <= LIMIT)
}

fn vec3(o: &Object, tag: Option<&str>) -> Option<Vec3> {
    record(o, &XYZ, tag)?;
    Some(Vec3::new(o.number("x")?, o.number("y")?, o.number("z")?))
}

fn color(o: &Object, tag: &mut Option<&str>) -> Option<[f32; 3]> {
    record(o, &RGB, tag.take())?;
    let rgb = [o.number("R")?, o.number("G")?, o.number("B")?];
    check(rgb.iter().all(|v| (0.0..=1.).contains(v)))?;
    Some(rgb.map(|x| x as f32))
}

fn corners(o: &Object, key: &str) -> Option<Vec<[Option<usize>; 3]>> {
    rows(o, key)?
        .iter()
        .map(|r| {
            record(r, &XYZ, None)?;
            let id = |k| match r.signed(k)? {
                -1 => Some(None),
                i => Some(Some(i.try_into().ok()?)),
            };
            Some([id("x")?, id("y")?, id("z")?])
        })
        .collect()
}

struct Properties {
    ids: BTreeSet<u32>,
    color: Option<&'static str>,
    quat: Option<&'static str>,
}

impl Properties {
    fn read(&mut self, o: &Object, key: &str, count: usize) -> Option<Vec<MeshProperty>> {
        let props = rows(o, key)?;
        check(props.len() <= 32)?;
        props
            .iter()
            .map(|p| {
                check(p.only_keys(&["_type", "_object_ID", "name", "data", "min", "max"]))?;
                let id = p.id("_object_ID")?;
                check(id > 0 && self.ids.insert(id))?;
                let name = p.string("name")?;
                check(safe(name))?;
                let kind = match p.string("_type")? {
                    "ChPropertyScalar" => PropertyKind::Scalar,
                    "ChPropertyVector" => PropertyKind::Vector,
                    "ChPropertyQuaternion" => PropertyKind::Quaternion,
                    "ChPropertyColor" => PropertyKind::Color,
                    _ => return None,
                };
                let mut data = Vec::new();
                if kind == PropertyKind::Scalar {
                    let values = p.numbers("data")?;
                    check(values.len() == count)?;
                    data.extend_from_slice(values);
                } else {
                    let values = rows(p, "data")?;
                    check(values.len() == count)?;
                    for item in values {
                        match kind {
                            PropertyKind::Vector => {
                                let v = vec3(item, None)?;
                                data.extend([v.x, v.y, v.z]);
                            }
                            PropertyKind::Quaternion => {
                                record(item, &WXYZ, self.quat.take())?;
                                for component in WXYZ {
                                    data.push(item.number(component)?);
                                }
                            }
                            PropertyKind::Color => {
                                data.extend(color(item, &mut self.color)?.map(f64::from))
                            }
                            PropertyKind::Scalar => return None,
                        }
                    }
                }
                Some(MeshProperty {
                    name: name.to_owned(),
                    kind,
                    data,
                    min: p.number("min")?,
                    max: p.number("max")?,
                })
            })
            .collect()
    }
}

impl ConnectedAsset {
    /// Read one versioned by-value `mesh` exported by ChArchiveOutJSON.
    /// Unregistered properties, aliases and external references are rejected.
    pub fn from_archive(json: &str) -> Option<Self> {
        check(json.len() <= MAX_BYTES)?;
        let root = Object::parse_archive(json)?;
        check(root.only_keys(&["mesh"]))?;
        let m = root.object("mesh")?;
        check(m.keys().all(|k| TYPES.contains(&k) || FIELDS.contains(&k)))?;
        for key in TYPES {
            check(m.id(key)? == 0)?;
        }
        check(m.string(FIELDS[0])? == Self::TYPE_NAME)?;
        let filename = m.string("m_filename")?;
        check(safe(filename))?;
        let mut tags = Properties {
            ids: BTreeSet::new(),
            color: Some(COLOR),
            quat: Some(QUAT),
        };
        let vertices = rows(m, "m_vertices")?
            .iter()
            .enumerate()
            .map(|(i, v)| vec3(v, (i == 0).then_some(VERTEX)))
            .collect::<Option<Vec<_>>>()?;
        let faces = rows(m, "m_face_v_indices")?
            .iter()
            .map(|f| {
                record(f, &XYZ, None)?;
                Some([
                    f.id("x")? as usize,
                    f.id("y")? as usize,
                    f.id("z")? as usize,
                ])
            })
            .collect::<Option<Vec<_>>>()?;
        let mesh = TriangleMesh::new(vertices, faces).ok()?;
        let normals = rows(m, "m_normals")?
            .iter()
            .map(|o| vec3(o, None))
            .collect::<Option<Vec<_>>>()?;
        let uv = rows(m, "m_UV")?
            .iter()
            .enumerate()
            .map(|(i, t)| {
                record(t, &XY, (i == 0).then_some(UV))?;
                Some([t.number("x")?, t.number("y")?])
            })
            .collect::<Option<Vec<_>>>()?;
        let colors = rows(m, "m_colors")?
            .iter()
            .map(|o| color(o, &mut tags.color))
            .collect::<Option<Vec<_>>>()?;
        let materials = m.numbers("m_face_mat_indices")?;
        check(materials.is_empty() || materials.len() == mesh.faces.len())?;
        let result = Self {
            filename: filename.into(),
            normals,
            uv,
            colors,
            normal_indices: corners(m, "m_face_n_indices")?,
            uv_indices: corners(m, "m_face_uv_indices")?,
            color_indices: corners(m, "m_face_col_indices")?,
            material_indices: materials
                .iter()
                .map(|&x| (x as i32 as f64 == x).then_some(x as i32))
                .collect::<Option<Vec<_>>>()?,
            vertex_properties: tags.read(m, "m_properties_per_vertex", mesh.vertices.len())?,
            face_properties: tags.read(m, "m_properties_per_face", mesh.faces.len())?,
            mesh,
        };
        result.can_archive().then_some(result)
    }

    // GetFaceColors dereferences every explicit corner index in C++.
    // No color rows denotes implicit per-vertex color or default gray.
    fn can_archive(&self) -> bool {
        self.is_valid() && self.color_indices.iter().flatten().all(Option::is_some)
    }
}

const SOUP: &str = "_version_ChTriangleMeshSoup";
const TRI: &str = "_version_ChTriangle";

impl super::TriangleSoup {
    /// Restore one GCC version-0 ChArchiveJSON value named `mesh`.
    pub fn from_archive(json: &str) -> Option<Self> {
        check(json.len() <= MAX_BYTES)?;
        let root = Object::parse_archive(json)?;
        check(root.only_keys(&["mesh"]))?;
        let m = root.object("mesh")?;
        check(m.only_keys(&[SOUP, TYPES[1], TYPES[2], FIELDS[0], "m_triangles"]))?;
        for key in [SOUP, TYPES[1], TYPES[2]] {
            check(m.id(key)? == 0)?;
        }
        check(m.string(FIELDS[0])? == "TRIANGLEMESH_SOUP")?;
        let mut tris = Vec::new();
        for (i, t) in rows(m, "m_triangles")?.iter().enumerate() {
            record(t, &[FIELDS[0], "p1", "p2", "p3"], (i == 0).then_some(TRI))?;
            check(t.string(FIELDS[0])? == "TRIANGLE")?;
            tris.push(super::Triangle([
                vec3(t.object("p1")?, (i == 0).then_some(VERTEX))?,
                vec3(t.object("p2")?, None)?,
                vec3(t.object("p3")?, None)?,
            ]));
        }
        Self::new(tris)
    }
}
