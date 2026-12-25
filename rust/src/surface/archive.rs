// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Standalone ChArchiveJSON value record (GCC type names, version 0).
//! No class instantiation or file resolution. Properties are owned values.
mod write;
use super::{property_archive, ConnectedAsset, TriangleMesh};
use crate::geometry::archive::{class, Node, Reader};

const MAX_BYTES: usize = 4 << 20;
const LIMIT: usize = 1 << 16;
const MESH: &str = "N6chrono14ChTriangleMeshE";
const SOUP: &str = "ChTriangleMeshSoup";
const TRIANGLE: &str = "ChTriangle";

fn check(condition: bool) -> Option<()> {
    condition.then_some(())
}

// The C++ output stream encloses text in quotes without escaping it.
fn safe(text: &str) -> bool {
    text.len() <= 1024 && !text.chars().any(|c| c < ' ' || matches!(c, '"' | '\\'))
}

fn limited<T>(rows: Vec<T>) -> Option<Vec<T>> {
    (rows.len() <= LIMIT).then_some(rows)
}

// Corner indices of an attribute, -1 for none.
fn corners(r: &mut Reader, n: &Node, key: &str) -> Option<Vec<[Option<usize>; 3]>> {
    limited(r.objects(n, key, |_, n| {
        let id = |k| match n.signed(k)? {
            -1 => Some(None),
            i => Some(Some(i.try_into().ok()?)),
        };
        Some([id("x")?, id("y")?, id("z")?])
    })?)
}

impl ConnectedAsset {
    /// Read one versioned by-value `mesh` exported by ChArchiveOutJSON.
    /// Aliases and external references are rejected.
    pub fn from_archive(json: &str) -> Option<Self> {
        Reader::default().read_document(MAX_BYTES, json, Some("mesh"), |r, n, _| Self::read(r, n))
    }

    /// The fields of the mesh inside a larger document.
    pub(crate) fn read(r: &mut Reader, n: &Node) -> Option<Self> {
        for class in ["ChTriangleMeshConnected", MESH, class::GEOMETRY] {
            r.version(n, class, 0)?;
        }
        n.expect("ChGeometry__Type", Self::TYPE_NAME)?;
        let filename = n.text("m_filename")?;
        check(safe(filename))?;
        let vertices = limited(r.vectors(n, "m_vertices")?)?;
        let normals = limited(r.vectors(n, "m_normals")?)?;
        let uv = limited(r.objects(n, "m_UV", |r, n| r.xy(n))?)?;
        let colors = limited(r.objects(n, "m_colors", |r, n| r.rgb(n))?)?;
        let faces = limited(r.objects(n, "m_face_v_indices", |_, n| {
            Some([
                n.id("x")? as usize,
                n.id("y")? as usize,
                n.id("z")? as usize,
            ])
        })?)?;
        let mesh = TriangleMesh::new(vertices, faces).ok()?;
        let materials = n.numbers("m_face_mat_indices")?;
        check(materials.is_empty() || materials.len() == mesh.faces.len())?;
        let result = Self {
            filename: filename.into(),
            normals,
            uv,
            colors,
            normal_indices: corners(r, n, "m_face_n_indices")?,
            uv_indices: corners(r, n, "m_face_uv_indices")?,
            color_indices: corners(r, n, "m_face_col_indices")?,
            material_indices: materials
                .iter()
                .map(|&x| (x as i32 as f64 == x).then_some(x as i32))
                .collect::<Option<Vec<_>>>()?,
            vertex_properties: property_archive::read(r, n, "m_properties_per_vertex", true)?,
            face_properties: property_archive::read(r, n, "m_properties_per_face", true)?,
            mesh,
        };
        check(
            result
                .vertex_properties
                .iter()
                .chain(&result.face_properties)
                .all(|p| safe(&p.name)),
        )?;
        result.can_archive().then_some(result)
    }

    // GetFaceColors dereferences every explicit corner index in C++.
    // No color rows denotes implicit per-vertex color or default gray.
    fn can_archive(&self) -> bool {
        self.is_valid() && self.color_indices.iter().flatten().all(Option::is_some)
    }
}

impl super::TriangleSoup {
    /// Restore one GCC version-0 ChArchiveJSON value named `mesh`.
    pub fn from_archive(json: &str) -> Option<Self> {
        Reader::default().read_document(MAX_BYTES, json, Some("mesh"), |r, n, _| {
            for class in [SOUP, MESH, class::GEOMETRY] {
                r.version(n, class, 0)?;
            }
            n.expect("ChGeometry__Type", "TRIANGLEMESH_SOUP")?;
            let triangles = r.objects(n, "m_triangles", |r, n| {
                r.version(n, TRIANGLE, 0)?;
                n.expect("ChGeometry__Type", "TRIANGLE")?;
                Some(super::Triangle([
                    r.vector(n, "p1")?,
                    r.vector(n, "p2")?,
                    r.vector(n, "p3")?,
                ]))
            })?;
            Self::new(limited(triangles)?)
        })
    }
}
