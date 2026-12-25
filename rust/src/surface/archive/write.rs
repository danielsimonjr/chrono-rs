//! The members of a ChTriangleMeshConnected in the C++ order.
use super::{check, safe, ConnectedAsset, LIMIT, MAX_BYTES, MESH, SOUP, TRIANGLE};
use crate::{
    geometry::archive::{class, Writer},
    surface::property_archive,
};

fn row(w: &mut Writer, row: [i64; 3]) -> Option<()> {
    for (key, i) in ["x", "y", "z"].into_iter().zip(row) {
        w.raw(key, i);
    }
    Some(())
}

impl ConnectedAsset {
    /// Write a version-0 ChArchiveJSON `mesh` with fresh property object IDs.
    /// Only strings safe for C++ re-export are accepted. Color properties
    /// use ChColor precision. The returned JSON is bounded to 4 MiB.
    pub fn to_archive(&self) -> Option<String> {
        Writer::document_within(MAX_BYTES, "mesh", |w| self.write(w))
    }

    /// The fields of the mesh inside a larger document.
    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        check(self.can_archive() && safe(&self.filename))?;
        check(
            self.vertex_properties
                .iter()
                .chain(&self.face_properties)
                .all(|p| safe(&p.name)),
        )?;
        check(
            [
                self.mesh.vertices.len(),
                self.mesh.faces.len(),
                self.normals.len(),
                self.colors.len(),
                self.uv.len(),
            ]
            .into_iter()
            .all(|n| n <= LIMIT),
        )?;
        w.version("ChTriangleMeshConnected", 0);
        w.version(MESH, 0);
        w.version(class::GEOMETRY, 0);
        w.text("ChGeometry__Type", Self::TYPE_NAME);
        w.vectors("m_vertices", self.mesh.vertices())?;
        w.vectors("m_normals", &self.normals)?;
        w.objects("m_UV", &self.uv, |w, &uv| w.xy(uv))?;
        w.objects("m_colors", &self.colors, |w, &rgb| w.rgb(rgb))?;
        w.objects("m_face_v_indices", self.mesh.faces(), |w, f| {
            row(w, f.map(|i| i as i64))
        })?;
        for (key, rows) in [
            ("m_face_n_indices", &self.normal_indices),
            ("m_face_uv_indices", &self.uv_indices),
            ("m_face_col_indices", &self.color_indices),
        ] {
            w.objects(key, rows, |w, f| {
                row(w, f.map(|i| i.map_or(-1, |v| v as i64)))
            })?;
        }
        let materials: Vec<_> = self.material_indices.iter().map(|&i| i.into()).collect();
        w.numbers("m_face_mat_indices", &materials)?;
        w.text("m_filename", &self.filename);
        property_archive::write(w, "m_properties_per_vertex", &self.vertex_properties, true)?;
        property_archive::write(w, "m_properties_per_face", &self.face_properties, true)
    }
}

impl super::super::TriangleSoup {
    /// Write the ordered coordinates as a standalone GCC version-0
    /// ChArchiveJSON value named `mesh`. Output is limited to 4 MiB.
    pub fn to_archive(&self) -> Option<String> {
        Writer::document_within(MAX_BYTES, "mesh", |w| {
            for class in [SOUP, MESH, class::GEOMETRY] {
                w.version(class, 0);
            }
            w.text("ChGeometry__Type", "TRIANGLEMESH_SOUP");
            w.objects("m_triangles", self.triangles(), |w, t| {
                w.version(TRIANGLE, 0);
                w.text("ChGeometry__Type", "TRIANGLE");
                for (key, &p) in ["p1", "p2", "p3"].into_iter().zip(&t.0) {
                    w.vector(key, p)?;
                }
                Some(())
            })
        })
    }
}
