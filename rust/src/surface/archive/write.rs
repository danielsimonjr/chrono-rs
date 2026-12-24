//! Standalone mesh writer. Version fields are shared across all channels.
use super::{
    check, safe, ConnectedAsset, MeshProperty, PropertyKind, COLOR, LIMIT, MAX_BYTES, QUAT, RGB,
    TYPES, UV, VERTEX, WXYZ, XY, XYZ,
};
use std::fmt::{self, Display, Write};

struct Output {
    text: String,
    color: Option<&'static str>,
    quat: Option<&'static str>,
    next_id: u32,
}

impl Write for Output {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        if s.len() > MAX_BYTES - self.text.len() {
            return Err(fmt::Error);
        }
        self.text.push_str(s);
        Ok(())
    }
}

impl Output {
    fn list<T>(
        &mut self,
        name: &str,
        items: impl IntoIterator<Item = T>,
        mut item: impl FnMut(&mut Self, T) -> fmt::Result,
    ) -> fmt::Result {
        write!(self, ",\"{name}\":[")?;
        for (i, value) in items.into_iter().enumerate() {
            if i != 0 {
                self.write_char(',')?;
            }
            item(self, value)?;
        }
        self.write_char(']')
    }

    fn tuple<T: Display, const N: usize>(
        &mut self,
        names: [&str; N],
        values: [T; N],
        version: Option<&str>,
    ) -> fmt::Result {
        self.write_char('{')?;
        if let Some(key) = version {
            write!(self, "\"{key}\":0,")?;
        }
        for (i, (name, value)) in names.into_iter().zip(values).enumerate() {
            if i != 0 {
                self.write_char(',')?;
            }
            write!(self, "\"{name}\":{value}")?;
        }
        self.write_char('}')
    }

    fn color(&mut self, rgb: [f32; 3]) -> fmt::Result {
        let tag = self.color.take();
        self.tuple(RGB, rgb, tag)
    }

    fn property(&mut self, field: &MeshProperty) -> fmt::Result {
        if !safe(&field.name) {
            return Err(fmt::Error);
        }
        let kind = match field.kind {
            PropertyKind::Scalar => "ChPropertyScalar",
            PropertyKind::Vector => "ChPropertyVector",
            PropertyKind::Quaternion => "ChPropertyQuaternion",
            PropertyKind::Color => "ChPropertyColor",
        };
        self.next_id += 1;
        let id = self.next_id;
        write!(
            self,
            "{{\"_type\":\"{kind}\",\"_object_ID\":{id},\"name\":\"{}\"",
            field.name
        )?;
        match field.kind {
            PropertyKind::Scalar => self.list("data", &field.data, |o, v| write!(o, "{v:?}"))?,
            PropertyKind::Vector => self.list("data", field.data.as_chunks::<3>().0, |o, &v| {
                o.tuple(XYZ, v, None)
            })?,
            PropertyKind::Color => self.list("data", field.data.as_chunks::<3>().0, |o, &v| {
                o.color(v.map(|x| x as f32))
            })?,
            PropertyKind::Quaternion => {
                self.list("data", field.data.as_chunks::<4>().0, |o, &v| {
                    let tag = o.quat.take();
                    o.tuple(WXYZ, v, tag)
                })?
            }
        }
        write!(self, ",\"min\":{:?},\"max\":{:?}}}", field.min, field.max)
    }

    fn emit(&mut self, a: &ConnectedAsset) -> fmt::Result {
        self.write_str("{\"mesh\":{")?;
        for key in TYPES {
            write!(self, "\"{key}\":0,")?;
        }
        write!(
            self,
            "\"ChGeometry__Type\":\"{}\"",
            ConnectedAsset::TYPE_NAME
        )?;
        let mut tag = Some(VERTEX);
        self.list("m_vertices", a.mesh.vertices(), |o, p| {
            o.tuple(XYZ, [p.x, p.y, p.z], tag.take())
        })?;
        self.list("m_normals", &a.normals, |o, p| {
            o.tuple(XYZ, [p.x, p.y, p.z], None)
        })?;
        let mut tag = Some(UV);
        self.list("m_UV", &a.uv, |o, &v| o.tuple(XY, v, tag.take()))?;
        self.list("m_colors", &a.colors, |o, &v| o.color(v))?;
        self.list("m_face_v_indices", a.mesh.faces(), |o, &v| {
            o.tuple(XYZ, v, None)
        })?;
        for (key, rows) in [
            ("m_face_n_indices", &a.normal_indices),
            ("m_face_uv_indices", &a.uv_indices),
            ("m_face_col_indices", &a.color_indices),
        ] {
            self.list(key, rows, |o, row| {
                o.tuple(XYZ, row.map(|i| i.map_or(-1, |v| v as i32)), None)
            })?;
        }
        self.list("m_face_mat_indices", &a.material_indices, |o, id| {
            write!(o, "{id}")
        })?;
        write!(self, ",\"m_filename\":\"{}\"", a.filename)?;
        self.list(
            "m_properties_per_vertex",
            &a.vertex_properties,
            Self::property,
        )?;
        self.list("m_properties_per_face", &a.face_properties, Self::property)?;
        self.write_str("}}")
    }
}

impl ConnectedAsset {
    /// Write a version-0 ChArchiveJSON `mesh` with fresh property object IDs.
    /// Only strings safe for C++ re-export are accepted. Color properties
    /// use ChColor precision. The returned JSON is bounded to 4 MiB.
    pub fn to_archive(&self) -> Option<String> {
        check(self.can_archive() && safe(&self.filename))?;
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
        check(self.vertex_properties.len() <= 32 && self.face_properties.len() <= 32)?;
        let mut out = Output {
            text: String::new(),
            color: Some(COLOR),
            quat: Some(QUAT),
            next_id: 1_000_000_000,
        };
        out.emit(self).ok()?;
        Some(out.text)
    }
}

impl super::super::TriangleSoup {
    /// Write the ordered coordinates as a standalone GCC version-0
    /// ChArchiveJSON value named `mesh`. Output is limited to 4 MiB.
    pub fn to_archive(&self) -> Option<String> {
        let mut out = Output {
            text: String::new(),
            color: None,
            quat: None,
            next_id: 0,
        };
        out.write_str("{\"mesh\":{").ok()?;
        for tag in [super::SOUP, TYPES[1], TYPES[2]] {
            write!(out, "\"{tag}\":0,").ok()?;
        }
        out.write_str("\"ChGeometry__Type\":\"TRIANGLEMESH_SOUP\"")
            .ok()?;
        let mut version = Some(VERTEX);
        out.list("m_triangles", self.triangles(), |out, t| {
            out.write_char('{')?;
            if version.is_some() {
                write!(out, "\"{}\":0,", super::TRI)?;
            }
            out.write_str("\"ChGeometry__Type\":\"TRIANGLE\"")?;
            for (i, p) in t.0.iter().enumerate() {
                write!(out, ",\"p{}\":", i + 1)?;
                out.tuple(XYZ, [p.x, p.y, p.z], version.take())?;
            }
            out.write_char('}')
        })
        .ok()?;
        out.write_str("}}").ok()?;
        Some(out.text)
    }
}
