//! ChSurfaceNurbs v0 with ChMatrix_dense_version_tag v1 in row-major order.
use super::NurbsSurface;
use crate::vehicle_json::{points, Object};
use std::fmt::Write;

const SURFACE: &str = "_version_N6chrono9ChSurfaceE";
const NURBS: &str = "_version_ChSurfaceNurbs";
const GEOMETRY: &str = "_version_N6chrono10ChGeometryE";
const TYPE: &str = "ChGeometry__Type";
const MATRIX: &str = "_version_N6chrono26ChMatrix_dense_version_tagE";
const LIMIT: usize = 65_536;
const MAX_BYTES: usize = 16 << 20;

fn numeric(o: &Object, n: usize, m: usize) -> Option<Vec<f64>> {
    let data = o.numbers("data")?;
    (o.only_keys(&["rows", "columns", "data"])
        && o.id("rows")? as usize == n
        && o.id("columns")? as usize == m
        && data.len() == n.checked_mul(m)?)
    .then(|| data.to_vec())
}

impl NurbsSurface {
    /// Standalone C++ "patch" value with GCC version labels. The type string
    /// is NONE because ChSurfaceNurbs inherits ChGeometry::GetType.
    pub fn from_archive(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("patch")?;
        if !root.only_keys(&["patch"])
            || !o.only_keys(&[
                NURBS,
                SURFACE,
                GEOMETRY,
                TYPE,
                "wireframe",
                "m_points",
                "m_weights",
                "m_knots_u",
                "m_knots_v",
                "m_p_u",
                "m_p_v",
            ])
            || o.id(NURBS)? != 0
            || o.id(SURFACE)? != 0
            || o.id(GEOMETRY)? != 0
            || o.string(TYPE)? != "NONE"
        {
            return None;
        }
        let p = o.object("m_points")?;
        let n = p.id("rows")? as usize;
        let m = p.id("columns")? as usize;
        let du = o.id("m_p_u")? as usize;
        let dv = o.id("m_p_v")? as usize;
        let data = p.objects("data")?;
        if !p.only_keys(&[MATRIX, "rows", "columns", "data"])
            || p.id(MATRIX)? != 1
            || !(1..=128).contains(&du)
            || !(1..=128).contains(&dv)
            || n <= du
            || m <= dv
            || data.len() > LIMIT
            || n.checked_mul(m)? != data.len()
        {
            return None;
        }
        let weights = numeric(o.object("m_weights")?, n, m)?;
        let u = numeric(o.object("m_knots_u")?, n + du + 1, 1)?;
        let v = numeric(o.object("m_knots_v")?, m + dv + 1, 1)?;
        let mut surface = Self::new(
            [du, dv],
            [n, m],
            points::read(data)?,
            [Some(u), Some(v)],
            Some(weights),
        )?;
        surface.set_wireframe(o.boolean("wireframe")?);
        Some(surface)
    }

    /// Emit the standalone layout, with only the first dense matrix tagged.
    /// Archives are limited to 65,536 controls and 16 MiB.
    pub fn to_archive(&self) -> Option<String> {
        if self.points.len() > LIMIT {
            return None;
        }
        let [n, m] = self.size();
        let mut out = format!(
            r#"{{"patch":{{"{NURBS}":0,"{SURFACE}":0,"{GEOMETRY}":0,"{TYPE}":"NONE","wireframe":{},"m_points":{{"{MATRIX}":1,"rows":{n},"columns":{m},"data":"#,
            self.wireframe
        );
        points::write(&mut out, &self.points);
        out.push('}');
        for (name, columns, values) in [
            ("m_weights", m, self.weights()),
            ("m_knots_u", 1, self.u.knots()),
            ("m_knots_v", 1, self.v.knots()),
        ] {
            let rows = values.len() / columns;
            write!(
                out,
                r#","{name}":{{"rows":{rows},"columns":{columns},"data":{values:?}}}"#
            )
            .ok()?;
        }
        write!(
            out,
            r#","m_p_u":{},"m_p_v":{}}}}}"#,
            self.u.degree(),
            self.v.degree()
        )
        .ok()?;
        (out.len() <= MAX_BYTES).then_some(out)
    }
}
