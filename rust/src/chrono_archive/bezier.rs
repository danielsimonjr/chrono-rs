// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Standalone ChBezierCurve and ChLineBezier JSON with clustered class versions.
//! ChBezierCurve::ArchiveOut omits m_closed. The caller supplies it on read.

use super::{body, math_archive, Object, MAX_BYTES};
use crate::{curve::BezierCurve, line_bezier::LineBezier, line_spline::Line};

const CURVE: &str = "_version_N6chrono13ChBezierCurveE";
const ARRAYS: [&str; 3] = ["m_points", "m_inCV", "m_outCV"];

fn valid_name(name: &str) -> bool {
    !name.is_empty() && name.len() <= 1024 && !name.contains('\0')
}

impl BezierCurve {
    /// Restore a named version-zero curve, preserving even unused handles.
    /// The closure flag controls tracking only. Never append a new knot
    /// while loading an existing control polygon.
    pub fn from_json(text: &str, closed: bool) -> Option<(String, Self)> {
        (text.len() <= MAX_BYTES).then_some(())?;
        let root = Object::parse_archive(text)?;
        let mut keys = root.keys();
        let name = keys.next()?;
        let record = root.object(name)?;
        if keys.next().is_some() || !valid_name(name) {
            return None;
        }
        Some((name.to_owned(), Self::read_record(record, closed, false)?))
    }

    fn read_record(record: &Object, closed: bool, pointer: bool) -> Option<Self> {
        if record.keys().count() != 8 + usize::from(pointer)
            || record.id(CURVE)? != 0
            || record.id("m_maxNumIters")? != 50
            || record.number("m_sqrDistTol")? != 1e-6
            || record.number("m_cosAngleTol")? != 1e-4
            || record.number("m_paramTol")? != 1e-5
        {
            return None;
        }
        let n = record.objects(ARRAYS[0])?.len();
        let mut knots = vec![[crate::math::Vec3::ZERO; 3]; n];
        for (j, key) in ARRAYS.iter().enumerate() {
            let column = record.objects(key)?;
            if column.len() != n {
                return None;
            }
            for (i, v) in column.iter().enumerate() {
                let first = i == 0 && j == 0;
                if v.keys().count() != 3 + usize::from(first)
                    || (first && v.id(math_archive::VECTOR)? != 0)
                {
                    return None;
                }
                knots[i][j] = body::vector(v)?;
            }
        }
        Self::from_knots(knots, closed)
    }

    /// Save one standalone curve with Chrono's fixed tolerance values.
    /// Limits are 1024 UTF-8 bytes for the name and 4 MiB for the archive.
    pub fn to_json(&self, name: &str) -> Option<String> {
        if !valid_name(name) {
            return None;
        }
        let text = Object::archive_record([(name, self.write_record()?)]).to_archive()?;
        (text.len() <= MAX_BYTES).then_some(text)
    }

    fn write_record(&self) -> Option<Object> {
        if self.knots().len() > MAX_BYTES / 64 {
            return None;
        }
        let mut record = Object::archive_components([
            ("m_sqrDistTol", 1e-6),
            ("m_cosAngleTol", 1e-4),
            ("m_paramTol", 1e-5),
        ]);
        record.ensure_archive_version(CURVE)?;
        record.add_archive_integer("m_maxNumIters", 50);
        for (j, key) in ARRAYS.iter().enumerate() {
            let values = self
                .knots()
                .iter()
                .enumerate()
                .map(|(i, k)| math_archive::vector(k[j], i == 0 && j == 0))
                .collect::<Option<Vec<_>>>()?;
            record.add_archive_objects(key, values);
        }
        Some(record)
    }
}

const WRAPPER: &str = "_version_ChLineBezier";
const LINE: &str = "_version_N6chrono6ChLineE";
const GEO: &str = "_version_N6chrono10ChGeometryE";
const OBJECT_ID: u32 = 1_000_000_001;

impl LineBezier {
    /// Standalone ChArchiveOutJSON line with one nested ChBezierCurve.
    /// No pointer graph resolution. The original tracking flag is omitted.
    pub fn from_archive(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("line")?;
        if !root.only_keys(&["line"])
            || !o.only_keys(&[
                WRAPPER,
                LINE,
                GEO,
                "ChGeometry__Type",
                "closed",
                "complexityU",
                "m_path",
            ])
            || o.id(WRAPPER)? != 0
            || o.id(LINE)? != 0
            || o.id(GEO)? != 0
            || o.string("ChGeometry__Type")? != "LINE_BEZIER"
            || o.boolean("closed")?
        {
            return None;
        }
        let record = o.object("m_path")?;
        if record.id("_object_ID")? != OBJECT_ID {
            return None;
        }
        let line = Self::new(BezierCurve::read_record(record, false, true)?);
        (o.id("complexityU")? as usize == line.complexity()).then_some(line)
    }

    /// Match the original field values. Chrono's own ChBezierCurve::ArchiveIn
    /// targets static constants, so use a writable-field reader on the C++ side.
    pub fn to_archive(&self) -> Option<String> {
        let mut record = self.path().write_record()?;
        record.add_archive_integer("_object_ID", OBJECT_ID);
        let path = record.to_archive()?;
        let n = self.complexity();
        let text = format!(
            r#"{{"line":{{"{WRAPPER}":0,"{LINE}":0,"{GEO}":0,"ChGeometry__Type":"LINE_BEZIER","closed":false,"complexityU":{n},"m_path":{path}}}}}"#
        );
        (text.len() <= MAX_BYTES).then_some(text)
    }
}
