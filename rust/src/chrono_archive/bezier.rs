// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Standalone, by-value ChBezierCurve JSON with clustered class versions.
//! ChBezierCurve::ArchiveOut omits m_closed. The caller supplies it on read.

use super::{body, math_archive, Object, MAX_BYTES};
use crate::curve::BezierCurve;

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
        if keys.next().is_some()
            || !valid_name(name)
            || record.keys().count() != 8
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
        Some((name.to_owned(), Self::from_knots(knots, closed)?))
    }

    /// Save one standalone curve with Chrono's fixed tolerance values.
    /// Limits are 1024 UTF-8 bytes for the name and 4 MiB for the archive.
    pub fn to_json(&self, name: &str) -> Option<String> {
        if !valid_name(name) || self.knots().len() > MAX_BYTES / 64 {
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
        let text = Object::archive_record([(name, record)]).to_archive()?;
        (text.len() <= MAX_BYTES).then_some(text)
    }
}
