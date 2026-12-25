// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Standalone ChBezierCurve and ChLineBezier JSON with clustered class versions.
//! ChBezierCurve::ArchiveOut omits m_closed. The caller supplies it on read.

use super::MAX_BYTES;
use crate::{
    curve::BezierCurve,
    geometry::{
        archive::{Node, Reader, Writer},
        AnyGeometry,
    },
    line_bezier::LineBezier,
    math::Vec3,
};

const CURVE: &str = "N6chrono13ChBezierCurveE";
const ARRAYS: [&str; 3] = ["m_points", "m_inCV", "m_outCV"];
// Static constants of the class.
const ITERATIONS: u32 = 50;
const TOLERANCES: [(&str, f64); 3] = [
    ("m_sqrDistTol", 1e-6),
    ("m_cosAngleTol", 1e-4),
    ("m_paramTol", 1e-5),
];

fn valid_name(name: &str) -> bool {
    !name.is_empty() && name.len() <= 1024 && !name.contains('\0')
}

impl BezierCurve {
    /// Restore a named version-zero curve, preserving even unused handles.
    /// The closure flag controls tracking only. Never append a new knot
    /// while loading an existing control polygon.
    pub fn from_json(text: &str, closed: bool) -> Option<(String, Self)> {
        Reader::default().read_document(MAX_BYTES, text, None, |r, n, name| {
            valid_name(name).then_some(())?;
            Some((name.to_owned(), Self::read(r, n, closed)?))
        })
    }

    pub(crate) fn read(r: &mut Reader, n: &Node, closed: bool) -> Option<Self> {
        r.version(n, CURVE, 0)?;
        (n.id("m_maxNumIters")? == ITERATIONS).then_some(())?;
        for (key, value) in TOLERANCES {
            (n.number(key)? == value).then_some(())?;
        }
        let [knots, inputs, outputs] = [
            r.vectors(n, ARRAYS[0])?,
            r.vectors(n, ARRAYS[1])?,
            r.vectors(n, ARRAYS[2])?,
        ];
        (inputs.len() == knots.len() && outputs.len() == knots.len()).then_some(())?;
        let rows = knots.into_iter().zip(inputs).zip(outputs);
        Self::from_knots(rows.map(|((a, b), c)| [a, b, c]).collect(), closed)
    }

    /// Save one standalone curve with Chrono's fixed tolerance values.
    /// Limits are 1024 UTF-8 bytes for the name and 4 MiB for the archive.
    pub fn to_json(&self, name: &str) -> Option<String> {
        valid_name(name).then_some(())?;
        Writer::document_within(MAX_BYTES, name, |w| self.write(w))
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        (self.knots().len() <= MAX_BYTES / 64).then_some(())?;
        w.version(CURVE, 0);
        for (j, key) in ARRAYS.into_iter().enumerate() {
            let column: Vec<Vec3> = self.knots().iter().map(|k| k[j]).collect();
            w.vectors(key, &column)?;
        }
        w.raw("m_maxNumIters", ITERATIONS);
        TOLERANCES
            .into_iter()
            .try_for_each(|(key, value)| w.number(key, value))
    }
}

impl LineBezier {
    /// Standalone ChArchiveOutJSON line with one nested ChBezierCurve.
    /// No pointer graph resolution. The original tracking flag is omitted.
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::default().read_document(MAX_BYTES, text, Some("line"), |r, n, _| {
            let line = AnyGeometry::read(r, n, "ChLineBezier")?;
            match line {
                AnyGeometry::Bezier(line) if r.single_object() => line,
                _ => None,
            }
        })
    }

    /// Match the original field values. Chrono's own ChBezierCurve::ArchiveIn
    /// targets static constants, so use a writable-field reader on the C++ side.
    pub fn to_archive(&self) -> Option<String> {
        AnyGeometry::Bezier(Some(self.clone())).to_named_archive("line", MAX_BYTES)
    }
}
