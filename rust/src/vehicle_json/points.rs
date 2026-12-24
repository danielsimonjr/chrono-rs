//! A standalone ChArchiveOutJSON array of untracked ChVector3d values.
//! The first entry declares the vector version once per archive.
use super::{Object, Vec3};
use std::fmt::Write;

const VECTOR: &str = "_version_N6chrono9ChVector3IdEE";

pub(crate) fn read(records: &[Object]) -> Option<Vec<Vec3>> {
    let mut points = Vec::with_capacity(records.len());
    for (i, p) in records.iter().enumerate() {
        let valid = if i == 0 {
            p.id(VECTOR)? == 0 && p.only_keys(&[VECTOR, "x", "y", "z"])
        } else {
            p.only_keys(&["x", "y", "z"])
        };
        if !valid {
            return None;
        }
        let v = Vec3::new(p.number("x")?, p.number("y")?, p.number("z")?);
        if !v.is_finite() {
            return None;
        }
        points.push(v);
    }
    Some(points)
}

/// The caller supplies a validated net of finite control points.
pub(crate) fn write(out: &mut String, points: &[Vec3]) {
    out.push('[');
    for (i, p) in points.iter().enumerate() {
        if i == 0 {
            write!(out, r#"{{"{VECTOR}":0,"#).unwrap();
        } else {
            out.push_str(",{");
        }
        write!(out, r#""x":{:?},"y":{:?},"z":{:?}}}"#, p.x, p.y, p.z).unwrap();
    }
    out.push(']');
}
