// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The ChArchiveOutJSON fields of a list of `ChProperty` pointers, which a
//! ChTriangleMeshConnected and a ChGlyphs hold.
//!
//! `AddProperty` clones into the unregistered template class `ChPropertyT`, so C++ writes
//! no `_type` for such a property and cannot read its own file. The writer names the
//! registered class; without a `_type` the reader takes the kind from the data.
use super::{MeshProperty, PropertyKind};
use crate::geometry::archive::{Node, Reader, Writer};
use crate::math::Vec3;

/// Most properties of one list.
pub(crate) const MAX_PROPERTIES: usize = 32;

const CLASSES: [(PropertyKind, &str); 4] = [
    (PropertyKind::Scalar, "ChPropertyScalar"),
    (PropertyKind::Vector, "ChPropertyVector"),
    (PropertyKind::Quaternion, "ChPropertyQuaternion"),
    (PropertyKind::Color, "ChPropertyColor"),
];

/// Write the list. `typed` false leaves out the class names, as C++ does for clones.
pub(crate) fn write(
    w: &mut Writer,
    key: &str,
    properties: &[MeshProperty],
    typed: bool,
) -> Option<()> {
    (properties.len() <= MAX_PROPERTIES).then_some(())?;
    w.objects(key, properties, |w, p| {
        let class = CLASSES.iter().find(|c| c.0 == p.kind)?.1;
        w.identity(if typed { class } else { "" });
        w.text("name", &p.name);
        match p.kind {
            PropertyKind::Scalar => w.numbers("data", &p.data)?,
            PropertyKind::Vector => {
                w.objects("data", p.data.as_chunks::<3>().0, |w, &[x, y, z]| {
                    w.xyz(Vec3::new(x, y, z))
                })?
            }
            PropertyKind::Quaternion => {
                w.objects("data", p.data.as_chunks::<4>().0, |w, &q| w.quaternion(q))?
            }
            PropertyKind::Color => w.objects("data", p.data.as_chunks::<3>().0, |w, &c| {
                w.rgb(c.map(|x| x as f32))
            })?,
        }
        w.number("min", p.min)?;
        w.number("max", p.max)
    })
}

/// Read the list. With `typed` every property must name its class.
pub(crate) fn read(r: &mut Reader, n: &Node, key: &str, typed: bool) -> Option<Vec<MeshProperty>> {
    let properties = r.objects(n, key, |r, n| {
        r.optional_identity(n)?;
        let class = if typed || n.has("_type") {
            Some(n.text("_type")?)
        } else {
            None
        };
        let kind = match class {
            Some(class) => CLASSES.iter().find(|c| c.1 == class)?.0,
            None => match n.first_of("data", &["x", "e0", "R"]) {
                Some("x") => PropertyKind::Vector,
                Some("e0") => PropertyKind::Quaternion,
                Some("R") => PropertyKind::Color,
                _ => PropertyKind::Scalar,
            },
        };
        let data = match kind {
            PropertyKind::Scalar => n.numbers("data")?,
            PropertyKind::Vector => r
                .vectors(n, "data")?
                .iter()
                .flat_map(|v| [v.x, v.y, v.z])
                .collect(),
            PropertyKind::Quaternion => r.objects(n, "data", |r, n| r.quaternion(n))?.concat(),
            PropertyKind::Color => r
                .objects(n, "data", |r, n| r.rgb(n))?
                .concat()
                .into_iter()
                .map(f64::from)
                .collect(),
        };
        Some(MeshProperty {
            name: n.text("name")?.to_owned(),
            kind,
            data,
            min: n.number("min")?,
            max: n.number("max")?,
        })
    })?;
    (properties.len() <= MAX_PROPERTIES).then_some(properties)
}
