//! Rigid, initially assembled ADAMS/View decks from the Chrono joint examples.
//!
//! Supports SI units, identity part reference frames, diagonal principal
//! moments, QP/REULER markers and five ideal joint types. CYLINDER,
//! ELLIPSOID and BOX GRAPHICS records become [Graphic] shapes; other GRAPHICS,
//! OUTPUT and REQUEST records are ignored. Other physics records fail closed.
use crate::joints::{Joint, Solver};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{Body, System};
use std::collections::BTreeMap;

pub mod report;

#[derive(Clone, Debug)]
pub struct Part {
    pub id: String,
    pub fixed: bool,
    pub mass: f64,
    pub inertia: Vec3,
    /// Center of mass in the initially world-aligned part reference frame.
    pub com: Frame,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    Revolute,
    Prismatic,
    Cylindrical,
    Spherical,
    Universal,
}

#[derive(Clone, Debug)]
pub struct Attachment {
    pub id: String,
    pub kind: Kind,
    /// Indices in the parts array, in I/J marker order.
    pub parts: [usize; 2],
    /// Initial world-space marker frames.
    pub frames: [Frame; 2],
}

impl Attachment {
    /// HOOKE uses the first X and second Y axes. Other joints use marker Z.
    pub fn axes(&self) -> [Vec3; 2] {
        let [a, b] = self.frames;
        if self.kind == Kind::Universal {
            [a.rotation.rotate(Vec3::X), b.rotation.rotate(Vec3::Y)]
        } else {
            self.frames.map(|f| f.rotation.rotate(Vec3::Z))
        }
    }

    fn constraint(&self, bodies: &[Body]) -> Option<Joint> {
        let [a, b] = self.parts;
        let point = self.frames[0].position;
        let [x, y] = self.axes();
        match self.kind {
            Kind::Revolute => Joint::lock_revolute(a, b, self.frames[0], bodies),
            Kind::Spherical => Joint::spherical(a, b, point, bodies),
            Kind::Universal => Joint::universal(a, b, point, x, y, bodies),
            Kind::Prismatic => Joint::prismatic(a, b, point, x, bodies),
            Kind::Cylindrical => Joint::cylindrical(a, b, point, x, bodies),
        }
    }
}

/// The geometry of a GRAPHICS record that ChParserAdams draws, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// `CYLINDER`: `RADIUS` and `LENGTH`.
    Cylinder { radius: f64, length: f64 },
    /// `ELLIPSOID`: `XSCALE`, `YSCALE` and `ZSCALE` (or `XS`, `YS`, `ZS`), as
    /// the radii of ChVisualShapeEllipsoid.
    Ellipsoid { scale: Vec3 },
    /// `BOX`: the edge lengths `X`, `Y` and `Z`.
    Box { size: Vec3 },
}

/// A drawn GRAPHICS record: the part of its marker, the marker frame in
/// the part reference frame (`CM` of a cylinder or ellipsoid, `CORNER` of a
/// box) and the geometry. A value that the record omits is 0, as in the
/// default ChCylinder, ChEllipsoid and ChBox.
#[derive(Clone, Debug, PartialEq)]
pub struct Graphic {
    pub id: String,
    /// The identifier of the marker, as the deck spells it.
    pub marker_id: String,
    pub part: usize,
    pub marker: Frame,
    pub shape: Shape,
    /// The BOX names its corner with the ADAMS abbreviation `COR`, which
    /// ChParserAdams does not know (ChParserAdams.cpp:607): the compiled
    /// parser reports the field as an unexpected token and draws no box.
    pub abbreviated: bool,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub gravity: Vec3,
    pub parts: Vec<Part>,
    pub joints: Vec<Attachment>,
    /// The CYLINDER, ELLIPSOID and BOX records in document order.
    pub graphics: Vec<Graphic>,
}

/// A GRAPHICS record: `Ok`-like `Some(Some(..))` for a drawn shape,
/// `Some(None)` for a record of another kind (ChParserAdams draws CYLINDER,
/// ELLIPSOID and BOX only) and `None` for a malformed drawn record.
fn graphic<'a>(
    key: &'a str,
    tokens: &[&'a str],
) -> Option<Option<(&'a str, &'a str, Shape, bool)>> {
    let Some((&kind, fields)) = tokens.split_first() else {
        return Some(None);
    };
    let marker_key = match kind {
        "CYLINDER" | "ELLIPSOID" => "CM",
        "BOX" => "CORNER",
        _ => return Some(None),
    };
    if fields.len() > 8 {
        return None;
    }
    let mut marker = None;
    let mut abbreviated = false;
    let mut values = BTreeMap::new();
    for field in fields {
        let (name, value) = field.split_once('=')?;
        let (name, value) = (name.trim(), value.trim());
        if name == marker_key || (kind == "BOX" && name == "COR") {
            abbreviated = name == "COR";
            if marker.replace(id(value)?).is_some() {
                return None;
            }
            continue;
        }
        let name = match (kind, name) {
            ("CYLINDER", "RADIUS" | "LENGTH") | ("BOX", "X" | "Y" | "Z") => name,
            ("ELLIPSOID", "XSCALE" | "XS") => "X",
            ("ELLIPSOID", "YSCALE" | "YS") => "Y",
            ("ELLIPSOID", "ZSCALE" | "ZS") => "Z",
            _ => return None,
        };
        let v = number(value, false)?;
        if v < 0. || values.insert(name, v).is_some() {
            return None;
        }
    }
    let get = |k: &str| values.get(k).copied().unwrap_or(0.);
    let xyz = Vec3::new(get("X"), get("Y"), get("Z"));
    let shape = match kind {
        "CYLINDER" => Shape::Cylinder {
            radius: get("RADIUS"),
            length: get("LENGTH"),
        },
        "ELLIPSOID" => Shape::Ellipsoid { scale: xyz },
        _ => Shape::Box { size: xyz },
    };
    Some(Some((id(key)?, marker?, shape, abbreviated)))
}

fn id(value: &str) -> Option<&str> {
    ((1..=24).contains(&value.len()) && value.bytes().all(|b| b.is_ascii_digit())).then_some(value)
}

fn number(value: &str, angle: bool) -> Option<f64> {
    let degrees = angle && value.ends_with('D');
    let raw = if degrees {
        value.strip_suffix('D')?
    } else {
        value
    };
    if !raw
        .strip_prefix('-')
        .unwrap_or(raw)
        .bytes()
        .all(|b| b.is_ascii_digit() || b == b'.')
    {
        return None;
    }
    let n = raw.parse::<f64>().ok()?;
    let n = if degrees { n.to_radians() } else { n };
    // Reject underflow as well as overflow. A subnormal positive mass or
    // moment can produce an infinite reciprocal in the very first step.
    (n.is_normal() || (n == 0. && !raw.bytes().any(|b| matches!(b, b'1'..=b'9')))).then_some(n)
}

#[derive(Default)]
struct Fields<'a> {
    flag: Option<&'a str>,
    scalars: BTreeMap<&'a str, &'a str>,
    triples: BTreeMap<&'a str, Vec3>,
}

impl<'a> Fields<'a> {
    fn parse(mut tokens: impl Iterator<Item = &'a str>) -> Option<Self> {
        let mut fields = Self::default();
        while let Some(token) = tokens.next() {
            if let Some((key, value)) = token.split_once('=') {
                let key = key.trim();
                let value = value.trim();
                if matches!(key, "QP" | "IP" | "REULER") {
                    let angle = key == "REULER";
                    let v = Vec3::new(
                        number(value, angle)?,
                        number(tokens.next()?, angle)?,
                        number(tokens.next()?, angle)?,
                    );
                    if fields.triples.insert(key, v).is_some() {
                        return None;
                    }
                } else if fields.scalars.len() >= 4 || fields.scalars.insert(key, value).is_some() {
                    return None;
                }
            } else if fields.flag.replace(token).is_some() {
                return None;
            }
        }
        Some(fields)
    }

    fn marker(&mut self) -> Frame {
        let p = self.triples.remove("QP").unwrap_or(Vec3::ZERO);
        let e = self.triples.remove("REULER").unwrap_or(Vec3::ZERO);
        // Preserve quaternion sign through the intrinsic 3-1-3 sequence.
        let q = Quat::from_axis_angle(Vec3::Z, e.x)
            * Quat::from_axis_angle(Vec3::X, e.y)
            * Quat::from_axis_angle(Vec3::Z, e.z);
        Frame::new(p, q)
    }
}

impl Model {
    /// Parse a complete ASCII deck (up to 4 MiB, 4096 parts and 4096 joints).
    /// Preserve string identifiers including leading zeroes in lexical order.
    pub fn parse(text: &str) -> Option<Self> {
        if text.len() > 4 * 1024 * 1024 || !text.is_ascii() || text.contains('\0') {
            return None;
        }
        let mut rows = Vec::<String>::new();
        for raw in text.lines() {
            let line = raw.split('!').next()?.trim();
            if line.starts_with(',') {
                rows.last_mut()?.push_str(line);
            } else if !line.is_empty() {
                if rows.len() >= 65536 {
                    return None;
                }
                rows.push(line.to_owned());
            }
        }
        let [header, records @ .., end] = rows.as_slice() else {
            return None;
        };
        let name = header.strip_prefix("ADAMS/View model name:")?.trim();
        if name.is_empty() || end != "END" {
            return None;
        }
        let mut units = false;
        let mut gravity = None;
        let mut parts = BTreeMap::new();
        let mut markers = BTreeMap::new();
        let mut joints = BTreeMap::new();
        let mut graphics = Vec::new();
        for record in records {
            let mut tokens = record.split(',').map(str::trim);
            let (kind, key) = tokens.next()?.split_once('/')?;
            if kind == "GRAPHICS" {
                let rest: Vec<&str> = tokens.collect();
                if let Some(g) = graphic(key, &rest)? {
                    graphics.push(g);
                }
                continue;
            }
            if matches!(kind, "OUTPUT" | "REQUEST") {
                continue;
            }
            let mut fields = Fields::parse(tokens)?;
            match kind {
                "UNITS" if key.is_empty() && !units => {
                    for (k, v) in [
                        ("FORCE", "NEWTON"),
                        ("MASS", "KILOGRAM"),
                        ("LENGTH", "METER"),
                        ("TIME", "SECOND"),
                    ] {
                        if fields.scalars.remove(k)? != v {
                            return None;
                        }
                    }
                    units = true;
                }
                "ACCGRAV" if key.is_empty() && gravity.is_none() && !fields.scalars.is_empty() => {
                    let mut component = |k| number(fields.scalars.remove(k).unwrap_or("0"), false);
                    gravity = Some(Vec3::new(
                        component("IGRAV")?,
                        component("JGRAV")?,
                        component("KGRAV")?,
                    ));
                }
                "PART" if parts.len() < 4096 => {
                    let part = match fields.flag.take() {
                        Some("GROUND") => (None, 0., Vec3::ZERO),
                        None => {
                            let mass = number(fields.scalars.remove("MASS")?, false)?;
                            let inertia = fields.triples.remove("IP")?;
                            if mass <= 0. || inertia.x <= 0. || inertia.y <= 0. || inertia.z <= 0. {
                                return None;
                            }
                            (Some(id(fields.scalars.remove("CM")?)?), mass, inertia)
                        }
                        _ => return None,
                    };
                    if parts.insert(id(key)?, part).is_some() {
                        return None;
                    }
                }
                "MARKER" => {
                    let parent = id(fields.scalars.remove("PART")?)?;
                    if markers
                        .insert(id(key)?, (parent, fields.marker()))
                        .is_some()
                    {
                        return None;
                    }
                }
                "JOINT" if joints.len() < 4096 => {
                    let category = match fields.flag.take()? {
                        "REVOLUTE" => Kind::Revolute,
                        "TRANSLATIONAL" => Kind::Prismatic,
                        "CYLINDRICAL" => Kind::Cylindrical,
                        "SPHERICAL" => Kind::Spherical,
                        "HOOKE" => Kind::Universal,
                        _ => return None,
                    };
                    let a = id(fields.scalars.remove("I")?)?;
                    let b = id(fields.scalars.remove("J")?)?;
                    if joints.insert(id(key)?, (category, a, b)).is_some() {
                        return None;
                    }
                }
                _ => return None,
            }
            if fields.flag.is_some() || !fields.scalars.is_empty() || !fields.triples.is_empty() {
                return None;
            }
        }
        if !units || parts.is_empty() || markers.values().any(|(p, _)| !parts.contains_key(p)) {
            return None;
        }
        let mut model = Self {
            name: name.to_owned(),
            gravity: gravity?,
            parts: Vec::new(),
            joints: Vec::new(),
            graphics: Vec::new(),
        };
        let mut indices = BTreeMap::new();
        for (key, (cm, mass, inertia)) in parts {
            let com = if let Some(marker) = cm {
                let &(p, frame) = markers.get(marker)?;
                if p != key {
                    return None;
                }
                frame
            } else {
                Frame::IDENTITY
            };
            indices.insert(key, model.parts.len());
            model.parts.push(Part {
                id: key.to_owned(),
                fixed: cm.is_none(),
                mass,
                inertia,
                com,
            });
        }
        for (key, (kind, i, j)) in joints {
            let &(first, a) = markers.get(i)?;
            let &(second, b) = markers.get(j)?;
            let parts = [*indices.get(first)?, *indices.get(second)?];
            if first == second
                || (model.parts[parts[0]].fixed && model.parts[parts[1]].fixed)
                || (a.position - b.position).norm() > 1e-10
                || (a.rotation.rotate(Vec3::Z) - b.rotation.rotate(Vec3::Z)).norm() > 1e-10
                || (a.rotation.rotate(Vec3::X) - b.rotation.rotate(Vec3::X)).norm() > 1e-10
            {
                return None;
            }
            // The absolute-frame initializers in ChParserAdams use marker I
            // for both frames, including its quaternion sign.
            let frames = if matches!(kind, Kind::Revolute | Kind::Spherical) {
                if model.parts[parts[0]].com != Frame::IDENTITY {
                    return None;
                }
                [a, a]
            } else {
                [a, b]
            };
            model.joints.push(Attachment {
                id: key.to_owned(),
                kind,
                parts,
                frames,
            });
        }
        // A GRAPHICS marker that is not in the deck would crash the C++
        // (SearchMarker returns null, ChParserAdams.cpp:538): refused.
        for (id, marker, shape, abbreviated) in graphics {
            let &(part, frame) = markers.get(marker)?;
            model.graphics.push(Graphic {
                id: id.to_owned(),
                marker_id: marker.to_owned(),
                part: *indices.get(part)?,
                marker: frame,
                shape,
                abbreviated,
            });
        }
        Some(model)
    }

    /// Assemble an independent rigid system with no visual or collision shapes.
    pub fn system(&self) -> Option<System> {
        let mut system = System::new(self.gravity);
        system.joint_solver = Solver::ChronoPsor;
        for part in &self.parts {
            // Fixed ground has zero declared mass and inertia in Adams. The
            // solver requires positive placeholders, with zero inverse mass.
            let mut body = Body::new(if part.fixed { 1. } else { part.mass }, Vec3::ZERO).ok()?;
            body.fixed = part.fixed;
            if !part.fixed {
                body.inertia = part.inertia;
            }
            body.set_com_to_reference(part.com).ok()?;
            system.add_body(body);
        }
        for attachment in &self.joints {
            system.joints.push(attachment.constraint(system.bodies())?);
        }
        Some(system)
    }
}
