//! Read GenericWheeledSuspension and expand each array in file order.
use super::{
    primaxx, Component, Connection, GenericSpec, Kind, LinkShape, Pivot, PivotSpec, Primitive,
    Spindle, Spring, Target, Torsion,
};
use crate::{
    composite::MassProperties,
    math::{Frame, Quat, Vec3},
    tsda::ForceLaw,
    vehicle_json::Object,
};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Side {
    Shared,
    Left,
    Right,
}

impl Side {
    /// 0 left, 1 right, 2 unmirrored.
    fn index(self) -> usize {
        match self {
            Self::Left => 0,
            Self::Right => 1,
            Self::Shared => 2,
        }
    }

    // Reflect X and Z basis vectors across the XZ plane, then rebuild
    // Y as Z cross X. This is S R S with S = diag(1, -1, 1).
    fn rotation(self, [w, x, y, z]: [f64; 4]) -> Quat {
        if self == Self::Right {
            Quat::new(w, -x, y, -z)
        } else {
            Quat::new(w, x, y, z)
        }
    }

    fn point(self, mut p: Vec3) -> Vec3 {
        if self == Self::Right {
            p.y = -p.y;
        }
        p
    }

    fn frame(self, part: &Object) -> Option<Frame> {
        let position = self.point(part.vector("Position")?);
        let &[w, x, y, z] = part.numbers("Rotation")? else {
            return None;
        };
        let q = self.rotation([w, x, y, z]);
        (q.norm() >= f64::MIN_POSITIVE).then(|| Frame::new(position, q))
    }
}

fn expanded<'a, T>(
    root: &'a Object,
    key: &str,
    mut read: impl FnMut(&'a Object, Side) -> Option<T>,
) -> Option<Vec<T>> {
    let mut parts = Vec::new();
    if !root.contains(key) {
        return Some(parts);
    }
    let mut seen = BTreeSet::new();
    for item in root.objects(key)? {
        let name = item.string("Name")?;
        if name.is_empty() || name.contains('\0') {
            return None;
        }
        let sides: &[Side] = if item.boolean("Mirrored")? {
            &[Side::Left, Side::Right]
        } else {
            &[Side::Shared]
        };
        for &side in sides {
            if !seen.insert((name, side)) {
                return None;
            }
            parts.push(read(item, side)?);
        }
    }
    Some(parts)
}

type Names<'a> = BTreeMap<(&'a str, Side), usize>;

fn target(names: &Names, part: &Object, key: &str, side: Side) -> Option<Target> {
    let (name, explicit) = if let Some(name) = part.string(key) {
        (name, None)
    } else {
        let [name, label] = part.strings(key)? else {
            return None;
        };
        let selected = match label.as_str() {
            "Left" => Side::Left,
            "Right" => Side::Right,
            _ => return None,
        };
        (name.as_str(), Some(selected))
    };
    match name {
        "Chassis" => Some(Target::Chassis),
        "Steering" => Some(Target::Steering),
        // ChGenericWheeledSuspension takes the left beam for side 0 and the right one for every other side.
        "Subchassis" => Some(Target::Subchassis(usize::from(side != Side::Left))),
        _ => {
            // Unqualified references prefer a shared part. An explicit
            // side can connect an unmirrored tie rod to either knuckle.
            let index = if let Some(s) = explicit {
                names.get(&(name, s))
            } else {
                names
                    .get(&(name, Side::Shared))
                    .or_else(|| names.get(&(name, side)))
            };
            index.copied().map(Target::Body)
        }
    }
}

fn connections<T>(
    root: &Object,
    key: &str,
    names: &Names,
    read: fn(&Object, Side) -> Option<T>,
) -> Option<Vec<Connection<T>>> {
    expanded(root, key, |part, side| {
        let a = target(names, part, "Body1", side)?;
        let b = target(names, part, "Body2", side)?;
        if a == b {
            return None;
        }
        Some(Connection {
            key: (part.string("Name")?.to_string(), side.index()),
            ends: [a, b],
            element: read(part, side)?,
        })
    })
}

fn component(part: &Object, side: Side) -> Option<Component> {
    if !part.only_keys(&[
        "Name",
        "Mirrored",
        "Position",
        "Rotation",
        "Mass",
        "Moments of Inertia",
        "Products of Inertia",
        "Visualization",
    ]) {
        return None;
    }
    let mut frame = side.frame(part)?;
    let d = part.vector("Moments of Inertia")?;
    let p = part.vector("Products of Inertia")?;
    // SetInertiaXY uses signed XY, XZ and YZ entries in the body frame.
    // Chrono keeps that tensor unchanged on the right side.
    let mass = part.number("Mass")?;
    let shapes = if part.contains("Visualization") {
        primitives(part.object("Visualization")?, side)?
    } else {
        Vec::new()
    };
    let principal = MassProperties {
        mass,
        com: Vec3::ZERO,
        inertia: [[d.x, p.x, p.y], [p.x, d.y, p.z], [p.y, p.z, d.z]],
    }
    .principal_body()?;
    frame.rotation = frame.rotation * principal.orientation;
    let turn = principal.orientation.conjugate();
    Some(Component {
        key: (part.string("Name")?.to_string(), side.index()),
        shapes: shapes.into_iter().map(|s| turned(s, turn)).collect(),
        mass,
        frame,
        inertia: principal.inertia,
    })
}

/// The Primitives of ReadBodyGeometryJSON, reflected as TransformVehicleGeometry does for a right part. A Mesh is
/// another visualization type and is left out.
fn primitives(vis: &Object, side: Side) -> Option<Vec<Primitive>> {
    if !vis.only_keys(&["Mesh", "Primitives"]) {
        return None;
    }
    if !vis.contains("Primitives") {
        return Some(Vec::new());
    }
    let positive = |v: f64| (v.is_finite() && v > 0.).then_some(v);
    vis.objects("Primitives")?
        .iter()
        .map(|shape| {
            let center = side.point(shape.vector("Location")?);
            Some(match shape.string("Type")? {
                "SPHERE" => Primitive::Sphere {
                    center,
                    radius: positive(shape.number("Radius")?)?,
                },
                "BOX" => {
                    let &[w, x, y, z] = shape.numbers("Orientation")? else {
                        return None;
                    };
                    let q = side.rotation([w, x, y, z]);
                    let size = shape.vector("Dimensions")?;
                    let valid = q.norm().is_normal() && super::positive(&[size.x, size.y, size.z]);
                    valid.then(|| Primitive::Box {
                        frame: Frame::new(center, q),
                        size,
                    })?
                }
                "CYLINDER" => {
                    let axis = side.point(shape.vector("Axis")?);
                    axis.norm().is_normal().then_some(())?;
                    let half = 0.5 * positive(shape.number("Length")?)? * axis.normalized();
                    Primitive::Cylinder {
                        ends: [center - half, center + half],
                        radius: positive(shape.number("Radius")?)?,
                    }
                }
                _ => return None,
            })
        })
        .collect()
}

/// The same primitive in axes that `q` turns it to.
fn turned(shape: Primitive, q: Quat) -> Primitive {
    match shape {
        Primitive::Sphere { center, radius } => Primitive::Sphere {
            center: q.rotate(center),
            radius,
        },
        Primitive::Box { frame, size } => Primitive::Box {
            frame: Frame::new(q.rotate(frame.position), q * frame.rotation),
            size,
        },
        Primitive::Cylinder { ends, radius } => Primitive::Cylinder {
            ends: ends.map(|p| q.rotate(p)),
            radius,
        },
    }
}

/// ReadTSDAGeometryJSON: a spring with the defaults of the C++ reader, or a segment.
fn link_shape(part: &Object) -> Option<Option<LinkShape>> {
    if !part.contains("Visualization") {
        return Some(None);
    }
    let vis = part.object("Visualization")?;
    match vis.string("Type")? {
        "SEGMENT" => Some(Some(LinkShape::Segment)),
        "SPRING" => {
            let radius = vis.number_or("Radius", 0.05)?;
            let resolution = vis.number_or("Resolution", 65.)?;
            let turns = vis.number_or("Turns", 5.)?;
            let whole = resolution.fract() == 0. && (1. ..=1e6).contains(&resolution);
            (whole && radius > 0. && turns > 0.).then_some(Some(LinkShape::Spring {
                radius,
                resolution: resolution as usize,
                turns,
            }))
        }
        _ => None,
    }
}

fn joint(part: &Object, side: Side) -> Option<Pivot> {
    if !part.only_keys(&[
        "Name",
        "Type",
        "Mirrored",
        "Body1",
        "Body2",
        "Position",
        "Rotation",
        "Bushing Data",
    ]) {
        return None;
    }
    let kind = match part.string("Type")? {
        "Lock" => Kind::Lock,
        "Revolute" => Kind::Revolute,
        "Spherical" => Kind::Spherical,
        "Universal" => Kind::Universal,
        "Prismatic" => Kind::Prismatic,
        "Cylindrical" => Kind::Cylindrical,
        "Point Line" => Kind::PointLine,
        "Point Plane" => Kind::PointPlane,
        _ => return None,
    };
    let bushing = if part.contains("Bushing Data") {
        let data = PivotSpec::from_object(part.object("Bushing Data")?)?;
        kind.bushing([0.; 3])?;
        Some(data.valid().then_some(data)?)
    } else {
        None
    };
    Some(Pivot {
        kind,
        frame: side.frame(part)?,
        bushing,
        world_axes: false,
    })
}

fn anchors(part: &Object, side: Side) -> Option<[Vec3; 2]> {
    let p = side.point(part.vector("Point1")?);
    let q = side.point(part.vector("Point2")?);
    (p - q).norm().is_normal().then_some([p, q])
}

fn distance(part: &Object, side: Side) -> Option<[Vec3; 2]> {
    if !part.only_keys(&["Name", "Mirrored", "Body1", "Body2", "Point1", "Point2"]) {
        return None;
    }
    anchors(part, side)
}

fn spring(part: &Object, side: Side) -> Option<Spring> {
    if !part.only_keys(&[
        "Name",
        "Mirrored",
        "Body1",
        "Body2",
        "Point1",
        "Point2",
        "Free Length",
        "Spring Coefficient",
        "Spring Curve Data",
        "Damping Coefficient",
        "Damping Curve Data",
        "Degressivity Compression",
        "Degressivity Expansion",
        "Minimum Length",
        "Maximum Length",
        "Deformation",
        "Map Data",
        "Preload",
        "Visualization",
    ]) {
        return None;
    }
    // The replica UAZ uses overlapping bump and rebound stops.
    Some(Spring {
        name: part.string("Name")?.to_string(),
        side: side.index(),
        points: anchors(part, side)?,
        law: ForceLaw::from_object_allowing_overlap(part)?,
        auto_length: false,
        shape: link_shape(part)?,
    })
}

fn torsion(part: &Object, side: Side) -> Option<Torsion> {
    if !part.only_keys(&[
        "Name",
        "Mirrored",
        "Body1",
        "Body2",
        "Position",
        "Axis",
        "Spring Coefficient",
        "Damping Coefficient",
        "Free Angle",
        "Preload",
    ]) {
        return None;
    }
    // A pure torque couple has no translational lever arm.
    part.vector("Position")?;
    let axis = part.vector("Axis")?;
    if axis.norm() < f64::MIN_POSITIVE {
        return None;
    }
    let mut axis = axis.normalized();
    if side == Side::Right {
        // ChGenericWheeledSuspension::DefineRSDA multiplies componentwise
        // by (-1, 0, -1) before reflecting Y. Preserve the zero Y, even for
        // a purely lateral axis. SetFromAxisX handles that case at assembly.
        axis = Vec3::new(-axis.x, 0., -axis.z);
    }
    let (stiffness, preload) = if part.contains("Spring Coefficient") {
        let k = part.number("Spring Coefficient")?;
        // LinearSpringDamperTorque: P - k (angle - free_angle) - c rate.
        (
            k,
            part.number_or("Preload", 0.)? + k * part.number("Free Angle")?,
        )
    } else {
        if !part.contains("Damping Coefficient")
            || part.contains("Free Angle")
            || part.contains("Preload")
        {
            return None;
        }
        (0., 0.)
    };
    let damping = part.number_or("Damping Coefficient", 0.)?;
    (stiffness >= 0. && damping >= 0. && preload.is_finite()).then_some(Torsion {
        axis,
        stiffness,
        damping,
        preload,
    })
}

impl GenericSpec {
    /// Parse a GenericWheeledSuspension with kinematic joints, distance
    /// constraints, translational force laws and linear rotational elements.
    /// Also accepts HendricksonPRIMAXX with massless tie rods. Chrono leaves
    /// its transverse beam free and attaches both shock types to the housing.
    /// A joint with Bushing Data becomes a bushing. Contact geometry is unsupported.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(root: &Object) -> Option<Self> {
        match root.part()? {
            ("Suspension", "HendricksonPRIMAXX") => return primaxx::from_object(root),
            ("Suspension", "GenericWheeledSuspension") => {}
            _ => return None,
        }
        if !root.only_keys(&[
            "Name",
            "Type",
            "Template",
            "Output",
            "Vehicle-Frame Inertia",
            "Independent",
            "Steerable",
            "Camber Angle (deg)",
            "Toe Angle (deg)",
            "Spindle",
            "Antiroll Body",
            "Bodies",
            "Joints",
            "Distance Constraints",
            "TSDAs",
            "RSDAs",
            "Axle",
        ]) || (root.contains("Vehicle-Frame Inertia")
            && root.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let mut names = Names::new();
        let bodies = expanded(root, "Bodies", |part, side| {
            let name = part.string("Name")?;
            if matches!(name, "Chassis" | "Subchassis" | "Steering") {
                return None;
            }
            names.insert((name, side), names.len());
            component(part, side)
        })?;
        let spindle = root.object("Spindle")?;
        let axle = root.object("Axle")?;
        if !spindle.only_keys(&[
            "Mass",
            "COM",
            "Inertia",
            "Radius",
            "Width",
            "Attachment Body",
        ]) || !axle.only_keys(&["Inertia"])
        {
            return None;
        }
        let attachments = [
            target(&names, spindle, "Attachment Body", Side::Left)?,
            target(&names, spindle, "Attachment Body", Side::Right)?,
        ];
        if attachments
            .iter()
            .any(|t| matches!(t, Target::Steering | Target::Subchassis(_)))
        {
            return None;
        }
        let independent = root.boolean("Independent")?;
        // UAZ declares Independent but supplies an empty antiroll name.
        let antiroll = if root.string("Antiroll Body") == Some("") || !independent {
            None
        } else {
            let body = |side| match target(&names, root, "Antiroll Body", side)? {
                Target::Body(id) => Some(id),
                _ => None,
            };
            let left = body(Side::Left)?;
            let right = body(Side::Right)?;
            if left == right {
                return None;
            }
            Some([left, right])
        };
        let spec = Self {
            template: super::super::Template::GenericWheeledSuspension,
            spindle: Spindle::from_object(spindle)?,
            axle_inertia: axle.number("Inertia")?,
            steerable: root.boolean("Steerable")?,
            independent,
            toe: root.number_or("Toe Angle (deg)", 0.)?.to_radians(),
            camber: root.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            attachments,
            antiroll,
            bodies,
            joints: connections(root, "Joints", &names, joint)?,
            distances: connections(root, "Distance Constraints", &names, distance)?,
            springs: connections(root, "TSDAs", &names, spring)?,
            torsions: connections(root, "RSDAs", &names, torsion)?,
            parts: Vec::new(),
            primaxx: None,
            tierod_body: None,
            tierod_bushing: None,
        };
        spec.valid().then_some(spec)
    }
}
