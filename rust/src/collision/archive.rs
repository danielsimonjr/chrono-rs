//! ChArchiveOutJSON documents of the collision shapes and models, in the C++
//! field order with GCC class names.
//!
//! C++ loses data in three places, and by default the writers here keep it:
//! - `ChCollisionShapeSegment::ArchiveOut` writes the radius only, and
//!   `ChCollisionShapeConnectedTriangle::ArchiveOut` nothing of its own. The
//!   default adds the missing fields under their C++ member names; the C++
//!   reader ignores them.
//! - ChArchive has no overload for `short int`, so `ChCollisionModel` writes
//!   its family group and mask as `{}`. The default writes the integers, which
//!   the C++ reader rejects.
//!
//! With `compiled_quirks` the writers give the C++ fields. The readers take
//! both forms.
use super::{
    model::{CollisionModel, CollisionShapeInstance},
    shape::{
        BarrelShape, CollisionShape, CollisionShapeType, ConnectedTriangle, SegmentShape,
        ShapeGeometry,
    },
};
use crate::{
    geometry::{
        archive::{Node, Reader, Writer},
        AnyGeometry,
    },
    physics::contact_material::{
        ContactMaterial, ContactMaterialNsc, ContactMaterialSmc, SurfaceFriction,
    },
};

const SHAPE: &str = "ChCollisionShape";
const MATERIAL: &str = "ChContactMaterial";
const NSC: &str = "ChContactMaterialNSC";
const SMC: &str = "ChContactMaterialSMC";
const MODEL: &str = "N6chrono16ChCollisionModelE";
const INSTANCE: &str = "N6chrono24ChCollisionShapeInstanceE";
const MESH: &str = "ChTriangleMeshConnected";
const PATH: &str = "ChLinePath";

const OWNERS: [&str; 2] = ["ownsP1", "ownsP2"];
const TRIANGLE_FLAGS: [&str; 6] = ["ownsV1", "ownsV2", "ownsV3", "ownsE1", "ownsE2", "ownsE3"];

// Written materials in ID order. Equal materials share one object, as the
// shapes of a C++ model usually share the pointer.
type Materials = Vec<(u32, ContactMaterial)>;

fn class_name(kind: CollisionShapeType) -> &'static str {
    match kind {
        CollisionShapeType::Sphere => "ChCollisionShapeSphere",
        CollisionShapeType::Ellipsoid => "ChCollisionShapeEllipsoid",
        CollisionShapeType::Box => "ChCollisionShapeBox",
        CollisionShapeType::RoundedBox => "ChCollisionShapeRoundedBox",
        CollisionShapeType::Cylinder => "ChCollisionShapeCylinder",
        CollisionShapeType::RoundedCylinder => "ChCollisionShapeRoundedCylinder",
        CollisionShapeType::Capsule => "ChCollisionShapeCapsule",
        CollisionShapeType::ConvexHull => "ChCollisionShapeConvexHull",
        CollisionShapeType::TriangleMesh => "ChCollisionShapeTriangleMesh",
        CollisionShapeType::Barrel => "ChCollisionShapeBarrel",
        CollisionShapeType::Point => "ChCollisionShapePoint",
        CollisionShapeType::Segment => "ChCollisionShapeSegment",
        CollisionShapeType::Triangle => "ChCollisionShapeTriangle",
        CollisionShapeType::ConnectedTriangle => "ChCollisionShapeConnectedTriangle",
        CollisionShapeType::Cone => "ChCollisionShapeCone",
        CollisionShapeType::Path2D => "ChCollisionShapePath2D",
        CollisionShapeType::Segment2D => "ChCollisionShapeSegment2D",
        CollisionShapeType::Arc2D => "ChCollisionShapeArc2D",
        CollisionShapeType::Tetrahedron | CollisionShapeType::Unknown => SHAPE,
    }
}

// The C++ enum mapper lacks SEGMENT and CONNECTEDTRIANGLE, whose archives
// hold the integer code as text.
fn type_text(kind: CollisionShapeType) -> &'static str {
    match kind {
        CollisionShapeType::Segment => "11",
        CollisionShapeType::ConnectedTriangle => "13",
        _ => kind.as_str(),
    }
}

fn write_material(
    w: &mut Writer,
    seen: &mut Materials,
    material: Option<&ContactMaterial>,
) -> Option<()> {
    let key = "m_material";
    let Some(material) = material else {
        w.null(key);
        return Some(());
    };
    let class = match material {
        ContactMaterial::Nsc(_) => NSC,
        ContactMaterial::Smc(_) => SMC,
    };
    if let Some(&(id, _)) = seen.iter().find(|(_, m)| m == material) {
        return w.object(key, |w| {
            w.text("_type", class);
            w.raw("_reference_ID", id);
            Some(())
        });
    }
    w.object(key, |w| {
        seen.push((w.identity(class), *material));
        w.version(class, 0);
        w.version(MATERIAL, 0);
        let friction = match material {
            ContactMaterial::Nsc(m) => &m.friction,
            ContactMaterial::Smc(m) => &m.friction,
        };
        w.raw("static_friction", friction.static_friction);
        w.raw("sliding_friction", friction.sliding_friction);
        w.raw("rolling_friction", friction.rolling_friction);
        w.raw("spinning_friction", friction.spinning_friction);
        w.raw("restitution", friction.restitution);
        match material {
            ContactMaterial::Nsc(m) => {
                w.raw("cohesion", m.cohesion);
                w.raw("dampingf", m.dampingf);
                w.raw("compliance", m.compliance);
                w.raw("complianceT", m.compliance_t);
                w.raw("complianceRoll", m.compliance_rolling);
                w.raw("complianceSpin", m.compliance_spinning);
                m.valid().then_some(())
            }
            ContactMaterial::Smc(m) => {
                w.raw("young_modulus", m.young_modulus);
                w.raw("poisson_ratio", m.poisson_ratio);
                w.raw("constant_adhesion", m.constant_adhesion);
                w.raw("adhesionMultDMT", m.adhesion_mult_dmt);
                w.raw("adhesionSPerko", m.adhesion_s_perko);
                w.raw("kn", m.kn);
                w.raw("kt", m.kt);
                w.raw("gn", m.gn);
                w.raw("gt", m.gt);
                m.valid().then_some(())
            }
        }
    })
}

fn read_material(r: &mut Reader, n: &Node) -> Option<Option<ContactMaterial>> {
    let key = "m_material";
    if Reader::is_null(n, key)? {
        r.null(n, key)?;
        return Some(None);
    }
    r.object(n, key, |r, n| {
        let smc = match n.text("_type")? {
            NSC => false,
            SMC => true,
            _ => return None,
        };
        if n.has("_reference_ID") {
            let material = *r.materials.get(&n.id("_reference_ID")?)?;
            return (matches!(material, ContactMaterial::Smc(_)) == smc).then_some(material);
        }
        let id = r.identity(n)?;
        r.version(n, if smc { SMC } else { NSC }, 0)?;
        r.version(n, MATERIAL, 0)?;
        let f = |key: &str| Some(n.number(key)? as f32);
        let friction = SurfaceFriction {
            static_friction: f("static_friction")?,
            sliding_friction: f("sliding_friction")?,
            rolling_friction: f("rolling_friction")?,
            spinning_friction: f("spinning_friction")?,
            restitution: f("restitution")?,
        };
        let material = if smc {
            let m = ContactMaterialSmc {
                friction,
                young_modulus: f("young_modulus")?,
                poisson_ratio: f("poisson_ratio")?,
                constant_adhesion: f("constant_adhesion")?,
                adhesion_mult_dmt: f("adhesionMultDMT")?,
                adhesion_s_perko: f("adhesionSPerko")?,
                kn: f("kn")?,
                kt: f("kt")?,
                gn: f("gn")?,
                gt: f("gt")?,
            };
            m.valid().then_some(ContactMaterial::Smc(m))?
        } else {
            let m = ContactMaterialNsc {
                friction,
                cohesion: f("cohesion")?,
                dampingf: f("dampingf")?,
                compliance: f("compliance")?,
                compliance_t: f("complianceT")?,
                compliance_rolling: f("complianceRoll")?,
                compliance_spinning: f("complianceSpin")?,
            };
            m.valid().then_some(ContactMaterial::Nsc(m))?
        };
        r.materials.insert(id, material);
        Some(material)
    })
    .map(Some)
}

impl ShapeGeometry {
    /// The geometry class kept by value, with its C++ member name.
    pub(super) fn member(&self) -> Option<(&'static str, AnyGeometry)> {
        use ShapeGeometry as G;
        Some(match self {
            G::Sphere(g) => ("gsphere", AnyGeometry::Sphere(*g)),
            G::Ellipsoid(g) => ("gellipsoid", AnyGeometry::Ellipsoid(*g)),
            G::Box(g) => ("gbox", AnyGeometry::Box(*g)),
            G::RoundedBox(g) => ("gbox", AnyGeometry::RoundedBox(*g)),
            G::Cylinder(g) => ("gcylinder", AnyGeometry::Cylinder(*g)),
            G::RoundedCylinder(g) => ("gcylinder", AnyGeometry::RoundedCylinder(*g)),
            G::Capsule(g) => ("gcapsule", AnyGeometry::Capsule(*g)),
            G::Cone(g) => ("gcone", AnyGeometry::Cone(*g)),
            G::Triangle(t) => ("gtriangle", AnyGeometry::Triangle(*t)),
            G::Segment2D { segment, .. } => ("m_segment", AnyGeometry::Piece(*segment, false)),
            G::Arc2D { arc, .. } => ("m_arc", AnyGeometry::Piece(*arc, false)),
            _ => return None,
        })
    }
}

fn write_pointer(w: &mut Writer, key: &str, geometry: Option<AnyGeometry>) -> Option<()> {
    match geometry {
        Some(g) => w.object(key, |w| {
            w.identity(g.class_name());
            g.write(w)
        }),
        None => {
            w.null(key);
            Some(())
        }
    }
}

fn read_pointer(r: &mut Reader, n: &Node, key: &str, class: &str) -> Option<Option<AnyGeometry>> {
    if Reader::is_null(n, key)? {
        r.null(n, key)?;
        return Some(None);
    }
    r.object(n, key, |r, n| {
        n.expect("_type", class)?;
        // A pointer read before is written again as a reference.
        if n.has("_reference_ID") {
            return r.geometries.get(&n.id("_reference_ID")?).cloned();
        }
        let id = r.identity(n)?;
        let geometry = AnyGeometry::read(r, n, class)?;
        r.geometries.insert(id, geometry.clone());
        Some(geometry)
    })
    .map(Some)
}

fn write_shape(
    w: &mut Writer,
    seen: &mut Materials,
    shape: &CollisionShape,
    quirks: bool,
) -> Option<()> {
    use ShapeGeometry as G;
    let kind = shape.kind();
    w.version(class_name(kind), 0);
    w.version(SHAPE, 0);
    write_material(w, seen, shape.material())?;
    w.raw("is_mutable", shape.is_mutable());
    w.text("ChCollisionShape__Type", type_text(kind));
    if let Some((key, geometry)) = shape.geometry().member() {
        w.object(key, |w| geometry.write(w))?;
    }
    match shape.geometry() {
        G::ConvexHull(points) => w.vectors("points", points),
        G::TriangleMesh {
            mesh,
            is_static,
            is_convex,
            radius,
        } => {
            write_pointer(
                w,
                "trimesh",
                mesh.clone().map(|m| AnyGeometry::Mesh(Some(m))),
            )?;
            w.raw("is_static", is_static);
            w.raw("is_convex", is_convex);
            w.number("radius", *radius)
        }
        G::Barrel(b) => {
            w.number("Y_low", b.y_low)?;
            w.number("Y_high", b.y_high)?;
            w.number("axis_vert", b.axis_vert)?;
            w.number("axis_hor", b.axis_hor)?;
            w.number("R_offset", b.r_offset)
        }
        G::Point { point, radius } => {
            w.vector("point", *point)?;
            w.number("radius", *radius)
        }
        G::Segment(s) => {
            w.number("radius", s.radius)?;
            if !quirks {
                w.vector("P1", s.points[0])?;
                w.vector("P2", s.points[1])?;
                for (key, own) in OWNERS.into_iter().zip(s.owns) {
                    w.raw(key, own);
                }
            }
            Some(())
        }
        G::ConnectedTriangle(t) if !quirks => {
            for (key, v) in ["V1", "V2", "V3"].into_iter().zip(t.vertices) {
                w.vector(key, v)?;
            }
            for (key, v) in ["eP1", "eP2", "eP3"].into_iter().zip(t.neighbors) {
                match v {
                    Some(v) => w.vector(key, v)?,
                    None => w.null(key),
                }
            }
            let flags = t.owns_vertex.into_iter().chain(t.owns_edge);
            for (key, own) in TRIANGLE_FLAGS.into_iter().zip(flags) {
                w.raw(key, own);
            }
            w.number("sradius", t.sphere_radius)
        }
        G::Path2D { path, sweep_radius } => {
            let path = path.clone().map(|p| AnyGeometry::Path(Some(p), false));
            write_pointer(w, "m_path", path)?;
            w.number("m_sweep_radius", *sweep_radius)
        }
        G::Segment2D { sweep_radius, .. } | G::Arc2D { sweep_radius, .. } => {
            w.number("m_sweep_radius", *sweep_radius)
        }
        _ => Some(()),
    }
}

fn read_geometry(r: &mut Reader, n: &Node, kind: CollisionShapeType) -> Option<ShapeGeometry> {
    use AnyGeometry as A;
    use ShapeGeometry as G;
    let empty = CollisionShape::empty(kind);
    if let Some((key, model)) = empty.geometry().member() {
        let value = r.object(n, key, |r, n| A::read(r, n, model.class_name()))?;
        return Some(match (value, kind) {
            (A::Sphere(g), _) => G::Sphere(g),
            (A::Ellipsoid(g), _) => G::Ellipsoid(g),
            (A::Box(g), _) => G::Box(g),
            (A::RoundedBox(g), _) => G::RoundedBox(g),
            (A::Cylinder(g), _) => G::Cylinder(g),
            (A::RoundedCylinder(g), _) => G::RoundedCylinder(g),
            (A::Capsule(g), _) => G::Capsule(g),
            (A::Cone(g), _) => G::Cone(g),
            (A::Triangle(t), _) => G::Triangle(t),
            (A::Piece(segment, false), CollisionShapeType::Segment2D) => G::Segment2D {
                segment,
                sweep_radius: n.number("m_sweep_radius")?,
            },
            (A::Piece(arc, false), CollisionShapeType::Arc2D) => G::Arc2D {
                arc,
                sweep_radius: n.number("m_sweep_radius")?,
            },
            _ => return None,
        });
    }
    Some(match kind {
        CollisionShapeType::ConvexHull => G::ConvexHull(r.vectors(n, "points")?),
        CollisionShapeType::TriangleMesh => G::TriangleMesh {
            mesh: match read_pointer(r, n, "trimesh", MESH)? {
                Some(A::Mesh(mesh)) => mesh,
                None => None,
                _ => return None,
            },
            is_static: n.boolean("is_static")?,
            is_convex: n.boolean("is_convex")?,
            radius: n.number("radius")?,
        },
        CollisionShapeType::Barrel => G::Barrel(BarrelShape {
            y_low: n.number("Y_low")?,
            y_high: n.number("Y_high")?,
            axis_vert: n.number("axis_vert")?,
            axis_hor: n.number("axis_hor")?,
            r_offset: n.number("R_offset")?,
        }),
        CollisionShapeType::Point => G::Point {
            point: r.vector(n, "point")?,
            radius: n.number("radius")?,
        },
        CollisionShapeType::Segment => {
            let radius = n.number("radius")?;
            let mut s = SegmentShape {
                radius,
                ..SegmentShape::default()
            };
            if n.has("P1") {
                s.points = [r.vector(n, "P1")?, r.vector(n, "P2")?];
                for (key, own) in OWNERS.into_iter().zip(&mut s.owns) {
                    *own = n.boolean(key)?;
                }
            }
            G::Segment(s)
        }
        CollisionShapeType::ConnectedTriangle => {
            let mut t = ConnectedTriangle::default();
            if n.has("V1") {
                for (key, v) in ["V1", "V2", "V3"].into_iter().zip(&mut t.vertices) {
                    *v = r.vector(n, key)?;
                }
                for (key, v) in ["eP1", "eP2", "eP3"].into_iter().zip(&mut t.neighbors) {
                    *v = if Reader::is_null(n, key)? {
                        r.null(n, key)?;
                        None
                    } else {
                        Some(r.vector(n, key)?)
                    };
                }
                let flags = t.owns_vertex.iter_mut().chain(&mut t.owns_edge);
                for (key, own) in TRIANGLE_FLAGS.into_iter().zip(flags) {
                    *own = n.boolean(key)?;
                }
                t.sphere_radius = n.number("sradius")?;
            }
            G::ConnectedTriangle(t)
        }
        CollisionShapeType::Path2D => G::Path2D {
            path: match read_pointer(r, n, "m_path", PATH)? {
                Some(A::Path(path, closed)) if path.is_some() || !closed => path,
                None => None,
                _ => return None,
            },
            sweep_radius: n.number("m_sweep_radius")?,
        },
        CollisionShapeType::Tetrahedron | CollisionShapeType::Unknown => G::Base(kind),
        _ => return None,
    })
}

fn read_shape(r: &mut Reader, n: &Node) -> Option<CollisionShape> {
    let text = n.text("ChCollisionShape__Type")?;
    let kind = CollisionShapeType::ALL
        .into_iter()
        .find(|&k| type_text(k) == text)?;
    if class_name(kind) != SHAPE {
        r.version(n, class_name(kind), 0)?;
    }
    r.version(n, SHAPE, 0)?;
    let material = read_material(r, n)?;
    let mutable = n.boolean("is_mutable")?;
    let geometry = read_geometry(r, n, kind)?;
    let mut shape = CollisionShape::new(geometry, material)?;
    shape.set_mutable(mutable);
    Some(shape)
}

impl CollisionShape {
    /// `ArchiveOut` of the shape class as the ChArchiveOutJSON document
    /// `{"shape": {...}}`. The parent shape is not part of the C++ archive.
    /// None for an invalid material and above 2 MiB. With
    /// `compiled_quirks` a segment and a connected triangle lose their points
    /// as in C++ (ChCollisionShapeSegment.cpp, ChCollisionShapeConnectedTriangle.cpp).
    pub fn to_archive(&self, compiled_quirks: bool) -> Option<String> {
        Writer::document("shape", |w| {
            write_shape(w, &mut Vec::new(), self, compiled_quirks)
        })
    }

    /// `ArchiveIn`: read what `to_archive` or C++ wrote, with any name for
    /// the document's one field. None for malformed text, unknown fields or
    /// invalid values. A shape archived without its points has them at zero.
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::document(text, read_shape)
    }
}

impl CollisionModel {
    /// `ArchiveOut` as the ChArchiveOutJSON document `{"model": {...}}`, with
    /// equal materials stored once. None with a contactable, which C++
    /// writes as the whole owner, for an invalid material and above 2 MiB.
    /// With `compiled_quirks` the family group and mask are written as `{}`,
    /// which C++ can read, and the shapes follow
    /// [CollisionShape::to_archive].
    pub fn to_archive(&self, compiled_quirks: bool) -> Option<String> {
        if self.contactable().is_some() {
            return None;
        }
        Writer::document("model", |w| {
            let mut seen = Vec::new();
            w.version(MODEL, 0);
            w.raw("model_envelope", self.envelope());
            w.raw("model_safe_margin", self.safe_margin());
            for (key, bits) in [
                ("family_group", self.family_group()),
                ("family_mask", self.family_mask()),
            ] {
                if compiled_quirks {
                    w.raw(key, "{}");
                } else {
                    w.raw(key, bits);
                }
            }
            w.objects("m_shape_instances", self.shape_instances(), |w, si| {
                w.version(INSTANCE, 0);
                w.object("shape", |w| {
                    w.identity(class_name(si.shape.kind()));
                    write_shape(w, &mut seen, &si.shape, compiled_quirks)
                })?;
                w.frame("frame", si.frame)
            })?;
            w.null("contactable");
            Some(())
        })
    }

    /// `ArchiveIn`: read what `to_archive` or C++ wrote. A shape, mesh or
    /// path that C++ writes again as a `_reference_ID` reads as a copy of the
    /// object read before; a reference to no such object is refused. Family fields
    /// written as `{}` keep the default family, as in C++. None for malformed
    /// text, unknown fields, invalid values or a contactable.
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::document(text, |r, n| {
            let mut model = Self::default();
            r.version(n, MODEL, 0)?;
            let envelope = n.number("model_envelope")? as f32;
            let margin = n.number("model_safe_margin")? as f32;
            let mut bits = |key: &str| {
                if let Some(value) = n.signed(key) {
                    return i16::try_from(value).ok().map(Some);
                }
                r.object(n, key, |_, _| Some(()))?;
                Some(None)
            };
            let (group, mask) = (bits("family_group")?, bits("family_mask")?);
            let instances = r.objects(n, "m_shape_instances", |r, n| {
                r.version(n, INSTANCE, 0)?;
                let shape = r.object(n, "shape", |r, n| {
                    let class = n.text("_type")?;
                    // A shape used twice is written again as a reference.
                    let shape = if n.has("_reference_ID") {
                        r.shapes.get(&n.id("_reference_ID")?)?.clone()
                    } else {
                        let id = r.identity(n)?;
                        let shape = read_shape(r, n)?;
                        r.shapes.insert(id, shape.clone());
                        shape
                    };
                    (class_name(shape.kind()) == class).then_some(shape)
                })?;
                Some(CollisionShapeInstance {
                    shape,
                    frame: r.frame(n, "frame")?,
                })
            })?;
            r.null(n, "contactable")?;
            let valid = model.set_envelope(envelope)
                && model.set_safe_margin(margin)
                && group.is_none_or(|g| model.set_family_group(g))
                && mask.is_none_or(|m| model.set_family_mask(m))
                && instances
                    .into_iter()
                    .all(|si| model.add_shape(si.shape, si.frame));
            valid.then_some(model)
        })
    }
}
