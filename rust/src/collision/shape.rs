//! The collision shapes of Chrono (src/chrono/collision/ChCollisionShape*.h):
//! one `CollisionShape` with the type-specific geometry in `ShapeGeometry`.
//! Lengths are in meters, angles in radians, and every shape is expressed in
//! its own frame, as the C++ classes are. The geometry reuses the solid and
//! line types of the port (`Sphere`, `Cuboid`, `Cylinder`, `Piece`, ...) and
//! their bounds.
//!
//! Points that C++ keeps by pointer into the owner (`ChCollisionShapeSegment`,
//! `ChCollisionShapeConnectedTriangle`) are copied here. Fields that a C++
//! default constructor leaves uninitialized (the barrel dimensions, the
//! segment and connected triangle points, the 2D sweep radii) start at zero.

use crate::{
    geometry::{
        Aabb, AnyGeometry, Capsule, Cone, Cuboid, Cylinder, Ellipsoid, RoundedBox, RoundedCylinder,
        Sphere,
    },
    line_path::{LinePath, Piece},
    math::{Frame, Vec3},
    physics::contact_material::{ContactMaterial, ContactMethod},
    surface::{Triangle, TriangleMesh, TriangleSoup},
};
use std::f64::consts::TAU;

/// `ChCollisionShape::Type`, in the order of its integer codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollisionShapeType {
    Sphere,
    Ellipsoid,
    Box,
    RoundedBox,
    Cylinder,
    RoundedCylinder,
    Capsule,
    ConvexHull,
    TriangleMesh,
    Barrel,
    Point,
    Segment,
    Triangle,
    ConnectedTriangle,
    Cone,
    Tetrahedron,
    Path2D,
    Segment2D,
    Arc2D,
    Unknown,
}

impl CollisionShapeType {
    /// All types in code order.
    pub const ALL: [CollisionShapeType; 20] = [
        Self::Sphere,
        Self::Ellipsoid,
        Self::Box,
        Self::RoundedBox,
        Self::Cylinder,
        Self::RoundedCylinder,
        Self::Capsule,
        Self::ConvexHull,
        Self::TriangleMesh,
        Self::Barrel,
        Self::Point,
        Self::Segment,
        Self::Triangle,
        Self::ConnectedTriangle,
        Self::Cone,
        Self::Tetrahedron,
        Self::Path2D,
        Self::Segment2D,
        Self::Arc2D,
        Self::Unknown,
    ];

    /// The integer value of the C++ enumerator.
    pub fn code(self) -> u32 {
        Self::ALL.iter().position(|&t| t == self).unwrap_or(19) as u32
    }

    /// The type with the given integer value.
    pub fn from_code(code: u32) -> Option<Self> {
        Self::ALL.get(code as usize).copied()
    }

    /// `ChCollisionShape::GetTypeAsString`.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Sphere => "SPHERE",
            Self::Ellipsoid => "ELLIPSOID",
            Self::Box => "BOX",
            Self::RoundedBox => "ROUNDEDBOX",
            Self::Cylinder => "CYLINDER",
            Self::RoundedCylinder => "ROUNDEDCYL",
            Self::Capsule => "CAPSULE",
            Self::ConvexHull => "CONVEXHULL",
            Self::TriangleMesh => "TRIANGLEMESH",
            Self::Barrel => "BARREL",
            Self::Point => "POINT",
            Self::Segment => "SEGMENT",
            Self::Triangle => "TRIANGLE",
            Self::ConnectedTriangle => "CONNECTEDTRIANGLE",
            Self::Cone => "CONE",
            Self::Tetrahedron => "TETRAHEDRON",
            Self::Path2D => "PATH2D",
            Self::Segment2D => "SEGMENT2D",
            Self::Arc2D => "ARC2D",
            Self::Unknown => "UNKNOWN_SHAPE",
        }
    }
}

/// `ChCollisionShapeBarrel` fields: the bottom and top levels, the vertical
/// and horizontal ellipse axes, and the lateral offset (radius at top and
/// bottom).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BarrelShape {
    pub y_low: f64,
    pub y_high: f64,
    pub axis_vert: f64,
    pub axis_hor: f64,
    pub r_offset: f64,
}

/// `ChCollisionShapeSegment` fields: the end points `P1`, `P2`, which end
/// points this segment owns (`ownsP1`, `ownsP2`) and the radius.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SegmentShape {
    pub points: [Vec3; 2],
    pub owns: [bool; 2],
    pub radius: f64,
}

/// `ChCollisionShapeConnectedTriangle` fields: the vertices `V1..V3`, the
/// neighboring vertex across each edge if any (`eP1..eP3`), the vertex and
/// edge ownership flags and the swept sphere radius `sradius`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ConnectedTriangle {
    pub vertices: [Vec3; 3],
    pub neighbors: [Option<Vec3>; 3],
    pub owns_vertex: [bool; 3],
    pub owns_edge: [bool; 3],
    pub sphere_radius: f64,
}

/// The type-specific part of a collision shape. `None` geometry is the
/// zero-size geometry of a C++ default constructor.
#[derive(Clone, Debug)]
pub enum ShapeGeometry {
    /// A bare `ChCollisionShape` of the given type.
    Base(CollisionShapeType),
    Sphere(Option<Sphere>),
    Ellipsoid(Option<Ellipsoid>),
    Box(Option<Cuboid>),
    RoundedBox(Option<RoundedBox>),
    Cylinder(Option<Cylinder>),
    RoundedCylinder(Option<RoundedCylinder>),
    Capsule(Option<Capsule>),
    Cone(Option<Cone>),
    /// `ChCollisionShapeConvexHull` points.
    ConvexHull(Vec<Vec3>),
    /// `ChCollisionShapeTriangleMesh` with a `ChTriangleMeshSoup`: faces without
    /// connectivity, for which C++ reads the static and convex flags.
    TriangleSoup {
        soup: TriangleSoup,
        is_static: bool,
        is_convex: bool,
        radius: f64,
    },
    /// `ChCollisionShapeTriangleMesh`: the mesh (none from the default
    /// constructor), the static and convex flags and the outward sweep radius.
    TriangleMesh {
        mesh: Option<TriangleMesh>,
        is_static: bool,
        is_convex: bool,
        radius: f64,
    },
    Barrel(BarrelShape),
    /// `ChCollisionShapePoint`: the point and its radius.
    Point {
        point: Vec3,
        radius: f64,
    },
    Segment(SegmentShape),
    Triangle(Triangle),
    ConnectedTriangle(ConnectedTriangle),
    /// `ChCollisionShapePath2D`: the path (none from the default constructor)
    /// and the sweep radius.
    Path2D {
        path: Option<LinePath>,
        sweep_radius: f64,
    },
    /// `ChCollisionShapeSegment2D`: a `Piece::Segment` and the sweep radius.
    Segment2D {
        segment: Piece,
        sweep_radius: f64,
    },
    /// `ChCollisionShapeArc2D`: a `Piece::Arc` and the sweep radius.
    Arc2D {
        arc: Piece,
        sweep_radius: f64,
    },
}

/// `ChCollisionShape::ReportUnsupported`: which shape types a collision system
/// has reported as unsupported. C++ keeps one list per process and prints to
/// the error stream; here the caller keeps the list and shows the message.
#[derive(Clone, Debug, Default)]
pub struct UnsupportedShapes(std::collections::BTreeSet<(String, u32)>);

impl UnsupportedShapes {
    /// Number of different reports.
    pub fn len(&self) -> usize {
        self.0.len()
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Whether `kind` was reported for this `backend`.
    pub fn is_reported(&self, kind: CollisionShapeType, backend: &str) -> bool {
        self.0.contains(&(backend.into(), kind.code()))
    }

    /// The C++ warning at the first report of `kind` for this `backend`, for
    /// example `Bullet collision`, and None at later ones.
    pub fn report(&mut self, kind: CollisionShapeType, backend: &str) -> Option<String> {
        self.0.insert((backend.into(), kind.code())).then(|| {
            format!(
                "Warning: the {backend} system does not support collision shapes of type {}; the shape is excluded from the collision model. Further occurrences of this shape type are not reported.",
                kind.as_str()
            )
        })
    }
}

/// `ChCollisionShape` and its subclasses.
#[derive(Clone, Debug)]
pub struct CollisionShape {
    geometry: ShapeGeometry,
    material: Option<ContactMaterial>,
    mutable: bool,
    // Preserve the pre-#693 URDF replay when its compiled quirks are requested.
    legacy_mesh_bounds: bool,
    parent: Option<usize>,
}

fn finite(v: Vec3) -> bool {
    v.is_finite()
}

fn length(x: f64) -> bool {
    x.is_finite() && x >= 0.
}

impl CollisionShape {
    fn with(geometry: ShapeGeometry, material: Option<ContactMaterial>) -> Self {
        Self {
            geometry,
            material,
            mutable: false,
            legacy_mesh_bounds: false,
            parent: None,
        }
    }

    /// `ChCollisionShape(type)` and `ChCollisionShape(type, material)`: a bare
    /// shape with no geometry of its own.
    pub fn base(kind: CollisionShapeType, material: Option<ContactMaterial>) -> Self {
        Self::with(ShapeGeometry::Base(kind), material)
    }

    /// The default constructor of each shape class: no material, zero-size
    /// geometry, a point radius of 0.01, the `ChLineArc` default arc (unit
    /// radius from 2π to 0, clockwise) and zero for fields C++ leaves
    /// uninitialized. `Unknown` and `Tetrahedron` give a bare shape.
    pub fn empty(kind: CollisionShapeType) -> Self {
        use ShapeGeometry as G;
        let geometry = match kind {
            CollisionShapeType::Sphere => G::Sphere(None),
            CollisionShapeType::Ellipsoid => G::Ellipsoid(None),
            CollisionShapeType::Box => G::Box(None),
            CollisionShapeType::RoundedBox => G::RoundedBox(None),
            CollisionShapeType::Cylinder => G::Cylinder(None),
            CollisionShapeType::RoundedCylinder => G::RoundedCylinder(None),
            CollisionShapeType::Capsule => G::Capsule(None),
            CollisionShapeType::Cone => G::Cone(None),
            CollisionShapeType::ConvexHull => G::ConvexHull(Vec::new()),
            CollisionShapeType::TriangleMesh => G::TriangleMesh {
                mesh: None,
                is_static: false,
                is_convex: false,
                radius: 0.,
            },
            CollisionShapeType::Barrel => G::Barrel(BarrelShape::default()),
            CollisionShapeType::Point => G::Point {
                point: Vec3::ZERO,
                radius: 0.01,
            },
            CollisionShapeType::Segment => G::Segment(SegmentShape::default()),
            CollisionShapeType::Triangle => G::Triangle(Triangle([Vec3::ZERO; 3])),
            CollisionShapeType::ConnectedTriangle => {
                G::ConnectedTriangle(ConnectedTriangle::default())
            }
            CollisionShapeType::Path2D => G::Path2D {
                path: None,
                sweep_radius: 0.,
            },
            CollisionShapeType::Segment2D => G::Segment2D {
                segment: Piece::Segment {
                    start: Vec3::ZERO,
                    end: Vec3::ZERO,
                },
                sweep_radius: 0.,
            },
            CollisionShapeType::Arc2D => G::Arc2D {
                arc: Piece::Arc {
                    origin: Frame::IDENTITY,
                    radius: 1.,
                    angle1: TAU,
                    angle2: 0.,
                    counterclockwise: false,
                },
                sweep_radius: 0.,
            },
            CollisionShapeType::Tetrahedron | CollisionShapeType::Unknown => G::Base(kind),
        };
        Self::with(geometry, None)
    }

    /// A shape from its geometry. None, with nothing built, when a value is
    /// not finite, a radius or length is negative, or a `Segment2D` or
    /// `Arc2D` does not hold the matching `Piece`.
    pub fn new(geometry: ShapeGeometry, material: Option<ContactMaterial>) -> Option<Self> {
        use ShapeGeometry as G;
        let ok = match &geometry {
            G::ConvexHull(points) => points.iter().all(|&p| finite(p)),
            G::TriangleMesh { radius, .. } | G::TriangleSoup { radius, .. } => length(*radius),
            G::Barrel(b) => [b.y_low, b.y_high, b.axis_vert, b.axis_hor, b.r_offset]
                .iter()
                .all(|x| x.is_finite()),
            G::Point { point, radius } => finite(*point) && length(*radius),
            G::Segment(s) => s.points.iter().all(|&p| finite(p)) && length(s.radius),
            G::Triangle(t) => t.0.iter().all(|&p| finite(p)),
            G::ConnectedTriangle(t) => {
                t.vertices.iter().all(|&p| finite(p))
                    && t.neighbors.iter().flatten().all(|&p| finite(p))
                    && length(t.sphere_radius)
            }
            G::Path2D { sweep_radius, .. } => length(*sweep_radius),
            G::Segment2D {
                segment: Piece::Segment { start, end },
                sweep_radius,
            } => finite(*start) && finite(*end) && length(*sweep_radius),
            G::Arc2D {
                arc:
                    Piece::Arc {
                        origin,
                        radius,
                        angle1,
                        angle2,
                        ..
                    },
                sweep_radius,
            } => {
                finite(origin.position)
                    && origin.rotation.is_finite()
                    && [*radius, *angle1, *angle2].iter().all(|x| x.is_finite())
                    && length(*sweep_radius)
            }
            G::Segment2D { .. } | G::Arc2D { .. } => false,
            _ => true,
        };
        ok.then(|| Self::with(geometry, material))
    }

    /// `ChCollisionShapeSphere(material, radius)`. As in C++, a zero size
    /// is kept, here and in the other solid shapes; a negative one is refused.
    pub fn sphere(material: Option<ContactMaterial>, radius: f64) -> Option<Self> {
        Self::new(
            ShapeGeometry::Sphere(Some(Sphere::sized(radius)?)),
            material,
        )
    }

    /// `ChCollisionShapeEllipsoid(material, axes)`: full axis lengths.
    pub fn ellipsoid(material: Option<ContactMaterial>, axes: Vec3) -> Option<Self> {
        Self::new(
            ShapeGeometry::Ellipsoid(Some(Ellipsoid::sized(axes)?)),
            material,
        )
    }

    /// `ChCollisionShapeBox(material, lengths)`: full side lengths.
    pub fn cuboid(material: Option<ContactMaterial>, lengths: Vec3) -> Option<Self> {
        Self::new(ShapeGeometry::Box(Some(Cuboid::sized(lengths)?)), material)
    }

    /// `ChCollisionShapeRoundedBox(material, lengths, sradius)`.
    pub fn rounded_box(
        material: Option<ContactMaterial>,
        lengths: Vec3,
        sphere_radius: f64,
    ) -> Option<Self> {
        let geometry = RoundedBox::sized(lengths, sphere_radius)?;
        Self::new(ShapeGeometry::RoundedBox(Some(geometry)), material)
    }

    /// `ChCollisionShapeCylinder(material, radius, height)`.
    pub fn cylinder(material: Option<ContactMaterial>, radius: f64, height: f64) -> Option<Self> {
        Self::new(
            ShapeGeometry::Cylinder(Some(Cylinder::sized(radius, height)?)),
            material,
        )
    }

    /// `ChCollisionShapeRoundedCylinder(material, radius, height, sradius)`.
    pub fn rounded_cylinder(
        material: Option<ContactMaterial>,
        radius: f64,
        height: f64,
        sphere_radius: f64,
    ) -> Option<Self> {
        let geometry = RoundedCylinder::sized(radius, height, sphere_radius)?;
        Self::new(ShapeGeometry::RoundedCylinder(Some(geometry)), material)
    }

    /// `ChCollisionShapeCapsule(material, radius, height)`.
    pub fn capsule(material: Option<ContactMaterial>, radius: f64, height: f64) -> Option<Self> {
        Self::new(
            ShapeGeometry::Capsule(Some(Capsule::sized(radius, height)?)),
            material,
        )
    }

    /// `ChCollisionShapeCone(material, radius, height)`.
    pub fn cone(material: Option<ContactMaterial>, radius: f64, height: f64) -> Option<Self> {
        Self::new(
            ShapeGeometry::Cone(Some(Cone::sized(radius, height)?)),
            material,
        )
    }

    /// `GetType`.
    pub fn kind(&self) -> CollisionShapeType {
        use ShapeGeometry as G;
        match &self.geometry {
            G::Base(kind) => *kind,
            G::Sphere(_) => CollisionShapeType::Sphere,
            G::Ellipsoid(_) => CollisionShapeType::Ellipsoid,
            G::Box(_) => CollisionShapeType::Box,
            G::RoundedBox(_) => CollisionShapeType::RoundedBox,
            G::Cylinder(_) => CollisionShapeType::Cylinder,
            G::RoundedCylinder(_) => CollisionShapeType::RoundedCylinder,
            G::Capsule(_) => CollisionShapeType::Capsule,
            G::Cone(_) => CollisionShapeType::Cone,
            G::ConvexHull(_) => CollisionShapeType::ConvexHull,
            G::TriangleMesh { .. } | G::TriangleSoup { .. } => CollisionShapeType::TriangleMesh,
            G::Barrel(_) => CollisionShapeType::Barrel,
            G::Point { .. } => CollisionShapeType::Point,
            G::Segment(_) => CollisionShapeType::Segment,
            G::Triangle(_) => CollisionShapeType::Triangle,
            G::ConnectedTriangle(_) => CollisionShapeType::ConnectedTriangle,
            G::Path2D { .. } => CollisionShapeType::Path2D,
            G::Segment2D { .. } => CollisionShapeType::Segment2D,
            G::Arc2D { .. } => CollisionShapeType::Arc2D,
        }
    }

    /// `GetGeometry` of every subclass, and the public fields of the barrel,
    /// segment and connected triangle classes.
    pub fn geometry(&self) -> &ShapeGeometry {
        &self.geometry
    }

    /// The geometry class that a solid, triangle, segment, arc or path shape
    /// keeps, or the triangles of a mesh shape. None for the others and for a
    /// shape without a path or mesh.
    pub fn any_geometry(&self) -> Option<AnyGeometry> {
        match &self.geometry {
            ShapeGeometry::Path2D { path, .. } => {
                Some(AnyGeometry::Path(Some(path.clone()?), false))
            }
            ShapeGeometry::TriangleMesh { mesh, .. } => {
                Some(AnyGeometry::Mesh(Some(mesh.clone()?)))
            }
            ShapeGeometry::TriangleSoup { soup, .. } => Some(AnyGeometry::Soup(soup.clone())),
            other => other.member().map(|(_, geometry)| geometry),
        }
    }

    /// `GetMaterial`.
    pub fn material(&self) -> Option<&ContactMaterial> {
        self.material.as_ref()
    }

    /// Replace the material, as `ChCollisionModel::SetAllShapesMaterial` does.
    pub fn set_material(&mut self, material: Option<ContactMaterial>) {
        self.material = material;
    }

    /// `GetContactMethod`, the method of the material. C++ dereferences a
    /// missing material; None here.
    pub fn contact_method(&self) -> Option<ContactMethod> {
        self.material.as_ref().map(ContactMaterial::method)
    }

    /// `SetMutable`: true for a deformable shape.
    pub fn set_mutable(&mut self, mutable: bool) {
        self.mutable = mutable;
    }

    /// `IsMutable`.
    pub fn is_mutable(&self) -> bool {
        self.mutable
    }

    /// `SetParentShape`: the index of the compound shape this shape belongs
    /// to, in the caller's shape list.
    pub fn set_parent_shape(&mut self, parent: Option<usize>) {
        self.parent = parent;
    }

    /// `GetParentShape`.
    pub fn parent_shape(&self) -> Option<usize> {
        self.parent
    }

    /// The radius of a sphere, cylinder, rounded cylinder, capsule, cone,
    /// point, segment or triangle mesh (`GetRadius`, `radius`), 0 for the
    /// zero-size default geometry. None for other types.
    pub fn radius(&self) -> Option<f64> {
        use ShapeGeometry as G;
        Some(match &self.geometry {
            G::Sphere(g) => g.map_or(0., Sphere::radius),
            G::Cylinder(g) => g.map_or(0., Cylinder::radius),
            G::RoundedCylinder(g) => g.map_or(0., RoundedCylinder::radius),
            G::Capsule(g) => g.map_or(0., Capsule::radius),
            G::Cone(g) => g.map_or(0., Cone::radius),
            G::Point { radius, .. }
            | G::TriangleMesh { radius, .. }
            | G::TriangleSoup { radius, .. } => *radius,
            G::Segment(s) => s.radius,
            _ => return None,
        })
    }

    /// `GetHeight` of a cylinder, rounded cylinder, capsule or cone.
    pub fn height(&self) -> Option<f64> {
        use ShapeGeometry as G;
        Some(match &self.geometry {
            G::Cylinder(g) => g.map_or(0., Cylinder::height),
            G::RoundedCylinder(g) => g.map_or(0., RoundedCylinder::height),
            G::Capsule(g) => g.map_or(0., Capsule::height),
            G::Cone(g) => g.map_or(0., Cone::height),
            _ => return None,
        })
    }

    /// `ChCollisionShapeCapsule::GetLength`: height plus both caps.
    pub fn capsule_length(&self) -> Option<f64> {
        match &self.geometry {
            ShapeGeometry::Capsule(g) => Some(g.map_or(0., Capsule::length)),
            _ => None,
        }
    }

    /// `GetLengths` of a box or rounded box, or `GetAxes` of an ellipsoid:
    /// full lengths.
    pub fn lengths(&self) -> Option<Vec3> {
        use ShapeGeometry as G;
        Some(match &self.geometry {
            G::Box(g) => g.map_or(Vec3::ZERO, Cuboid::lengths),
            G::RoundedBox(g) => g.map_or(Vec3::ZERO, RoundedBox::lengths),
            G::Ellipsoid(g) => g.map_or(Vec3::ZERO, Ellipsoid::axes),
            _ => return None,
        })
    }

    /// `GetHalflengths` of a box or rounded box, or `GetSemiaxes` of an
    /// ellipsoid.
    pub fn half_lengths(&self) -> Option<Vec3> {
        self.lengths().map(|l| l * 0.5)
    }

    /// `GetSweepRadius` of a rounded box, rounded cylinder, path, segment or
    /// arc.
    pub fn sweep_radius(&self) -> Option<f64> {
        use ShapeGeometry as G;
        Some(match &self.geometry {
            G::RoundedBox(g) => g.map_or(0., RoundedBox::sphere_radius),
            G::RoundedCylinder(g) => g.map_or(0., RoundedCylinder::sphere_radius),
            G::Path2D { sweep_radius, .. }
            | G::Segment2D { sweep_radius, .. }
            | G::Arc2D { sweep_radius, .. } => *sweep_radius,
            _ => return None,
        })
    }

    pub(crate) fn with_legacy_mesh_bounds(mut self) -> Self {
        self.legacy_mesh_bounds = true;
        self
    }

    /// `GetBoundingBox` in the shape frame. Shapes whose class does not
    /// override it (bare shapes, segments, 2D paths, segments and arcs) and
    /// empty hulls return the inverted `ChAABB()`; the zero-size default
    /// geometry returns the origin. Meshes include their outward sweep except
    /// in legacy URDF replays. A missing mesh gives the inverted box.
    pub fn bounding_box(&self) -> Aabb {
        use ShapeGeometry as G;
        let points = |points: &[Vec3]| {
            let mut bounds = Aabb::default();
            for &p in points {
                bounds.include(p);
            }
            bounds
        };
        if let Some((_, solid)) = self.geometry.member() {
            return solid.bounding_box();
        }
        match &self.geometry {
            G::ConvexHull(p) => points(p),
            G::ConnectedTriangle(t) => points(&t.vertices),
            G::TriangleSoup { soup, radius, .. } => {
                soup.bounds().unwrap_or_default().with_mesh_sweep(*radius)
            }
            G::TriangleMesh { mesh, radius, .. } => {
                let raw = mesh
                    .as_ref()
                    .map_or_else(Aabb::default, TriangleMesh::bounds);
                if self.legacy_mesh_bounds {
                    raw
                } else {
                    raw.with_mesh_sweep(*radius)
                }
            }
            G::Point { point, radius } => {
                let r = Vec3::new(*radius, *radius, *radius);
                Aabb {
                    min: *point - r,
                    max: *point + r,
                }
            }
            G::Barrel(b) => {
                let h = b.axis_hor / 2.;
                Aabb {
                    min: Vec3::new(-h, b.y_low.min(-b.axis_vert / 2.), -h),
                    max: Vec3::new(h, b.y_high.max(b.axis_vert / 2.), h),
                }
            }
            G::Base(_) | G::Segment(_) | G::Path2D { .. } => Aabb::default(),
            // The other types keep a geometry class by value.
            _ => Aabb::default(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_round_trip_and_rejections_build_nothing() {
        for (k, t) in CollisionShapeType::ALL.iter().enumerate() {
            assert_eq!(t.code() as usize, k);
            assert_eq!(CollisionShapeType::from_code(k as u32), Some(*t));
            assert_eq!(CollisionShape::empty(*t).kind(), *t);
        }
        assert_eq!(CollisionShapeType::from_code(20), None);
        assert!(CollisionShape::sphere(None, -1.).is_none());
        let point = ShapeGeometry::Point {
            point: Vec3::new(f64::NAN, 0., 0.),
            radius: 0.1,
        };
        assert!(CollisionShape::new(point, None).is_none());
        let wrong = ShapeGeometry::Arc2D {
            arc: Piece::Segment {
                start: Vec3::ZERO,
                end: Vec3::X,
            },
            sweep_radius: 0.,
        };
        assert!(CollisionShape::new(wrong, None).is_none());
    }
}
