//! `ChGeometry` (src/chrono/geometry/ChGeometry.h), the common base of the
//! geometry classes, with the `ChVolume`, `ChSurface` and `ChLine` calls that
//! each class answers, and the ChArchiveJSON fields of the classes.
//! Lengths are in meters and every geometry is in its own frame.
use super::{
    archive::{class, Node, Reader, Writer, MAX_BYTES},
    Aabb, Capsule, Cone, Cuboid, Cylinder, Ellipsoid, IntAabb, RoundedBox, RoundedCylinder, Sphere,
};
use crate::{
    cam::{Cam, Follower},
    curve::BezierCurve,
    line_bezier::LineBezier,
    line_path::{Element, LinePath, Piece},
    line_poly::LinePoly,
    line_spline::{Line, LineBSpline},
    math::{Frame, Vec3},
    nurbs::Nurbs,
    nurbs_surface::NurbsSurface,
    surface::{Triangle, TriangleMesh, TriangleSoup},
};

/// `ChGeometry::Type`, in the order of its integer codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometryKind {
    None,
    Sphere,
    Ellipsoid,
    Box,
    Cylinder,
    Triangle,
    Capsule,
    Cone,
    Line,
    LineArc,
    LineBezier,
    LineCam,
    LinePath,
    LinePoly,
    LineSegment,
    RoundedBox,
    RoundedCylinder,
    TriangleMesh,
    TriangleMeshConnected,
    TriangleMeshSoup,
}

impl GeometryKind {
    /// All types in code order.
    pub const ALL: [Self; 20] = [
        Self::None,
        Self::Sphere,
        Self::Ellipsoid,
        Self::Box,
        Self::Cylinder,
        Self::Triangle,
        Self::Capsule,
        Self::Cone,
        Self::Line,
        Self::LineArc,
        Self::LineBezier,
        Self::LineCam,
        Self::LinePath,
        Self::LinePoly,
        Self::LineSegment,
        Self::RoundedBox,
        Self::RoundedCylinder,
        Self::TriangleMesh,
        Self::TriangleMeshConnected,
        Self::TriangleMeshSoup,
    ];

    /// The integer value of the C++ enumerator.
    pub fn code(self) -> u32 {
        self as u32
    }

    /// The enumerator name, as the archives write it.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::None => "NONE",
            Self::Sphere => "SPHERE",
            Self::Ellipsoid => "ELLIPSOID",
            Self::Box => "BOX",
            Self::Cylinder => "CYLINDER",
            Self::Triangle => "TRIANGLE",
            Self::Capsule => "CAPSULE",
            Self::Cone => "CONE",
            Self::Line => "LINE",
            Self::LineArc => "LINE_ARC",
            Self::LineBezier => "LINE_BEZIER",
            Self::LineCam => "LINE_CAM",
            Self::LinePath => "LINE_PATH",
            Self::LinePoly => "LINE_POLY",
            Self::LineSegment => "LINE_SEGMENT",
            Self::RoundedBox => "ROUNDED_BOX",
            Self::RoundedCylinder => "ROUNDED_CYLINDER",
            Self::TriangleMesh => "TRIANGLEMESH",
            Self::TriangleMeshConnected => "TRIANGLEMESH_CONNECTED",
            Self::TriangleMeshSoup => "TRIANGLEMESH_SOUP",
        }
    }
}

/// Any concrete `ChGeometry`. A `None` payload is the geometry of the C++
/// default constructor where the Rust type has no such value: zero
/// dimensions for a solid, no sub-lines for a path, no curve for a Bezier line
/// and no triangles for a mesh. `Clone` is the C++ `Clone`; it copies what C++ shares by pointer.
#[derive(Clone, Debug)]
pub enum AnyGeometry {
    Sphere(Option<Sphere>),
    Ellipsoid(Option<Ellipsoid>),
    Box(Option<Cuboid>),
    Cylinder(Option<Cylinder>),
    Capsule(Option<Capsule>),
    Cone(Option<Cone>),
    RoundedBox(Option<RoundedBox>),
    RoundedCylinder(Option<RoundedCylinder>),
    Triangle(Triangle),
    /// `ChLineSegment` or `ChLineArc`, and the `closed` member of `ChLine`,
    /// which C++ stores and reports but no segment or arc reads.
    Piece(Piece, bool),
    /// `ChLinePath`. The flag is the `closed` member of an empty path; a
    /// path with lines keeps its own.
    Path(Option<LinePath>, bool),
    Poly(LinePoly),
    Bezier(Option<LineBezier>),
    BSpline(LineBSpline),
    Nurbs(Nurbs),
    /// The motion law stays with the caller, so a cam does not evaluate here.
    Cam(Cam),
    Surface(NurbsSurface),
    /// `ChTriangleMeshConnected` with positions and faces only.
    Mesh(Option<TriangleMesh>),
    Soup(TriangleSoup),
}

/// The classes that `AnyGeometry::empty` builds.
pub const GEOMETRY_CLASSES: [&str; 24] = [
    "ChSphere",
    "ChEllipsoid",
    "ChBox",
    "ChCylinder",
    "ChCapsule",
    "ChCone",
    "ChRoundedBox",
    "ChRoundedCylinder",
    "ChTriangle",
    "ChLineSegment",
    "ChLineArc",
    "ChLinePath",
    "ChLinePoly",
    "ChLineBezier",
    "ChLineBSpline",
    "ChLineNurbs",
    "ChLineCamTranslatingInline",
    "ChLineCamTranslatingOffset",
    "ChLineCamTranslatingFlat",
    "ChLineCamOscillatingRoller",
    "ChLineCamOscillatingFlat",
    "ChSurfaceNurbs",
    "ChTriangleMeshConnected",
    "ChTriangleMeshSoup",
];

impl AnyGeometry {
    /// The default constructor of a concrete class named in
    /// `GEOMETRY_CLASSES`. The default arc has the CSYSNULL origin, see
    /// [Piece::DEFAULT_ARC].
    pub fn empty(class: &str) -> Option<Self> {
        Some(match class {
            "ChSphere" => Self::Sphere(None),
            "ChEllipsoid" => Self::Ellipsoid(None),
            "ChBox" => Self::Box(None),
            "ChCylinder" => Self::Cylinder(None),
            "ChCapsule" => Self::Capsule(None),
            "ChCone" => Self::Cone(None),
            "ChRoundedBox" => Self::RoundedBox(None),
            "ChRoundedCylinder" => Self::RoundedCylinder(None),
            "ChTriangle" => Self::Triangle(Triangle([Vec3::ZERO; 3])),
            "ChLineSegment" => Self::Piece(
                Piece::Segment {
                    start: Vec3::ZERO,
                    end: Vec3::ZERO,
                },
                false,
            ),
            "ChLineArc" => Self::Piece(Piece::DEFAULT_ARC, false),
            "ChLinePath" => Self::Path(None, false),
            "ChLinePoly" => Self::Poly(LinePoly::new(vec![Vec3::ZERO], false)?),
            "ChLineBezier" => Self::Bezier(None),
            "ChLineBSpline" => Self::BSpline(LineBSpline::default()),
            "ChLineNurbs" => Self::Nurbs(Nurbs::default()),
            "ChSurfaceNurbs" => Self::Surface(NurbsSurface::default()),
            "ChTriangleMeshConnected" => Self::Mesh(None),
            "ChTriangleMeshSoup" => Self::Soup(TriangleSoup::default()),
            cam => Self::Cam(Cam::empty(cam.strip_prefix("ChLineCam")?)?),
        })
    }

    /// The C++ class name.
    pub fn class_name(&self) -> &'static str {
        match self {
            Self::Sphere(_) => "ChSphere",
            Self::Ellipsoid(_) => "ChEllipsoid",
            Self::Box(_) => "ChBox",
            Self::Cylinder(_) => "ChCylinder",
            Self::Capsule(_) => "ChCapsule",
            Self::Cone(_) => "ChCone",
            Self::RoundedBox(_) => "ChRoundedBox",
            Self::RoundedCylinder(_) => "ChRoundedCylinder",
            Self::Triangle(_) => "ChTriangle",
            Self::Piece(Piece::Segment { .. }, _) => "ChLineSegment",
            Self::Piece(Piece::Arc { .. }, _) => "ChLineArc",
            Self::Path(..) => "ChLinePath",
            Self::Poly(_) => "ChLinePoly",
            Self::Bezier(_) => "ChLineBezier",
            Self::BSpline(_) => "ChLineBSpline",
            Self::Nurbs(_) => "ChLineNurbs",
            Self::Cam(cam) => match cam.follower() {
                Follower::TranslatingInline { .. } => "ChLineCamTranslatingInline",
                Follower::TranslatingOffset { .. } => "ChLineCamTranslatingOffset",
                Follower::TranslatingFlat { .. } => "ChLineCamTranslatingFlat",
                Follower::OscillatingRoller { .. } => "ChLineCamOscillatingRoller",
                Follower::OscillatingFlat { .. } => "ChLineCamOscillatingFlat",
            },
            Self::Surface(_) => "ChSurfaceNurbs",
            Self::Mesh(_) => "ChTriangleMeshConnected",
            Self::Soup(_) => "ChTriangleMeshSoup",
        }
    }

    /// `GetType`. As in C++, a B-spline and a NURBS line report the generic
    /// line and a NURBS surface reports no type.
    pub fn kind(&self) -> GeometryKind {
        use GeometryKind as T;
        match self {
            Self::Sphere(_) => T::Sphere,
            Self::Ellipsoid(_) => T::Ellipsoid,
            Self::Box(_) => T::Box,
            Self::Cylinder(_) => T::Cylinder,
            Self::Capsule(_) => T::Capsule,
            Self::Cone(_) => T::Cone,
            Self::RoundedBox(_) => T::RoundedBox,
            Self::RoundedCylinder(_) => T::RoundedCylinder,
            Self::Triangle(_) => T::Triangle,
            Self::Piece(Piece::Segment { .. }, _) => T::LineSegment,
            Self::Piece(Piece::Arc { .. }, _) => T::LineArc,
            Self::Path(..) => T::LinePath,
            Self::Poly(_) => T::LinePoly,
            Self::Bezier(_) => T::LineBezier,
            Self::BSpline(_) | Self::Nurbs(_) => T::Line,
            Self::Cam(_) => T::LineCam,
            Self::Surface(_) => T::None,
            Self::Mesh(_) => T::TriangleMeshConnected,
            Self::Soup(_) => T::TriangleMeshSoup,
        }
    }

    /// `Update`: the generic update of internal data, an empty function that no C++ class overrides. A value has no cached
    /// state to bring up to date either.
    pub fn update(&mut self) {}

    /// `GetManifoldDimension`: 1 for a line, 2 for a surface, a mesh or a
    /// triangle, 3 for a solid.
    pub fn manifold_dimension(&self) -> u32 {
        match self {
            Self::Triangle(_) | Self::Surface(_) | Self::Mesh(_) | Self::Soup(_) => 2,
            _ if self.is_line() => 1,
            _ => 3,
        }
    }

    fn is_line(&self) -> bool {
        matches!(
            self,
            Self::Piece(..)
                | Self::Path(..)
                | Self::Poly(_)
                | Self::Bezier(_)
                | Self::BSpline(_)
                | Self::Nurbs(_)
                | Self::Cam(_)
        )
    }

    /// The shared line interface. None for other geometries, for the empty
    /// path and Bezier line, and for a cam, whose motion law is separate.
    pub fn as_line(&self) -> Option<&dyn Line> {
        Some(match self {
            Self::Piece(l, _) => l,
            Self::Path(Some(l), _) => l,
            Self::Poly(l) => l,
            Self::Bezier(Some(l)) => l,
            Self::BSpline(l) => l,
            Self::Nurbs(l) => l,
            _ => return None,
        })
    }

    /// `ChLine::IsClosed`. A cam is always closed. None if not a line.
    pub fn is_closed(&self) -> Option<bool> {
        match self {
            Self::Cam(cam) => Some(cam.is_closed()),
            Self::Piece(_, closed) | Self::Path(None, closed) => Some(*closed),
            _ => self
                .is_line()
                .then(|| self.as_line().is_some_and(|line| line.is_closed())),
        }
    }

    /// `ChLine::GetComplexity`: 2 for an empty path or Bezier line, and any
    /// int for a cam. None if not a line.
    pub fn complexity(&self) -> Option<i64> {
        match self {
            Self::Cam(cam) => Some(cam.complexity().into()),
            _ => self
                .is_line()
                .then(|| self.as_line().map_or(2, |line| line.complexity() as i64)),
        }
    }

    /// `IsClosedU`, `IsClosedV` and `IsClosedW` of a volume, or the first two
    /// of a parametric surface: no class is periodic. None where C++ has no
    /// such call.
    pub fn is_periodic(&self) -> [Option<bool>; 3] {
        match self {
            Self::Surface(_) => [Some(false), Some(false), None],
            _ if self.manifold_dimension() == 3 => [Some(false); 3],
            _ => [None; 3],
        }
    }

    /// `GetBoundingBox`. A line class other than the Bezier line has no
    /// override, so the inverted default box is returned as in C++. An empty
    /// mesh gives that box too. A triangle soup gives the box of its
    /// corners; see [AnyGeometry::bounding_box_quirks] for the compiled box.
    pub fn bounding_box(&self) -> Aabb {
        self.bounding_box_quirks(false)
    }

    /// [AnyGeometry::bounding_box], and with `compiled_quirks` the box that
    /// compiled C++ gives a triangle soup: `ChGeometry::InflateBoundingBox`
    /// (ChGeometry.cpp:56) takes the smaller of the maxima, so the maximum
    /// stays at -DBL_MAX on each axis.
    pub fn bounding_box_quirks(&self, compiled_quirks: bool) -> Aabb {
        if let (true, Self::Soup(soup)) = (compiled_quirks, self) {
            let mut bounds = soup.bounds().unwrap_or_default();
            bounds.max = Vec3::new(-f64::MAX, -f64::MAX, -f64::MAX);
            return bounds;
        }
        let zero = Aabb {
            min: Vec3::ZERO,
            max: Vec3::ZERO,
        };
        let id = Frame::IDENTITY;
        let around = |points: &mut dyn Iterator<Item = Vec3>| {
            let mut bounds = Aabb::default();
            points.for_each(|p| bounds.include(p));
            bounds
        };
        match self {
            Self::Sphere(g) => g.map_or(zero, Sphere::bounds),
            Self::Ellipsoid(g) => g.map_or(zero, |g| g.properties().bounds),
            Self::Box(g) => g.map_or(zero, Cuboid::bounds),
            Self::Cylinder(g) => g.map_or(zero, |g| g.bounds(id)),
            Self::Capsule(g) => g.map_or(zero, |g| g.bounds(id)),
            Self::Cone(g) => g.map_or(zero, |g| g.properties().bounds),
            Self::RoundedBox(g) => g.map_or(zero, |g| g.properties().bounds),
            Self::RoundedCylinder(g) => g.map_or(zero, |g| g.properties().bounds),
            Self::Triangle(t) => around(&mut t.0.into_iter()),
            Self::Bezier(Some(line)) => line.knot_bounds(),
            Self::Mesh(Some(mesh)) => mesh.bounds(),
            Self::Soup(soup) => soup.bounds().unwrap_or_default(),
            _ => Aabb::default(),
        }
    }

    /// `GetBoundingSphereRadius`. None for the inverted default box, where
    /// C++ returns infinity.
    pub fn bounding_radius(&self) -> Option<f64> {
        self.bounding_radius_quirks(false)
    }

    /// [AnyGeometry::bounding_radius] from
    /// [AnyGeometry::bounding_box_quirks]: None for a soup with
    /// `compiled_quirks`, where C++ overflows to infinity.
    pub fn bounding_radius_quirks(&self, compiled_quirks: bool) -> Option<f64> {
        Some(match self {
            Self::Sphere(g) => g.map_or(0., Sphere::bounding_radius),
            Self::Ellipsoid(g) => g.map_or(0., |g| g.properties().bounding_radius),
            Self::Box(g) => g.map_or(0., Cuboid::bounding_radius),
            Self::Cylinder(g) => g.map_or(0., Cylinder::bounding_radius),
            Self::Capsule(g) => g.map_or(0., Capsule::bounding_radius),
            Self::Cone(g) => g.map_or(0., |g| g.properties().bounding_radius),
            Self::RoundedBox(g) => g.map_or(0., |g| g.properties().bounding_radius),
            Self::RoundedCylinder(g) => g.map_or(0., |g| g.properties().bounding_radius),
            _ => {
                let bounds = self.bounding_box_quirks(compiled_quirks);
                (!bounds.is_inverted()).then(|| bounds.size().norm() / 2.)?
            }
        })
    }

    /// `Evaluate` at normalized parameters: `u` for a line, `u, v` for a
    /// surface and all three for a volume. The box follows
    /// [Cuboid::evaluate] without the compiled quirks and the rounded box
    /// [RoundedBox::evaluate]; the other volumes give their center, the
    /// documented ChVolume default. None for non-finite parameters, for a
    /// triangle or mesh, which C++ does not parametrize, and for a line or
    /// surface that cannot be evaluated.
    pub fn evaluate(&self, uvw: Vec3) -> Option<Vec3> {
        self.evaluate_quirks(uvw, false)
    }

    /// [AnyGeometry::evaluate], and with `compiled_quirks` the box of
    /// ChBox.cpp:33, which scales by the half lengths and so reaches only
    /// half of the box that "position in box volume" documents.
    pub fn evaluate_quirks(&self, uvw: Vec3, compiled_quirks: bool) -> Option<Vec3> {
        if !uvw.is_finite() {
            return None;
        }
        match self {
            Self::Box(Some(g)) => g.evaluate(uvw, compiled_quirks),
            Self::RoundedBox(Some(g)) => g.evaluate(uvw),
            Self::Surface(g) => g.evaluate(uvw.x, uvw.y),
            _ if self.manifold_dimension() == 3 => Some(Vec3::ZERO),
            _ => self.as_line()?.evaluate(uvw.x),
        }
    }

    /// The ChArchiveOutJSON document `{"geometry": {...}}`, with the C++
    /// fields in the C++ order. None for a soup, whose own type writes its
    /// archive, for a cam, which needs its motion law ([Cam::to_archive]), and
    /// above 2 MiB.
    pub fn to_archive(&self) -> Option<String> {
        self.to_named_archive("geometry", MAX_BYTES)
    }

    pub(crate) fn to_named_archive(&self, name: &str, limit: usize) -> Option<String> {
        Writer::document_within(limit, name, |w| self.write(w))
    }

    /// Read what `to_archive` or C++ wrote, with any name for the document's
    /// one field. The class is taken from the class version field. None for
    /// malformed text, unknown fields or invalid values.
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::document(text, |r, n| {
            let class = GEOMETRY_CLASSES
                .into_iter()
                .find(|c| n.has(&format!("_version_{c}")))?;
            Self::read(r, n, class)
        })
    }

    /// Read a document `{"name": {...}}` of one class and at most `limit` bytes.
    pub(crate) fn of_class(text: &str, limit: usize, name: &str, class: &str) -> Option<Self> {
        Reader::default().read_document(limit, text, Some(name), |r, n, _| {
            n.has(&format!("_version_{class}")).then_some(())?;
            Self::read(r, n, class)
        })
    }

    fn write_base(&self, w: &mut Writer) {
        w.version(class::GEOMETRY, 0);
        w.text("ChGeometry__Type", self.kind().as_str());
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        w.version(self.class_name(), 0);
        if matches!(self, Self::Box(_) | Self::RoundedBox(_)) {
            w.version(class::VOLUME, 0);
        }
        if matches!(self, Self::Mesh(_)) {
            w.version(MESH, 0);
        }
        if self.is_line() {
            w.version(class::LINE, 0);
        }
        if matches!(self, Self::Surface(_)) {
            w.version(SURFACE, 0);
        }
        self.write_base(w);
        if self.is_line() {
            w.raw("closed", self.is_closed()?);
            // The compiled GetComplexity of ChLineBezier alone is not the unused base value.
            w.raw(
                "complexityU",
                match self {
                    Self::Bezier(Some(line)) => line.complexity(),
                    _ => 2,
                },
            );
        }
        match self {
            Self::Sphere(g) => w.number("rad", g.map_or(0., Sphere::radius)),
            Self::Ellipsoid(g) => w.vector("rad", g.map_or(Vec3::ZERO, Ellipsoid::semiaxes)),
            Self::Box(g) => w.vector("lengths", g.map_or(Vec3::ZERO, Cuboid::lengths)),
            Self::RoundedBox(g) => {
                w.vector("lengths", g.map_or(Vec3::ZERO, RoundedBox::lengths))?;
                w.number("srad", g.map_or(0., RoundedBox::sphere_radius))
            }
            Self::Cylinder(g) => {
                w.number("r", g.map_or(0., Cylinder::radius))?;
                w.number("h", g.map_or(0., Cylinder::height))
            }
            Self::Capsule(g) => {
                w.number("r", g.map_or(0., Capsule::radius))?;
                w.number("h", g.map_or(0., Capsule::height))
            }
            Self::Cone(g) => {
                w.number("r", g.map_or(0., Cone::radius))?;
                w.number("h", g.map_or(0., Cone::height))
            }
            Self::RoundedCylinder(g) => {
                w.number("r", g.map_or(0., RoundedCylinder::radius))?;
                w.number("h", g.map_or(0., RoundedCylinder::height))?;
                w.number("sr", g.map_or(0., RoundedCylinder::sphere_radius))
            }
            Self::Triangle(t) => ["p1", "p2", "p3"]
                .into_iter()
                .zip(t.0)
                .try_for_each(|(key, p)| w.vector(key, p)),
            Self::Piece(Piece::Segment { start, end }, _) => {
                w.vector("pA", *start)?;
                w.vector("pB", *end)
            }
            Self::Piece(
                Piece::Arc {
                    origin,
                    radius,
                    angle1,
                    angle2,
                    counterclockwise,
                },
                _,
            ) => {
                w.coordsys("origin", *origin)?;
                w.number("radius", *radius)?;
                w.number("angle1", *angle1)?;
                w.number("angle2", *angle2)?;
                w.raw("counterclockwise", counterclockwise);
                Some(())
            }
            Self::BSpline(line) => {
                w.vectors("m_points", line.points())?;
                w.column("m_knots", line.basis().knots())?;
                w.raw("m_p", line.basis().degree());
                Some(())
            }
            Self::Nurbs(line) => {
                w.vectors("m_points", line.points())?;
                w.column("m_weights", line.weights())?;
                w.column("m_knots", line.knots())?;
                w.raw("m_p", line.degree());
                Some(())
            }
            Self::Path(path, _) => {
                let pieces = path.as_ref().map_or(&[][..], LinePath::elements);
                w.objects("lines", pieces, |w, (element, _)| {
                    let line = match element {
                        Element::Primitive(p) => Self::Piece(*p, false),
                        Element::Spline(s) => Self::BSpline(s.clone()),
                    };
                    w.identity(line.class_name());
                    line.write(w)
                })?;
                w.numbers(
                    "end_times",
                    path.as_ref().map_or(&[], LinePath::end_times_raw),
                )?;
                w.numbers("durations", &pieces.iter().map(|p| p.1).collect::<Vec<_>>())
            }
            Self::Mesh(mesh) => {
                let (vertices, faces) = mesh
                    .as_ref()
                    .map_or((&[][..], &[][..]), |m| (m.vertices(), m.faces()));
                w.vectors("m_vertices", vertices)?;
                for key in ["m_normals", "m_UV", "m_colors"] {
                    w.numbers(key, &[])?;
                }
                w.objects("m_face_v_indices", faces, |w, f| {
                    for (key, i) in ["x", "y", "z"].into_iter().zip(f) {
                        w.raw(key, i);
                    }
                    Some(())
                })?;
                for key in EMPTY_INDICES {
                    w.numbers(key, &[])?;
                }
                w.text("m_filename", "");
                w.numbers("m_properties_per_vertex", &[])?;
                w.numbers("m_properties_per_face", &[])
            }
            Self::Poly(line) => line.write(w),
            Self::Bezier(line) => match line {
                None => {
                    w.null("m_path");
                    Some(())
                }
                Some(line) => w.object("m_path", |w| {
                    w.identity("");
                    line.path().write(w)
                }),
            },
            Self::Surface(surface) => surface.write(w),
            Self::Soup(_) | Self::Cam(_) => None,
        }
    }

    pub(crate) fn read(r: &mut Reader, n: &Node, class_name: &str) -> Option<Self> {
        // The static name of the class and its type come from its empty value.
        let shape = Self::empty(class_name)?;
        r.version(n, shape.class_name(), 0)?;
        if matches!(shape, Self::Box(_) | Self::RoundedBox(_)) {
            r.version(n, class::VOLUME, 0)?;
        }
        if matches!(shape, Self::Mesh(_)) {
            r.version(n, MESH, 0)?;
        }
        if shape.is_line() {
            r.version(n, class::LINE, 0)?;
        }
        if matches!(shape, Self::Surface(_)) {
            r.version(n, SURFACE, 0)?;
        }
        r.version(n, class::GEOMETRY, 0)?;
        n.expect("ChGeometry__Type", shape.kind().as_str())?;
        let mut complexity = 0;
        let closed = shape.is_line() && {
            // C++ writes the unused base value, except in ChLineBezier.
            complexity = n.signed("complexityU")?;
            n.boolean("closed")?
        };
        // Zero dimensions are those of the default constructor.
        let solid = |dims: &[f64]| dims.iter().any(|&x| x != 0.);
        let result = match shape {
            Self::Sphere(_) => {
                let rad = n.number("rad")?;
                Self::Sphere(optional(solid(&[rad]), || Sphere::sized(rad))?)
            }
            Self::Ellipsoid(_) => {
                let v = r.vector(n, "rad")?;
                Self::Ellipsoid(optional(v != Vec3::ZERO, || Ellipsoid::sized(v * 2.))?)
            }
            Self::Box(_) => {
                let v = r.vector(n, "lengths")?;
                Self::Box(optional(v != Vec3::ZERO, || Cuboid::sized(v))?)
            }
            Self::RoundedBox(_) => {
                let (v, s) = (r.vector(n, "lengths")?, n.number("srad")?);
                let some = v != Vec3::ZERO || s != 0.;
                Self::RoundedBox(optional(some, || RoundedBox::sized(v, s))?)
            }
            Self::Cylinder(_) => {
                let d = [n.number("r")?, n.number("h")?];
                Self::Cylinder(optional(solid(&d), || Cylinder::sized(d[0], d[1]))?)
            }
            Self::Capsule(_) => {
                let d = [n.number("r")?, n.number("h")?];
                Self::Capsule(optional(solid(&d), || Capsule::sized(d[0], d[1]))?)
            }
            Self::Cone(_) => {
                let d = [n.number("r")?, n.number("h")?];
                Self::Cone(optional(solid(&d), || Cone::sized(d[0], d[1]))?)
            }
            Self::RoundedCylinder(_) => {
                let d = [n.number("r")?, n.number("h")?, n.number("sr")?];
                let some = solid(&d);
                Self::RoundedCylinder(optional(some, || RoundedCylinder::sized(d[0], d[1], d[2]))?)
            }
            Self::Triangle(_) => {
                let mut p = [Vec3::ZERO; 3];
                for (key, p) in ["p1", "p2", "p3"].into_iter().zip(&mut p) {
                    *p = r.vector(n, key)?;
                }
                Self::Triangle(Triangle(p))
            }
            Self::Piece(Piece::Segment { .. }, _) => {
                let piece = Piece::Segment {
                    start: r.vector(n, "pA")?,
                    end: r.vector(n, "pB")?,
                };
                return Some(Self::Piece(piece, closed));
            }
            Self::Piece(Piece::Arc { .. }, _) => {
                let piece = Piece::Arc {
                    origin: r.arc_origin(n, "origin")?,
                    radius: n.number("radius")?,
                    angle1: n.number("angle1")?,
                    angle2: n.number("angle2")?,
                    counterclockwise: n.boolean("counterclockwise")?,
                };
                let Piece::Arc {
                    origin,
                    radius,
                    angle1,
                    angle2,
                    ..
                } = piece
                else {
                    return None;
                };
                // C++ reads any radius, also zero or negative.
                (origin.position.is_finite()
                    && origin.rotation.is_finite()
                    && [radius, angle1, angle2].iter().all(|x| x.is_finite()))
                .then_some(())?;
                return Some(Self::Piece(piece, closed));
            }
            Self::BSpline(_) => {
                let points = r.vectors(n, "m_points")?;
                let knots = r.column(n, "m_knots")?;
                let degree = n.id("m_p")? as usize;
                return bspline(degree, points, knots, closed).map(Self::BSpline);
            }
            Self::Nurbs(_) => {
                let points = r.vectors(n, "m_points")?;
                let weights = r.column(n, "m_weights")?;
                let knots = r.column(n, "m_knots")?;
                let degree = n.id("m_p")? as usize;
                let mut line = Nurbs::new(degree, points, Some(knots), Some(weights))?;
                line.set_closed(closed);
                return Some(Self::Nurbs(line));
            }
            Self::Path(..) => {
                let lines = r.objects(n, "lines", |r, n| {
                    let class = n.text("_type")?;
                    r.identity(n)?;
                    match Self::read(r, n, class)? {
                        Self::Piece(p, false) => Some(Element::from(p)),
                        Self::BSpline(s) => Some(Element::from(s)),
                        _ => None,
                    }
                })?;
                let (ends, durations) = (n.numbers("end_times")?, n.numbers("durations")?);
                if durations.len() != lines.len() || ends.len() != lines.len() {
                    return None;
                }
                if lines.is_empty() {
                    return Some(Self::Path(None, closed));
                }
                let pieces = lines.into_iter().zip(durations).collect();
                let path = LinePath::from_elements(pieces, closed)?;
                // The compiled schedule quirks can leave other end times.
                let agrees = |(a, b): (&f64, &f64)| (a - b).abs() <= 1e-12 * a.abs().max(b.abs());
                path.end_times_raw()
                    .iter()
                    .zip(&ends)
                    .all(agrees)
                    .then_some(())?;
                return Some(Self::Path(Some(path), closed));
            }
            Self::Mesh(_) => {
                let vertices = r.vectors(n, "m_vertices")?;
                let faces = r.objects(n, "m_face_v_indices", |_, n| {
                    Some([
                        n.id("x")? as usize,
                        n.id("y")? as usize,
                        n.id("z")? as usize,
                    ])
                })?;
                let empty = ["m_normals", "m_UV", "m_colors"]
                    .into_iter()
                    .chain(EMPTY_INDICES)
                    .chain(["m_properties_per_vertex", "m_properties_per_face"]);
                for key in empty {
                    n.numbers(key)?.is_empty().then_some(())?;
                }
                n.text("m_filename")?;
                let some = !vertices.is_empty() || !faces.is_empty();
                Self::Mesh(optional(some, || TriangleMesh::new(vertices, faces).ok())?)
            }
            Self::Poly(_) => return LinePoly::read(r, n, closed).map(Self::Poly),
            Self::Bezier(_) if Reader::is_null(n, "m_path")? => {
                r.null(n, "m_path")?;
                Self::Bezier(None)
            }
            Self::Bezier(_) => {
                let line = LineBezier::new(r.object(n, "m_path", |r, n| {
                    r.optional_identity(n)?;
                    BezierCurve::read(r, n, false)
                })?);
                (complexity as usize == line.complexity()).then_some(())?;
                Self::Bezier(Some(line))
            }
            Self::Surface(_) => Self::Surface(NurbsSurface::read(r, n)?),
            _ => return None,
        };
        // No other class closes, so a set flag has no counterpart here.
        (!closed).then_some(result)
    }
}

const SURFACE: &str = "N6chrono9ChSurfaceE";
const MESH: &str = "N6chrono14ChTriangleMeshE";
const EMPTY_INDICES: [&str; 4] = [
    "m_face_n_indices",
    "m_face_uv_indices",
    "m_face_col_indices",
    "m_face_mat_indices",
];

// Some(None) for the zero-size default, None for invalid dimensions.
fn optional<T>(some: bool, build: impl FnOnce() -> Option<T>) -> Option<Option<T>> {
    if some {
        build().map(Some)
    } else {
        Some(None)
    }
}

// The archive of a closed curve already holds the wrapped controls and the
// uniform knots. Rebuild them from the first controls and require the same.
fn bspline(
    degree: usize,
    mut points: Vec<Vec3>,
    knots: Vec<f64>,
    closed: bool,
) -> Option<LineBSpline> {
    if !closed {
        return LineBSpline::new(degree, points, Some(knots), false);
    }
    let wrapped = points.clone();
    points.truncate(points.len().checked_sub(degree)?);
    let line = LineBSpline::new(degree, points, None, true)?;
    let same = line.points() == wrapped
        && line.basis().knots().len() == knots.len()
        && line
            .basis()
            .knots()
            .iter()
            .zip(&knots)
            .all(|(a, b)| (a - b).abs() < 1e-12);
    same.then_some(line)
}

// ChVector3d and ChVector3i write the same class version in an archive.
fn corners(aabb_class: &'static str, min: Vec3, max: Vec3) -> Option<String> {
    Writer::document("aabb", |w| {
        w.version(aabb_class, 0);
        w.vector("min", min)?;
        w.vector("max", max)
    })
}

fn read_corners(text: &str, aabb_class: &'static str) -> Option<[Vec3; 2]> {
    Reader::document(text, |r, n| {
        r.version(n, aabb_class, 0)?;
        Some([r.vector(n, "min")?, r.vector(n, "max")?])
    })
}

const AABB: &str = "N6chrono6ChAABBE";
const INT_AABB: &str = "N6chrono9ChIntAABBE";

impl Aabb {
    /// The ChArchiveOutJSON document `{"aabb": {...}}` of a ChAABB. None for
    /// a non-finite corner.
    pub fn to_archive(self) -> Option<String> {
        corners(AABB, self.min, self.max)
    }

    /// Read what `to_archive` or C++ wrote.
    pub fn from_archive(text: &str) -> Option<Self> {
        let [min, max] = read_corners(text, AABB)?;
        Some(Self { min, max })
    }
}

impl IntAabb {
    /// The ChArchiveOutJSON document `{"aabb": {...}}` of a ChIntAABB.
    pub fn to_archive(self) -> Option<String> {
        let corner = |c: [i32; 3]| Vec3::new(c[0].into(), c[1].into(), c[2].into());
        corners(INT_AABB, corner(self.min), corner(self.max))
    }

    /// Read what `to_archive` or C++ wrote. None for a corner that is not an
    /// `i32`.
    pub fn from_archive(text: &str) -> Option<Self> {
        let int = |x: f64| (x.fract() == 0. && f64::from(x as i32) == x).then_some(x as i32);
        let corner = |c: Vec3| Some([int(c.x)?, int(c.y)?, int(c.z)?]);
        let [min, max] = read_corners(text, INT_AABB)?;
        Some(Self {
            min: corner(min)?,
            max: corner(max)?,
        })
    }
}
