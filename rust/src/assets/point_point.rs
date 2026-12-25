//! ChVisualShapePointPoint and its kinds ChVisualShapeSegment and ChVisualShapeSpring, and
//! ChVisualShapeRotSpring: line shapes whose geometry follows the end points of a link. The
//! caller passes the absolute end points (or the RSDA angle) at each update, where C++ reads
//! them from the link; the line geometry is kept as straight segments in the frame of the
//! shape, ready for a line renderer. Lengths are in m, angles in rad. Rejected input returns
//! None and leaves the shape unchanged.
use super::shape::{LineShape, ShapeLine};
use crate::{
    geometry::AnyGeometry,
    line_path::{LinePath, Piece},
    math::{Frame, Quat, Vec3},
    render::camera::rotational_spring,
};

/// Most segments of a spring or rotational spring line.
pub const MAX_RESOLUTION: usize = 1 << 18;

/// The kind of a [PointPointShape].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PointPointKind {
    /// ChVisualShapeSegment: one segment between the end points.
    Segment,
    /// ChVisualShapeSpring: a helix of `resolution` segments with `turns` turns of radius
    /// `radius` about the line between the end points.
    Spring {
        radius: f64,
        resolution: usize,
        turns: f64,
        /// SetGeometryUpdatesDisabled: keep the line geometry when the end points move.
        updates_disabled: bool,
    },
}

/// ChVisualShapePointPoint: a mutable line shape between two moving points.
#[derive(Clone, Debug)]
pub struct PointPointShape {
    /// The ChVisualShapeLine base: thickness, render points, name and materials.
    pub line: LineShape,
    kind: PointPointKind,
    point1: Vec3,
    point2: Vec3,
    segments: Vec<[Vec3; 2]>,
}

/// The line geometry of the C++ base before the first update: a zero-length segment at
/// the origin.
fn initial_segments() -> Vec<[Vec3; 2]> {
    vec![[Vec3::ZERO; 2]]
}

/// A ChLine for `segments`: one segment, a path of segments, or None when there is none.
fn line_of(segments: &[[Vec3; 2]]) -> Option<ShapeLine> {
    let pieces: Vec<_> = segments
        .iter()
        .map(|&[start, end]| (Piece::Segment { start, end }, 1.))
        .collect();
    match pieces.as_slice() {
        [] => None,
        [(piece, _)] => Some(ShapeLine::from(*piece)),
        _ => ShapeLine::new(AnyGeometry::Path(
            Some(LinePath::new(pieces, false)?),
            false,
        )),
    }
}

impl PointPointShape {
    fn with_kind(kind: PointPointKind) -> Self {
        let mut line = LineShape::default();
        // ChVisualShapePointPoint(): SetMutable(true).
        line.properties.set_mutable(true);
        Self {
            line,
            kind,
            point1: Vec3::ZERO,
            point2: Vec3::ZERO,
            segments: initial_segments(),
        }
    }

    /// ChVisualShapeSegment().
    pub fn segment() -> Self {
        Self::with_kind(PointPointKind::Segment)
    }

    /// ChVisualShapeSpring(radius, resolution, turns); C++ defaults 0.05, 65 and 5. None for a
    /// radius or a number of turns that is not finite and for a resolution above
    /// [MAX_RESOLUTION].
    pub fn spring(radius: f64, resolution: usize, turns: f64) -> Option<Self> {
        (radius.is_finite() && turns.is_finite() && resolution <= MAX_RESOLUTION).then(|| {
            Self::with_kind(PointPointKind::Spring {
                radius,
                resolution,
                turns,
                updates_disabled: false,
            })
        })
    }

    /// The kind and its parameters.
    pub fn kind(&self) -> PointPointKind {
        self.kind
    }

    /// GetRadius of a spring.
    pub fn radius(&self) -> Option<f64> {
        match self.kind {
            PointPointKind::Spring { radius, .. } => Some(radius),
            PointPointKind::Segment => None,
        }
    }

    /// GetResolution of a spring.
    pub fn resolution(&self) -> Option<usize> {
        match self.kind {
            PointPointKind::Spring { resolution, .. } => Some(resolution),
            PointPointKind::Segment => None,
        }
    }

    /// GetTurns of a spring.
    pub fn turns(&self) -> Option<f64> {
        match self.kind {
            PointPointKind::Spring { turns, .. } => Some(turns),
            PointPointKind::Segment => None,
        }
    }

    /// SetGeometryUpdatesDisabled of a spring. None for a segment, which has no such switch.
    pub fn set_geometry_updates_disabled(&mut self, disable: bool) -> Option<()> {
        match &mut self.kind {
            PointPointKind::Spring {
                updates_disabled, ..
            } => {
                *updates_disabled = disable;
                Some(())
            }
            PointPointKind::Segment => None,
        }
    }

    /// GetPoint1Abs: the first end point of the last update, in world coordinates.
    pub fn point1_abs(&self) -> Vec3 {
        self.point1
    }

    /// GetPoint2Abs.
    pub fn point2_abs(&self) -> Vec3 {
        self.point2
    }

    /// The line geometry as segments in the frame of the shape.
    pub fn segments(&self) -> &[[Vec3; 2]] {
        &self.segments
    }

    /// GetLineGeometry: None for a spring of zero resolution, whose C++ path is empty.
    pub fn line_geometry(&self) -> Option<ShapeLine> {
        line_of(&self.segments)
    }

    /// Update(updater, frame): store the absolute end points that C++ reads from the link and
    /// rebuild the line geometry in `frame`, the frame of the visual model. A spring with
    /// geometry updates disabled keeps its line. None for non-finite input and for a line whose
    /// points overflow.
    pub fn update(&mut self, point1: Vec3, point2: Vec3, frame: Frame) -> Option<()> {
        let finite = point1.is_finite()
            && point2.is_finite()
            && frame.position.is_finite()
            && frame.rotation.is_finite();
        if !finite {
            return None;
        }
        let (a, b) = (
            frame.inverse_transform_point(point1),
            frame.inverse_transform_point(point2),
        );
        let segments = match self.kind {
            PointPointKind::Segment => Some(finite_line(vec![[a, b]])?),
            PointPointKind::Spring {
                updates_disabled: true,
                ..
            } => None,
            PointPointKind::Spring {
                radius,
                resolution,
                turns,
                ..
            } => Some(helix(a, b, radius, resolution, turns)?),
        };
        self.point1 = point1;
        self.point2 = point2;
        if let Some(segments) = segments {
            self.segments = segments;
        }
        Some(())
    }
}

/// UpdateLineGeometry of ChVisualShapeSpring, after irrlicht::tools::drawSpring: a helix
/// along the X axis of `SetFromAxisX(b - a, Y)` placed at `a`.
fn helix(a: Vec3, b: Vec3, radius: f64, resolution: usize, turns: f64) -> Option<Vec<[Vec3; 2]>> {
    let dist = b - a;
    let length = dist.norm();
    let [x, y, z] = dist.direction_axes_as_x(Some(Vec3::Y))?;
    let frame = Frame::new(a, Quat::from_axes(x, y, z));
    let mut segments = Vec::with_capacity(resolution);
    let (mut phase_a, mut height_a) = (0_f64, 0_f64);
    for iu in 1..=resolution {
        let fraction = iu as f64 / resolution as f64;
        let phase_b = turns * std::f64::consts::TAU * fraction;
        let height_b = length * fraction;
        let v1 = Vec3::new(height_a, radius * phase_a.cos(), radius * phase_a.sin());
        let v2 = Vec3::new(height_b, radius * phase_b.cos(), radius * phase_b.sin());
        segments.push([frame.transform_point(v1), frame.transform_point(v2)]);
        (phase_a, height_a) = (phase_b, height_b);
    }
    finite_line(segments)
}

/// The segments, or None when a point overflowed.
fn finite_line(segments: Vec<[Vec3; 2]>) -> Option<Vec<[Vec3; 2]>> {
    let ok = segments.iter().flatten().all(|p| p.is_finite());
    ok.then_some(segments)
}

/// ChVisualShapeRotSpring: a planar spiral in the XY plane of the RSDA frame on body 1, which
/// turns by the RSDA angle and shrinks by a tenth of the radius per turn.
#[derive(Clone, Debug)]
pub struct RotSpringShape {
    /// The ChVisualShapeLine base.
    pub line: LineShape,
    radius: f64,
    resolution: usize,
    segments: Vec<[Vec3; 2]>,
}

impl RotSpringShape {
    /// ChVisualShapeRotSpring(radius, resolution); C++ default resolution 65. None for a
    /// radius that is not finite and a resolution above [MAX_RESOLUTION].
    pub fn new(radius: f64, resolution: usize) -> Option<Self> {
        (radius.is_finite() && resolution <= MAX_RESOLUTION).then(|| Self {
            line: LineShape::default(),
            radius,
            resolution,
            segments: initial_segments(),
        })
    }

    /// The radius of the spiral at angle zero.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The number of segments of the spiral.
    pub fn resolution(&self) -> usize {
        self.resolution
    }

    /// The line geometry as segments in the RSDA frame.
    pub fn segments(&self) -> &[[Vec3; 2]] {
        &self.segments
    }

    /// GetLineGeometry: None for zero resolution, whose C++ path is empty.
    pub fn line_geometry(&self) -> Option<ShapeLine> {
        line_of(&self.segments)
    }

    /// Update(rsda, frame) with the angle that C++ reads from ChLinkRSDA::GetAngle. None for a
    /// non-finite angle and for a spiral whose points overflow.
    pub fn update(&mut self, angle: f64) -> Option<()> {
        if !angle.is_finite() {
            return None;
        }
        self.segments = if self.resolution == 0 {
            Vec::new()
        } else {
            let points = rotational_spring(self.radius, [0., angle], self.resolution);
            finite_line(points.windows(2).map(|w| [w[0], w[1]]).collect())?
        };
        Some(())
    }
}
