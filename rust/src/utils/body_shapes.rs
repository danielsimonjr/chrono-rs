use crate::{
    assets::{
        point_point::PointPointShape,
        shape::{LineShape, TriangleMeshShape},
        Material,
    },
    collision::CollisionModel,
    math::Frame,
    render::model::Shape,
};

/// The geometry of a visual shape.
#[derive(Clone, Debug)]
pub enum VisualGeometry {
    /// A primitive `ChVisualShape`.
    Primitive(Shape),
    /// `ChVisualShapeTriangleMesh`.
    Mesh(TriangleMeshShape),
    /// `ChVisualShapeLine`.
    Line(LineShape),
    /// `ChVisualShapeSegment` or `ChVisualShapeSpring` of a link.
    PointPoint(PointPointShape),
}

impl VisualGeometry {
    /// `ChVisualShape::GetTypeAsString`; a segment and a spring are lines.
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::Primitive(shape) => shape.type_name(),
            Self::Mesh(_) => "TRIANGLEMESH",
            Self::Line(_) | Self::PointPoint(_) => "LINE",
        }
    }
}

/// `ChVisualShapeInstance`: a visual shape placed by a frame in its model.
#[derive(Clone, Debug)]
pub struct VisualShape {
    pub geometry: VisualGeometry,
    /// The visual material; None where C++ adds none.
    pub material: Option<Material>,
    pub frame: Frame,
    pub wireframe: bool,
}

/// The shapes that the functions of `chrono/utils` attach to a `ChBody`:
/// its collision model and its visual model.
#[derive(Clone, Debug, Default)]
pub struct BodyShapes {
    pub collision: CollisionModel,
    pub visuals: Vec<VisualShape>,
}
