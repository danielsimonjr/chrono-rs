//! ChNVDBVolume and ChNVDBShape: a body whose visual shape is the bounding
//! box of a volume that a sensor renders.
use crate::{
    geometry::{
        archive::{Reader, Writer},
        AnyGeometry, Cuboid,
    },
    math::Vec3,
    physics::Body,
};

const SHAPE: &str = "N6chrono6sensor11ChNVDBShapeE";
const BASE: &str = "N6chrono13ChVisualShapeE";
const BOX: &str = "ChBox";

/// `ChNVDBShape`: the box around a volume, with the flags of its visual
/// shape. The default has a box of zero size.
#[derive(Clone, Debug, PartialEq)]
pub struct VolumeShape {
    pub visible: bool,
    pub mutable: bool,
    pub double_faced: bool,
    /// `GetBoxGeometry`, or None for the box of zero size.
    pub geometry: Option<Cuboid>,
}

impl Default for VolumeShape {
    fn default() -> Self {
        Self {
            visible: true,
            mutable: false,
            double_faced: false,
            geometry: None,
        }
    }
}

impl VolumeShape {
    /// The shape of a box.
    pub fn new(geometry: Cuboid) -> Self {
        Self {
            geometry: Some(geometry),
            ..Self::default()
        }
    }

    /// `ArchiveOut` in a ChArchiveOutJSON document `{"shape": {...}}`. The
    /// shape has no material of its own, so `material_list` is empty.
    pub fn to_archive(&self) -> Option<String> {
        Writer::document("shape", |w| {
            w.version(SHAPE, 0);
            w.version(BASE, 0);
            w.raw("is_visible", self.visible);
            w.raw("is_mutable", self.mutable);
            w.raw("is_double_faced", self.double_faced);
            w.objects("material_list", &[(); 0], |_, _| None)?;
            w.object("gbox", |w| AnyGeometry::Box(self.geometry).write(w))
        })
    }

    /// `ArchiveIn` of what [Self::to_archive] or C++ wrote. None for
    /// malformed text, unknown fields and a list with materials.
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::document(text, |r, n| {
            r.version(n, SHAPE, 0)?;
            r.version(n, BASE, 0)?;
            n.nodes("material_list")?.is_empty().then_some(())?;
            Some(Self {
                visible: n.boolean("is_visible")?,
                mutable: n.boolean("is_mutable")?,
                double_faced: n.boolean("is_double_faced")?,
                geometry: r.object(n, "gbox", |r, n| match AnyGeometry::read(r, n, BOX)? {
                    AnyGeometry::Box(geometry) => Some(geometry),
                    _ => None,
                })?,
            })
        })
    }
}

/// `ChNVDBVolume`: a body at the origin with the mass and the inertia of a
/// homogeneous box.
#[derive(Clone, Debug)]
pub struct Volume {
    pub body: Body,
    /// The visual shape, unless the constructor got `visualize = false`.
    pub shape: Option<VolumeShape>,
}

impl Volume {
    /// `SetupBody` with the side lengths in metres and the density in kg/m³.
    /// None unless all of them are positive and finite; the C++ takes any
    /// value. The box is no collision shape.
    pub fn new(lengths: Vec3, density: f64, visualize: bool) -> Option<Self> {
        let geometry = Cuboid::new(lengths)?;
        let mass = density * (lengths.x * lengths.y * lengths.z);
        let mut body = Body::cuboid(mass, Vec3::ZERO, lengths).ok()?;
        body.cuboid = None;
        Some(Self {
            body,
            shape: visualize.then(|| VolumeShape::new(geometry)),
        })
    }
}
