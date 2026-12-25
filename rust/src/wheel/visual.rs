// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Spindle visualization assets of `ChWheel` (`src/chrono_vehicle/wheeled_vehicle/ChWheel.cpp`),
//! `ChTire::AddVisualizationMesh` (`ChTire.cpp`), `ChForceElementTire` and the JSON tires
//! `TMeasyTire`, `FialaTire`, `Pac89Tire`, `Pac02Tire` and `TMsimpleTire`.
//!
//! The record holds the shapes, frames and mesh file names that the C++ parts put on the spindle
//! body: a mesh file is named, never read. Lengths are in metres; frames are in spindle axes.

use super::{FialaTire, Pac02Tire, Pac89Tire, Side, TMeasyModel, TMsimpleTire, WheelSpec};
use crate::{
    collision::{CollisionModel, CollisionShape},
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    mbs_yaml::utils::VisualizationType,
    physics::contact_material::ContactMaterial,
    vehicle_json::Object,
};

/// Longest mesh file name kept from a description, in bytes.
pub const MAX_MESH_NAME: usize = 4096;

/// One visual shape on the spindle (`ChVisualShapeCylinder` or `ChVisualShapeTriangleMesh`).
#[derive(Clone, Debug, PartialEq)]
pub enum SpindleShape {
    /// Cylinder along the frame Z axis, centred at the frame origin; radius and height in metres.
    Cylinder {
        frame: Frame,
        radius: f64,
        height: f64,
    },
    /// Triangle mesh named by its vehicle data file, placed at the frame.
    Mesh { frame: Frame, file: String },
}

impl SpindleShape {
    /// The shape frame in spindle axes.
    pub fn frame(&self) -> Frame {
        match self {
            Self::Cylinder { frame, .. } | Self::Mesh { frame, .. } => *frame,
        }
    }
}

/// `utils::ChBodyGeometry::AddVisualizationCylinder` between two points: the frame of
/// `ChLineSegment::GetFrame` (Z from `a` to `b`, Y suggested as the second axis) and the length.
pub(crate) fn segment_cylinder(a: Vec3, b: Vec3, radius: f64) -> Option<SpindleShape> {
    let d = b - a;
    let height = d.dot(d).sqrt();
    let [w, u, v] = (d * height.recip()).direction_axes_as_x(Some(Vec3::Y))?;
    let frame = Frame::from_rotation_matrix((a + b) * 0.5, Matrix33::from_columns(u, v, w))?;
    Some(SpindleShape::Cylinder {
        frame,
        radius,
        height,
    })
}

/// The mesh frame of `ChWheel` and `ChTire::AddVisualizationMesh`: `QuatFromAngleZ(0)` on the
/// left and `QuatFromAngleZ(π)` on the right, at the signed offset along spindle Y.
fn mesh_frame(side: Side, offset: f64) -> Option<Frame> {
    let angle = if side == Side::Left {
        0.
    } else {
        std::f64::consts::PI
    };
    let rotation =
        Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::Z, angle)).rotation_matrix()?;
    Frame::from_rotation_matrix(Vec3::new(0., offset, 0.), rotation)
}

fn mesh_name(vis: &Object, key: &str) -> Option<String> {
    let name = vis.string(key)?;
    (name.len() <= MAX_MESH_NAME).then(|| name.to_owned())
}

/// Visualization data of a JSON wheel (`Wheel`): the rim cylinder and the optional mesh file.
#[derive(Clone, Debug, PartialEq)]
pub struct WheelVisual {
    /// `ChWheel::GetRadius` in metres.
    pub radius: f64,
    /// `ChWheel::GetWidth` in metres.
    pub width: f64,
    /// `ChWheel::GetMeshFilename`: the "Mesh Filename" entry, if any.
    pub mesh: Option<String>,
    /// The name that a model class gives the mesh shape (`ARTcar_Wheel::GetMeshName`): the port
    /// entry "Mesh Name" of [crate::vehicle_models], if any.
    pub mesh_name: Option<String>,
    /// The mesh lies in the spindle axes, without the wheel offset and the half turn of a right
    /// wheel (`ARTcar_Wheel::AddVisualizationAssets`): the port entry "Mesh In Spindle Axes", 0 or 1.
    pub mesh_in_spindle_axes: bool,
}

impl WheelVisual {
    /// Parse a Chrono `Wheel` description (`Wheel::Create`). Rejects what `WheelSpec::from_json`
    /// rejects, a non-text mesh entry and a mesh name longer than [`MAX_MESH_NAME`].
    pub fn from_json(text: &str) -> Option<Self> {
        let spec = WheelSpec::from_json(text)?;
        let part = Object::parse_tabulated(text)?;
        let mut visual = Self {
            radius: spec.radius,
            width: spec.width,
            mesh: None,
            mesh_name: None,
            mesh_in_spindle_axes: false,
        };
        if part.contains("Visualization") {
            let vis = part.object("Visualization")?;
            if vis.contains("Mesh Filename") {
                visual.mesh = Some(mesh_name(vis, "Mesh Filename")?);
            }
            if vis.contains("Mesh Name") {
                visual.mesh_name = Some(mesh_name(vis, "Mesh Name")?);
            }
            if vis.contains("Mesh In Spindle Axes") {
                visual.mesh_in_spindle_axes = match vis.number("Mesh In Spindle Axes")? {
                    0. => false,
                    1. => true,
                    _ => return None,
                };
            }
        }
        Some(visual)
    }
}

impl WheelVisual {
    /// `Generic_Wheel::Construct`: adds a collision cylinder with the radius and the width of the rim to the collision
    /// `model` of the spindle, along the spindle Y axis at the wheel `offset` in metres, mirrored for a right wheel
    /// (`ChWheel::Construct`). False, with nothing added, for an offset that is not finite.
    ///
    /// The wheel is offset along Y, but Generic_Wheel.cpp:47 (as HMMWV_Wheel.cpp and Cherokee_Wheel.cpp) puts the
    /// offset on the Z axis: a wheel with an offset of 0.1 m gets a rim shape that is 0.1 m above or below its axis.
    /// `compiled_quirks` gives that place.
    pub fn add_rim_collision(
        &self,
        model: &mut CollisionModel,
        material: Option<ContactMaterial>,
        side: Side,
        offset: f64,
        compiled_quirks: bool,
    ) -> bool {
        if !offset.is_finite() {
            return false;
        }
        let offset = if side == Side::Left { offset } else { -offset };
        let center = if compiled_quirks { Vec3::Z } else { Vec3::Y } * offset;
        let rotation = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
        CollisionShape::cylinder(material, self.radius, self.width)
            .is_some_and(|shape| model.add_shape(shape, Frame::new(center, rotation)))
    }
}

/// Visualization data of a JSON force-element tire.
#[derive(Clone, Debug, PartialEq)]
pub struct TireVisual {
    /// `ChTire::GetRadius` in metres.
    pub radius: f64,
    /// `ChForceElementTire::GetVisualizationWidth` in metres: the "Visualization" "Width" entry,
    /// else the tire width of the class (`m_width`, or `m_par.WIDTH` of `ChPac02Tire`).
    pub width: f64,
    /// Left and right mesh files, kept only when both entries are present (`m_has_mesh`).
    pub meshes: Option<[String; 2]>,
    /// `ChRigidTire::GetMeshFilename` of a contact mesh, shown for `Collision`.
    pub contact_mesh: Option<String>,
}

impl TireVisual {
    /// Parse a JSON `TMeasyTire`, `FialaTire`, `Pac89Tire`, `Pac02Tire`, `TMsimpleTire` or
    /// `RigidTire`
    /// description through its model parser. Rejects what that parser rejects, another template,
    /// a non-numeric visualization width, a non-text mesh entry and an over-long mesh name.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_json_with(text, |_| None)
    }

    /// [`TireVisual::from_json`] for a `Pac02Tire` that names a TIR file: `tir` maps the
    /// `TIR Specification File` name to the text of that file, as in [`Pac02Tire::from_json_with`].
    pub fn from_json_with(text: &str, tir: impl FnOnce(&str) -> Option<String>) -> Option<Self> {
        let part = Object::parse_tabulated(text)?;
        let (radius, width) = match part.part()? {
            ("Tire", "TMeasyTire") => {
                TMeasyModel::from_json(text).map(|t| (t.design.radius, t.design.width))?
            }
            ("Tire", "FialaTire") => {
                FialaTire::from_json(text).map(|t| (t.radius, t.patch.width))?
            }
            ("Tire", "Pac89Tire") => Pac89Tire::from_json(text).map(|t| (t.radius, t.width))?,
            ("Tire", "Pac02Tire") => Pac02Tire::from_json_with(text, false, tir)
                .map(|t| (t.unloaded_radius, t.tire_width))?,
            ("Tire", "TMsimpleTire") => {
                TMsimpleTire::from_json(text).map(|t| (t.radius, t.width))?
            }
            // The contact mesh of a rigid tire is not read, only named.
            ("Tire", "RigidTire") => (part.number("Radius")?, part.number("Width")?),
            _ => return None,
        };
        let rigid = part.part()?.1 == "RigidTire";
        let mut visual = Self {
            radius,
            width,
            meshes: None,
            contact_mesh: None,
        };
        if rigid && part.contains("Contact Mesh") {
            let mesh = part.object("Contact Mesh")?;
            visual.contact_mesh = Some(mesh_name(mesh, "Mesh Filename")?);
        }
        if part.contains("Visualization") {
            let vis = part.object("Visualization")?;
            let (left, right) = ("Mesh Filename Left", "Mesh Filename Right");
            if vis.contains(left) && vis.contains(right) {
                visual.meshes = Some([mesh_name(vis, left)?, mesh_name(vis, right)?]);
            }
            // RigidTire has no visualization width.
            if !rigid && vis.contains("Width") {
                visual.width = vis.number("Width")?;
            }
        }
        visual.width.is_finite().then_some(visual)
    }
}

/// The spindle shapes of one wheel and its tire, after `ChWheel::Initialize` with a side and an
/// offset. Each part keeps at most one shape: adding again replaces it (the C++ part appends a
/// second shape and keeps the handle of the last one only).
#[derive(Clone, Debug, PartialEq)]
pub struct SpindleVisual {
    side: Side,
    offset: f64,
    shapes: Vec<(SpindlePart, SpindleShape)>,
    tire_mesh: Option<String>,
}

/// The part that added a spindle shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpindlePart {
    Wheel,
    Tire,
}

impl SpindleVisual {
    /// `ChWheel::Initialize`: `offset` in metres along spindle Y for a left wheel, mirrored for a
    /// right wheel. Returns `None` for a non-finite offset.
    pub fn new(side: Side, offset: f64) -> Option<Self> {
        offset.is_finite().then(|| Self {
            side,
            offset: if side == Side::Left { offset } else { -offset },
            shapes: Vec::new(),
            tire_mesh: None,
        })
    }

    /// `ChWheel::GetSide`.
    pub fn side(&self) -> Side {
        self.side
    }

    /// `ChWheel::m_offset` and `ChTire::GetOffset`: the signed offset along spindle Y, in metres.
    pub fn offset(&self) -> f64 {
        self.offset
    }

    /// Shapes with the part that added each, in the order of addition (`ChBody::GetVisualModel`).
    pub fn shapes(&self) -> impl Iterator<Item = (SpindlePart, &SpindleShape)> {
        self.shapes.iter().map(|(o, s)| (*o, s))
    }

    /// `ChTire::GetMeshFilename`: the side mesh file once the tire added its mesh, else `None`.
    pub fn tire_mesh_file(&self) -> Option<&str> {
        self.tire_mesh.as_deref()
    }

    fn put(&mut self, owner: SpindlePart, shape: Option<SpindleShape>) {
        self.remove(owner);
        if let Some(shape) = shape {
            self.shapes.push((owner, shape));
        }
    }

    fn remove(&mut self, owner: SpindlePart) {
        self.shapes.retain(|(o, _)| *o != owner);
    }

    fn cylinder(&self, width: f64, radius: f64) -> Option<SpindleShape> {
        let half = width / 2.;
        segment_cylinder(
            Vec3::new(0., self.offset + half, 0.),
            Vec3::new(0., self.offset - half, 0.),
            radius,
        )
    }

    /// `ChWheel::AddVisualizationAssets`: the rim mesh for `Mesh` when the wheel names one, else
    /// a cylinder of the wheel radius and width (none when either is zero) for `Primitives`,
    /// `Collision` and a mesh-less `Mesh`; nothing for `None`.
    /// Returns `None`, leaving the shapes unchanged, for a non-finite or negative dimension.
    pub fn add_wheel(&mut self, wheel: &WheelVisual, vis: VisualizationType) -> Option<()> {
        if !(wheel.radius >= 0.
            && wheel.width >= 0.
            && wheel.radius.is_finite()
            && wheel.width.is_finite())
        {
            return None;
        }
        let shape = match (vis, &wheel.mesh) {
            (VisualizationType::None, _) => return Some(()),
            (VisualizationType::Mesh, Some(file)) => SpindleShape::Mesh {
                frame: if wheel.mesh_in_spindle_axes {
                    Frame::IDENTITY
                } else {
                    mesh_frame(self.side, self.offset)?
                },
                file: file.clone(),
            },
            _ if wheel.radius == 0. || wheel.width == 0. => return Some(()),
            _ => self.cylinder(wheel.width, wheel.radius)?,
        };
        self.put(SpindlePart::Wheel, Some(shape));
        Some(())
    }

    /// `TMeasyTire::AddVisualizationAssets` (and the other JSON tires): the side mesh for `Mesh`
    /// when both mesh files are named, else `ChForceElementTire::AddVisualizationAssets`, a
    /// cylinder of the tire radius and visualization width; nothing for `None`. A rigid tire with
    /// a contact mesh shows that mesh for `Collision`, in the spindle axes. Returns `None`,
    /// leaving the shapes unchanged, for a non-finite or non-positive dimension.
    pub fn add_tire(&mut self, tire: &TireVisual, vis: VisualizationType) -> Option<()> {
        if !(tire.radius > 0.
            && tire.width > 0.
            && tire.radius.is_finite()
            && tire.width.is_finite())
        {
            return None;
        }
        let shape = match (vis, &tire.meshes) {
            (VisualizationType::None, _) => return Some(()),
            (VisualizationType::Mesh, Some([left, right])) => {
                let file = if self.side == Side::Left { left } else { right };
                let shape = SpindleShape::Mesh {
                    frame: mesh_frame(self.side, self.offset)?,
                    file: file.clone(),
                };
                self.tire_mesh = Some(file.clone());
                shape
            }
            (VisualizationType::Collision, _) if tire.contact_mesh.is_some() => {
                SpindleShape::Mesh {
                    frame: Frame::new(Vec3::new(0., self.offset, 0.), Quat::IDENTITY),
                    file: tire.contact_mesh.clone()?,
                }
            }
            _ => self.cylinder(tire.width, tire.radius)?,
        };
        self.put(SpindlePart::Tire, Some(shape));
        Some(())
    }

    /// `ChWheel::RemoveVisualizationAssets`: removes the wheel shape only.
    pub fn remove_wheel(&mut self) {
        self.remove(SpindlePart::Wheel);
    }

    /// `TMeasyTire::RemoveVisualizationAssets` (and the other JSON tires): removes the tire
    /// mesh and cylinder only. As in C++, the mesh file name stays.
    pub fn remove_tire(&mut self) {
        self.remove(SpindlePart::Tire);
    }
}
