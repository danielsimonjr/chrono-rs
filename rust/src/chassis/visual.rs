// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The visualization and collision shapes of a chassis file, as
//! `ReadBodyGeometryJSON` keeps them in the `ChBodyGeometry` of
//! `ChRigidChassis` and `CreateVisualizationAssets` shows them.
use crate::{
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    vehicle_core::record::{
        ShapeAssets, ShapeItem, ShapeKind, MAX_NAME, MAX_PART_ITEMS, UNIT_TOLERANCE,
    },
    vehicle_json::Object,
};

/// Shapes of a RigidChassis or RigidChassisRear file. Poses are in the
/// chassis reference frame, lengths in m.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ChassisShapes {
    primitives: Vec<ShapeItem>,
    collision: Vec<ShapeItem>,
    /// Shapes of the `Contact` object, with those that have no visual form.
    contacts: usize,
    mesh: Option<String>,
}

/// The rotation of a cylinder along `axis` (`ChBodyGeometry::CylinderShape`).
fn along(axis: Vec3) -> Option<Quat> {
    let [x, y, z] = axis.normalized().direction_axes_as_x(None)?;
    let frame = Frame::from_rotation_matrix(Vec3::ZERO, Matrix33::from_columns(x, y, z))?;
    Some(frame.rotation * Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2))
}

/// One shape; None for an invalid one, Some(None) for a type that
/// `ReadBodyGeometryJSON` does not show.
fn shape(s: &Object, contact: bool) -> Option<Option<ShapeItem>> {
    let positive = |key| s.number(key).filter(|&x| x > 0.);
    let mut item = ShapeItem::default();
    let position = || s.vector("Location");
    match s.string("Type")? {
        "SPHERE" => {
            item.radius = positive("Radius")?;
            item.frame.position = position()?;
        }
        "BOX" => {
            let &[w, x, y, z] = s.numbers("Orientation")? else {
                return None;
            };
            let rotation = Quat::new(w, x, y, z);
            if (rotation.norm() - 1.).abs() > UNIT_TOLERANCE {
                return None;
            }
            item.kind = ShapeKind::Box;
            item.lengths = s.vector("Dimensions")?;
            item.frame = Frame {
                position: position()?,
                rotation,
            };
        }
        "CYLINDER" => {
            item.kind = ShapeKind::Cylinder;
            item.radius = positive("Radius")?;
            item.height = positive("Length")?;
            item.frame = Frame::new(position()?, along(s.vector("Axis")?)?);
        }
        // The C++ visual shape ignores the location of the mesh.
        "MESH" if contact => item.kind = ShapeKind::Trimesh,
        _ => return Some(None),
    }
    Some(Some(item))
}

/// Shapes in the order of `CreateVisualizationAssets`: spheres, boxes,
/// cylinders, meshes.
fn shapes(list: &[Object], contact: bool) -> Option<Vec<ShapeItem>> {
    if list.len() > MAX_PART_ITEMS {
        return None;
    }
    let all = list
        .iter()
        .map(|s| shape(s, contact))
        .collect::<Option<Vec<_>>>()?;
    let mut all: Vec<_> = all.into_iter().flatten().collect();
    all.sort_by_key(|s| match s.kind {
        ShapeKind::Sphere => 0,
        ShapeKind::Box => 1,
        ShapeKind::Cylinder => 2,
        _ => 3,
    });
    Some(all)
}

impl ChassisShapes {
    /// Read `Contact` and `Visualization` of a chassis file. None for a file
    /// that is not a chassis, a shape without its numbers or without a unit
    /// quaternion, a radius or length
    /// that is not positive or more than [MAX_PART_ITEMS] shapes of one list.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_vehicle(text)?;
        let ("Chassis" | "ChassisRear", "RigidChassis" | "RigidChassisRear") = root.part()? else {
            return None;
        };
        let mut out = Self::default();
        if root.contains("Contact") {
            let list = root.object("Contact")?.objects("Shapes")?;
            out.contacts = list.len();
            out.collision = shapes(list, true)?;
        }
        if root.contains("Visualization") {
            let vis = root.object("Visualization")?;
            if vis.contains("Mesh") {
                let name = vis.string("Mesh")?;
                (name.len() <= MAX_NAME).then(|| out.mesh = Some(name.to_owned()))?;
            }
            if vis.contains("Primitives") {
                out.primitives = shapes(vis.objects("Primitives")?, false)?;
            }
        }
        Some(out)
    }

    /// `ChRigidChassis::HasCollision`.
    pub fn has_collision(&self) -> bool {
        self.contacts > 0
    }

    /// `ChRigidChassis::HasPrimitives`: visualization primitives.
    pub fn has_primitives(&self) -> bool {
        !self.primitives.is_empty()
    }

    /// `ChRigidChassis::HasMesh`: a visualization mesh.
    pub fn has_mesh(&self) -> bool {
        self.mesh.is_some()
    }

    /// `ChRigidChassis::GetMeshFilename`, relative to the data directory.
    pub fn mesh_filename(&self) -> Option<&str> {
        self.mesh.as_deref()
    }

    /// `ChRigidChassis::AddVisualizationAssets` per visualization type, for
    /// the body of a [crate::vehicle_core::record::PartRecord]. The mesh
    /// shape has the file name without directory and extension; without a
    /// mesh file the type MESH shows the primitives.
    pub fn assets(&self) -> ShapeAssets {
        let mesh = match self.mesh_filename() {
            Some(file) => {
                let name = file.rsplit(['/', '\\']).next().unwrap_or(file);
                let stem = match name.rfind('.') {
                    Some(dot) if dot > 0 => &name[..dot],
                    _ => name,
                };
                vec![ShapeItem {
                    kind: ShapeKind::Trimesh,
                    name: Some(stem.to_owned()),
                    ..ShapeItem::default()
                }]
            }
            None => self.primitives.clone(),
        };
        ShapeAssets {
            primitives: self.primitives.clone(),
            mesh,
            collision: self.collision.clone(),
        }
    }
}
