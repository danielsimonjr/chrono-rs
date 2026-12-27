// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The contact shapes of the model classes: `X_Chassis(name, fixed, collision_type)` of the wheeled vehicles and the
//! contact meshes of the rigid tires.
//!
//! The table names the Wavefront files of the hulls and meshes by their path in `data/vehicle`; the caller gives
//! their texts. A [System](crate::physics::System) does not detect the contacts of these models: the caller does.
use crate::{
    collision::model::{CollisionModel, ModelDefaults},
    math::{Frame, Quat, Vec3},
    physics::contact_material::{ContactMaterialData, ContactMethod},
    surface::ConnectedAsset,
    utils::body_geometry::{BodyGeometry, BoxShape, ConvexHullsShape, TrimeshShape},
    vehicle_core::collision_family,
    wheel::RigidTire,
};

use super::wrapper::{ChassisCollision, ModelError};

/// Bytes of a Wavefront file that the models take. The largest file of the vehicle data that they name has 0.8 MB.
pub const MAX_FILE_TEXT: usize = 1 << 21;

const TABLE: &str = include_str!("contact-shapes.tsv");

/// The values of the rows of `class` and `kind`.
fn rows(class: &str, kind: &str) -> impl Iterator<Item = &'static str> {
    let key = format!("{class}\t{kind}\t");
    TABLE.lines().filter_map(move |l| l.strip_prefix(&key))
}

/// The shapes of a chassis class for a collision type.
#[derive(Clone, Debug, PartialEq)]
pub struct ChassisContact {
    pub material: ContactMaterialData,
    /// Center, rotation and side lengths (m) in the chassis reference frame.
    pub boxes: Vec<(Frame, Vec3)>,
    /// The Wavefront file of the hulls or the mesh.
    pub file: Option<&'static str>,
    /// The sweep radius of the mesh in m; None for hulls.
    pub sweep_radius: Option<f64>,
}

impl ChassisContact {
    /// `ChBodyGeometry::HasCollision`.
    pub fn has_collision(&self) -> bool {
        !self.boxes.is_empty() || self.file.is_some()
    }
}

/// The contact shapes that the constructor of the chassis class `class` (for example `"HMMWV_Chassis"`) makes for
/// `collision`, or None for another class.
///
/// `Duro_Chassis`, `mrole_Chassis` and `Kraz_trailer_Chassis` have boxes for every type. The documented type NONE has
/// no contact shapes; `Duro_Chassis.cpp:74`, `mrole_Chassis.cpp:97` and `Kraz_trailer_Chassis.cpp` add their boxes
/// before they look at the type, and so does `compiled_quirks`.
pub fn chassis_contact(
    class: &str,
    collision: ChassisCollision,
    compiled_quirks: bool,
) -> Option<ChassisContact> {
    let [mu, cr, young, poisson, kn, gn, kt, gt] =
        super::numbers(rows(class, "material").next()?)?[..]
    else {
        return None;
    };
    let mut out = ChassisContact {
        // The table holds the single precision values of ChContactMaterialData.
        material: ContactMaterialData {
            mu: mu as f32,
            cr: cr as f32,
            young: young as f32,
            poisson: poisson as f32,
            kn: kn as f32,
            gn: gn as f32,
            kt: kt as f32,
            gt: gt as f32,
        },
        boxes: Vec::new(),
        file: None,
        sweep_radius: None,
    };
    let kind = match collision {
        ChassisCollision::None if !compiled_quirks => return Some(out),
        ChassisCollision::None => "none",
        ChassisCollision::Primitives => "primitives",
        ChassisCollision::Hulls => "hulls",
        ChassisCollision::Mesh => "mesh",
    };
    for row in rows(class, kind) {
        if let Some(v) = super::numbers(row) {
            let [x, y, z, e0, e1, e2, e3, a, b, c] = v[..] else {
                return None;
            };
            let frame = Frame {
                position: Vec3::new(x, y, z),
                rotation: Quat::new(e0, e1, e2, e3),
            };
            out.boxes.push((frame, Vec3::new(a, b, c)));
        } else if let Some((file, radius)) = row.split_once(',') {
            out.file = Some(file);
            out.sweep_radius = Some(radius.parse().ok()?);
        } else {
            out.file = Some(row);
        }
    }
    Some(out)
}

/// The Wavefront file of the contact mesh of a rigid tire class constructed with `use_mesh` (`ChRigidTire::
/// SetMeshFilename`) and its sweep radius in m. None for a class that has a cylinder all the same (`ARTcar_RigidTire`)
/// and for any other class.
pub fn tire_contact_mesh(class: &str) -> Option<(&'static str, f64)> {
    let (file, radius) = rows(class, "tire").next()?.split_once(',')?;
    Some((file, radius.parse().ok()?))
}

/// The text of `file`, which the caller gives.
pub(super) fn read_file(
    files: &dyn Fn(&str) -> Option<String>,
    file: &'static str,
) -> Result<String, ModelError> {
    let text = files(file).ok_or(ModelError::MissingFile(file))?;
    if text.len() > MAX_FILE_TEXT {
        return Err(ModelError::Invalid);
    }
    Ok(text)
}

/// The collision model that the chassis class `class` gives its body in a system of `method`, in the chassis
/// reference frame and in the chassis family 0, which collides with every family. None without contact shapes.
/// `files` returns the text of a Wavefront file by its path in `data/vehicle`.
///
/// [ModelError::MissingFile] when `files` does not know the file of the hulls or the mesh, [ModelError::Invalid] for
/// another class, for more than [MAX_FILE_TEXT] bytes and for a file without faces.
pub fn chassis_collision_model(
    class: &str,
    collision: ChassisCollision,
    method: ContactMethod,
    files: &dyn Fn(&str) -> Option<String>,
    compiled_quirks: bool,
) -> Result<Option<CollisionModel>, ModelError> {
    let bad = ModelError::Invalid;
    let contact = chassis_contact(class, collision, compiled_quirks).ok_or(bad)?;
    if !contact.has_collision() {
        return Ok(None);
    }
    let mut geometry = BodyGeometry {
        materials: vec![contact.material],
        ..BodyGeometry::default()
    };
    for (frame, lengths) in &contact.boxes {
        let shape = BoxShape::new(frame.position, frame.rotation, *lengths, 0);
        geometry.coll_boxes.push(shape);
    }
    if let Some(file) = contact.file {
        let text = read_file(files, file)?;
        let (o, q) = (Vec3::ZERO, Quat::IDENTITY);
        match contact.sweep_radius {
            Some(radius) => {
                let mesh = RigidTire::contact_surface(&text).ok_or(bad)?;
                let mesh = ConnectedAsset::from_mesh(mesh);
                let mesh = TrimeshShape::new(o, q, &mesh, o, 1., radius, 0);
                geometry.coll_meshes.push(mesh.ok_or(bad)?);
            }
            None => {
                let hulls = ConvexHullsShape::from_wavefront(&text, 0);
                let hulls = hulls.filter(|h| !h.hulls.is_empty());
                geometry.coll_hulls.push(hulls.ok_or(bad)?);
            }
        }
    }
    let mut model = ModelDefaults::for_system(method).model();
    let family = i32::from(collision_family::CHASSIS);
    geometry
        .create_collision_shapes(&mut model, Frame::IDENTITY, family, method)
        .ok_or(bad)?;
    Ok(Some(model))
}

#[cfg(test)]
mod tests {
    use super::*;

    const NO_FILES: &dyn Fn(&str) -> Option<String> = &|_| None;

    #[test]
    fn missing_and_invalid_files_are_refused() {
        let model = |collision, files: &dyn Fn(&str) -> Option<String>| {
            let nsc = ContactMethod::Nsc;
            chassis_collision_model("HMMWV_Chassis", collision, nsc, files, false).map(|_| ())
        };
        let file = "hmmwv/hmmwv_chassis_col.obj";
        for collision in [ChassisCollision::Hulls, ChassisCollision::Mesh] {
            let refused = Err(ModelError::MissingFile(file));
            assert_eq!(model(collision, NO_FILES), refused);
            let triangle = "o a\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
            for (text, ok) in [
                (triangle.to_owned(), true),
                ("v 0 0 0\n".to_owned(), false),
                ("v 0 0 x\nf 1 1 1\n".to_owned(), false),
                (format!("{triangle}{}", "#".repeat(MAX_FILE_TEXT)), false),
            ] {
                let given = model(collision, &|name| {
                    assert_eq!(name, file);
                    Some(text.clone())
                });
                assert_eq!(given.is_ok(), ok, "{collision:?} {}", text.len());
            }
        }
        for class in ["", "HMMWV_Wheel", "HMMWV_RigidTire", "HMMWV"] {
            let none = ChassisCollision::None;
            assert_eq!(chassis_contact(class, none, true), None);
        }
        assert_eq!(tire_contact_mesh("ARTcar_RigidTire"), None);
        assert_eq!(tire_contact_mesh("HMMWV_Chassis"), None);
    }

    /// Every row of the table is read: a chassis class has its material and shapes, a tire its file.
    #[test]
    fn every_row_of_the_table_is_read() {
        let mut rest = TABLE.lines().count();
        let mut classes: Vec<&str> = TABLE
            .lines()
            .map(|l| l.split('\t').next().unwrap())
            .collect();
        classes.dedup();
        for class in classes {
            assert!(super::super::json(class).is_some(), "{class}");
            if tire_contact_mesh(class).is_some() {
                rest -= 1;
                continue;
            }
            rest -= 1;
            use ChassisCollision as C;
            for collision in [C::None, C::Primitives, C::Hulls, C::Mesh] {
                let c = chassis_contact(class, collision, true).unwrap();
                rest -= c.boxes.len() + usize::from(c.file.is_some());
            }
            assert!(!chassis_contact(class, C::None, false)
                .unwrap()
                .has_collision());
        }
        assert_eq!(rest, 0);
    }
}
