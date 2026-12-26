// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The visualization shapes of a wrapper vehicle: `SetChassisVisualizationType`, `SetSuspensionVisualizationType`,
//! `SetSteeringVisualizationType`, `SetWheelVisualizationType` and `SetTireVisualizationType` of the wrapper classes,
//! which `ChVehicle` and `ChWheeledVehicle` pass on to every part.
use super::{ChassisCollision, Manifest, ModelError, VehicleModel};
use crate::{
    axle::{VisualBox, VisualCylinder, VisualLink},
    chassis::ChassisShapes,
    math::{Frame, Quat},
    mbs_yaml::utils::VisualizationType,
    physics::System,
    steering::Subsystem,
    vehicle_core::record::{ShapeItem, ShapeKind},
    vehicle_json::Object,
    vehicle_models::{
        contact::{chassis_contact, ChassisContact},
        trucks::RollStabilizer,
    },
    wheel::{
        segment_cylinder, Side, SpindlePart, SpindleShape, SpindleVisual, TireVisual, WheelVisual,
    },
    wheeled::{Steering, SteeringSpec, SuspensionSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

/// The visualization type of each group of parts, all `NONE` after `Initialize`. Wheels, tires and chassis have the
/// four types; the suspensions and steering mechanisms draw the same primitives for every type but `NONE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VehicleVisualization {
    pub chassis: VisualizationType,
    /// `SetChassisRearVisualizationType` of the LMTV and the MTV; no effect on a vehicle with one chassis.
    pub chassis_rear: VisualizationType,
    /// `SetSubchassisVisualizationType` of the MTV: the walking beams, with the same shapes for every type but `NONE`;
    /// no effect on a vehicle without them.
    pub subchassis: VisualizationType,
    pub suspension: VisualizationType,
    pub steering: VisualizationType,
    pub wheel: VisualizationType,
    pub tire: VisualizationType,
}

impl Default for VehicleVisualization {
    fn default() -> Self {
        let none = VisualizationType::None;
        Self {
            chassis: none,
            chassis_rear: none,
            subchassis: none,
            suspension: none,
            steering: none,
            wheel: none,
            tire: none,
        }
    }
}

/// The group of parts that a shape belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VehiclePart {
    Chassis,
    Suspension,
    Steering,
    Wheel,
    Tire,
    ChassisRear,
    /// The arms of the anti-roll bars and the roll stabilizer of the Duro, which show for every type.
    AntirollBar,
    /// The walking beams of the MTV.
    Subchassis,
}

/// A shape on a body of the [System]: a sphere, box, cylinder or triangle mesh. Its frame is in body axes from the
/// center of mass, for the chassis in the chassis reference frame. The name of a mesh is its file in the vehicle data
/// folder.
#[derive(Clone, Debug, PartialEq)]
pub struct VehicleShape {
    pub part: VehiclePart,
    pub body: usize,
    pub item: ShapeItem,
}

/// The shapes of a vehicle: those on bodies and the springs and segments along links.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VehicleShapes {
    pub bodies: Vec<VehicleShape>,
    pub links: Vec<(VehiclePart, VisualLink)>,
}

impl VehicleShapes {
    fn push(&mut self, part: VehiclePart, body: usize, item: ShapeItem) {
        self.bodies.push(VehicleShape { part, body, item });
    }

    fn cylinders(&mut self, part: VehiclePart, list: &[VisualCylinder]) -> Option<()> {
        for c in list {
            let shape = segment_cylinder(c.ends[0], c.ends[1], c.radius)?;
            self.push(part, c.body, spindle_item(shape));
        }
        Some(())
    }

    fn boxes(&mut self, part: VehiclePart, list: &[VisualBox]) {
        for b in list {
            let item = ShapeItem {
                kind: ShapeKind::Box,
                frame: b.frame,
                lengths: b.size,
                ..ShapeItem::default()
            };
            self.push(part, b.body, item);
        }
    }
}

fn spindle_item(shape: SpindleShape) -> ShapeItem {
    match shape {
        SpindleShape::Cylinder {
            frame,
            radius,
            height,
        } => ShapeItem {
            kind: ShapeKind::Cylinder,
            frame,
            radius,
            height,
            ..ShapeItem::default()
        },
        SpindleShape::Mesh { frame, file } => ShapeItem {
            kind: ShapeKind::Trimesh,
            frame,
            name: Some(file),
            ..ShapeItem::default()
        },
    }
}

/// The shapes of a chassis class for a visualization type (`ChRigidChassis::AddVisualizationAssets`). `COLLISION`
/// shows the contact shapes of the class, the hulls of a file as one mesh of that name; without contact shapes it
/// falls back on the mesh file, then on the primitives (ChBodyGeometry.h:162-171). The compiled class shows no hulls
/// and nothing without contact shapes (ChBodyGeometry.cpp, CreateVisualizationAssets).
fn chassis_items(
    text: &str,
    vis: VisualizationType,
    contact: &ChassisContact,
    compiled_quirks: bool,
) -> Option<Vec<ShapeItem>> {
    let shapes = ChassisShapes::from_json(text)?;
    let mesh = |file: &str| ShapeItem {
        kind: ShapeKind::Trimesh,
        name: Some(file.to_owned()),
        ..ShapeItem::default()
    };
    let assets = shapes.assets();
    Some(match vis {
        VisualizationType::None => Vec::new(),
        VisualizationType::Primitives => assets.primitives,
        VisualizationType::Collision if compiled_quirks || contact.has_collision() => {
            let boxes = contact.boxes.iter().map(|&(frame, lengths)| ShapeItem {
                kind: ShapeKind::Box,
                frame,
                lengths,
                ..ShapeItem::default()
            });
            let hulls = contact.sweep_radius.is_none();
            let file = contact.file.filter(|_| !(hulls && compiled_quirks));
            boxes.chain(file.map(mesh)).collect()
        }
        _ => match shapes.mesh_filename() {
            Some(file) => vec![mesh(file)],
            None => assets.primitives,
        },
    })
}

/// The rims of an axle entry of a manifest, each with its side and offset: left and right, or the inside pair and
/// then the outside pair (`ChAxle::Initialize`).
pub(super) fn rims(axle: &Object) -> Option<Vec<(&str, Side, f64)>> {
    let file = |key: &str| axle.string(key);
    let (l, r) = (Side::Left, Side::Right);
    if !axle.contains("Wheel Separation") {
        return Some(vec![
            (file("Left Wheel Input File")?, l, 0.),
            (file("Right Wheel Input File")?, r, 0.),
        ]);
    }
    let half = 0.5 * axle.number("Wheel Separation")?;
    Some(vec![
        (file("Left Inside Wheel Input File")?, l, -half),
        (file("Right Inside Wheel Input File")?, r, -half),
        (file("Left Outside Wheel Input File")?, l, half),
        (file("Right Outside Wheel Input File")?, r, half),
    ])
}

impl VehicleModel {
    /// The shapes that the vehicle shows after `Initialize` and one `Set*VisualizationType` call per group, in the
    /// order chassis, walking beams, suspensions, steering mechanisms, anti-roll bars, then wheels and tires, each from the front axle.
    /// The anti-roll bars show for every type, as their classes draw them once in `Initialize`. `car` is the
    /// vehicle that [Self::initialize_in] built in `world` with these options. The points of the suspensions and
    /// steering mechanisms are fixed to the bodies at their current poses, as in C++: call it before the first step.
    ///
    /// The shapes come from the descriptions of the parts. `MESH` shows the cylinder of a rim or tire that names no
    /// mesh file, but no rim of the Gator (Gator.cpp:182). [ModelError::Invalid] for a vehicle of other options or
    /// another world.
    pub fn visual_shapes(
        &self,
        world: &System,
        car: &WheeledVehicle,
        types: VehicleVisualization,
    ) -> Result<VehicleShapes, ModelError> {
        use VisualizationType as V;
        let bad = ModelError::Invalid;
        let parts = self.parts()?;
        let edits = self.edits(parts.vehicle);
        let (text, _) = super::super::compiled_vehicle(parts.vehicle, false, &edits).ok_or(bad)?;
        let files = super::super::compiled_input_files(parts.vehicle, false, &edits).ok_or(bad)?;
        let catalog: BTreeMap<_, _> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
        let manifest = Manifest::read(&text, &catalog).ok_or(bad)?;
        let object = Object::parse_vehicle(&text).ok_or(bad)?;
        let origin = self.options.init_position;
        let mut out = VehicleShapes::default();

        let quirks = self.compiled_quirks;
        for (path, class) in super::super::chassis_classes(parts.vehicle) {
            let front = path == "Chassis|Input File";
            let (part, vis, body, collision) = if front {
                let body = car.car.chassis.body;
                let collision = self.options.chassis_collision;
                (VehiclePart::Chassis, types.chassis, body, collision)
            } else {
                let body = car.car.rear_chassis.as_ref().ok_or(bad)?.body;
                let part = VehiclePart::ChassisRear;
                (part, types.chassis_rear, body, ChassisCollision::None)
            };
            if vis == V::None {
                continue;
            }
            world.body(body).ok_or(bad)?;
            let text = catalog.get(class).ok_or(bad)?;
            let contact = chassis_contact(class, collision, quirks).ok_or(bad)?;
            for item in chassis_items(text, vis, &contact, quirks).ok_or(bad)? {
                out.push(part, body, item);
            }
        }

        if let Some((spec, location)) = manifest.balancer() {
            let balancer = car.balancer().ok_or(bad)?;
            let mount = Frame::new(location, Quat::IDENTITY);
            let shapes = Subsystem::Balancer(spec, balancer)
                .visual_shapes(world, origin, mount, types.subchassis != V::None)
                .ok_or(bad)?;
            out.cylinders(VehiclePart::Subchassis, &shapes.cylinders)
                .ok_or(bad)?;
            out.boxes(VehiclePart::Subchassis, &shapes.boxes);
        }

        let suspensions = manifest.suspensions();
        if suspensions.len() != car.axle_count() {
            return Err(bad);
        }
        for ((spec, location), axle) in suspensions.into_iter().zip(car.axles()) {
            let part = VehiclePart::Suspension;
            let frame = origin * Frame::new(location, Quat::IDENTITY);
            let draw = types.suspension != V::None;
            // The lost stabilizer point is one of the class DeDionAxle that reads a file; the axles of the Duro have it.
            let quirks = self.compiled_quirks && matches!(spec, SuspensionSpec::Rigid(_));
            let shapes = spec
                .visual_shapes(world, axle, frame, draw, quirks)
                .ok_or(bad)?;
            out.cylinders(part, &shapes.cylinders).ok_or(bad)?;
            for s in shapes.spheres {
                let item = ShapeItem {
                    frame: Frame::new(s.center, Quat::IDENTITY),
                    radius: s.radius,
                    ..ShapeItem::default()
                };
                out.push(part, s.body, item);
            }
            out.boxes(part, &shapes.boxes);
            out.links
                .extend(shapes.links.into_iter().map(|link| (part, link)));
        }

        let steering = manifest.steering();
        if steering.len() != car.steerings().count() {
            return Err(bad);
        }
        for ((spec, mount), mechanism) in steering.into_iter().zip(car.steerings()) {
            let part = VehiclePart::Steering;
            let subsystem = match (spec, mechanism) {
                (SteeringSpec::Rack(s), Steering::Rack(a)) => Subsystem::Rack(s, a),
                (SteeringSpec::Rotary(s), Steering::Rotary(a)) => Subsystem::Rotary(s, a),
                (SteeringSpec::Pitman(s), Steering::Pitman(a)) => Subsystem::Pitman(s, a),
                _ => return Err(bad),
            };
            let shapes = subsystem
                .visual_shapes(world, origin, mount, types.steering != V::None)
                .ok_or(bad)?;
            out.cylinders(part, &shapes.cylinders).ok_or(bad)?;
            out.boxes(part, &shapes.boxes);
            out.links
                .extend(shapes.links.into_iter().map(|link| (part, link)));
        }

        for (i, spec) in manifest.bars().into_iter().enumerate() {
            let Some(spec) = spec else { continue };
            let bar = car.car.bars.get(i).and_then(|b| b.as_ref()).ok_or(bad)?;
            let shapes = Subsystem::Antiroll(spec, bar)
                .visual_shapes(world, origin, Frame::IDENTITY, true)
                .ok_or(bad)?;
            out.cylinders(VehiclePart::AntirollBar, &shapes.cylinders)
                .ok_or(bad)?;
        }
        if self.name() == "Duro" {
            let first = car.body_range().end.checked_sub(6).ok_or(bad)?;
            let stabilizer = RollStabilizer::find(world, first, origin.rotation).ok_or(bad)?;
            let links = stabilizer.visualization_links(world).ok_or(bad)?;
            out.cylinders(VehiclePart::AntirollBar, &links.map(|(c, _)| c))
                .ok_or(bad)?;
        }

        let tire = |class: &str| match types.tire {
            V::None => Ok(None),
            _ => {
                let text = self.class_json(class).ok_or(bad)?;
                let text = super::contact::with_contact_mesh(class, self.options.tire, text);
                let text = text.ok_or(bad)?;
                let tir = |file: &str| super::super::tir(file).map(str::to_owned);
                TireVisual::from_json_with(&text, tir).ok_or(bad).map(Some)
            }
        };
        // The front axle and the others, as in [Self::initialize_in].
        let rear = super::super::car_wrappers::rear_tire(parts.tire);
        let tires = [tire(parts.tire)?, tire(rear)?];
        let wheel_type = match types.wheel {
            V::Mesh if self.name() == "Gator" => V::None,
            other => other,
        };
        let entries = object.objects("Axles").ok_or(bad)?;
        for (index, (entry, axle)) in entries.iter().zip(car.axles()).enumerate() {
            for (file, side, offset) in rims(entry).ok_or(bad)? {
                let body = axle.spindles()[usize::from(side == Side::Right)];
                world.body(body).ok_or(bad)?;
                let mut spindle = SpindleVisual::new(side, offset).ok_or(bad)?;
                if wheel_type != V::None {
                    let text = catalog.get(file).ok_or(bad)?;
                    let wheel = WheelVisual::from_json(text).ok_or(bad)?;
                    spindle.add_wheel(&wheel, wheel_type).ok_or(bad)?;
                }
                if let Some(tire) = &tires[index.min(1)] {
                    spindle.add_tire(tire, types.tire).ok_or(bad)?;
                }
                for (owner, shape) in spindle.shapes() {
                    let part = match owner {
                        SpindlePart::Wheel => VehiclePart::Wheel,
                        SpindlePart::Tire => VehiclePart::Tire,
                    };
                    out.push(part, body, spindle_item(shape.clone()));
                }
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// ChAxle.cpp:59-62: the inside pair at minus half the wheel separation, then the outside pair at plus half;
    /// SpindleVisual::new turns the sign on the right side as ChWheel.cpp:50 does.
    #[test]
    fn twin_wheels_stand_on_both_sides_of_the_spindle() {
        let text = r#"{"Wheel Separation": 0.5, "Left Inside Wheel Input File": "a",
            "Right Inside Wheel Input File": "b", "Left Outside Wheel Input File": "c",
            "Right Outside Wheel Input File": "d"}"#;
        let (l, r) = (Side::Left, Side::Right);
        assert_eq!(
            rims(&Object::parse_vehicle(text).unwrap()),
            Some(vec![
                ("a", l, -0.25),
                ("b", r, -0.25),
                ("c", l, 0.25),
                ("d", r, 0.25)
            ])
        );
        let single = r#"{"Left Wheel Input File": "a", "Right Wheel Input File": "b"}"#;
        assert_eq!(
            rims(&Object::parse_vehicle(single).unwrap()),
            Some(vec![("a", l, 0.), ("b", r, 0.)])
        );
        for missing in ["{}", r#"{"Wheel Separation": 0.5}"#] {
            assert_eq!(rims(&Object::parse_vehicle(missing).unwrap()), None);
        }
    }
}
