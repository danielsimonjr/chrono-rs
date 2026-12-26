// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The visualization shapes of a wrapper vehicle: `SetChassisVisualizationType`, `SetSuspensionVisualizationType`,
//! `SetSteeringVisualizationType`, `SetWheelVisualizationType` and `SetTireVisualizationType` of the wrapper classes,
//! which `ChVehicle` and `ChWheeledVehicle` pass on to every part.
use super::{Manifest, ModelError, VehicleModel};
use crate::{
    axle::{VisualBox, VisualCylinder, VisualLink},
    chassis::ChassisShapes,
    math::{Frame, Quat},
    mbs_yaml::utils::VisualizationType,
    physics::System,
    steering::Subsystem,
    vehicle_core::record::{ShapeItem, ShapeKind},
    vehicle_json::Object,
    wheel::{
        segment_cylinder, Side, SpindlePart, SpindleShape, SpindleVisual, TireVisual, WheelVisual,
    },
    wheeled::{Steering, SteeringSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

/// The visualization type of each group of parts, all `NONE` after `Initialize`. Wheels and tires have the four types;
/// the suspensions and steering mechanisms draw the same primitives for every type but `NONE`, and the chassis draws
/// nothing for `COLLISION`, since a wrapper of this port has no chassis contact shapes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VehicleVisualization {
    pub chassis: VisualizationType,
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

/// The rims of an axle entry of a manifest, each with its side and offset: left and right, or the inside pair and
/// then the outside pair (`ChAxle::Initialize`).
fn rims(axle: &Object) -> Option<Vec<(&str, Side, f64)>> {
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
    /// order chassis, suspensions, steering mechanisms, then wheels and tires, each from the front axle. `car` is the
    /// vehicle that [Self::initialize_in] built in `world` with these options. The points of the suspensions and
    /// steering mechanisms are fixed to the bodies at their current poses, as in C++: call it before the first step.
    ///
    /// The shapes come from the descriptions of the parts. [ModelError::Unsupported] for a chassis or a mesh whose
    /// visualization data the description does not hold (all but the MAN models at present), [ModelError::Invalid]
    /// for a vehicle of other options or another world.
    pub fn visual_shapes(
        &self,
        world: &System,
        car: &WheeledVehicle,
        types: VehicleVisualization,
    ) -> Result<VehicleShapes, ModelError> {
        use VisualizationType as V;
        let bad = ModelError::Invalid;
        let parts = self.parts()?;
        let text = super::super::json(parts.vehicle).ok_or(bad)?;
        let files = super::super::input_files(parts.vehicle).ok_or(bad)?;
        let catalog: BTreeMap<_, _> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
        let manifest = Manifest::read(&text, &catalog).ok_or(bad)?;
        let object = Object::parse_vehicle(&text).ok_or(bad)?;
        let origin = self.options.init_position;
        let mut out = VehicleShapes::default();

        if types.chassis != V::None {
            let name = object
                .object("Chassis")
                .and_then(|c| c.string("Input File"));
            let text = catalog.get(name.ok_or(bad)?).ok_or(bad)?;
            if !Object::parse_vehicle(text)
                .ok_or(bad)?
                .contains("Visualization")
            {
                return Err(ModelError::Unsupported("chassis visualization data"));
            }
            let shapes = ChassisShapes::from_json(text).ok_or(bad)?;
            let body = car.car.chassis.body;
            world.body(body).ok_or(bad)?;
            let assets = shapes.assets();
            let list = match types.chassis {
                V::Primitives => assets.primitives,
                V::Mesh => assets.mesh,
                _ => Vec::new(),
            };
            for mut item in list {
                if item.kind == ShapeKind::Trimesh {
                    item.name = shapes.mesh_filename().map(str::to_owned);
                }
                out.push(VehiclePart::Chassis, body, item);
            }
        }

        let suspensions = manifest.suspensions();
        if suspensions.len() != car.axle_count() {
            return Err(bad);
        }
        for ((spec, location), axle) in suspensions.into_iter().zip(car.axles()) {
            let part = VehiclePart::Suspension;
            let frame = origin * Frame::new(location, Quat::IDENTITY);
            let draw = types.suspension != V::None;
            let shapes = spec
                .visual_shapes(world, axle, frame, draw, self.compiled_quirks)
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

        let tire = |class: &str| match types.tire {
            V::None => Ok(None),
            _ => {
                let text = self.class_json(class).ok_or(bad)?;
                let tir = |file: &str| super::super::tir(file).map(str::to_owned);
                TireVisual::from_json_with(&text, tir).ok_or(bad).map(Some)
            }
        };
        // The front axle and the others, as in [Self::initialize_in].
        let rear = super::super::car_wrappers::rear_tire(parts.tire);
        let tires = [tire(parts.tire)?, tire(rear)?];
        if types.tire == V::Mesh && tires.iter().flatten().any(|t| t.meshes.is_none()) {
            return Err(ModelError::Unsupported("tire mesh files"));
        }
        let entries = object.objects("Axles").ok_or(bad)?;
        for (index, (entry, axle)) in entries.iter().zip(car.axles()).enumerate() {
            for (file, side, offset) in rims(entry).ok_or(bad)? {
                let body = axle.spindles()[usize::from(side == Side::Right)];
                world.body(body).ok_or(bad)?;
                let mut spindle = SpindleVisual::new(side, offset).ok_or(bad)?;
                if types.wheel != V::None {
                    let text = catalog.get(file).ok_or(bad)?;
                    let wheel = WheelVisual::from_json(text).ok_or(bad)?;
                    if types.wheel == V::Mesh && wheel.mesh.is_none() {
                        return Err(ModelError::Unsupported("rim mesh file"));
                    }
                    spindle.add_wheel(&wheel, types.wheel).ok_or(bad)?;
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
