// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The visualization shapes of a wrapper vehicle: `SetChassisVisualizationType`, `SetSuspensionVisualizationType`,
//! `SetSteeringVisualizationType`, `SetWheelVisualizationType` and `SetTireVisualizationType` of the wrapper classes,
//! which `ChVehicle` and `ChWheeledVehicle` pass on to every part.
use super::{ChassisCollision, Manifest, ModelError, VehicleModel};
use crate::{
    axle::{VisualBox, VisualCylinder, VisualLink},
    chassis::ChassisShapes,
    math::{Frame, Quat, Vec3},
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
    wheeled::{Axle, Steering, SteeringSpec, SuspensionSpec, Trailer, TrailerSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

/// The visualization type of each group of parts, all `NONE` after `Initialize`. Wheels, tires and chassis have the
/// four types; the suspensions and steering mechanisms draw the same primitives for every type but `NONE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VehicleVisualization {
    pub chassis: VisualizationType,
    /// `SetChassisRearVisualizationType` of the LMTV and the MTV and the trailer chassis of the Kraz; no effect on a vehicle with one chassis.
    pub chassis_rear: VisualizationType,
    /// `SetSubchassisVisualizationType` of the MTV: the walking beams, with the same shapes for every type but `NONE`;
    /// no effect on a vehicle without them.
    pub subchassis: VisualizationType,
    pub suspension: VisualizationType,
    pub steering: VisualizationType,
    pub wheel: VisualizationType,
    pub tire: VisualizationType,
    /// The second argument of `Kraz::SetSuspensionVisualizationType`, `SetWheelVisualizationType` and
    /// `SetTireVisualizationType`: the parts of the trailer, whose chassis takes [Self::chassis_rear]. No effect on a
    /// vehicle without a trailer.
    pub trailer_suspension: VisualizationType,
    pub trailer_wheel: VisualizationType,
    pub trailer_tire: VisualizationType,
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
            trailer_suspension: none,
            trailer_wheel: none,
            trailer_tire: none,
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
    TrailerSuspension,
    TrailerWheel,
    TrailerTire,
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
    pub(crate) fn add_suspension(
        &mut self,
        part: VehiclePart,
        shapes: crate::axle::VisualShapes,
    ) -> Option<()> {
        self.cylinders(part, &shapes.cylinders)?;
        for s in shapes.spheres {
            let item = ShapeItem {
                frame: Frame::new(s.center, Quat::IDENTITY),
                radius: s.radius,
                ..ShapeItem::default()
            };
            self.push(part, s.body, item);
        }
        self.boxes(part, &shapes.boxes);
        self.links
            .extend(shapes.links.into_iter().map(|link| (part, link)));
        Some(())
    }

    pub(crate) fn add_tire(
        &mut self,
        body: usize,
        tire: &TireVisual,
        vis: VisualizationType,
    ) -> Option<()> {
        // The wheel test rig always mounts the left wheel at zero offset.
        let mut spindle = SpindleVisual::new(Side::Left, 0.)?;
        spindle.add_tire(tire, vis)?;
        for (_, shape) in spindle.shapes() {
            self.push(VehiclePart::Tire, body, spindle_item(shape.clone()));
        }
        Some(())
    }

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
        let text = super::super::compiled_vehicle(parts.vehicle, false, &edits).ok_or(bad)?;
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

        let own = car.trailer().map_or(car.axle_count(), |t| t.first_axle);
        let mut axles = car.axles();
        let parts_of = (VehiclePart::Suspension, types.suspension);
        let list = manifest.suspensions();
        let these = axles.by_ref().take(own);
        self.suspension_shapes(&mut out, parts_of, world, origin, (list, these.collect()))
            .ok_or(bad)?;

        let steering = manifest.steering();
        if steering.len() != car.steerings().count() {
            return Err(bad);
        }
        for ((spec, mount), mechanism) in steering.into_iter().zip(car.steerings()) {
            let part = VehiclePart::Steering;
            let subsystem = match (spec, mechanism) {
                (SteeringSpec::Rack(s), Steering::Rack(a)) => Subsystem::Rack(s, a),
                (SteeringSpec::Rotary(s), Steering::Rotary(a)) => Subsystem::Rotary(s, a),
                (SteeringSpec::Column(s, _), Steering::Column(a)) => Subsystem::Column(s, a),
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

        // The front axle and the others, as in [Self::initialize_in].
        let rear = super::super::car_wrappers::rear_tire(parts.tire);
        let unit = AxleShapes {
            parts: [VehiclePart::Wheel, VehiclePart::Tire],
            types: [types.wheel, types.tire],
            tires: [parts.tire, rear],
            object: &object,
            catalog: &catalog,
        };
        let these = car.axles().take(own).collect();
        self.wheel_shapes(&mut out, world, unit, these).ok_or(bad)?;

        if let Some(trailer) = car.trailer() {
            self.trailer_shapes(&mut out, world, trailer, axles.collect(), types)
                .ok_or(bad)?;
        }
        Ok(out)
    }

    /// The shapes of the suspensions `list`, each at its location in the chassis frame `origin`, of the installed axles.
    fn suspension_shapes(
        &self,
        out: &mut VehicleShapes,
        (part, vis): (VehiclePart, VisualizationType),
        world: &System,
        origin: Frame,
        (list, axles): (Vec<(&SuspensionSpec, Vec3)>, Vec<&Axle>),
    ) -> Option<()> {
        (list.len() == axles.len()).then_some(())?;
        for ((spec, location), axle) in list.into_iter().zip(axles) {
            let frame = origin * Frame::new(location, Quat::IDENTITY);
            let draw = vis != VisualizationType::None;
            // The lost stabilizer point is one of the class DeDionAxle that reads a file; the axles of the Duro have it.
            let quirks = self.compiled_quirks && matches!(spec, SuspensionSpec::Rigid(_));
            let shapes = spec.visual_shapes(world, axle, frame, draw, quirks)?;
            out.add_suspension(part, shapes)?;
        }
        Some(())
    }

    /// The shapes of the wheels and tires of the axles of a description.
    fn wheel_shapes(
        &self,
        out: &mut VehicleShapes,
        world: &System,
        unit: AxleShapes,
        axles: Vec<&Axle>,
    ) -> Option<()> {
        use VisualizationType as V;
        let [wheel_part, tire_part] = unit.parts;
        let [wheel_type, tire_type] = unit.types;
        let tire = |class: &str| match tire_type {
            V::None => Some(None),
            _ => {
                let text = self.class_json(class)?;
                let text = super::contact::with_contact_mesh(class, self.options.tire, text)?;
                let tir = |file: &str| super::super::tir(file).map(str::to_owned);
                TireVisual::from_json_with(&text, tir).map(Some)
            }
        };
        let tires = [tire(unit.tires[0])?, tire(unit.tires[1])?];
        let wheel_type = match wheel_type {
            V::Mesh if self.name() == "Gator" => V::None,
            other => other,
        };
        let entries = unit.object.objects("Axles")?;
        (entries.len() == axles.len()).then_some(())?;
        for (index, (entry, axle)) in entries.iter().zip(axles).enumerate() {
            for (file, side, offset) in rims(entry)? {
                let body = axle.spindles()[usize::from(side == Side::Right)];
                world.body(body)?;
                let mut spindle = SpindleVisual::new(side, offset)?;
                if wheel_type != V::None {
                    let wheel = WheelVisual::from_json(unit.catalog.get(file)?)?;
                    spindle.add_wheel(&wheel, wheel_type)?;
                }
                if let Some(tire) = &tires[index.min(1)] {
                    spindle.add_tire(tire, tire_type)?;
                }
                for (owner, shape) in spindle.shapes() {
                    let part = match owner {
                        SpindlePart::Wheel => wheel_part,
                        SpindlePart::Tire => tire_part,
                    };
                    out.push(part, body, spindle_item(shape.clone()));
                }
            }
        }
        Some(())
    }

    /// The shapes of the trailer of the wrapper on its installed `axles`.
    fn trailer_shapes(
        &self,
        out: &mut VehicleShapes,
        world: &System,
        trailer: &Trailer,
        axles: Vec<&Axle>,
        types: VehicleVisualization,
    ) -> Option<()> {
        let (class, tire) = super::super::trucks::trailer(self.name())?;
        let text = super::super::json(class)?;
        let files = super::super::input_files(class)?;
        let catalog: BTreeMap<_, _> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
        let spec = TrailerSpec::from_json(&text, &catalog)?;
        let object = Object::parse_vehicle(&text)?;
        let origin = trailer.chassis.reference_moving_frame(world)?.frame;
        if types.chassis_rear != VisualizationType::None {
            let (_, chassis) = super::super::chassis_classes(class).next()?;
            let collision = self.options.chassis_collision;
            let contact = chassis_contact(chassis, collision, self.compiled_quirks)?;
            let text = catalog.get(chassis)?;
            for item in chassis_items(text, types.chassis_rear, &contact, self.compiled_quirks)? {
                out.push(VehiclePart::ChassisRear, trailer.chassis.body, item);
            }
        }
        let list = spec.axles.iter().map(|a| (&a.suspension, a.location));
        let part = (VehiclePart::TrailerSuspension, types.trailer_suspension);
        self.suspension_shapes(out, part, world, origin, (list.collect(), axles.clone()))?;
        let unit = AxleShapes {
            parts: [VehiclePart::TrailerWheel, VehiclePart::TrailerTire],
            types: [types.trailer_wheel, types.trailer_tire],
            tires: [tire, tire],
            object: &object,
            catalog: &catalog,
        };
        self.wheel_shapes(out, world, unit, axles)
    }
}

/// The wheels and tires that [VehicleModel::wheel_shapes] draws: the parts and types of the wheels and the tires, the
/// tire classes of the first and the other axles and the description with its input files.
struct AxleShapes<'a> {
    parts: [VehiclePart; 2],
    types: [VisualizationType; 2],
    tires: [&'a str; 2],
    object: &'a Object,
    catalog: &'a BTreeMap<&'static str, &'a str>,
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
