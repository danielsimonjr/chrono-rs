// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Part and vehicle records ([crate::vehicle_core::record]) as JSON messages,
//! and the step clock of a vehicle.
use super::geometry::{DATA, INPUT};
use crate::{
    chassis::ChassisShapes,
    chrono_io::output::{OutputFormat, OutputMode},
    json::Value,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    vehicle_core::{
        next_vehicle_tag,
        record::{
            BodyItem, OutputSettings, OutputTarget, PartRecord, TrackPart, TrackedVehicleRecord,
            VehicleCheckpoint, VehicleRecord, WheelLocation,
        },
        StepClock,
    },
    vehicle_models::tracked::GuidePinType,
    wheel::Side,
    wheeled::{RigVisualization, SuspensionRigSpec},
};
use std::cell::RefCell;

/// Largest message in bytes.
const MAX_MESSAGE: usize = 1 << 20;

/// The largest [weight] of a message. A record writes every field that its text leaves out: `{}`
/// in a list of two bytes grows to more than a kilobyte.
const MAX_WEIGHT: usize = 1 << 18;

/// The number of values in `value`, an object counting for 16.
fn weight(value: &Value) -> usize {
    match value {
        Value::Array(items) => 1 + items.iter().map(weight).sum::<usize>(),
        Value::Object(fields) => 16 + fields.iter().map(|(_, v)| weight(v)).sum::<usize>(),
        _ => 1,
    }
}

thread_local! {
    static CLOCK: RefCell<StepClock> = RefCell::new(StepClock::default());
}

/// Typed access to the arguments of an operation.
struct Args<'a>(&'a [Value]);

impl Args<'_> {
    fn text(&self, i: usize) -> Option<&str> {
        self.0.get(i)?.as_str()
    }
    fn number(&self, i: usize) -> Option<f64> {
        self.0.get(i)?.as_f64().filter(|x| x.is_finite())
    }
    fn index(&self, i: usize) -> Option<usize> {
        self.0.get(i)?.as_i64()?.try_into().ok()
    }
    fn flag(&self, i: usize) -> Option<bool> {
        self.0.get(i)?.as_bool()
    }
    fn visualization(&self, i: usize) -> Option<VisualizationType> {
        Some(match self.text(i)? {
            "none" => VisualizationType::None,
            "primitives" => VisualizationType::Primitives,
            "mesh" => VisualizationType::Mesh,
            "collision" => VisualizationType::Collision,
            _ => return None,
        })
    }
    fn side(&self, i: usize) -> Option<Side> {
        match self.text(i)? {
            "left" => Some(Side::Left),
            "right" => Some(Side::Right),
            _ => None,
        }
    }
    fn location(&self, i: usize) -> Option<WheelLocation> {
        match self.text(i)? {
            "single" => Some(WheelLocation::Single),
            "inner" => Some(WheelLocation::Inner),
            "outer" => Some(WheelLocation::Outer),
            _ => None,
        }
    }
    fn frame(&self, i: usize) -> Option<Frame> {
        let v: Vec<f64> = self
            .0
            .get(i)?
            .as_array()?
            .iter()
            .map(Value::as_f64)
            .collect::<Option<_>>()?;
        let &[x, y, z, a, b, c, d] = v.as_slice() else {
            return None;
        };
        let rotation = Quat::new(a, b, c, d);
        let valid = v.iter().all(|x| x.is_finite()) && rotation.norm() > f64::MIN_POSITIVE;
        valid.then(|| Frame::new(Vec3::new(x, y, z), rotation))
    }
}

fn text_value(s: &str) -> Value {
    Value::Str(s.to_owned())
}

fn part_operation(part: &mut PartRecord, op: &str, a: &Args) -> Option<Value> {
    match op {
        "read" => {}
        "create" => part.create(a.0.first()?)?,
        "setName" => part.set_name(a.text(0)?).then_some(())?,
        "setOutput" => part.set_output(a.flag(0)?),
        "outputEnabled" => return Some(Value::Bool(part.output_enabled())),
        "setVisualization" => part.set_visualization(a.visualization(0)?),
        "removeVisualizationAssets" => part.remove_visualization_assets(),
        "removeVisualizationAsset" => {
            part.remove_visualization_asset(a.index(0)?, a.index(1)?)?;
        }
        "addMarker" => part.add_marker(a.text(0)?, a.0.get(1)?.as_i64()?, a.frame(2)?)?,
        "hasBushings" => return Some(Value::Bool(part.has_bushings())),
        "bodyTag" => {
            let vehicle = u16::try_from(a.0.first()?.as_i64()?).ok()?;
            return Some(Value::Int(i64::from(part.body_tag(vehicle))));
        }
        "componentList" => return Some(part.component_list(a.flag(0)?)),
        _ => return None,
    }
    Some(Value::Null)
}

fn vehicle_operation(car: &mut VehicleRecord, op: &str, a: &Args) -> Option<Value> {
    match op {
        "read" => {}
        "setName" => car.set_name(a.text(0)?).then_some(())?,
        "hasBushings" => return Some(Value::Bool(car.has_bushings())),
        "bodyList" => {
            return Some(body_names(&car.body_list()));
        }
        "wheel" => {
            let wheel = car.wheel(a.index(0)?, a.side(1)?, a.location(2)?)?;
            return Some(wheel.part.to_value());
        }
        "tire" => {
            // A location that does not exist is an error, a bare wheel is not.
            car.wheel(a.index(0)?, a.side(1)?, a.location(2)?)?;
            let tire = car.tire(a.index(0)?, a.side(1)?, a.location(2)?);
            return Some(tire.map_or(Value::Null, PartRecord::to_value));
        }
        "brake" => {
            car.axles.get(a.index(0)?)?;
            let brake = car.brake(a.index(0)?, a.side(1)?);
            return Some(brake.map_or(Value::Null, PartRecord::to_value));
        }
        "componentList" => return Some(car.component_list(a.flag(0)?)),
        "setVisualization" => {
            let vis = a.visualization(1)?;
            match a.text(0)? {
                "chassis" => car.set_chassis_visualization(vis, false),
                "rearChassis" => car.set_chassis_visualization(vis, true),
                "subchassis" => car.set_subchassis_visualization(vis),
                "steering" => car.set_steering_visualization(vis),
                "suspension" => car.set_suspension_visualization(vis),
                "wheel" => car.set_wheel_visualization(vis),
                "tire" => car.set_tire_visualization(vis),
                _ => return None,
            }
        }
        // The rig file, then the visualization types of the suspension, steering, subchassis, wheel and tire.
        "configureRig" => {
            let spec = SuspensionRigSpec::from_json(a.text(0)?)?;
            let vis = RigVisualization {
                suspension: a.visualization(1)?,
                steering: a.visualization(2)?,
                subchassis: a.visualization(3)?,
                wheel: a.visualization(4)?,
                tire: a.visualization(5)?,
            };
            spec.configure(car, &vis)?;
        }
        "setChassisCollide" => car.set_chassis_collide(a.flag(0)?),
        "setWheelCollide" => car.set_wheel_collide(a.flag(0)?),
        "setChassisVehicleCollide" => car.chassis_vehicle_collide = a.flag(0)?,
        "setChassisOutput" => car.set_chassis_output(a.flag(0)?),
        "setAxleOutput" => car.set_axle_output(a.index(0)?, a.flag(1)?)?,
        "setAxlePartsOutput" => car.axles.get_mut(a.index(0)?)?.set_output(a.flag(1)?),
        "setSteeringOutput" => car.set_steering_output(a.index(0)?, a.flag(1)?)?,
        "setSubchassisOutput" => car.set_subchassis_output(a.index(0)?, a.flag(1)?)?,
        "setDrivelineOutput" => car.set_driveline_output(a.flag(0)?),
        "setOutput" => {
            set_output(&mut car.output, a)?;
        }
        "outputDue" => return Some(car.output_due(a.number(0)?).map_or(Value::Null, Value::Int)),
        "outputTargets" => {
            return Some(target_list(car.output_targets()));
        }
        "checkpointParts" => return Some(part_names(&car.checkpoint_parts())),
        "readCheckpoint" => return read_checkpoint(a.text(0)?, &car.checkpoint_parts()),
        "constraintViolations" => {
            // With a rig file, those of the tested parts.
            let groups = match a.0.first() {
                Some(_) => SuspensionRigSpec::from_json(a.text(0)?)?.constraint_violations(car),
                None => car.constraint_violations(),
            };
            let groups = groups.into_iter().map(|g| {
                Value::object(vec![
                    ("index", Value::Int(g.index as i64)),
                    ("side", g.side.map_or(Value::Null, side_name)),
                    ("joints", joint_list(g.joints)),
                ])
            });
            return Some(Value::Array(groups.collect()));
        }
        "subsystemTypes" => return Some(Value::Str(car.subsystem_types(a.flag(0)?))),
        _ => return None,
    }
    Some(Value::Null)
}

fn side_name(side: Side) -> Value {
    text_value(match side {
        Side::Left => "left",
        Side::Right => "right",
    })
}

fn body_names(bodies: &[&BodyItem]) -> Value {
    let item = |b: &&BodyItem| {
        Value::object(vec![
            ("name", text_value(&b.name)),
            ("id", Value::Int(b.id)),
        ])
    };
    Value::Array(bodies.iter().map(item).collect())
}

fn part_names(parts: &[&PartRecord]) -> Value {
    Value::Array(parts.iter().map(|p| text_value(&p.name)).collect())
}

fn joint_list(joints: Vec<(String, Vec<f64>)>) -> Value {
    let joints = joints.into_iter().map(|(name, v)| {
        let v = Value::Array(v.into_iter().map(Value::Float).collect());
        Value::object(vec![("name", Value::Str(name)), ("violations", v)])
    });
    Value::Array(joints.collect())
}

fn target_list(targets: Vec<OutputTarget>) -> Value {
    let targets = targets.into_iter().map(|t| {
        let parts = t.parts.iter().map(|p| p.to_value()).collect();
        Value::object(vec![
            ("file", Value::Str(t.file)),
            ("parts", Value::Array(parts)),
        ])
    });
    Value::Array(targets.collect())
}

/// The arguments of `ChVehicle::SetOutput`: format, mode, directory, name and step.
fn set_output(output: &mut OutputSettings, a: &Args) -> Option<()> {
    let format = match a.text(0)? {
        "none" => OutputFormat::None,
        "ascii" => OutputFormat::Ascii,
        "hdf5" => OutputFormat::Hdf5,
        _ => return None,
    };
    let mode = match a.text(1)? {
        "frames" => OutputMode::Frames,
        "series" => OutputMode::Series,
        _ => return None,
    };
    output.set(format, mode, a.text(2)?, a.text(3)?, a.number(4)?)
}

fn read_checkpoint(text: &str, parts: &[&PartRecord]) -> Option<Value> {
    let file = VehicleCheckpoint::parse(text, parts)?;
    let numbers = |row: &[f64]| Value::Array(row.iter().copied().map(Value::Float).collect());
    let states = file.parts.iter().map(|p| {
        let bodies = p.bodies.iter().map(|b| numbers(&b.fields())).collect();
        let shafts = p.shafts.iter().map(|s| numbers(s)).collect();
        let internal = p.internal.iter().map(|l| text_value(l)).collect();
        Value::object(vec![
            ("bodies", Value::Array(bodies)),
            ("shafts", Value::Array(shafts)),
            ("internal", Value::Array(internal)),
        ])
    });
    Some(Value::object(vec![
        ("time", Value::Float(file.time)),
        ("parts", Value::Array(states.collect())),
        ("text", Value::Str(file.to_ascii(parts)?)),
    ]))
}

fn track_part(name: &str) -> Option<TrackPart> {
    Some(match name {
        "sprocket" => TrackPart::Sprocket,
        "idler" => TrackPart::Idler,
        "idlerWheel" => TrackPart::IdlerWheel,
        "suspension" => TrackPart::Suspension,
        "roadWheel" => TrackPart::RoadWheel,
        "roller" => TrackPart::Roller,
        "shoe" => TrackPart::Shoe,
        _ => return None,
    })
}

fn tracked_operation(car: &mut TrackedVehicleRecord, op: &str, a: &Args) -> Option<Value> {
    let side = |i| a.side(i).map(|s| usize::from(s == Side::Right));
    match op {
        "read" => {}
        "setName" => car.set_name(a.text(0)?).then_some(())?,
        "hasBushings" => return Some(Value::Bool(car.has_bushings())),
        "bodyList" => return Some(body_names(&car.body_list(a.flag(0)?))),
        "track" => return Some(car.track(a.side(0)?).to_value()),
        "guidePins" => {
            let track = car.track(a.side(0)?);
            let pin = |pin| {
                text_value(match pin {
                    GuidePinType::CentralPin => "central",
                    GuidePinType::LateralPin => "lateral",
                })
            };
            let suspensions = track.suspensions.iter().map(|s| pin(s.guide_pin()));
            let shoe = track.shoes.first();
            return Some(Value::object(vec![
                ("idler", pin(track.idler.guide_pin())),
                ("suspensions", Value::Array(suspensions.collect())),
                ("shoe", shoe.map_or(Value::Null, |s| pin(s.guide_pin))),
            ]));
        }
        "trackLength" => return Some(Value::Float(car.track(a.side(0)?).track_length())),
        "removeTrackShoes" => car.tracks[side(0)?].remove_track_shoes(),
        "componentList" => return Some(car.component_list(a.flag(0)?)),
        "setVisualization" => {
            let vis = a.visualization(1)?;
            match a.text(0)? {
                "chassis" => car.set_chassis_visualization(vis, false),
                "rearChassis" => car.set_chassis_visualization(vis, true),
                part => car.set_visualization(track_part(part)?, vis),
            }
        }
        "setCollide" => match a.text(0)? {
            "chassis" => car.set_chassis_collide(a.flag(1)?),
            part => car.set_collide(track_part(part)?, a.flag(1)?)?,
        },
        "enableCollision" => {
            car.enable_collision(u32::try_from(a.0.first()?.as_i64()?).ok()?);
        }
        "setChassisVehicleCollide" => car.chassis_vehicle_collide = a.flag(0)?,
        "setChassisOutput" => car.set_chassis_output(a.flag(0)?),
        "setTrackAssemblyOutput" => {
            car.set_track_assembly_output(a.side(0)?, a.flag(1)?, a.flag(2)?);
        }
        "setDrivelineOutput" => car.set_driveline_output(a.flag(0)?),
        "setOutput" => set_output(&mut car.output, a)?,
        "outputDue" => {
            return Some(car.output.due(a.number(0)?).map_or(Value::Null, Value::Int));
        }
        "outputTargets" => return Some(target_list(car.output_targets())),
        "checkpointParts" => return Some(part_names(&car.checkpoint_parts(a.flag(0)?))),
        "readCheckpoint" => {
            return read_checkpoint(a.text(0)?, &car.checkpoint_parts(a.flag(1)?));
        }
        "constraintViolations" => {
            let groups = car.constraint_violations().into_iter().map(|g| {
                let part = match g.part {
                    TrackPart::Sprocket => "sprocket",
                    TrackPart::Idler | TrackPart::IdlerWheel => "idler",
                    TrackPart::Suspension | TrackPart::RoadWheel => "suspension",
                    TrackPart::Roller => "roller",
                    TrackPart::Shoe => "shoe",
                };
                Value::object(vec![
                    ("side", side_name(g.side)),
                    ("part", text_value(part)),
                    ("index", Value::Int(g.index as i64)),
                    ("joints", joint_list(g.joints)),
                ])
            });
            return Some(Value::Array(groups.collect()));
        }
        "subsystemTypes" => return Some(Value::Str(car.subsystem_types())),
        _ => return None,
    }
    Some(Value::Null)
}

fn message(bytes: &[u8]) -> Option<String> {
    if bytes.len() > MAX_MESSAGE {
        return None;
    }
    let request = Value::parse(std::str::from_utf8(bytes).ok()?)
        .filter(|request| weight(request) <= MAX_WEIGHT)?;
    let (record, op) = (request.get("record")?, request.get("op")?.as_str()?);
    let args = Args(request.get("args")?.as_array()?);
    let (record, result) = match request.get("kind")?.as_str()? {
        "part" => {
            let mut part = PartRecord::from_value(record)?;
            let result = part_operation(&mut part, op, &args)?;
            (part.to_value(), result)
        }
        "vehicle" => {
            let mut car = VehicleRecord::from_value(record)?;
            let result = vehicle_operation(&mut car, op, &args)?;
            (car.to_value(), result)
        }
        "tracked" => {
            let mut car = TrackedVehicleRecord::from_value(record)?;
            let result = tracked_operation(&mut car, op, &args)?;
            (car.to_value(), result)
        }
        _ => return None,
    };
    Some(Value::object(vec![("record", record), ("result", result)]).to_text())
}

/// Apply one operation to a part, wheeled or tracked vehicle record
/// (`kind` "part", "vehicle" or "tracked"). INPUT holds the JSON
/// message `{kind, record, op, args}` of at most 1 MiB and 2^18 values, an
/// object counting for 16 of them, and receives
/// `{record, result}` with the changed record. Returns the byte count of the
/// answer, or 0 for an invalid message; INPUT is then empty.
#[no_mangle]
pub extern "C" fn vehicle_record() -> usize {
    let Some(answer) = message(&INPUT.take()) else {
        return 0;
    };
    let size = answer.len();
    INPUT.set(answer.into_bytes());
    size
}

/// Shapes of a chassis file ([ChassisShapes]): INPUT holds the text (at most
/// 1 MiB) and receives a JSON object with `collision`, `primitives`, `mesh`
/// (the three HasX queries), `file` and `assets`. Returns its byte count, or 0
/// for an invalid file; INPUT is then empty.
#[no_mangle]
pub extern "C" fn chassis_shapes() -> usize {
    let bytes = INPUT.take();
    let text = std::str::from_utf8(&bytes)
        .ok()
        .filter(|t| t.len() <= MAX_MESSAGE);
    let Some(shapes) = text.and_then(ChassisShapes::from_json) else {
        return 0;
    };
    let file = shapes.mesh_filename();
    let answer = Value::object(vec![
        ("collision", Value::Bool(shapes.has_collision())),
        ("primitives", Value::Bool(shapes.has_primitives())),
        ("mesh", Value::Bool(shapes.has_mesh())),
        ("file", file.map_or(Value::Null, text_value)),
        ("assets", shapes.assets().to_value()),
    ])
    .to_text();
    let size = answer.len();
    INPUT.set(answer.into_bytes());
    size
}

/// `ChVehicle::SetVehicleTag`: the next vehicle tag of this instance.
#[no_mangle]
pub extern "C" fn vehicle_next_tag() -> u32 {
    u32::from(next_vehicle_tag())
}

/// The step clock ([StepClock]) with clock readings in seconds. `op` 0
/// resets it, 1 enables (`step` nonzero) or disables soft real-time at `now`,
/// 2 ends the step that began its dynamics at `start` and 3 starts the next
/// step at `now`. Op 2 writes the seconds to wait, the step real-time factor
/// and the dynamics real-time factor to DATA. Returns 1, or 0 for invalid
/// input.
#[no_mangle]
pub extern "C" fn vehicle_clock(op: u32, start: f64, now: f64, step: f64) -> u32 {
    let ns = |t: f64| (0. ..1e9).contains(&t).then_some((t * 1e9) as u64);
    let (Some(start), Some(now)) = (ns(start), ns(now)) else {
        return 0;
    };
    CLOCK.with_borrow_mut(|clock| {
        match op {
            0 => *clock = StepClock::default(),
            1 => clock.enable_realtime(step != 0., now),
            2 => {
                let Some(wait) = clock.advance(start, now, step) else {
                    return 0;
                };
                DATA.set(vec![wait, clock.step_rtf(), clock.rtf()]);
            }
            3 => clock.restart(now),
            _ => return 0,
        }
        1
    })
}
