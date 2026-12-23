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
        record::{PartRecord, VehicleCheckpoint, VehicleRecord, WheelLocation},
        StepClock,
    },
    wheel::Side,
    wheeled::{RigVisualization, SuspensionRigSpec},
};
use std::cell::RefCell;

/// Largest message in bytes.
const MAX_MESSAGE: usize = 1 << 20;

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
            let item = |b: &crate::vehicle_core::record::BodyItem| {
                Value::object(vec![
                    ("name", text_value(&b.name)),
                    ("id", Value::Int(b.id)),
                ])
            };
            return Some(Value::Array(
                car.body_list().into_iter().map(item).collect(),
            ));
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
            car.set_output(format, mode, a.text(2)?, a.text(3)?, a.number(4)?)?;
        }
        "outputDue" => return Some(car.output_due(a.number(0)?).map_or(Value::Null, Value::Int)),
        "outputTargets" => {
            let targets = car.output_targets().into_iter().map(|t| {
                let parts = t.parts.iter().map(|p| p.to_value()).collect();
                Value::object(vec![
                    ("file", Value::Str(t.file)),
                    ("parts", Value::Array(parts)),
                ])
            });
            return Some(Value::Array(targets.collect()));
        }
        "checkpointParts" => {
            let names = car
                .checkpoint_parts()
                .into_iter()
                .map(|p| text_value(&p.name));
            return Some(Value::Array(names.collect()));
        }
        "readCheckpoint" => {
            let file = VehicleCheckpoint::parse(a.text(0)?, &car.checkpoint_parts())?;
            let numbers =
                |row: &[f64]| Value::Array(row.iter().copied().map(Value::Float).collect());
            let parts = file.parts.iter().map(|p| {
                Value::object(vec![
                    (
                        "bodies",
                        Value::Array(p.bodies.iter().map(|b| numbers(&b.fields())).collect()),
                    ),
                    (
                        "shafts",
                        Value::Array(p.shafts.iter().map(|s| numbers(s)).collect()),
                    ),
                    (
                        "internal",
                        Value::Array(p.internal.iter().map(|l| text_value(l)).collect()),
                    ),
                ])
            });
            return Some(Value::object(vec![
                ("time", Value::Float(file.time)),
                ("parts", Value::Array(parts.collect())),
                ("text", Value::Str(file.to_ascii(&car.checkpoint_parts())?)),
            ]));
        }
        "constraintViolations" => {
            // With a rig file, those of the tested parts.
            let groups = match a.0.first() {
                Some(_) => SuspensionRigSpec::from_json(a.text(0)?)?.constraint_violations(car),
                None => car.constraint_violations(),
            };
            let groups = groups.into_iter().map(|g| {
                let joints = g.joints.into_iter().map(|(name, v)| {
                    let v = Value::Array(v.into_iter().map(Value::Float).collect());
                    Value::object(vec![("name", Value::Str(name)), ("violations", v)])
                });
                let side = match g.side {
                    Some(Side::Left) => text_value("left"),
                    Some(Side::Right) => text_value("right"),
                    None => Value::Null,
                };
                Value::object(vec![
                    ("index", Value::Int(g.index as i64)),
                    ("side", side),
                    ("joints", Value::Array(joints.collect())),
                ])
            });
            return Some(Value::Array(groups.collect()));
        }
        "subsystemTypes" => return Some(Value::Str(car.subsystem_types(a.flag(0)?))),
        _ => return None,
    }
    Some(Value::Null)
}

fn message(bytes: &[u8]) -> Option<String> {
    if bytes.len() > MAX_MESSAGE {
        return None;
    }
    let request = Value::parse(std::str::from_utf8(bytes).ok()?)?;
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
        _ => return None,
    };
    Some(Value::object(vec![("record", record), ("result", result)]).to_text())
}

/// Apply one operation to a part or vehicle record. INPUT holds the JSON
/// message `{kind, record, op, args}` of at most 1 MiB and receives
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
