//! `ChParserVehicleYAML`: one parser with its vehicle per Wasm instance (`mbs_yaml::car`). Text goes through the input
//! buffer with NUL between fields, numbers through the number buffer. A call that can be refused returns minus the length of
//! the message, which the input buffer then holds.
use super::geometry::DATA;
use super::rig_parser::{answer, read_scene};
use super::yaml_parser::give;
use crate::math::Vec3;
use crate::mbs_yaml::car::{CreatedVehicle, VehicleParser};
use crate::mbs_yaml::utils::VisualizationType;
use crate::mbs_yaml::vehicle::{VehicleDescription, VehicleKind};
use crate::vehicle_core::DriverCommands;
use std::cell::RefCell;
use std::collections::BTreeMap;

struct Loaded {
    parser: VehicleParser,
    /// The files of the caller by their names.
    files: BTreeMap<String, String>,
}

thread_local! {
    static LOADED: RefCell<Option<Loaded>> = const { RefCell::new(None) };
}

/// The base class of the parser, for the exports of `yaml_parser`.
pub(super) fn with_base<T>(f: impl FnOnce(&mut crate::mbs_yaml::ParserYaml) -> T) -> Option<T> {
    LOADED.with_borrow_mut(|l| Some(f(l.as_mut()?.parser.parser_mut())))
}

fn call(f: impl FnOnce(&mut Loaded) -> Result<usize, String>) -> isize {
    answer(LOADED.with_borrow_mut(|l| f(l.as_mut().ok_or("no parser is loaded")?)))
}

fn created(l: &mut Loaded) -> Result<&mut CreatedVehicle, String> {
    Ok(l.parser.created_mut().ok_or("there is no vehicle")?)
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

/// `ChParserVehicleYAML(file)` and `CreateSystem` of the files of `read_scene`. Returns 0; a refusal keeps the parser of
/// before.
#[no_mangle]
pub extern "C" fn vehicle_parser_load(compiled_quirks: bool) -> isize {
    let made = read_scene(|wrapper, read, reference, exists| {
        let d = VehicleDescription::load(wrapper, read, reference, exists);
        let d = d.map_err(|e| e.to_string())?;
        VehicleParser::new(d, compiled_quirks).map_err(|e| e.to_string())
    });
    answer(made.map(|(parser, files)| {
        LOADED.set(Some(Loaded { parser, files }));
        0
    }))
}

/// `CreateVehicle` with the files of [vehicle_parser_load]. Returns 0; a refusal keeps the vehicle of before.
#[no_mangle]
pub extern "C" fn vehicle_parser_create() -> isize {
    call(|l| {
        let files = l.files.iter().map(|(k, v)| (k.as_str(), v.as_str()));
        let made = l.parser.create_vehicle(&files.collect());
        made.map(|_| 0).map_err(|e| e.to_string())
    })
}

/// The number buffer: `HasModelData`, `OutputEnabled`, whether the vehicle is tracked, `GetTimestep` (s), whether there is a
/// vehicle and a terrain, the subsystems with output (chassis, axles, steerings, track assemblies, driveline), then the
/// `VisualizationType` or -1 of the chassis, trailer, subchassis, suspension, steering, wheels, tires and track parts.
/// Returns the count.
#[no_mangle]
pub extern "C" fn vehicle_parser_info() -> isize {
    call(|l| {
        let p = &l.parser;
        let outputs = p.created().map(|c| c.outputs).unwrap_or_default();
        let mut out = vec![
            flag(p.has_model_data()),
            flag(p.parser().output_enabled()),
            flag(p.description.model.kind == VehicleKind::Tracked),
            p.timestep(),
            flag(p.vehicle().is_some()),
            flag(p.terrain().is_some()),
            flag(outputs.chassis),
            outputs.axles as f64,
            outputs.steerings as f64,
            outputs.tracks as f64,
            flag(outputs.driveline),
        ];
        let v = p.visuals();
        let kind = |v: Option<VisualizationType>| v.map_or(-1., |v| f64::from(v as u8));
        out.extend(
            [
                Some(v.chassis),
                v.trailer,
                v.subchassis,
                Some(v.suspension),
                v.steering,
                v.wheel,
                v.tire,
                v.track,
            ]
            .map(kind),
        );
        let size = out.len();
        DATA.set(out);
        Ok(size)
    })
}

/// `PrintOutputFileInfo`: returns the length of the text in the input buffer.
#[no_mangle]
pub extern "C" fn vehicle_parser_file_info() -> isize {
    call(|l| Ok(give(l.parser.print_output_file_info().into_bytes()) as usize))
}

/// `ChVehicle::Synchronize` with throttle, steering, braking and clutch, limited to their ranges as by `ChDriver`, then `Advance` and `DoStepDynamics` over `step` in s.
/// Returns 0; a refusal keeps the state.
#[no_mangle]
pub extern "C" fn vehicle_parser_advance(
    throttle: f64,
    steering: f64,
    braking: f64,
    clutch: f64,
    step: f64,
) -> isize {
    call(|l| {
        let c = created(l)?;
        let mut driver = DriverCommands::default();
        let valid = driver.set_throttle(throttle)
            && driver.set_steering(steering)
            && driver.set_braking(braking)
            && driver.set_clutch(clutch);
        if !valid {
            return Err("a driver input is not a number".to_owned());
        }
        let mut trial = c.clone();
        if !trial.synchronize(&driver) {
            return Err("the vehicle refused the inputs".to_owned());
        }
        trial
            .advance(step)
            .map_err(|e| format!("the step failed: {e:?}"))?;
        *c = trial;
        Ok(0)
    })
}

/// The state of the vehicle in the number buffer: time (s), position (m) and rotation of the chassis reference frame, speed (m/s),
/// output torque (N·m), engine and transmission motorshaft speed (rad/s), gear, driveshaft speed (rad/s), mass (kg), then
/// position, rotation, velocity (m/s) and angular velocity (rad/s) of each spindle or body. Returns the count.
#[no_mangle]
pub extern "C" fn vehicle_parser_state() -> isize {
    call(|l| {
        let c = created(l)?;
        let (r, parts) = c
            .report()
            .zip(c.parts())
            .ok_or("the vehicle has no state")?;
        let frame = |f: crate::math::Frame| {
            let (p, q) = (f.position, f.rotation);
            [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
        };
        let mut out = vec![r.time];
        out.extend(frame(r.frame));
        out.extend([
            r.speed,
            r.output_torque,
            r.motor_speed,
            r.motorshaft_speed,
            f64::from(r.gear),
            r.driveshaft_speed,
            r.mass,
        ]);
        for m in parts {
            out.extend(frame(m.frame));
            for v in [m.velocity, m.angular_velocity] {
                out.extend([v.x, v.y, v.z]);
            }
        }
        let size = out.len();
        DATA.set(out);
        Ok(size)
    })
}

/// `GetHeight`, `GetNormal` and `GetCoefficientFriction` of the terrain below a point in m, in the number buffer. Returns 5.
#[no_mangle]
pub extern "C" fn vehicle_parser_terrain(x: f64, y: f64, z: f64) -> isize {
    call(|l| {
        let terrain = l.parser.terrain().ok_or("there is no terrain")?;
        let s = terrain.query(Vec3::new(x, y, z));
        let s = s.ok_or("the point is not finite")?;
        DATA.set(vec![
            s.height, s.normal.x, s.normal.y, s.normal.z, s.friction,
        ]);
        Ok(5)
    })
}
