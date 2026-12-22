//! Import the OpenSim tree into the current standalone rigid world.
use super::geometry::{fields, DATA, INPUT};
use super::WORLD;
use crate::math::Vec3;
use crate::opensim::Model;
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<Option<Model>> = const { RefCell::new(None) };
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn load() -> Option<usize> {
    let model = INPUT.with_borrow(|input| Model::parse(std::str::from_utf8(input).ok()?))?;
    let world = model.system()?;
    let n = model.bodies.len();
    let m = model.joints.len();
    let size = 6 + 14 * n + 10 * m;
    let mut names = model.name.clone();
    let mut out = Vec::new();
    out.try_reserve_exact(size).ok()?;
    out.extend([n as f64, m as f64, 0.]);
    out.extend(xyz(model.gravity));
    for body in &model.bodies {
        names.push('\n');
        names.push_str(&body.name);
        out.push(body.mass);
        out.extend(xyz(body.mass_center));
        out.extend(xyz(body.inertia));
        out.extend(fields(body.reference));
    }
    for joint in &model.joints {
        names.push('\n');
        names.push_str(&joint.name);
        out.extend([
            joint.kind as u8 as f64,
            joint.parent as f64,
            joint.child as f64,
        ]);
        out.extend(fields(joint.frame));
    }
    for ignored in &model.ignored_coordinate_actuators {
        names.push('\n');
        names.push_str(ignored);
    }
    for actuator in &model.actuators {
        names.push('\n');
        names.push_str(&actuator.name);
    }
    out[2] = names.len() as f64;
    DATA.with(|slot| slot.replace(out));
    INPUT.with(|slot| slot.replace(names.into_bytes()));
    WORLD.with(|slot| slot.replace(world));
    MODEL.with(|slot| slot.replace(Some(model)));
    Some(size)
}

/// On success INPUT holds the model, body, joint, ignored actuator and actuator
/// names in order, one per line. Return the length of the numeric report.
#[no_mangle]
pub extern "C" fn parse_opensim() -> usize {
    load().unwrap_or(0)
}

/// Number of point and torque actuators of the last parsed model; their
/// names follow the ignored coordinate actuator names.
#[no_mangle]
pub extern "C" fn opensim_actuator_count() -> usize {
    MODEL.with_borrow(|model| model.as_ref().map_or(0, |m| m.actuators.len()))
}

/// Place the actuator loads on the current world for its next step, with the
/// modulations in the value array written by `mesh_values`.
#[no_mangle]
pub extern "C" fn opensim_apply(compiled_quirks: bool) -> bool {
    MODEL.with_borrow_mut(|model| {
        let Some(model) = model.as_mut() else {
            return false;
        };
        model.compiled_quirks = compiled_quirks;
        DATA.with_borrow(|values| {
            WORLD.with_borrow_mut(|world| model.apply_actuators(world, values))
        })
    })
}
