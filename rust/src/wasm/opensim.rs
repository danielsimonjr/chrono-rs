//! Import the OpenSim tree into the current standalone rigid world.
use super::geometry::{fields, DATA, INPUT};
use super::WORLD;
use crate::math::Vec3;
use crate::opensim::Model;

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn load() -> Option<usize> {
    let model = INPUT.with_borrow(|input| Model::parse(std::str::from_utf8(input).ok()?))?;
    let world = model.system()?;
    let n = model.bodies.len();
    let m = model.joints.len();
    let size = 6 + 14 * n + 10 * m;
    let mut names = model.name;
    let mut out = Vec::new();
    out.try_reserve_exact(size).ok()?;
    out.extend([n as f64, m as f64, 0.]);
    out.extend(xyz(model.gravity));
    for body in model.bodies {
        names.push('\n');
        names.push_str(&body.name);
        out.push(body.mass);
        out.extend(xyz(body.mass_center));
        out.extend(xyz(body.inertia));
        out.extend(fields(body.reference));
    }
    for joint in model.joints {
        names.push('\n');
        names.push_str(&joint.name);
        out.extend([
            joint.kind as u8 as f64,
            joint.parent as f64,
            joint.child as f64,
        ]);
        out.extend(fields(joint.frame));
    }
    for ignored in model.ignored_coordinate_actuators {
        names.push('\n');
        names.push_str(&ignored);
    }
    out[2] = names.len() as f64;
    DATA.with(|slot| slot.replace(out));
    INPUT.with(|slot| slot.replace(names.into_bytes()));
    WORLD.with(|slot| slot.replace(world));
    Some(size)
}

/// On success INPUT holds the model, body, joint and ignored actuator
/// names in order, one per line. Return the length of the numeric report.
#[no_mangle]
pub extern "C" fn parse_opensim() -> usize {
    load().unwrap_or(0)
}
