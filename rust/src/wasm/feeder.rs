//! ChFeeder of the world: the vibrating feeder that sets the tangential speed of the NSC contacts of one body.
//! Parameters and results pass through the values buffer of `mesh_values` and `output_buffer`.
use super::{geometry::DATA, WORLD};
use crate::math::{Frame, Quat, Vec3};

/// A body index passed as a number: a whole number within the index range.
fn body(value: f64) -> Option<usize> {
    (value.fract() == 0. && (0. ..=f64::from(u32::MAX)).contains(&value)).then_some(value as usize)
}

/// Adds a ChFeeder of the body `object` with a zero vibration. Returns its index, or -1 for a missing body or past
/// `MAX_FEEDERS`.
#[no_mangle]
pub extern "C" fn feeder_add(object: f64) -> i32 {
    let Some(object) = body(object) else {
        return -1;
    };
    WORLD
        .with_borrow_mut(|w| w.add_feeder(object))
        .map_or(-1, |id| id as i32)
}

/// Change one setting: 0 SetFeederObject (the body index in `value`), 1 SetFeederVibration with x, y, z, qw, qx,
/// qy, qz, v_x, v_y, v_z, w_x, w_y, w_z of the values buffer, 2 the compiled quirks (0 or 1). Returns 0, or -1 with
/// no change.
#[no_mangle]
pub extern "C" fn feeder_set(id: usize, op: u32, value: f64) -> i32 {
    let d = DATA.with_borrow(Clone::clone);
    WORLD
        .with_borrow_mut(|w| match op {
            0 => w.set_feeder_object(id, body(value)?).ok(),
            1 => {
                let [x, y, z, qw, qx, qy, qz, vx, vy, vz, wx, wy, wz] =
                    <[f64; 13]>::try_from(&d[..]).ok()?;
                let frame = Frame {
                    position: Vec3::new(x, y, z),
                    rotation: Quat::new(qw, qx, qy, qz),
                };
                w.set_feeder_vibration(id, frame, Vec3::new(vx, vy, vz), Vec3::new(wx, wy, wz))
                    .ok()
            }
            2 => {
                let on = match value {
                    0. => false,
                    1. => true,
                    _ => return None,
                };
                w.set_feeder_compiled_quirks(id, on).ok()
            }
            _ => None,
        })
        .map_or(-1, |()| 0)
}

/// Write the state of a feeder to the values buffer and return its length (18), or -1: the body, the vibration
/// frame (x, y, z, qw, qx, qy, qz), v_x, v_y, v_z, w_x, w_y, w_z, the compiled quirks and the three sizes
/// GetNumCoordsPosLevel, GetNumCoordsVelLevel and GetNumConstraintsBilateral.
#[no_mangle]
pub extern "C" fn feeder_state(id: usize) -> i32 {
    let Some(feeder) = WORLD.with_borrow(|w| w.feeder(id).copied()) else {
        return -1;
    };
    let (frame, v, w) = feeder.vibration();
    let (p, q) = (frame.position, frame.rotation);
    let mut out = vec![
        feeder.body() as f64,
        p.x,
        p.y,
        p.z,
        q.w,
        q.x,
        q.y,
        q.z,
        v.x,
        v.y,
        v.z,
        w.x,
        w.y,
        w.z,
    ];
    out.push(f64::from(u8::from(feeder.compiled_quirks())));
    out.extend(
        [
            crate::physics::Feeder::NUM_COORDS_POS_LEVEL,
            crate::physics::Feeder::NUM_COORDS_VEL_LEVEL,
            crate::physics::Feeder::NUM_CONSTRAINTS_BILATERAL,
        ]
        .map(|n| n as f64),
    );
    let n = out.len() as i32;
    DATA.with(|d| d.replace(out));
    n
}
