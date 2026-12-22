//! ChLinkLock subclasses with imposed motion and the other joints that add
//! rows of their own (marker links). Each export validates its input and
//! leaves the world unchanged on failure. Laws use the motion-law encoding
//! of the motor exports: kind 0 constant, 1 ramp, 2 sine, then four values.

use super::{geometry::index, Joint, Vec3, WORLD};
use crate::shaft::MotorFunction;

fn motion_law(kind: f64, a: f64, b: f64, c: f64, d: f64) -> Option<MotorFunction> {
    MotorFunction::unpack(u8::try_from(index(kind)?).ok()?, [a, b, c, d])
}

/// ChLinkLockLinActuator between the world points (ax, ay, az) on body A and
/// (bx, by, bz) on body B. The distance is `law(t) + offset`.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lin_actuator_joint(
    a: usize,
    b: usize,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    kind: f64,
    p0: f64,
    p1: f64,
    p2: f64,
    p3: f64,
    offset: f64,
) -> bool {
    let Some(law) = motion_law(kind, p0, p1, p2, p3) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::lin_actuator(
            a,
            b,
            Vec3::new(ax, ay, az),
            Vec3::new(bx, by, bz),
            law,
            offset,
            world.bodies(),
        ) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}
