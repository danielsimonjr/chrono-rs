//! Rack-and-pinion steering in the rigid-body world.
use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    math::{Frame, Quat, Vec3},
    steering::{set_steering, steering_state, RackSpec},
};

/// Install a rack from the UTF-8 JSON input buffer at a chassis-local frame.
/// Return link, guide and actuator IDs in DATA, or a count of zero on failure.
#[no_mangle]
pub extern "C" fn steering_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> usize {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    let spec = INPUT.with_borrow(|bytes| RackSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(spec) = spec else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        // Reserve first so a failed allocation cannot leave an unreported rack.
        data.clear();
        if data.try_reserve_exact(3).is_err() {
            return 0;
        }
        let Some(rack) = WORLD.with_borrow_mut(|world| spec.install(world, chassis, frame)) else {
            return 0;
        };
        data.extend([rack.link as f64, rack.guide as f64, rack.actuator as f64]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn steering_set(actuator: usize, input: f64) -> bool {
    WORLD.with_borrow_mut(|world| set_steering(world, actuator, input))
}

/// Report steering input, target travel, actual travel and rack velocity.
#[no_mangle]
pub extern "C" fn steering_read(actuator: usize) -> usize {
    let Some(state) = WORLD.with_borrow(|world| steering_state(world, actuator)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(4).is_err() {
            return 0;
        }
        data.extend([
            state.input,
            state.target,
            state.displacement,
            state.velocity,
        ]);
        data.len()
    })
}
