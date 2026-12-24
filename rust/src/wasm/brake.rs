//! Simple hub brakes and shaft brakes for the coupled system.
use super::{coupled::COUPLINGS, geometry::INPUT, shafts::TRAIN, WORLD};
use crate::brake::{
    brake_speed, brake_state, clutch_limit, set_brake_tie, set_braking, BrakeSpec, SimpleBrakeSpec,
};

#[no_mangle]
pub extern "C" fn joint_count() -> usize {
    WORLD.with_borrow(|world| world.joints.len())
}

/// Install a simple brake on an existing revolute joint.
#[no_mangle]
pub extern "C" fn simple_brake_json(hub: usize, can_lock: u32) -> i32 {
    let can_lock = match can_lock {
        0 => false,
        1 => true,
        _ => return -1,
    };
    let spec =
        INPUT.with_borrow(|bytes| SimpleBrakeSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(spec) = spec else {
        return -1;
    };
    WORLD.with_borrow_mut(|world| {
        spec.install(world, hub, can_lock)
            .and_then(|id| i32::try_from(id).ok())
            .unwrap_or(-1)
    })
}

#[no_mangle]
pub extern "C" fn simple_brake_set(id: usize, braking: f64) -> bool {
    WORLD.with_borrow_mut(|world| set_braking(world, id, braking))
}

#[no_mangle]
pub extern "C" fn simple_brake_read(id: usize, field: usize) -> f64 {
    WORLD.with_borrow(|world| {
        if field == 3 {
            return brake_speed(world, id).unwrap_or(f64::NAN);
        }
        let Some(state) = brake_state(world, id) else {
            return f64::NAN;
        };
        match field {
            0 => state.modulation,
            1 => state.capacity,
            2 => f64::from(state.locked),
            _ => f64::NAN,
        }
    })
}

/// [crate::brake::simple::set_brake_tie] for brake `id`: the slip in rad/s when `given`, else none.
#[no_mangle]
pub extern "C" fn simple_brake_tie(id: usize, given: bool, slip: f64) -> bool {
    WORLD.with_borrow_mut(|world| set_brake_tie(world, id, given.then_some(slip)))
}

fn install(spec: BrakeSpec, body: usize, axle: usize) -> i32 {
    WORLD.with_borrow(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| {
                spec.install(world, train, couplings, body, axle)
                    .and_then(|brake| i32::try_from(brake.coupling).ok())
                    .unwrap_or(-1)
            })
        })
    })
}

/// Return the new brake coupling ID, or -1 for an invalid specification.
#[no_mangle]
pub extern "C" fn brake_add(
    body: usize,
    axle: usize,
    inertia: f64,
    max_torque: f64,
    tracked: u32,
) -> i32 {
    let tracked = match tracked {
        0 => false,
        1 => true,
        _ => return -1,
    };
    install(
        BrakeSpec {
            inertia,
            max_torque,
            tracked,
        },
        body,
        axle,
    )
}

/// Read one UTF-8 brake specification from the current input buffer.
#[no_mangle]
pub extern "C" fn brake_json(body: usize, axle: usize) -> i32 {
    let spec = INPUT.with_borrow(|bytes| BrakeSpec::from_json(std::str::from_utf8(bytes).ok()?));
    spec.map_or(-1, |spec| install(spec, body, axle))
}

#[no_mangle]
pub extern "C" fn brake_limit(clutch: usize) -> f64 {
    TRAIN.with_borrow(|train| clutch_limit(train, clutch).unwrap_or(f64::NAN))
}
