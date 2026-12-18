//! Shaft brake installation in the coupled rigid-body and shaft system.
use super::{coupled::COUPLINGS, geometry::INPUT, shafts::TRAIN, WORLD};
use crate::brake::{clutch_limit, BrakeSpec};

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
