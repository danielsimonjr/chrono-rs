//! Four-wheel driveline assembly for the coupled world and shaft train.
use super::{coupled::COUPLINGS, shafts::TRAIN, WORLD};
use crate::driveline::{self, Driveline4WD};

/// Install the HMMWV driveline using four existing wheel shafts.
/// Return the first gearbox coupling index, or -1 for invalid input.
#[no_mangle]
pub extern "C" fn hmmwv_4wd(chassis: usize, fl: usize, fr: usize, rl: usize, rr: usize) -> i32 {
    WORLD.with_borrow(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| {
                Driveline4WD::hmmwv(world, train, couplings, chassis, [fl, fr, rl, rr])
                    .and_then(|drive| i32::try_from(drive.gears[0]).ok())
                    .unwrap_or(-1)
            })
        })
    })
}

/// Last spindle torque in N·m. Select the left (0) or right (1) wheel.
#[no_mangle]
pub extern "C" fn spindle_torque(differential: usize, clutch: usize, right: u32) -> f64 {
    let right = match right {
        0 => false,
        1 => true,
        _ => return f64::NAN,
    };
    TRAIN.with_borrow(|train| {
        driveline::spindle_torque(train, differential, clutch, right).unwrap_or(f64::NAN)
    })
}
