//! Shaft driveline assembly for the coupled world and shaft train.
use super::{coupled::COUPLINGS, shafts::TRAIN, WORLD};
use crate::driveline::{self, ShaftDriveline};
use std::cell::RefCell;

thread_local! {
    // Temporary copyout for JS. The mechanical state lives in TRAIN and COUPLINGS.
    static LAST: RefCell<Option<ShaftDriveline>> = const { RefCell::new(None) };
}

fn install(model: u32, chassis: usize, axles: &[usize]) -> Option<ShaftDriveline> {
    let build = match (model, axles.len()) {
        (0, 2 | 4) => ShaftDriveline::hmmwv,
        (1, 2 | 4 | 6 | 8) => ShaftDriveline::mrole,
        _ => return None,
    };
    WORLD.with_borrow(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| build(world, train, couplings, chassis, axles))
        })
    })
}

/// Install the HMMWV driveline using four existing wheel shafts.
/// Return the first gearbox coupling index, or -1 for invalid input.
#[no_mangle]
pub extern "C" fn hmmwv_4wd(chassis: usize, fl: usize, fr: usize, rl: usize, rr: usize) -> i32 {
    let drive = install(0, chassis, &[fl, fr, rl, rr]);
    LAST.set(drive);
    driveline_id(6, 0)
}

/// Model 0 is HMMWV and model 1 is MROLE. Read only the first count
/// wheel shafts, in left/right pairs from front to rear.
#[no_mangle]
pub extern "C" fn driveline_add(
    model: u32,
    chassis: usize,
    count: usize,
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    e: usize,
    f: usize,
    g: usize,
    h: usize,
) -> bool {
    let wheels = [a, b, c, d, e, f, g, h];
    let drive = wheels
        .get(..count)
        .and_then(|axles| install(model, chassis, axles));
    let success = drive.is_some();
    LAST.set(drive);
    success
}

/// Copy one ID from the latest assembly. Missing fields and indices return -1.
#[no_mangle]
pub extern "C" fn driveline_id(field: u32, index: usize) -> i32 {
    LAST.with_borrow(|last| {
        let drive = last.as_ref()?;
        let id = match field {
            0 if index == 0 => drive.drive,
            1 => *drive.branches.get(index)?,
            2 => *drive.carriers.get(index)?,
            3 => *drive.groups.get(index)?,
            4 => *drive.differentials.get(index)?,
            5 => *drive.locks.get(index)?,
            6 => *drive.gears.get(index)?,
            7 if index == 0 => drive.hang_on?,
            _ => return None,
        };
        i32::try_from(id).ok()
    })
    .unwrap_or(-1)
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
