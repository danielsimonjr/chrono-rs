//! Shaft driveline assembly for the coupled world and shaft train.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::driveline::{self, track, ShaftDriveline, ShaftSpec, SimpleDriveline};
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
    save_ids(drive)
}

pub(super) fn save_ids(drive: Option<ShaftDriveline>) -> bool {
    let success = drive.is_some();
    LAST.set(drive);
    success
}

fn read_json<T>(parse: fn(&str) -> Option<T>) -> Option<T> {
    INPUT.with_borrow(|bytes| parse(std::str::from_utf8(bytes).ok()?))
}

/// Install a two- or four-wheel shaft driveline from the JSON input buffer.
#[no_mangle]
pub extern "C" fn driveline_json(
    chassis: usize,
    count: usize,
    a: usize,
    b: usize,
    c: usize,
    d: usize,
) -> bool {
    let wheels = [a, b, c, d];
    save_ids(read_json(ShaftSpec::from_json).and_then(|spec| {
        let axles = wheels.get(..count)?;
        WORLD.with_borrow(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install(world, train, couplings, chassis, axles)
                })
            })
        })
    }))
}

/// Replace the shaft speeds in DATA with the drive speed followed by
/// wheel torques when available. Return zero on invalid input.
#[no_mangle]
pub extern "C" fn simple_driveline(count: usize, torque: f64) -> i32 {
    let Some(spec) = read_json(SimpleDriveline::from_json) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        if data.len() != count {
            return None;
        }
        let (speed, torques) = spec.evaluate(data, torque)?;
        let torques = torques.unwrap_or_default();
        let size = torques.len().checked_add(1)?;
        let result = i32::try_from(size).ok()?;
        data.try_reserve_exact(size.saturating_sub(count)).ok()?;
        data.clear();
        data.push(speed);
        data.extend(torques);
        Some(result)
    })
    .unwrap_or(0)
}

/// Attach a tracked driveline using defaults (0) or a UTF-8 JSON
/// specification from the input buffer (1).
#[no_mangle]
pub extern "C" fn track_add(chassis: usize, left: usize, right: usize, json: u32) -> bool {
    let spec = match json {
        0 => Some(track::TrackSpec::default()),
        1 => read_json(track::TrackSpec::from_json),
        _ => None,
    };
    save_ids(spec.and_then(|spec| {
        WORLD.with_borrow(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install(world, train, couplings, chassis, [left, right])
                })
            })
        })
    }))
}

fn field_at<const N: usize>(values: Option<[f64; N]>, field: usize) -> f64 {
    values
        .and_then(|v| v.get(field).copied())
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn track_torque(differential: usize, side: usize) -> f64 {
    TRAIN.with_borrow(|train| field_at(track::sprocket_torques(train, differential), side))
}

#[no_mangle]
pub extern "C" fn track_braking(steering: f64, braking: f64, side: usize) -> f64 {
    field_at(track::brake_inputs(steering, braking), side)
}

#[no_mangle]
pub extern "C" fn track_simple(
    left_speed: f64,
    right_speed: f64,
    torque: f64,
    steering: f64,
    bias: f64,
    gyration: u32,
    field: usize,
) -> f64 {
    let gyration = match gyration {
        0 => false,
        1 => true,
        _ => return f64::NAN,
    };
    field_at(
        track::simple_split([left_speed, right_speed], torque, steering, bias, gyration),
        field,
    )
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

#[no_mangle]
pub extern "C" fn track_bias() -> f64 {
    INPUT
        .with_borrow(|bytes| track::simple_bias(std::str::from_utf8(bytes).ok()?))
        .unwrap_or(f64::NAN)
}
