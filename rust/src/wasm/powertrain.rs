//! Two-stage JSON configuration for an isolated powertrain assembly.
use super::geometry::INPUT;
use crate::powertrain::{
    ConfiguredPowertrain, DriveMode, DriveOutput, EngineModel, TransmissionModel,
};
use std::cell::RefCell;

#[derive(Default)]
struct PowertrainSlot {
    pending: Option<EngineModel>,
    active: Option<ConfiguredPowertrain>,
    last: Option<DriveOutput>,
}

thread_local! {
    static POWER: RefCell<PowertrainSlot> = RefCell::new(PowertrainSlot::default());
}

/// Stage an engine without interrupting an already configured assembly.
#[no_mangle]
pub extern "C" fn power_engine() -> bool {
    let engine =
        INPUT.with_borrow(|bytes| EngineModel::from_json(std::str::from_utf8(bytes).ok()?));
    POWER.with_borrow_mut(|slot| {
        slot.pending = engine;
        slot.pending.is_some()
    })
}

/// Complete the staged configuration only after both inputs parse.
#[no_mangle]
pub extern "C" fn power_transmission() -> bool {
    let transmission =
        INPUT.with_borrow(|bytes| TransmissionModel::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(transmission) = transmission else {
        return false;
    };
    POWER.with_borrow_mut(|slot| {
        let Some(engine) = slot.pending.take() else {
            return false;
        };
        slot.active = Some(ConfiguredPowertrain::new(engine, transmission));
        slot.last = None;
        true
    })
}

#[no_mangle]
pub extern "C" fn power_reset() -> bool {
    POWER.with_borrow_mut(|slot| {
        let Some(powertrain) = slot.active.as_mut() else {
            return false;
        };
        powertrain.reset();
        slot.last = None;
        true
    })
}

#[no_mangle]
pub extern "C" fn power_sync(shaft_speed: f64, throttle: f64, mode: i32) -> bool {
    let mode = match mode {
        -1 => DriveMode::Reverse,
        0 => DriveMode::Neutral,
        1 => DriveMode::Forward,
        _ => return false,
    };
    POWER.with_borrow_mut(|slot| {
        let Some(powertrain) = slot.active.as_mut() else {
            return false;
        };
        let Some(output) = powertrain.synchronize(shaft_speed, throttle, mode) else {
            return false;
        };
        slot.last = Some(output);
        true
    })
}

/// Read the most recent successful synchronization since setup or reset.
#[no_mangle]
pub extern "C" fn power_read(field: usize) -> f64 {
    POWER.with_borrow(|slot| {
        let (Some(powertrain), Some(output)) = (&slot.active, &slot.last) else {
            return f64::NAN;
        };
        match field {
            0 => f64::from(powertrain.gear()),
            1 => output.ratio,
            2 => output.motor_speed,
            3 => output.motor_torque,
            4 => output.shaft_torque,
            _ => f64::NAN,
        }
    })
}
