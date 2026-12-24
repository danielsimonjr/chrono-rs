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

/// Field of the queries record: 0 gear, 1 gear ratio, 2 GetMotorSpeed,
/// 3 GetOutputMotorshaftTorque, 4 engine chassis reaction, 5 converter
/// slippage, 6 converter input torque, 7 converter output torque,
/// 8 converter output speed, 9 GetOutputDriveshaftTorque,
/// 10 GetOutputMotorshaftSpeed, 11 transmission chassis reaction.
/// NaN for another field.
pub(super) fn query_field(q: &crate::powertrain::PowertrainQueries, field: usize) -> f64 {
    match field {
        0 => f64::from(q.gear),
        1 => q.gear_ratio,
        2 => q.motor_speed,
        3 => q.motorshaft_torque,
        4 => q.engine_reaction_torque,
        5 => q.converter.slippage,
        6 => q.converter.input_torque,
        7 => q.converter.output_torque,
        8 => q.converter.output_speed,
        9 => q.driveshaft_torque,
        10 => q.motorshaft_speed,
        11 => q.transmission_reaction_torque,
        _ => f64::NAN,
    }
}

/// The template codes of an engine and a transmission in one number:
/// 16 times the engine code (0 shafts, 1 simple, 2 simple map) plus the
/// transmission code (0 automatic shafts, 1 manual shafts, 2 simple map,
/// 3 simple CVT).
pub(super) fn template_code(
    engine: crate::powertrain::EngineTemplate,
    transmission: crate::powertrain::TransmissionTemplate,
) -> i32 {
    use crate::powertrain::{EngineTemplate as E, TransmissionTemplate as T};
    let e = match engine {
        E::Shafts => 0,
        E::Simple => 1,
        E::SimpleMap => 2,
    };
    let t = match transmission {
        T::AutomaticShafts => 0,
        T::ManualShafts => 1,
        T::AutomaticSimpleMap => 2,
        T::AutomaticSimpleCvt => 3,
    };
    16 * e + t
}

/// Copy a parameter list into the output buffer; its length, 0 on failure.
pub(super) fn write_parameters(values: &[f64]) -> usize {
    super::geometry::DATA.with_borrow_mut(|out| {
        out.clear();
        if out.try_reserve_exact(values.len()).is_err() {
            return 0;
        }
        out.extend_from_slice(values);
        out.len()
    })
}

/// One field of [ConfiguredPowertrain::queries] (see [query_field]); NaN
/// without a configured powertrain.
#[no_mangle]
pub extern "C" fn power_query(field: usize) -> f64 {
    POWER.with_borrow(|slot| {
        slot.active
            .as_ref()
            .map_or(f64::NAN, |p| query_field(&p.queries(), field))
    })
}

/// [template_code] of the configured powertrain; -1 without one.
#[no_mangle]
pub extern "C" fn power_templates() -> i32 {
    POWER.with_borrow(|slot| {
        slot.active.as_ref().map_or(-1, |p| {
            template_code(p.engine().template(), p.transmission().template())
        })
    })
}

/// [ConfiguredPowertrain::parameters] in the output buffer; its length,
/// 0 without a configured powertrain.
#[no_mangle]
pub extern "C" fn power_parameters() -> usize {
    POWER.with_borrow(|slot| {
        slot.active
            .as_ref()
            .map_or(0, |p| write_parameters(&p.parameters()))
    })
}
