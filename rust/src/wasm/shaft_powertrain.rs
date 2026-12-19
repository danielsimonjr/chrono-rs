//! Stage a pair of vehicle descriptions for the coupled shaft train.
use super::{coupled::COUPLINGS, geometry::INPUT, shafts::TRAIN, WORLD};
use crate::powertrain::{ShaftPowertrain, ShaftPowertrainSpec};
use std::cell::RefCell;

thread_local! {
    static ENGINE: RefCell<Option<String>> = const { RefCell::new(None) };
    static LAST: RefCell<Option<ShaftPowertrain>> = const { RefCell::new(None) };
}

/// Take ownership of the input allocation before JS writes the transmission.
/// The native parser validates the two descriptions together at installation.
#[no_mangle]
pub extern "C" fn shaft_power_engine() -> bool {
    LAST.set(None);
    ENGINE.set(None);
    let Ok(text) = String::from_utf8(INPUT.take()) else {
        return false;
    };
    if text.trim().is_empty() {
        return false;
    }
    ENGINE.set(Some(text));
    true
}

/// Consume the staged engine even on failure, so a later request cannot
/// inadvertently install a transmission with an old engine.
#[no_mangle]
pub extern "C" fn shaft_power_install(chassis: usize, drive: usize) -> bool {
    LAST.set(None);
    let Some(engine) = ENGINE.take() else {
        return false;
    };
    let spec = INPUT.with_borrow(|bytes| {
        ShaftPowertrainSpec::from_json(&engine, std::str::from_utf8(bytes).ok()?)
    });
    let Some(spec) = spec else {
        return false;
    };
    let installed = WORLD.with_borrow(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS
                .with_borrow_mut(|couplings| spec.install(world, train, couplings, chassis, drive))
        })
    });
    let success = installed.is_some();
    LAST.set(installed);
    success
}

/// Copy out component IDs from the latest installation. Missing components,
/// unknown fields and failed installations return -1.
#[no_mangle]
pub extern "C" fn shaft_power_id(field: usize) -> i32 {
    LAST.with_borrow(|last| {
        let model = last.as_ref()?;
        let id = match field {
            0 => model.motor,
            1 => model.block,
            2 => model.input,
            3 => model.engine,
            4 => model.converter?,
            5 => model.transmission,
            6 => model.clutch?,
            7 => model.coupling,
            _ => return None,
        };
        i32::try_from(id).ok()
    })
    .unwrap_or(-1)
}

/// Optional converter and clutch IDs use -1. Gear -2 requests automatic
/// shifting, while -1, 0 and positive gears select reverse, neutral and forward.
#[no_mangle]
pub extern "C" fn shaft_power_control(
    engine: usize,
    transmission: usize,
    converter: i32,
    clutch: i32,
    throttle: f64,
    gear: i32,
    clutch_pedal: f64,
) -> bool {
    if converter < -1 || clutch < -1 || gear < -2 {
        return false;
    }
    let ids = (
        engine,
        transmission,
        usize::try_from(converter).ok(),
        usize::try_from(clutch).ok(),
    );
    let gear = (gear != -2).then_some(gear);
    TRAIN.with_borrow_mut(|train| {
        crate::powertrain::shaft_controls(train, ids, throttle, gear, clutch_pedal)
    })
}
