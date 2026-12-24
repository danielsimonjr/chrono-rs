//! Stage a pair of vehicle descriptions for the coupled shaft train.
use super::{coupled::COUPLINGS, geometry::INPUT, shafts::TRAIN, WORLD};
use crate::powertrain::{
    DriveMode, ShaftPowertrain, ShaftPowertrainAssembly, ShaftPowertrainSpec, ShaftTorques,
};
use std::cell::RefCell;

thread_local! {
    static ENGINE: RefCell<Option<String>> = const { RefCell::new(None) };
    static LAST: RefCell<Option<ShaftPowertrain>> = const { RefCell::new(None) };
    static ASSEMBLY: RefCell<Option<Assembly>> = const { RefCell::new(None) };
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

/// A ChPowertrainAssembly of shaft classes on the coupled system: the IDs,
/// the descriptions, the drive mode and the element torques that the last
/// Synchronize found, which the next step applies.
struct Assembly {
    ids: ShaftPowertrainAssembly,
    spec: ShaftPowertrainSpec,
    mode: DriveMode,
    torques: Option<ShaftTorques>,
}

/// `ChPowertrainAssembly::Initialize` of the staged engine and the
/// transmission in the input on the chassis body: separate engine and
/// transmission shafts ([ShaftPowertrainSpec::install_assembly]). With
/// `linear_clutch` the manual clutch takes the stick/slip decisions of a
/// linear solver. Replaces an earlier assembly of this module; the staged
/// engine is consumed even on failure, which leaves the systems unchanged.
#[no_mangle]
pub extern "C" fn shaft_assembly_install(chassis: usize, linear_clutch: bool) -> bool {
    ASSEMBLY.set(None);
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
            COUPLINGS.with_borrow_mut(|couplings| {
                let mut trial = train.clone();
                let ids = spec.install_assembly(world, &mut trial, couplings, chassis)?;
                if let (true, Some(clutch)) = (linear_clutch, ids.clutch) {
                    if !trial.set_linear_clutch(clutch, true) {
                        return None;
                    }
                }
                *train = trial;
                Some(ids)
            })
        })
    });
    let Some(ids) = installed else {
        return false;
    };
    ASSEMBLY.set(Some(Assembly {
        ids,
        spec,
        mode: DriveMode::Forward,
        torques: None,
    }));
    true
}

/// Shaft and element IDs of the assembly: 0 engine motorshaft, 1 engine
/// block, 2 transmission motorshaft, 3 driveshaft, 4 transmission block,
/// 5 ingear shaft, 6 engine, 7 gearbox, 8 converter, 9 clutch, 10 and 11
/// the block couplings. -1 for an absent element or without an assembly.
#[no_mangle]
pub extern "C" fn shaft_assembly_id(field: usize) -> i32 {
    ASSEMBLY
        .with_borrow(|a| {
            let ids = a.as_ref()?.ids;
            let id = match field {
                0 => ids.engine_motor,
                1 => ids.engine_block,
                2 => ids.motor,
                3 => ids.drive,
                4 => ids.block,
                5 => ids.input,
                6 => ids.engine,
                7 => ids.transmission,
                8 => ids.converter?,
                9 => ids.clutch?,
                10 | 11 => ids.couplings[field - 10],
                _ => return None,
            };
            i32::try_from(id).ok()
        })
        .unwrap_or(-1)
}

/// `ChAutomaticTransmission::SetDriveMode` (mode -1 reverse, 0 neutral,
/// 1 forward; 2 keeps the mode) then `ChPowertrainAssembly::Synchronize`
/// with the throttle and clutch fractions and the driveshaft speed in
/// rad/s. `gear` -2 keeps the gear and its shift mode, -1, 0 or a forward
/// gear selects it with manual shifting. Records the element torques
/// before the change for [shaft_assembly_advance]. Rejected input leaves
/// the systems and the assembly unchanged.
#[no_mangle]
pub extern "C" fn shaft_assembly_sync(
    throttle: f64,
    clutch: f64,
    gear: i32,
    speed: f64,
    mode: i32,
) -> bool {
    let mode = match mode {
        -1 => Some(DriveMode::Reverse),
        0 => Some(DriveMode::Neutral),
        1 => Some(DriveMode::Forward),
        2 => None,
        _ => return false,
    };
    if gear < -2 {
        return false;
    }
    let gear = (gear != -2).then_some(gear);
    ASSEMBLY.with_borrow_mut(|slot| {
        let Some(a) = slot.as_mut() else {
            return false;
        };
        TRAIN.with_borrow_mut(|train| {
            let Some(torques) = a.ids.element_torques(train) else {
                return false;
            };
            let mut trial = train.clone();
            let new_mode = mode.unwrap_or(a.mode);
            if new_mode != a.mode && a.ids.select_drive_mode(&mut trial, new_mode).is_none() {
                return false;
            }
            if a.ids
                .synchronize(&mut trial, throttle, clutch, gear, speed)
                .is_none()
            {
                return false;
            }
            *train = trial;
            a.mode = new_mode;
            a.torques = Some(torques);
            true
        })
    })
}

/// [ShaftPowertrainAssembly::advance] by `dt` seconds with the element
/// torques of the last [shaft_assembly_sync] (the present ones without
/// one). Failure leaves the systems unchanged.
#[no_mangle]
pub extern "C" fn shaft_assembly_advance(dt: f64) -> bool {
    if !(dt.is_finite() && dt > 0.) {
        return false;
    }
    ASSEMBLY.with_borrow_mut(|slot| {
        let Some(a) = slot.as_mut() else {
            return false;
        };
        WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    let Some(torques) = a.torques.or_else(|| a.ids.element_torques(train)) else {
                        return false;
                    };
                    let done = a.ids.advance(world, train, couplings, dt, torques).is_ok();
                    if done {
                        a.torques = None;
                    }
                    done
                })
            })
        })
    })
}

/// One field of [ShaftPowertrainAssembly::queries] (the fields of
/// [super::powertrain::query_field]); NaN without an assembly or when its
/// IDs no longer match the systems.
#[no_mangle]
pub extern "C" fn shaft_assembly_query(field: usize) -> f64 {
    ASSEMBLY.with_borrow(|slot| {
        let Some(a) = slot.as_ref() else {
            return f64::NAN;
        };
        TRAIN.with_borrow(|train| {
            COUPLINGS.with_borrow(|couplings| {
                a.ids
                    .queries(train, couplings)
                    .map_or(f64::NAN, |q| super::powertrain::query_field(&q, field))
            })
        })
    })
}

/// The template code of the assembly ([super::powertrain::template_code]); -1 without one.
#[no_mangle]
pub extern "C" fn shaft_assembly_templates() -> i32 {
    ASSEMBLY.with_borrow(|slot| {
        slot.as_ref().map_or(-1, |a| {
            let (e, t) = a.spec.templates();
            super::powertrain::template_code(e, t)
        })
    })
}

/// [ShaftPowertrainSpec::parameters] in the output buffer; its length, 0
/// without an assembly.
#[no_mangle]
pub extern "C" fn shaft_assembly_parameters() -> usize {
    ASSEMBLY.with_borrow(|slot| {
        slot.as_ref().map_or(0, |a| {
            super::powertrain::write_parameters(&a.spec.parameters())
        })
    })
}
