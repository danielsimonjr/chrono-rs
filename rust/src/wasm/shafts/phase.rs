use super::{super::geometry::DATA, has_room, TRAIN};
use crate::shaft::GearMode;

#[no_mangle]
pub extern "C" fn phased_gear_add(a: usize, b: usize, ratio: f64) -> i32 {
    if !TRAIN.with_borrow(has_room) {
        return -1;
    }
    TRAIN.with_borrow_mut(|train| {
        let Ok(id) = i32::try_from(train.links.len()) else {
            return -1;
        };
        train.add_phased_gear(a, b, ratio).map_or(-1, |_| id)
    })
}

#[no_mangle]
pub extern "C" fn phased_planetary_add(
    a: usize,
    b: usize,
    c: usize,
    x: f64,
    y: f64,
    z: f64,
) -> i32 {
    if !TRAIN.with_borrow(has_room) {
        return -1;
    }
    TRAIN.with_borrow_mut(|train| {
        let Ok(id) = i32::try_from(train.links.len()) else {
            return -1;
        };
        train
            .add_phased_planetary([a, b, c], [x, y, z])
            .map_or(-1, |_| id)
    })
}

#[no_mangle]
pub extern "C" fn shaft_phase_correction(id: usize, enabled: u32) -> bool {
    enabled <= 1 && TRAIN.with_borrow_mut(|t| t.set_phase_correction(id, enabled == 1))
}

#[no_mangle]
pub extern "C" fn phased_gear_ratio(id: usize, ratio: f64) -> bool {
    TRAIN.with_borrow_mut(|t| t.set_gear_ratio(id, ratio))
}

#[no_mangle]
pub extern "C" fn phased_gear_mode(id: usize, kind: u32, x: f64, y: f64) -> bool {
    let mode = match kind {
        0 => GearMode::Rigid,
        1 | 2 => GearMode::Compliant {
            enabled: kind == 1,
            stiffness: x,
            damping: y,
        },
        3 => GearMode::Stiffness(x),
        4 => GearMode::Damping(x),
        5 => GearMode::Teeth {
            tangential: x,
            radius: y,
        },
        _ => return false,
    };
    TRAIN.with_borrow_mut(|t| t.set_gear_mode(id, mode))
}

#[no_mangle]
pub extern "C" fn phased_planetary_ratios(id: usize, x: f64, y: f64, z: f64) -> bool {
    TRAIN.with_borrow_mut(|t| t.set_planetary_ratios(id, [x, y, z]))
}

#[no_mangle]
pub extern "C" fn phased_planetary_disabled(id: usize, disabled: u32) -> bool {
    disabled <= 1 && TRAIN.with_borrow_mut(|t| t.set_planetary_disabled(id, disabled == 1))
}

#[no_mangle]
pub extern "C" fn phased_gear_force(id: usize, radius: f64) -> f64 {
    TRAIN.with_borrow(|t| {
        t.phased_gear_state(id)
            .and_then(|s| s.tangential_force(radius))
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn phased_gear_state(id: usize) -> usize {
    let Some(s) = TRAIN.with_borrow(|t| t.phased_gear_state(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend(s.shafts.map(|v| v as f64));
        d.extend([
            s.ratio,
            f64::from(s.avoid_phase_drift),
            f64::from(s.compliant),
            s.stiffness,
            s.damping,
            s.violation,
            s.rate,
        ]);
        d.extend(s.reactions);
        d.extend(s.loads);
        d.push(crate::shaft::PhasedGearState::BILATERAL_CONSTRAINTS as f64);
        d.len()
    })
}

#[no_mangle]
pub extern "C" fn phased_planetary_state(id: usize) -> usize {
    let Some(s) = TRAIN.with_borrow(|t| t.phased_planetary_state(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend(s.shafts.map(|v| v as f64));
        d.extend(s.ratios);
        d.extend(s.speeds);
        d.extend(s.reactions);
        d.extend([
            f64::from(s.avoid_phase_drift),
            f64::from(s.disabled),
            s.violation,
            s.rate,
        ]);
        if let Some(r) = s.ordinary {
            d.push(r);
        }
        d.len()
    })
}
