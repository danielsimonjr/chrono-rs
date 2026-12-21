use super::{super::geometry::DATA, TRAIN};
use crate::shaft::{GearPair, GearState, Shaft};
use std::cell::RefCell;

thread_local! {
    static PAIR: RefCell<Option<GearPair>> = const { RefCell::new(None) };
}

fn fields(state: GearState) -> [f64; 7] {
    [
        state.slip,
        state.rate,
        state.tooth_torque,
        state.torques[0],
        state.torques[1],
        state.energy,
        state.loss_power,
    ]
}

#[no_mangle]
pub extern "C" fn shaft_compliant_state(id: usize) -> usize {
    TRAIN
        .with_borrow(|train| {
            let state = train.links.get(id)?.compliant_gear_state(&train.shafts)?;
            DATA.with_borrow_mut(|values| {
                values.clear();
                values.extend(fields(state));
                Some(values.len())
            })
        })
        .unwrap_or(0)
}

/// Each shaft supplies inertia, angle, speed, fixed flag and acceleration.
#[no_mangle]
pub extern "C" fn gear_pair_init(
    ratio: f64,
    stiffness: f64,
    damping: f64,
    alpha: f64,
    multiplier: f64,
) -> bool {
    let Some(pair) = DATA.with_borrow(|v| {
        let data: &[f64; 10] = v.as_slice().try_into().ok()?;
        let shaft = |i: usize| {
            Some(Shaft {
                inertia: data[i],
                angle: data[i + 1],
                speed: data[i + 2],
                torque: 0.,
                fixed: match data[i + 3] {
                    0. => false,
                    1. => true,
                    _ => return None,
                },
            })
        };
        GearPair::new([shaft(0)?, shaft(5)?], ratio, stiffness, damping, alpha)?
            .with_history([data[4], data[9]], multiplier)
    }) else {
        return false;
    };
    PAIR.with(|state| state.replace(Some(pair)));
    true
}

#[no_mangle]
pub extern "C" fn gear_pair_step(dt: f64, torque_a: f64, torque_b: f64) -> bool {
    PAIR.with_borrow_mut(|state| {
        state
            .as_mut()
            .is_some_and(|pair| pair.step(dt, [torque_a, torque_b]).is_some())
    })
}

#[no_mangle]
pub extern "C" fn gear_pair_state() -> usize {
    PAIR.with_borrow(|state| {
        let Some(pair) = state else {
            return 0;
        };
        DATA.with_borrow_mut(|values| {
            values.clear();
            values.extend(fields(pair.state()));
            for (s, a) in pair.shafts().iter().zip(pair.acceleration()) {
                values.extend([s.angle, s.speed, a]);
            }
            values.extend(pair.reactions());
            values.push(pair.multiplier());
            values.len()
        })
    })
}
