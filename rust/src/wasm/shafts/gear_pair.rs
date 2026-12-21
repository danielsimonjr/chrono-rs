use super::{super::geometry::DATA, TRAIN};
use crate::shaft::{GearChain, GearMesh, GearPair, GearState, Shaft};
use std::cell::RefCell;

thread_local! {
    static CHAIN:RefCell<Option<GearChain>> = const { RefCell::new(None) };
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

fn shaft(data: &[f64]) -> Option<Shaft> {
    let &[inertia, angle, speed, fixed, _] = data else {
        return None;
    };
    Some(Shaft {
        inertia,
        angle,
        speed,
        torque: 0.,
        fixed: match fixed {
            0. => false,
            1. => true,
            _ => return None,
        },
    })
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
        GearPair::new(
            [shaft(&data[..5])?, shaft(&data[5..])?],
            ratio,
            stiffness,
            damping,
            alpha,
        )?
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

/// Packed shaft rows as in gear_pair_init followed by one ratio, stiffness,
/// damping and initial reaction multiplier per consecutive mesh.
#[no_mangle]
pub extern "C" fn gear_chain_init(count: usize, alpha: f64) -> bool {
    if !(2..=4096).contains(&count) {
        return false;
    }
    let Some(chain) = DATA.with_borrow(|v| {
        if v.len() != 9 * count - 4 {
            return None;
        }
        let (head, tail) = v.split_at(5 * count);
        let mut shafts = Vec::with_capacity(count);
        let mut acceleration = Vec::with_capacity(count);
        for data in head.as_chunks::<5>().0 {
            shafts.push(shaft(data)?);
            acceleration.push(data[4]);
        }
        let mut gears = Vec::with_capacity(count - 1);
        let mut multipliers = Vec::with_capacity(count - 1);
        for &[ratio, stiffness, damping, m] in tail.as_chunks::<4>().0 {
            gears.push(GearMesh {
                ratio,
                stiffness,
                damping,
            });
            multipliers.push(m);
        }
        GearChain::new(shafts, &gears, alpha)?.with_history(&acceleration, &multipliers)
    }) else {
        return false;
    };
    CHAIN.with(|state| state.replace(Some(chain)));
    true
}

#[no_mangle]
pub extern "C" fn gear_chain_step(dt: f64) -> bool {
    CHAIN.with_borrow_mut(|state| {
        state
            .as_mut()
            .is_some_and(|chain| DATA.with_borrow(|t| chain.step(dt, t).is_some()))
    })
}

#[no_mangle]
pub extern "C" fn gear_chain_state() -> usize {
    CHAIN
        .with_borrow(|state| {
            let chain = state.as_ref()?;
            DATA.with_borrow_mut(|values| {
                values.clear();
                for (s, &a) in chain.shafts().iter().zip(chain.acceleration()) {
                    values.extend([s.angle, s.speed, a]);
                }
                for (i, &g) in chain.states().iter().enumerate() {
                    values.extend(fields(g));
                    values.extend(chain.reactions(i)?);
                    values.push(chain.multipliers()[i]);
                }
                Some(values.len())
            })
        })
        .unwrap_or(0)
}
