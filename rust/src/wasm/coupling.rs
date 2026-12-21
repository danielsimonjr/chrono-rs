//! One in-process, serial sphere-drop exchange per Wasm instance.
use super::geometry::DATA;
use crate::coupling::{Buoyancy, DropState, SphereDrop, SphereDropConfig};
use std::cell::RefCell;

thread_local! {
    static DROP: RefCell<Option<SphereDrop>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn drop_init(windows: u32) -> bool {
    let Some(drop) = DATA.with_borrow(|input| {
        let &[mass, gravity, height, velocity, window_size, solid_step, radius, density, drag_coefficient, fluid_gravity] = input.as_slice() else {
            return None;
        };
        SphereDrop::new(SphereDropConfig {
            mass, gravity, height, velocity, window_size, windows, solid_step,
            fluid: Buoyancy { radius, density, drag_coefficient, gravity: fluid_gravity },
        })
    }) else {
        return false;
    };
    DROP.with(|slot| slot.replace(Some(drop)));
    true
}

#[no_mangle]
pub extern "C" fn drop_sample(height: f64, velocity: f64) -> usize {
    let Some(load) = DROP.with_borrow(|slot| slot.as_ref()?.fluid().sample(height, velocity))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([load.depth, load.buoyancy, load.drag, load.force]);
        data.len()
    })
}

fn values(state: DropState) -> [f64; 5] {
    [
        f64::from(state.window),
        state.time,
        state.height,
        state.velocity,
        state.acceleration,
    ]
}

#[no_mangle]
pub extern "C" fn drop_exchange(action: u32, force: f64) -> usize {
    DROP.with_borrow_mut(|slot| {
        let Some(drop) = slot.as_mut() else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            let exchange = match action {
                0 => {
                    data.extend(values(drop.state()));
                    return data.len();
                }
                1 => drop.trial(),
                2 => drop.trial_with_force(force),
                3 => drop.accept(),
                4 => return usize::from(drop.reject()),
                5 => drop.step(),
                _ => return 0,
            };
            let Some(exchange) = exchange else { return 0 };
            data.extend(values(exchange.start));
            data.extend(values(exchange.end));
            data.extend([
                f64::from(exchange.substeps),
                exchange.depth,
                exchange.force,
                exchange.solid_impulse,
                exchange.fluid_impulse,
            ]);
            data.len()
        })
    })
}
