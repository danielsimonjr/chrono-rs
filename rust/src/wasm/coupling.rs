//! One in-process, serial sphere-drop exchange per Wasm instance.
use super::geometry::DATA;
use crate::coupling::{
    Buoyancy, DropState, Exchange, InterfaceMap, IterationSettings, SphereDrop, SphereDropConfig,
};
use crate::math::Vec3;
use std::cell::RefCell;

thread_local! {
    static MAPPING: RefCell<Option<InterfaceMap>> = const { RefCell::new(None) };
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

fn write_exchange(data: &mut Vec<f64>, exchange: Exchange) {
    data.extend(values(exchange.start));
    data.extend(values(exchange.end));
    data.extend([
        f64::from(exchange.substeps),
        exchange.depth,
        exchange.force,
        exchange.solid_impulse,
        exchange.fluid_impulse,
    ]);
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
            write_exchange(data, exchange);
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn drop_implicit(
    fluid_step: f64,
    tolerance: f64,
    relaxation: f64,
    max_iterations: u32,
) -> usize {
    let Some(trace) = DROP.with_borrow_mut(|slot| {
        slot.as_mut()?.trial_implicit(IterationSettings {
            fluid_step,
            tolerance,
            relaxation,
            max_iterations,
        })
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(trace.converged),
            trace.solid_steps.len() as f64,
            trace.fluid_steps.len() as f64,
        ]);
        data.extend(trace.solid_steps);
        data.extend(trace.fluid_steps);
        for trial in trace.iterations {
            write_exchange(data, trial.exchange);
            let load = trial.response;
            data.extend([
                load.depth,
                load.buoyancy,
                load.drag,
                load.force,
                trial.residual,
            ]);
        }
        data.len()
    })
}

fn vectors(data: &[f64]) -> Option<Vec<Vec3>> {
    let (rows, []) = data.as_chunks::<3>() else {
        return None;
    };
    (rows.len() <= 200_001).then(|| rows.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect())
}

#[no_mangle]
pub extern "C" fn coupling_map_init(solid: usize) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(points) = vectors(data) else {
            return 0;
        };
        let Some((left, right)) = points.split_at_checked(solid) else {
            return 0;
        };
        let Some(map) = InterfaceMap::new(left, right) else {
            return 0;
        };
        data.clear();
        data.extend(map.indices().iter().map(|&i| i as f64));
        MAPPING.with(|slot| slot.replace(Some(map)));
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn coupling_map_apply(conservative: bool) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(result) = MAPPING.with_borrow(|slot| {
            let map = slot.as_ref()?;
            let input = vectors(data)?;
            if conservative {
                map.conservative(&input)
            } else {
                map.consistent(&input)
            }
        }) else {
            return 0;
        };
        data.clear();
        for p in result {
            data.extend([p.x, p.y, p.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn coupling_map_resultant() -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((force, moment)) = MAPPING.with_borrow(|slot| {
            let map = slot.as_ref()?;
            let input = vectors(data)?;
            let (loads, rest) = input.split_at_checked(map.indices().len())?;
            let (center, points) = rest.split_first()?;
            map.resultant(loads, points, *center)
        }) else {
            return 0;
        };
        data.clear();
        data.extend([force.x, force.y, force.z, moment.x, moment.y, moment.z]);
        data.len()
    })
}
