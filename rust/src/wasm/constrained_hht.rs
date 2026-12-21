//! Slider-pendulum application of the constrained HHT integrator.
use super::geometry::DATA;
use crate::constrained_hht::{Hht, Model, SliderPendulum, State};
use std::cell::RefCell;

type Pendulum = (SliderPendulum, Hht, State<4, 2>);

thread_local! {
    static PENDULUM: RefCell<Option<Pendulum>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn slider_hht_init(
    cart_mass: f64,
    pendulum_mass: f64,
    inertia: f64,
    arm: f64,
    stiffness: f64,
    gravity: f64,
    cart_x: f64,
    angle: f64,
    alpha: f64,
) -> bool {
    if !(-1. / 3.0..=0.).contains(&alpha) {
        return false;
    }
    let model = SliderPendulum {
        cart_mass,
        pendulum_mass,
        inertia,
        arm,
        stiffness,
        gravity,
    };
    let Some(state) = model.initial(cart_x, angle) else {
        return false;
    };
    if !model.energy(&state).is_finite() {
        return false;
    }
    PENDULUM.set(Some((
        model,
        Hht {
            alpha,
            ..Hht::default()
        },
        state,
    )));
    true
}

#[no_mangle]
pub extern "C" fn slider_hht_step(dt: f64) -> bool {
    PENDULUM.with_borrow_mut(|simulation| {
        let Some((model, hht, state)) = simulation else {
            return false;
        };
        let Ok(next) = state.step(model, dt, *hht) else {
            return false;
        };
        if !model.energy(&next).is_finite() {
            return false;
        }
        *state = next;
        true
    })
}

#[no_mangle]
pub extern "C" fn slider_hht_state() -> usize {
    PENDULUM.with_borrow(|simulation| {
        let Some((model, _, state)) = simulation else {
            return 0;
        };
        let c = model.constraints(state.time, &state.position);
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                state.time,
                model.energy(state),
                c[0].value.hypot(c[1].value),
            ]);
            out.extend(state.position);
            out.extend(state.velocity);
            out.extend(state.acceleration);
            out.extend(state.multipliers);
            out.len()
        })
    })
}
