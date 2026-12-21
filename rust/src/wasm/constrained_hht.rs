//! Slider-pendulum application of the constrained HHT integrator.
use super::geometry::DATA;
use crate::constrained_hht::{AdaptiveHht, Hht, Model, SliderPendulum, State, StepControl};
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

fn append_state(out: &mut Vec<f64>, model: &SliderPendulum, state: &State<4, 2>) {
    let c = model.constraints(state.time, &state.position);
    out.extend([
        state.time,
        model.energy(state),
        c[0].value.hypot(c[1].value),
    ]);
    out.extend(state.position);
    out.extend(state.velocity);
    out.extend(state.acceleration);
    out.extend(state.multipliers);
}

#[no_mangle]
pub extern "C" fn slider_hht_state() -> usize {
    PENDULUM.with_borrow(|simulation| {
        let Some((model, _, state)) = simulation else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            append_state(out, model, state);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn slider_hht_controlled(
    dt: f64,
    stiffness: f64,
    step_size: f64,
    successful_steps: u32,
    min_step: f64,
    relative_tolerance: f64,
    max_attempts: usize,
    state_tolerance: f64,
    multiplier_tolerance: f64,
    max_iterations: usize,
) -> usize {
    if !stiffness.is_finite() || stiffness < 0. || !(1..=256).contains(&max_iterations) {
        return 0;
    }
    PENDULUM.with_borrow_mut(|simulation| {
        let Some((mut model, hht, mut state)) = *simulation else {
            return 0;
        };
        let mut control = StepControl {
            step_size,
            successful_steps,
            min_step,
            relative_tolerance,
            max_attempts,
        };
        let settings = AdaptiveHht {
            alpha: hht.alpha,
            state_tolerance,
            multiplier_tolerance,
            max_iterations,
        };
        model.stiffness = stiffness;
        let Ok(trace) = state.step_controlled(&model, dt, settings, &mut control) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                control.step_size,
                f64::from(control.successful_steps),
                trace.report.accepted as f64,
                trace.report.rejected as f64,
                trace.report.iterations as f64,
            ]);
            for endpoint in &trace.substeps {
                append_state(out, &model, endpoint);
            }
            if !out.iter().all(|x| x.is_finite()) {
                return 0;
            }
            *simulation = Some((model, hht, state));
            out.len()
        })
    })
}
