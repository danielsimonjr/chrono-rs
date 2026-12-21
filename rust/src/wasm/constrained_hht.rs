//! Slider-pendulum application of the constrained HHT integrator.
use super::geometry::DATA;
use crate::constrained_hht::{
    AdaptiveHht, Hht, JacobianUpdate, Model, SliderAssembly, SliderJoint, SliderPendulum, State,
    StepControl, StepReport,
};
use std::cell::RefCell;

type Pendulum = (SliderPendulum, Hht, State<4, 2>);

thread_local! {
    static ASSEMBLY: RefCell<Option<(SliderAssembly, f64)>> = const { RefCell::new(None) };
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
            append_report(out, control, trace.report);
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

fn append_report(out: &mut Vec<f64>, control: StepControl, report: StepReport) {
    out.clear();
    out.extend([
        control.step_size,
        f64::from(control.successful_steps),
        report.accepted as f64,
        report.rejected as f64,
        report.iterations as f64,
    ]);
}

/// Return the number of removed constraints, or -1 for invalid parameters.
#[no_mangle]
pub extern "C" fn slider_assembly_init(
    cart_mass: f64,
    pendulum_mass: f64,
    inertia: f64,
    arm: f64,
    stiffness: f64,
    gravity: f64,
    cart_x: f64,
    angle: f64,
    alpha: f64,
    joint: u32,
    amplitude: f64,
    angular_frequency: f64,
    redundant_guide: u32,
) -> i32 {
    if !(-1. / 3.0..=0.).contains(&alpha) || redundant_guide > 1 {
        return -1;
    }
    let joint = match joint {
        0 => SliderJoint::Lock,
        1 => SliderJoint::Mate,
        _ => return -1,
    };
    let slider = SliderPendulum {
        cart_mass,
        pendulum_mass,
        inertia,
        arm,
        stiffness,
        gravity,
    };
    let Ok(assembly) = SliderAssembly::new(
        slider,
        joint,
        cart_x,
        angle,
        amplitude,
        angular_frequency,
        redundant_guide == 1,
    ) else {
        return -1;
    };
    let removed = assembly.removed_constraints();
    ASSEMBLY.set(Some((assembly, alpha)));
    removed as i32
}

/// 0 selects EVERY_ITERATION, 1 selects EVERY_STEP (Chrono default).
#[no_mangle]
pub extern "C" fn slider_assembly_set_jacobian(method: u32) -> bool {
    let update = match method {
        0 => JacobianUpdate::EveryIteration,
        1 => JacobianUpdate::EveryStep,
        _ => return false,
    };
    ASSEMBLY.with_borrow_mut(|simulation| {
        let Some((assembly, _)) = simulation else {
            return false;
        };
        assembly.set_jacobian_update(update);
        true
    })
}

/// Jacobian strategy, then the last interval and cumulative work, each
/// in the order Newton iterations, matrix setups and linear solves.
#[no_mangle]
pub extern "C" fn slider_assembly_counts() -> usize {
    ASSEMBLY.with_borrow(|simulation| {
        let Some((assembly, _)) = simulation else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(f64::from(
                assembly.jacobian_update() == JacobianUpdate::EveryStep,
            ));
            for counts in [assembly.step_counts(), assembly.counts()] {
                out.extend([
                    counts.iterations as f64,
                    counts.setup_calls as f64,
                    counts.solve_calls as f64,
                ]);
            }
            out.len()
        })
    })
}

fn append_assembly(out: &mut Vec<f64>, state: &State<12, 10>) {
    out.push(state.time);
    out.extend(state.position);
    out.extend(state.velocity);
    out.extend(state.acceleration);
    out.extend(state.multipliers);
}

/// Time, 12 coordinates, 12 speeds, 12 accelerations and ten multipliers.
#[no_mangle]
pub extern "C" fn slider_assembly_state() -> usize {
    ASSEMBLY.with_borrow(|simulation| {
        let Some((assembly, _)) = simulation else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            append_assembly(out, assembly.state());
            out.len()
        })
    })
}

/// Same five report fields as slider_hht_controlled, then all accepted states.
#[no_mangle]
pub extern "C" fn slider_assembly_controlled(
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
    if !(1..=256).contains(&max_iterations) {
        return 0;
    }
    ASSEMBLY.with_borrow_mut(|simulation| {
        let Some((assembly, alpha)) = simulation else {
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
            alpha: *alpha,
            state_tolerance,
            multiplier_tolerance,
            max_iterations,
        };
        let Ok(trace) = assembly.step_controlled(dt, stiffness, settings, &mut control) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            append_report(out, control, trace.report);
            for endpoint in &trace.substeps {
                append_assembly(out, endpoint);
            }
            out.len()
        })
    })
}
