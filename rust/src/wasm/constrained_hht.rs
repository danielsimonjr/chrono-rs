//! Slider-pendulum application of the constrained HHT integrator.
use super::chrono_archive::{flag, settings_words};
use super::geometry::{index, DATA, INPUT};
use crate::constrained_hht::{
    AdaptiveHht, AssemblyLevel, AssemblyReport, AssemblySettings, Convergence, DynamicsMethod,
    DynamicsReport, Hht, ImplicitMethod, ImplicitReport, ImplicitSettings, JacobianUpdate,
    KinematicsReport, Model, NewmarkSettings, SliderAssembly, SliderJoint, SliderPendulum, State,
    StepControl, StepPolicy, StepReport, SystemAssemblyReport, SystemAssemblySettings,
};
use crate::solver::ChronoPsor;
use crate::timestepper::{ExplicitMethod, ExplicitStepper, Projection};
use std::cell::RefCell;

type Pendulum = (SliderPendulum, Hht, State<4, 2>, Option<Convergence>);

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
        None,
    )));
    true
}

#[no_mangle]
pub extern "C" fn slider_hht_step(dt: f64) -> bool {
    PENDULUM.with_borrow_mut(|simulation| {
        let Some((model, hht, state, check)) = simulation else {
            return false;
        };
        let Ok(next) = state.step(model, dt, *hht) else {
            return false;
        };
        if !model.energy(&next).is_finite() {
            return false;
        }
        *state = next;
        *check = None;
        true
    })
}

fn append_state(out: &mut Vec<f64>, model: &SliderPendulum, state: &State<4, 2>) {
    let c = model.constraints(state.time, &state.position);
    out.extend([
        state.time,
        model.energy(state),
        crate::math::hypot(c[0].value, c[1].value),
    ]);
    out.extend(state.position);
    out.extend(state.velocity);
    out.extend(state.acceleration);
    out.extend(state.multipliers);
}

#[no_mangle]
pub extern "C" fn slider_hht_state() -> usize {
    PENDULUM.with_borrow(|simulation| {
        let Some((model, _, state, _)) = simulation else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            append_state(out, model, state);
            out.len()
        })
    })
}

pub(super) fn parse_policy(
    enabled: u32,
    accept_terminated: u32,
    max_success_iterations: usize,
    required_successful_steps: u32,
    increase_factor: f64,
    decrease_factor: f64,
) -> Option<StepPolicy> {
    (enabled <= 1 && accept_terminated <= 1).then_some(StepPolicy {
        enabled: enabled == 1,
        accept_terminated: accept_terminated == 1,
        max_success_iterations,
        required_successful_steps,
        increase_factor,
        decrease_factor,
    })
}

// Maintain the original signatures and five-value header. The explicit
// policy variants add a termination count ahead of the accepted states.
macro_rules! slider_exports {
    ($legacy:ident, $explicit:ident, $run:ident) => {
        #[no_mangle]
        pub extern "C" fn $legacy(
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
            $run(
                dt,
                stiffness,
                StepControl {
                    step_size,
                    successful_steps,
                    min_step,
                    relative_tolerance,
                    max_attempts,
                },
                AdaptiveHht {
                    state_tolerance,
                    multiplier_tolerance,
                    max_iterations,
                    ..Default::default()
                },
                None,
            )
        }

        #[no_mangle]
        pub extern "C" fn $explicit(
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
            enabled: u32,
            accept_terminated: u32,
            max_success_iterations: usize,
            required_successful_steps: u32,
            increase_factor: f64,
            decrease_factor: f64,
        ) -> usize {
            let Some(policy) = parse_policy(
                enabled,
                accept_terminated,
                max_success_iterations,
                required_successful_steps,
                increase_factor,
                decrease_factor,
            ) else {
                return 0;
            };
            $run(
                dt,
                stiffness,
                StepControl {
                    step_size,
                    successful_steps,
                    min_step,
                    relative_tolerance,
                    max_attempts,
                },
                AdaptiveHht {
                    state_tolerance,
                    multiplier_tolerance,
                    max_iterations,
                    ..Default::default()
                },
                Some(policy),
            )
        }
    };
}

slider_exports!(
    slider_hht_controlled,
    slider_hht_controlled_policy,
    run_pendulum
);
slider_exports!(
    slider_assembly_controlled,
    slider_assembly_controlled_policy,
    run_assembly
);

fn run_pendulum(
    dt: f64,
    stiffness: f64,
    mut control: StepControl,
    mut settings: AdaptiveHht,
    policy: Option<StepPolicy>,
) -> usize {
    if !stiffness.is_finite() || stiffness < 0. || !(1..=256).contains(&settings.max_iterations) {
        return 0;
    }
    PENDULUM.with_borrow_mut(|simulation| {
        let Some((mut model, hht, mut state, _)) = *simulation else {
            return 0;
        };
        settings.alpha = hht.alpha;
        model.stiffness = stiffness;
        let result = match policy {
            Some(p) => state.step_with_policy(
                &model,
                dt,
                settings,
                &mut control,
                JacobianUpdate::EveryIteration,
                p,
            ),
            None => state.step_controlled(&model, dt, settings, &mut control),
        };
        let Ok(trace) = result else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            append_report(out, control, trace.report, policy.is_some());
            for endpoint in &trace.substeps {
                append_state(out, &model, endpoint);
            }
            if !out.iter().all(|x| x.is_finite()) {
                return 0;
            }
            *simulation = Some((model, hht, state, Some(trace.convergence)));
            out.len()
        })
    })
}

pub(super) fn append_report(
    out: &mut Vec<f64>,
    control: StepControl,
    report: StepReport,
    explicit: bool,
) {
    out.clear();
    out.extend([
        control.step_size,
        f64::from(control.successful_steps),
        report.accepted as f64,
        report.rejected as f64,
        report.iterations as f64,
    ]);
    if explicit {
        out.push(report.terminated as f64);
    }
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

/// ChTimestepperImplicit::JacobianUpdate enum order.
#[no_mangle]
pub extern "C" fn slider_assembly_set_jacobian(method: u32) -> bool {
    let update = match method {
        0 => JacobianUpdate::EveryIteration,
        1 => JacobianUpdate::EveryStep,
        2 => JacobianUpdate::Never,
        3 => JacobianUpdate::Automatic,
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

#[no_mangle]
pub extern "C" fn slider_assembly_force_setup() -> bool {
    ASSEMBLY.with_borrow_mut(|simulation| {
        let Some((assembly, _)) = simulation else {
            return false;
        };
        assembly.force_setup();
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
            out.push(match assembly.jacobian_update() {
                JacobianUpdate::EveryIteration => 0.,
                JacobianUpdate::EveryStep => 1.,
                JacobianUpdate::Never => 2.,
                JacobianUpdate::Automatic => 3.,
            });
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

#[no_mangle]
pub extern "C" fn slider_assembly_terminated() -> f64 {
    ASSEMBLY.with_borrow(|simulation| {
        simulation
            .as_ref()
            .map_or(-1., |(assembly, _)| assembly.num_terminated() as f64)
    })
}

fn run_assembly(
    dt: f64,
    stiffness: f64,
    mut control: StepControl,
    mut settings: AdaptiveHht,
    policy: Option<StepPolicy>,
) -> usize {
    if !(1..=256).contains(&settings.max_iterations) {
        return 0;
    }
    ASSEMBLY.with_borrow_mut(|simulation| {
        let Some((assembly, alpha)) = simulation else {
            return 0;
        };
        settings.alpha = *alpha;
        let result = match policy {
            Some(p) => assembly.step_with_policy(dt, stiffness, settings, &mut control, p),
            None => assembly.step_controlled(dt, stiffness, settings, &mut control),
        };
        let Ok(trace) = result else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            append_report(out, control, trace.report, policy.is_some());
            for endpoint in &trace.substeps {
                append_assembly(out, endpoint);
            }
            out.len()
        })
    })
}

fn internal_entries(entries: [f64; 2]) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(entries);
        out.len()
    })
}

/// ChTimestepperImplicit has exactly two numeric checkpoint entries.
#[no_mangle]
pub extern "C" fn implicit_save_internal_state(step_size: f64, successful_steps: u32) -> usize {
    let control = StepControl {
        step_size,
        successful_steps,
        ..Default::default()
    };
    control.save_internal_state().map_or(0, internal_entries)
}

#[no_mangle]
pub extern "C" fn implicit_load_internal_state(step_size: f64, successful_steps: f64) -> usize {
    let mut control = StepControl::default();
    if control
        .load_internal_state(&[step_size, successful_steps])
        .is_err()
    {
        return 0;
    }
    internal_entries([control.step_size, f64::from(control.successful_steps)])
}

#[no_mangle]
pub extern "C" fn slider_assembly_save_checkpoint(step_size: f64, successful_steps: u32) -> usize {
    ASSEMBLY.with_borrow(|simulation| {
        let Some((assembly, _)) = simulation else {
            return 0;
        };
        let control = StepControl {
            step_size,
            successful_steps,
            ..Default::default()
        };
        let Ok(text) = assembly.save_checkpoint(&control) else {
            return 0;
        };
        let len = text.len();
        INPUT.set(text.into_bytes());
        len
    })
}

#[no_mangle]
pub extern "C" fn slider_assembly_load_checkpoint() -> usize {
    ASSEMBLY.with_borrow_mut(|simulation| {
        let Some((assembly, _)) = simulation else {
            return 0;
        };
        let mut control = StepControl::default();
        let loaded = INPUT.with_borrow(|bytes| {
            if bytes.len() > 8192 {
                return false;
            }
            std::str::from_utf8(bytes)
                .is_ok_and(|text| assembly.load_checkpoint(text, &mut control).is_ok())
        });
        if !loaded {
            return 0;
        }
        internal_entries([control.step_size, f64::from(control.successful_steps)])
    })
}

pub(super) fn write_convergence(report: Option<Convergence>, format: u32) -> usize {
    let Some(check) = report else {
        return 0;
    };
    let text = match format {
        0 => {
            return DATA.with_borrow_mut(|out| {
                out.clear();
                out.extend([
                    check.dynamics_residual,
                    check.constraint_violation,
                    check.state_wrms,
                    check.multiplier_wrms,
                    check.absolute_tolerance,
                    check.estimated_rate.unwrap_or(0.),
                    f64::from(check.estimated_rate.is_some()),
                    f64::from(check.residual_passed()),
                    f64::from(check.update_passed()),
                ]);
                out.len()
            })
        }
        1 => check.residual_test_report(),
        2 => check.convergence_report(),
        _ => return 0,
    };
    let size = text.len();
    INPUT.set(text.into_bytes());
    size
}

#[no_mangle]
pub extern "C" fn slider_hht_convergence(format: u32) -> usize {
    PENDULUM.with_borrow(|simulation| {
        write_convergence(simulation.as_ref().and_then(|entry| entry.3), format)
    })
}

#[no_mangle]
pub extern "C" fn slider_assembly_convergence(format: u32) -> usize {
    ASSEMBLY.with_borrow(|simulation| {
        write_convergence(
            simulation
                .as_ref()
                .and_then(|(assembly, _)| assembly.convergence()),
            format,
        )
    })
}

/// 0/1/3/4 select reduced EVERY_STEP/EVERY_ITERATION/NEVER/AUTOMATIC. The full
/// assembly (2) reuses the update policy configured by its setter.
#[no_mangle]
pub extern "C" fn slider_newmark(
    kind: u32,
    dt: f64,
    stiffness: f64,
    gamma: f64,
    beta: f64,
    max_iterations: usize,
    relative_tolerance: f64,
    state_tolerance: f64,
    multiplier_tolerance: f64,
    accept_terminated: u32,
) -> usize {
    if !stiffness.is_finite()
        || stiffness < 0.
        || !(1..=256).contains(&max_iterations)
        || accept_terminated > 1
    {
        return 0;
    }
    let settings = NewmarkSettings {
        gamma,
        beta,
        max_iterations,
        relative_tolerance,
        state_tolerance,
        multiplier_tolerance,
        accept_terminated: accept_terminated == 1,
    };
    let result = match kind {
        0 | 1 | 3 | 4 => PENDULUM.with_borrow_mut(|simulation| {
            let (mut model, hht, mut state, _) = (*simulation)?;
            let update = match kind {
                0 => JacobianUpdate::EveryStep,
                1 => JacobianUpdate::EveryIteration,
                3 => JacobianUpdate::Never,
                _ => JacobianUpdate::Automatic,
            };
            model.stiffness = stiffness;
            let report = state.step_newmark(&model, dt, settings, update).ok()?;
            if !model.energy(&state).is_finite() {
                return None;
            }
            *simulation = Some((model, hht, state, None));
            Some(report)
        }),
        2 => ASSEMBLY.with_borrow_mut(|simulation| {
            let (assembly, _) = simulation.as_mut()?;
            assembly.step_newmark(dt, stiffness, settings).ok()
        }),
        _ => None,
    };
    let Some(report) = result else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            report.counts.iterations as f64,
            report.counts.setup_calls as f64,
            report.counts.solve_calls as f64,
            f64::from(report.terminated),
            report.dynamics_residual,
            report.constraint_violation,
        ]);
        data.len()
    })
}

fn append_implicit<const M: usize>(report: ImplicitReport<M>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            report.counts.iterations as f64,
            report.counts.setup_calls as f64,
            report.counts.solve_calls as f64,
            f64::from(report.terminated),
        ]);
        data.extend(report.multipliers);
        data.len()
    })
}

/// Reduced slider (0) or full assembly (1). Use -1 to disable recovery clamping.
#[no_mangle]
pub extern "C" fn slider_implicit(
    kind: u32,
    dt: f64,
    stiffness: f64,
    method: usize,
    max_iterations: usize,
    relative_tolerance: f64,
    state_tolerance: f64,
    multiplier_tolerance: f64,
    accept_terminated: u32,
    max_recovery_speed: f64,
) -> usize {
    let Some(&method) = ImplicitMethod::ALL.get(method) else {
        return 0;
    };
    if !stiffness.is_finite()
        || stiffness < 0.
        || !(1..=256).contains(&max_iterations)
        || accept_terminated > 1
    {
        return 0;
    }
    let settings = ImplicitSettings {
        max_iterations,
        relative_tolerance,
        state_tolerance,
        multiplier_tolerance,
        accept_terminated: accept_terminated == 1,
        max_recovery_speed: (max_recovery_speed != -1.).then_some(max_recovery_speed),
    };
    match kind {
        0 => PENDULUM.with_borrow_mut(|simulation| {
            let (mut model, hht, mut state, _) = (*simulation)?;
            model.stiffness = stiffness;
            let report = state.step_implicit(&model, dt, method, settings).ok()?;
            if !model.energy(&state).is_finite() {
                return None;
            }
            *simulation = Some((model, hht, state, None));
            Some(append_implicit(report))
        }),
        1 => ASSEMBLY.with_borrow_mut(|simulation| {
            let (assembly, _) = simulation.as_mut()?;
            assembly
                .step_implicit(dt, stiffness, method, settings)
                .ok()
                .map(append_implicit)
        }),
        _ => None,
    }
    .unwrap_or(0)
}

pub(super) fn explicit_stepper(method: usize, ck: f64, cr: f64) -> Option<ExplicitStepper> {
    let mut stepper = ExplicitStepper {
        method: *ExplicitMethod::ALL.get(method)?,
        ..Default::default()
    };
    if (ck, cr) != (-1., 0.) {
        stepper.set_constraints_as_penalty(Some((ck, cr))).ok()?;
    }
    Some(stepper)
}

/// Reduced slider (0) or full assembly (1). Penalty stiffness -1 selects
/// direct acceleration constraints with centered finite differences.
#[no_mangle]
pub extern "C" fn slider_explicit(
    kind: u32,
    dt: f64,
    stiffness: f64,
    method: usize,
    ck: f64,
    cr: f64,
) -> usize {
    let Some(stepper) = explicit_stepper(method, ck, cr) else {
        return 0;
    };
    if !stiffness.is_finite() || stiffness < 0. {
        return 0;
    }
    let report = match kind {
        0 => PENDULUM.with_borrow_mut(|simulation| {
            let (mut model, hht, mut state, _) = (*simulation)?;
            model.stiffness = stiffness;
            let report = state.step_explicit(&model, dt, stepper).ok()?;
            if !model.energy(&state).is_finite() {
                return None;
            }
            *simulation = Some((model, hht, state, None));
            Some(report)
        }),
        1 => ASSEMBLY.with_borrow_mut(|simulation| {
            let (assembly, _) = simulation.as_mut()?;
            assembly.step_explicit(dt, stiffness, stepper).ok()
        }),
        _ => None,
    };
    let Some(report) = report else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([report.solve_calls as f64, report.lumping_error]);
        out.len()
    })
}

fn projection_settings(
    stabilization: f64,
    max_recovery_speed: f64,
    max_iterations: usize,
    tolerance: f64,
    omega: f64,
    sharpness: f64,
    warm_start: u32,
) -> Option<Projection> {
    if warm_start > 1 {
        return None;
    }
    let projection = Projection {
        stabilization,
        max_recovery_speed,
        solver: ChronoPsor {
            max_iterations,
            tolerance,
            omega,
            sharpness,
            warm_start: warm_start == 1,
        },
    };
    Some(projection)
}

fn projection_result(report: Option<crate::constrained_hht::ProjectedReport>) -> usize {
    let Some(report) = report else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            report.solve_calls as f64,
            report.lumping_error,
            report.iterations as f64,
            report.max_violation,
        ]);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn system_projected(
    dt: f64,
    method: usize,
    ck: f64,
    cr: f64,
    stabilization: f64,
    max_recovery_speed: f64,
    max_iterations: usize,
    tolerance: f64,
    omega: f64,
    sharpness: f64,
    warm_start: u32,
) -> usize {
    let Some(stepper) = explicit_stepper(method, ck, cr) else {
        return 0;
    };
    let Some(projection) = projection_settings(
        stabilization,
        max_recovery_speed,
        max_iterations,
        tolerance,
        omega,
        sharpness,
        warm_start,
    ) else {
        return 0;
    };
    let report =
        super::WORLD.with_borrow_mut(|world| world.step_projected(dt, stepper, projection).ok());
    projection_result(report)
}

#[no_mangle]
pub extern "C" fn slider_projected(
    kind: u32,
    dt: f64,
    stiffness: f64,
    method: usize,
    ck: f64,
    cr: f64,
    stabilization: f64,
    max_recovery_speed: f64,
    max_iterations: usize,
    tolerance: f64,
    omega: f64,
    sharpness: f64,
    warm_start: u32,
) -> usize {
    let Some(stepper) = explicit_stepper(method, ck, cr) else {
        return 0;
    };
    if !stiffness.is_finite() || stiffness < 0. {
        return 0;
    }
    let Some(projection) = projection_settings(
        stabilization,
        max_recovery_speed,
        max_iterations,
        tolerance,
        omega,
        sharpness,
        warm_start,
    ) else {
        return 0;
    };
    let report = match kind {
        0 => PENDULUM.with_borrow_mut(|simulation| {
            let (mut model, hht, mut state, _) = (*simulation)?;
            model.stiffness = stiffness;
            let report = state.step_projected(&model, dt, stepper, projection).ok()?;
            if !model.energy(&state).is_finite() {
                return None;
            }
            *simulation = Some((model, hht, state, None));
            Some(report)
        }),
        1 => ASSEMBLY.with_borrow_mut(|simulation| {
            let (assembly, _) = simulation.as_mut()?;
            assembly
                .step_projected(dt, stiffness, stepper, projection)
                .ok()
        }),
        _ => None,
    };
    projection_result(report)
}

#[no_mangle]
pub extern "C" fn slider_bias(kind: u32, interval: f64, forward: u32) -> usize {
    if forward > 1 {
        return 0;
    }
    let values = match kind {
        0 => PENDULUM.with_borrow(|simulation| {
            let (model, _, state, _) = simulation.as_ref()?;
            Some(
                state
                    .constraint_bias(model, interval, forward == 1)
                    .ok()?
                    .to_vec(),
            )
        }),
        1 => ASSEMBLY.with_borrow(|simulation| {
            let (assembly, _) = simulation.as_ref()?;
            Some(
                assembly
                    .constraint_bias(interval, forward == 1)
                    .ok()?
                    .to_vec(),
            )
        }),
        _ => None,
    };
    let Some(values) = values else {
        return 0;
    };
    let count = values.len();
    DATA.set(values);
    count
}

fn append_assembly_report<const M: usize>(report: AssemblyReport<M>) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            report.exit_flag as usize as f64,
            report.last_iterations as f64,
            report.position_solves as f64,
            report.solve_calls as f64,
            report.last_residual_norm(),
            report.last_update_norm(),
        ]);
        out.extend(report.multipliers);
        out.len()
    })
}

/// ChAssemblyAnalysis on a reduced (0) or full (1) assembly.
#[no_mangle]
pub extern "C" fn slider_assemble(
    kind: u32,
    action: u32,
    dt: f64,
    max_iterations: usize,
    relative_tolerance_update: f64,
    absolute_tolerance_update: f64,
    absolute_tolerance_residual: f64,
    bias_interval: f64,
) -> usize {
    let Some(level) = AssemblyLevel::from_mask(action) else {
        return 0;
    };
    let settings = AssemblySettings {
        dt,
        max_iterations,
        relative_tolerance_update,
        absolute_tolerance_update,
        absolute_tolerance_residual,
        bias_interval,
    };
    match kind {
        0 => PENDULUM.with_borrow_mut(|simulation| {
            let (model, hht, mut state, _) = (*simulation)?;
            let report = state.assemble(&model, level, settings).ok()?;
            if !model.energy(&state).is_finite() {
                return None;
            }
            *simulation = Some((model, hht, state, None));
            Some(append_assembly_report(report))
        }),
        1 => ASSEMBLY.with_borrow_mut(|simulation| {
            let (assembly, _) = simulation.as_mut()?;
            assembly
                .assemble(level, settings)
                .ok()
                .map(append_assembly_report)
        }),
        _ => None,
    }
    .unwrap_or(0)
}

fn system_assembly_data(report: SystemAssemblyReport) -> [f64; 7] {
    [
        report.exit_flag as usize as f64,
        report.position_solves as f64,
        report.solve_calls as f64,
        report.model_size,
        report.position_residual,
        report.velocity_residual,
        report.acceleration_error,
    ]
}

fn append_system_assembly(report: SystemAssemblyReport) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(system_assembly_data(report));
        out.len()
    })
}

/// ChSystem::DoAssembly. A zero sweep limit selects direct elimination.
#[no_mangle]
pub extern "C" fn slider_do_assembly(
    kind: u32,
    action: u32,
    max_iterations: usize,
    relative_tolerance_update: f64,
    absolute_tolerance_update: f64,
    absolute_tolerance_residual: f64,
    acceleration_tolerance: f64,
    sweeps: usize,
    tolerance: f64,
    omega: f64,
    sharpness: f64,
) -> usize {
    let Some(level) = AssemblyLevel::from_mask(action) else {
        return 0;
    };
    let settings = SystemAssemblySettings {
        max_iterations,
        relative_tolerance_update,
        absolute_tolerance_update,
        absolute_tolerance_residual,
        acceleration_tolerance,
        solver: (sweeps != 0).then_some(ChronoPsor {
            max_iterations: sweeps,
            tolerance,
            omega,
            sharpness,
            warm_start: false,
        }),
    };
    match kind {
        0 => PENDULUM.with_borrow_mut(|simulation| {
            let (model, hht, mut state, _) = (*simulation)?;
            let report = state.do_assembly(&model, level, settings).ok()?;
            if !model.energy(&state).is_finite() {
                return None;
            }
            *simulation = Some((model, hht, state, None));
            Some(append_system_assembly(report))
        }),
        1 => ASSEMBLY.with_borrow_mut(|simulation| {
            let (assembly, _) = simulation.as_mut()?;
            assembly
                .do_assembly(level, settings)
                .ok()
                .map(append_system_assembly)
        }),
        _ => None,
    }
    .unwrap_or(0)
}

fn append_kinematics(report: KinematicsReport) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            report.exit_flag as usize as f64,
            report.steps as f64,
            report.last_step,
            report.position_solves as f64,
            report.solve_calls as f64,
        ]);
        if let Some(last) = report.last {
            out.extend(system_assembly_data(last));
        }
        out.len()
    })
}

/// One signed kinematic step (0) or repeated positive frame steps (1).
#[no_mangle]
pub extern "C" fn slider_kinematics(
    kind: u32,
    frame: u32,
    target: f64,
    step: f64,
    acceleration_tolerance: f64,
    sweeps: usize,
    tolerance: f64,
    omega: f64,
    sharpness: f64,
) -> usize {
    if frame > 1 || !target.is_finite() {
        return 0;
    }
    let settings = SystemAssemblySettings {
        acceleration_tolerance,
        solver: (sweeps != 0).then_some(ChronoPsor {
            max_iterations: sweeps,
            tolerance,
            omega,
            sharpness,
            warm_start: false,
        }),
        ..Default::default()
    };
    let within_budget = |time: f64| {
        // Bound nested PSOR work before attempting a multi-step frame.
        frame == 0
            || target <= time
            || sweeps == 0
            || ((target - time) / step).ceil() * (sweeps as f64) <= 1_000_000.
    };
    match kind {
        0 => PENDULUM.with_borrow_mut(|simulation| {
            let (model, hht, mut state, _) = (*simulation)?;
            if !within_budget(state.time) {
                return None;
            }
            let report = if frame == 0 {
                state.do_step_kinematics(&model, step, settings)
            } else {
                state.do_frame_kinematics(&model, target, step, settings)
            }
            .ok()?;
            if !model.energy(&state).is_finite() {
                return None;
            }
            if report.steps != 0 {
                *simulation = Some((model, hht, state, None));
            }
            Some(append_kinematics(report))
        }),
        1 => ASSEMBLY.with_borrow_mut(|simulation| {
            let (assembly, _) = simulation.as_mut()?;
            if !within_budget(assembly.state().time) {
                return None;
            }
            let report = if frame == 0 {
                assembly.do_step_kinematics(step, settings)
            } else {
                assembly.do_frame_kinematics(target, step, settings)
            }
            .ok()?;
            Some(append_kinematics(report))
        }),
        _ => None,
    }
    .unwrap_or(0)
}

fn dynamics_method(method: usize, input: &[u8]) -> Option<DynamicsMethod> {
    match method {
        0..=5 => {
            let [ck, cr] = settings_words::<2>(input)?;
            Some(DynamicsMethod::Explicit(explicit_stepper(method, ck, cr)?))
        }
        6..=10 => {
            let [max, relative_tolerance, state_tolerance, multiplier_tolerance, accept, speed] =
                settings_words::<6>(input)?;
            Some(DynamicsMethod::Implicit(
                *ImplicitMethod::ALL.get(method - 6)?,
                ImplicitSettings {
                    max_iterations: index(max)?,
                    relative_tolerance,
                    state_tolerance,
                    multiplier_tolerance,
                    accept_terminated: flag(accept)?,
                    max_recovery_speed: (speed != -1.).then_some(speed),
                },
            ))
        }
        11 => {
            let [gamma, beta, max, relative_tolerance, state_tolerance, multiplier_tolerance, accept] =
                settings_words::<7>(input)?;
            Some(DynamicsMethod::Newmark(NewmarkSettings {
                gamma,
                beta,
                max_iterations: index(max)?,
                relative_tolerance,
                state_tolerance,
                multiplier_tolerance,
                accept_terminated: flag(accept)?,
            }))
        }
        12..=17 => {
            let [ck, cr, stabilization, max_recovery_speed, sweeps, tolerance, omega, sharpness, warm] =
                settings_words::<9>(input)?;
            Some(DynamicsMethod::Projected(
                explicit_stepper(method - 12, ck, cr)?,
                Projection {
                    stabilization,
                    max_recovery_speed,
                    solver: ChronoPsor {
                        max_iterations: index(sweeps)?,
                        tolerance,
                        omega,
                        sharpness,
                        warm_start: flag(warm)?,
                    },
                },
            ))
        }
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn slider_dynamics(
    request: u32,
    target: f64,
    step: f64,
    stiffness: f64,
    method: usize,
) -> usize {
    if request > 2 || !target.is_finite() {
        return 0;
    }
    let Some(method) = INPUT.with_borrow(|input| dynamics_method(method, input)) else {
        return 0;
    };
    let Some(report) = ASSEMBLY.with_borrow_mut(|simulation| {
        let (assembly, _) = simulation.as_mut()?;
        match request {
            0 => assembly.do_step_dynamics(step, stiffness, method),
            1 => assembly.do_frame_dynamics(target, step, stiffness, method),
            _ => assembly.do_static_relaxing(step, index(target)?, stiffness, method),
        }
        .ok()
    }) else {
        return 0;
    };
    dynamics_report(report, [])
}

#[no_mangle]
pub extern "C" fn slider_hht_dynamics(
    request: u32,
    target: f64,
    step: f64,
    stiffness: f64,
) -> usize {
    if request > 2 || !target.is_finite() {
        return 0;
    }
    let Some((report, control)) = ASSEMBLY.with_borrow_mut(|simulation| {
        let (assembly, alpha) = simulation.as_mut()?;
        let [step_size, streak, min_step, relative_tolerance, attempts, state_tolerance,
            multiplier_tolerance, iterations, enabled, accept, easy, required, increase_factor, decrease_factor] =
            INPUT.with_borrow(|input| settings_words::<14>(input))?;
        let mut control = StepControl {
            step_size,
            successful_steps: index(streak)? as u32,
            min_step,
            relative_tolerance,
            max_attempts: index(attempts)?,
        };
        let settings = AdaptiveHht {
            alpha: *alpha,
            state_tolerance,
            multiplier_tolerance,
            max_iterations: index(iterations)?,
        };
        let policy = StepPolicy {
            enabled: flag(enabled)?,
            accept_terminated: flag(accept)?,
            max_success_iterations: index(easy)?,
            required_successful_steps: index(required)? as u32,
            increase_factor,
            decrease_factor,
        };
        let report = if request == 2 {
            assembly.do_static_relaxing_hht(
                step, index(target)?, stiffness, settings, &mut control, policy,
            )
        } else {
            let end = (request == 1).then_some(target);
            assembly.do_hht_dynamics(end, step, stiffness, settings, &mut control, policy)
        }
        .ok()?;
        Some((report, control))
    }) else {
        return 0;
    };
    dynamics_report(
        report.dynamics,
        [
            report.accepted as f64,
            report.rejected as f64,
            control.step_size,
            f64::from(control.successful_steps),
        ],
    )
}

fn dynamics_report<const N: usize>(report: DynamicsReport, additional: [f64; N]) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            report.steps as f64,
            report.last_step,
            report.counts.iterations as f64,
            report.counts.setup_calls as f64,
            report.counts.solve_calls as f64,
            report.terminated as f64,
        ]);
        out.extend(additional);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn slider_num_steps() -> f64 {
    ASSEMBLY.with_borrow(|simulation| {
        simulation
            .as_ref()
            .map_or(f64::NAN, |(a, _)| a.num_steps() as f64)
    })
}

#[no_mangle]
pub extern "C" fn slider_reset_num_steps() -> bool {
    ASSEMBLY.with_borrow_mut(|simulation| {
        let Some((assembly, _)) = simulation.as_mut() else {
            return false;
        };
        assembly.reset_num_steps();
        true
    })
}

#[no_mangle]
pub extern "C" fn slider_step_size() -> f64 {
    ASSEMBLY.with_borrow(|simulation| simulation.as_ref().map_or(f64::NAN, |(a, _)| a.step_size()))
}
