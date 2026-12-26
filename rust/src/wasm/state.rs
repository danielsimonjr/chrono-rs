//! Each call takes body offsets followed by one or two concatenated vectors.
//! Success returns one plus the output width, including for an empty state.
mod distance;

use super::geometry::{index, DATA};
use crate::timestepper::{StateDelta, StateLayout, StateVector};

fn evaluate(
    op: u32,
    nv: usize,
    body_count: usize,
    width: usize,
    factor: f64,
    data: &[f64],
) -> Option<Vec<f64>> {
    if body_count > nv / 6 || nv > 1 << 20 {
        return None;
    }
    let (offsets, inputs) = data.split_at_checked(body_count)?;
    let bodies = offsets
        .iter()
        .copied()
        .map(index)
        .collect::<Option<Vec<_>>>()?;
    let layout = StateLayout::new(nv, &bodies).ok()?;
    let (a, b) = inputs.split_at_checked(width)?;
    if op == 0 && inputs.is_empty() {
        return Some(vec![layout.position_size() as f64]);
    }
    let state = || StateVector::new(a, Some(&layout)).ok();
    let delta = || StateDelta::new(b, Some(&layout)).ok();
    let result = match op {
        1 => layout.pack(a, b),
        2 => state()?.increment(&delta()?),
        3 => state()?.decrement(&delta()?),
        4 => return layout.get_increment(a, b).ok(),
        5 => state()?.plus_vector(b),
        6 => state()?.minus_vector(b),
        7 if b.is_empty() => state()?.scaled(factor),
        8 if b.is_empty() => return Some((-state()?).into_values()),
        9 if b.is_empty() => {
            layout.split(a).ok()?;
            return Some(a.to_vec());
        }
        _ => return None,
    };
    result.ok().map(StateVector::into_values)
}

#[no_mangle]
pub extern "C" fn state_vector(
    op: u32,
    nv: usize,
    body_count: usize,
    width: usize,
    factor: f64,
) -> usize {
    DATA.with_borrow_mut(|data| {
        if let Some(result) = evaluate(op, nv, body_count, width, factor, data) {
            *data = result;
            data.len() + 1
        } else {
            0
        }
    })
}

/// A gathered rigid state starts with time and the position width. The
/// acceleration-only variant still includes time to support an empty world.
#[no_mangle]
pub extern "C" fn system_state_gather(acceleration: bool) -> usize {
    super::WORLD.with_borrow(|world| {
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(world.time());
            if acceleration {
                let Ok(a) = world.state_gather_acceleration() else {
                    return 0;
                };
                data.extend(a);
            } else {
                let Ok(state) = world.state_gather() else {
                    return 0;
                };
                data.push(state.x.len() as f64);
                data.extend(state.x);
                data.extend(state.v);
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn system_state_scatter(mode: u32, width: usize, time: f64) -> bool {
    super::WORLD.with_borrow_mut(|world| {
        DATA.with_borrow(|data| {
            let Some((values, rest)) = data.split_at_checked(width) else {
                return false;
            };
            match mode {
                0 => world.state_scatter(values, rest, time),
                1 if rest.is_empty() => world.state_scatter_packed(values, time),
                2 if rest.is_empty() => world.state_scatter_acceleration(values),
                3 if rest.is_empty() => world.state_scatter_derivative(values),
                _ => return false,
            }
            .is_ok()
        })
    })
}

#[no_mangle]
pub extern "C" fn system_state_increment(width: usize) -> usize {
    super::WORLD.with_borrow(|world| {
        DATA.with_borrow_mut(|data| {
            let Some((state, delta)) = data.split_at_checked(width) else {
                return 0;
            };
            let Ok(layout) = world.state_layout() else {
                return 0;
            };
            let Ok(result) = layout.increment(state, delta) else {
                return 0;
            };
            *data = result;
            data.len() + 1
        })
    })
}

/// Input is an initial residual followed by optional M*v operands.
/// The lumped-mass variant also returns the updated error accumulator.
#[no_mangle]
pub extern "C" fn system_residual(op: u32, width: usize, scale: f64, error: f64) -> usize {
    super::WORLD.with_borrow(|world| {
        DATA.with_borrow_mut(|data| {
            let Some((r, w)) = data.split_at_mut_checked(width) else {
                return 0;
            };
            let result = match op {
                0 if w.is_empty() => world.load_residual_f(r, scale),
                1 if w.is_empty() => world.load_residual_f_applied(r, scale),
                2 => world.load_residual_mv(r, w, scale),
                3 if w.is_empty() => {
                    let Ok(next_error) = world.load_lumped_mass_md(r, error, scale) else {
                        return 0;
                    };
                    data.push(next_error);
                    return data.len() + 1;
                }
                _ => return 0,
            };
            if result.is_err() {
                return 0;
            }
            data.truncate(width);
            data.len() + 1
        })
    })
}

/// Compatibility with StateSolveA, packed StateSolve and StateSolveCorrection.
/// The extended correction returns [dv, multipliers].
#[no_mangle]
pub extern "C" fn system_state_solve(
    op: u32,
    width: usize,
    time: f64,
    dt: f64,
    scatter: bool,
    mass_factor: f64,
) -> usize {
    super::WORLD.with_borrow_mut(|world| {
        DATA.with_borrow_mut(|data| {
            let Some((state, rest)) = data.split_at_checked(width) else {
                return 0;
            };
            let result = match op {
                0 => world.state_solve_a(state, rest, time, dt, scatter),
                1 if rest.is_empty() => world.state_solve(state, time, dt, scatter),
                2 if rest.is_empty() => world.state_solve_correction(state, mass_factor),
                3 => world
                    .state_solve_correction_with_reactions(state, rest, mass_factor)
                    .map(|(mut dv, lambda)| {
                        dv.extend(lambda);
                        dv
                    }),
                4 if data.is_empty() => world.state_gather_reactions(),
                5 if rest.is_empty() => world.state_scatter_reactions(state).map(|()| vec![]),
                _ => return 0,
            };
            let Ok(values) = result else {
                return 0;
            };
            *data = values;
            data.len() + 1
        })
    })
}

/// Return [acceleration, multipliers]. The first vector is the size of v.
#[no_mangle]
pub extern "C" fn system_acceleration_reactions(
    width: usize,
    time: f64,
    dt: f64,
    scatter: bool,
    stiffness: f64,
    damping: f64,
) -> usize {
    let Some(stepper) = super::constrained_hht::explicit_stepper(0, stiffness, damping) else {
        return 0;
    };
    super::WORLD.with_borrow_mut(|world| {
        DATA.with_borrow_mut(|data| {
            let Some((x, v)) = data.split_at_checked(width) else {
                return 0;
            };
            let Ok((mut a, lambda)) =
                world.state_solve_a_with_reactions(x, v, time, dt, scatter, stepper.penalty)
            else {
                return 0;
            };
            a.extend(lambda);
            *data = a;
            data.len() + 1
        })
    })
}

#[no_mangle]
pub extern "C" fn system_explicit(dt: f64, method: usize, stiffness: f64, damping: f64) -> usize {
    let Some(stepper) = super::constrained_hht::explicit_stepper(method, stiffness, damping) else {
        return 0;
    };
    let Ok(report) = super::WORLD.with_borrow_mut(|world| world.step_explicit(dt, stepper)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([report.solve_calls as f64, report.lumping_error]);
        data.len()
    })
}

/// ChSystem::SetTimestepperType with the ChTimestepper::Type value `id`. False for an unknown value and for the
/// types that C++ refuses, with the state unchanged.
#[no_mangle]
pub extern "C" fn system_set_timestepper(id: usize) -> bool {
    let Some(kind) = crate::timestepper::Type::from_id(id) else {
        return false;
    };
    super::WORLD.with_borrow_mut(|world| world.set_timestepper_type(kind).is_ok())
}

/// ChSystem::GetTimestepperType as its ChTimestepper::Type value.
#[no_mangle]
pub extern "C" fn system_timestepper() -> usize {
    super::WORLD.with_borrow(|world| world.timestepper_type().id())
}

use crate::physics::JACOBIAN_UPDATES;
/// Largest Newton iteration limit and step count limits of [system_set_implicit_stepper]: one step then runs at most
/// this many solves for each trial step size.
const MAX_IMPLICIT_ITERATIONS: usize = 1000;

/// Settings of the implicit stepper of the system (ChTimestepperImplicit::SetMaxIters, SetRelTolerance,
/// SetAbsTolerances, SetJacobianUpdateMethod, AcceptTerminatedStep, SetStepControl, SetMinStepSize,
/// SetMaxItersSuccess, SetRequiredSuccessfulSteps, SetStepIncreaseFactor, SetStepDecreaseFactor and SetVerbose), with
/// `parameters` of the type: alpha of HHT, or gamma and beta of Newmark; the other types take none. `jacobian` is the
/// C++ JacobianUpdate value. False with the stepper unchanged for a system without an implicit type, a setting out of
/// range, or an iteration or step count above 1000.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn system_set_implicit_stepper(
    first: f64,
    second: f64,
    max_iterations: usize,
    relative_tolerance: f64,
    state_tolerance: f64,
    multiplier_tolerance: f64,
    jacobian: usize,
    accept_terminated: bool,
    step_control: bool,
    min_step: f64,
    max_iterations_success: usize,
    successful_steps: usize,
    increase_factor: f64,
    decrease_factor: f64,
    verbose: bool,
) -> bool {
    use crate::timestepper::TimestepperKind as K;
    if [max_iterations, max_iterations_success, successful_steps]
        .iter()
        .any(|&n| n > MAX_IMPLICIT_ITERATIONS)
    {
        return false;
    }
    let Some(&jacobian_update) = JACOBIAN_UPDATES.get(jacobian) else {
        return false;
    };
    super::WORLD.with_borrow_mut(|world| {
        let Some(stepper) = world.implicit_stepper().copied() else {
            return false;
        };
        let kind = match stepper.kind {
            K::Hht { .. } => K::Hht { alpha: first },
            K::Newmark { .. } => K::Newmark {
                gamma: first,
                beta: second,
            },
            other => other,
        };
        let controls = crate::timestepper::ImplicitControls {
            max_iterations,
            relative_tolerance,
            state_tolerance,
            multiplier_tolerance,
            jacobian_update,
            accept_terminated,
            step_control,
            min_step,
            max_iterations_success,
            successful_steps,
            increase_factor,
            decrease_factor,
            ..stepper.controls
        };
        world.set_implicit_stepper(kind, controls).is_ok()
            && world.set_implicit_verbose(verbose).is_ok()
    })
}

/// The implicit stepper of the system: its two parameters (as in [system_set_implicit_stepper], 0 when unused), the
/// settings in the order of [system_set_implicit_stepper] (flags as 0 or 1), the counts of the last step
/// (GetNumStepIterations, GetNumStepSetupCalls, GetNumStepSolveCalls), the counts since the type was set
/// (GetNumIterations, GetNumSetupCalls, GetNumSolveCalls) and GetNumTerminated: 22 values. 0 for a system without an
/// implicit type.
#[no_mangle]
pub extern "C" fn system_implicit_stepper() -> usize {
    use crate::timestepper::TimestepperKind as K;
    let Some(stepper) = super::WORLD.with_borrow(|world| world.implicit_stepper().copied()) else {
        return 0;
    };
    let (first, second) = match stepper.kind {
        K::Hht { alpha } => (alpha, 0.),
        K::Newmark { gamma, beta } => (gamma, beta),
        _ => (0., 0.),
    };
    let c = stepper.controls;
    let jacobian = JACOBIAN_UPDATES
        .iter()
        .position(|&j| j == c.jacobian_update)
        .unwrap_or(1);
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            first,
            second,
            c.max_iterations as f64,
            c.relative_tolerance,
            c.state_tolerance,
            c.multiplier_tolerance,
            jacobian as f64,
            f64::from(u8::from(c.accept_terminated)),
            f64::from(u8::from(c.step_control)),
            c.min_step,
            c.max_iterations_success as f64,
            c.successful_steps as f64,
            c.increase_factor,
            c.decrease_factor,
            f64::from(u8::from(stepper.verbose)),
        ]);
        data.extend(stepper.step_counts().map(|n| n as f64));
        data.extend(stepper.total_counts().map(|n| n as f64));
        data.push(stepper.num_terminated() as f64);
        data.len()
    })
}

/// Largest number of structural entries that [system_matrix] and [system_matrix_text] export: three numbers (24 MiB)
/// or one line of at most 40 bytes each (40 MiB) besides the 24 MiB of the triplets keep one call below 96 MiB.
const MAX_MATRIX_ENTRIES: usize = 1 << 20;

fn matrix_kind(kind: u32) -> Option<crate::physics::MatrixKind> {
    crate::physics::MatrixKind::ALL.get(kind as usize).copied()
}

/// ChSystem::GetMassMatrix (`kind` 0), GetStiffnessMatrix (1), GetDampingMatrix (2) or GetConstraintJacobianMatrix
/// (3): rows, columns, entry count, then row, column and value of each structural entry in row-major order. 0 for an
/// unknown kind, a refused system or more than 2^20 entries.
#[no_mangle]
pub extern "C" fn system_matrix(kind: u32) -> usize {
    let Some(kind) = matrix_kind(kind) else {
        return 0;
    };
    let Ok(m) = super::WORLD.with_borrow(|world| world.system_matrix(kind)) else {
        return 0;
    };
    if m.entries.len() > MAX_MATRIX_ENTRIES {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([m.rows as f64, m.cols as f64, m.entries.len() as f64]);
        for (i, j, v) in m.entries {
            data.extend([i as f64, j as f64, v]);
        }
        data.len()
    })
}

/// The file of ChSystem::WriteSystemMatrices for one matrix (`kind` as in [system_matrix]), one-indexed unless
/// `one_indexed` is false, in the byte buffer of `surface_bytes`: its size in bytes. 0 for an unknown kind, a refused
/// system, more than 2^20 entries, or an empty file.
#[no_mangle]
pub extern "C" fn system_matrix_text(kind: u32, one_indexed: bool) -> usize {
    let Some(kind) = matrix_kind(kind) else {
        return 0;
    };
    let Ok(m) = super::WORLD.with_borrow(|world| world.system_matrix(kind)) else {
        return 0;
    };
    if m.entries.len() > MAX_MATRIX_ENTRIES {
        return 0;
    }
    let text = m.stream_out(one_indexed).into_bytes();
    let n = text.len();
    super::geometry::INPUT.with_borrow_mut(|bytes| *bytes = text);
    n
}

/// Row header is joint, one-sided flag, C, Ct, mode and current distance (-1 and 0 for another joint than a distance) and
/// entry count.
/// Each sparse entry is a velocity index followed by its coefficient.
#[no_mangle]
pub extern "C" fn system_distance_rows() -> usize {
    let Ok(rows) = super::WORLD.with_borrow(|world| world.load_constraint_jacobians()) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(rows.len() as f64);
        for row in rows {
            let (mode, distance) = row
                .distance
                .map_or((-1., 0.), |(mode, d)| (distance::mode_id(mode), d));
            data.extend([
                row.joint as f64,
                f64::from(row.unilateral),
                row.gap,
                row.rate,
                mode,
                distance,
                row.jacobian.len() as f64,
            ]);
            for (index, value) in row.jacobian {
                data.extend([index as f64, value]);
            }
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn system_distance_residual(
    op: u32,
    width: usize,
    scale: f64,
    parameter: f64,
    enabled: bool,
) -> usize {
    super::WORLD.with_borrow(|world| {
        DATA.with_borrow_mut(|data| {
            let Some((out, operand)) = data.split_at_mut_checked(width) else {
                return 0;
            };
            let result = match op {
                0 if operand.is_empty() => {
                    world.load_constraint_c(out, scale, enabled.then_some(parameter))
                }
                1 if operand.is_empty() => world.load_constraint_ct(out, scale),
                2 => world.load_constraint_cqv(out, operand, scale),
                3 => world.load_residual_cql(out, operand, scale),
                4 if operand.is_empty() => {
                    world.load_constraint_bias(out, scale, parameter, enabled)
                }
                _ => return 0,
            };
            if result.is_err() {
                return 0;
            }
            data.truncate(width);
            data.len() + 1
        })
    })
}
