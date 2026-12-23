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

/// Row header is mode, current distance, signed gap and entry count.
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
            let kind = distance::mode_id(row.mode);
            data.extend([kind, row.distance, row.gap, row.jacobian.len() as f64]);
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
