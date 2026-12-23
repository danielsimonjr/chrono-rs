//! Shared scratch buffer for persistent rigid loads and six-axis bushings.
//! A successful bushing query overwrites the first 21 values of the buffer.

use super::WORLD;
use crate::{
    loads::{BodyLoad, Bushing, Matrix6, Modulation},
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;

type Buffer = [f64; 104];

thread_local! {
    static BUFFER: RefCell<Buffer> = const { RefCell::new([0.; 104]) };
}

#[no_mangle]
pub extern "C" fn load_buffer() -> *mut f64 {
    BUFFER.with_borrow_mut(|data| data.as_mut_ptr())
}

fn index(value: f64) -> Option<usize> {
    ((0.0..=u32::MAX as f64).contains(&value) && value.fract() == 0.).then_some(value as usize)
}

fn flag(value: f64) -> Option<bool> {
    match value {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

fn vector(data: &Buffer, i: usize) -> Vec3 {
    Vec3::new(data[i], data[i + 1], data[i + 2])
}

fn frame(data: &Buffer, i: usize) -> Option<Frame> {
    let q = Quat::new(data[i + 3], data[i + 4], data[i + 5], data[i + 6]);
    let norm = q.norm();
    (norm.is_finite() && norm >= f64::MIN_POSITIVE).then(|| Frame::new(vector(data, i), q))
}

fn matrix(data: &Buffer, start: usize) -> Matrix6 {
    std::array::from_fn(|i| std::array::from_fn(|j| data[start + 6 * i + j]))
}

/// The load of the buffer and its `compiled_quirks` flag (value 16: 0 or 1, only for a torque pair).
fn decode_load(data: &Buffer) -> Option<(BodyLoad, bool)> {
    if !data[..17].iter().all(|v| v.is_finite()) {
        return None;
    }
    let modulation = match index(data[11])? {
        0 => Modulation::Constant(data[12]),
        1 => Modulation::Ramp {
            intercept: data[12],
            slope: data[13],
        },
        2 => Modulation::Sine {
            amplitude: data[12],
            frequency_hz: data[13],
            phase: data[14],
            shift: data[15],
        },
        3 => Modulation::SineStep {
            start: data[12],
            end: data[13],
            from: data[14],
            to: data[15],
        },
        _ => return None,
    };
    let load = BodyLoad {
        body: index(data[0])?,
        vector: vector(data, 1),
        local: flag(data[4])?,
        point: (!flag(data[5])?).then(|| vector(data, 6)),
        point_local: flag(data[9])?,
        reaction: if data[10] == -1. {
            None
        } else {
            Some(index(data[10])?)
        },
        modulation,
        compiled_frame: None,
    };
    Some((load, flag(data[16])?))
}

#[no_mangle]
pub extern "C" fn load_add() -> i32 {
    BUFFER
        .with_borrow(decode_load)
        .and_then(|(load, compiled_quirks)| {
            WORLD.with_borrow_mut(|system| {
                let load = if compiled_quirks {
                    // ChLoadBodyBodyTorque as compiled keeps the rotation of the loaded body (C++ body B) at this call.
                    BodyLoad::body_body_torque(
                        load.reaction?,
                        load.body,
                        load.vector,
                        load.local,
                        load.modulation,
                        true,
                        system.bodies(),
                    )?
                } else {
                    load
                };
                system.add_load(load)
            })
        })
        .and_then(|id| i32::try_from(id).ok())
        .unwrap_or(-1)
}

#[no_mangle]
pub extern "C" fn bushing_add() -> i32 {
    BUFFER
        .with_borrow(|data| {
            if !data[..100].iter().all(|v| v.is_finite()) {
                return None;
            }
            WORLD.with_borrow_mut(|system| {
                let mut bushing = Bushing::new(
                    index(data[0])?,
                    index(data[1])?,
                    frame(data, 2)?,
                    matrix(data, 9),
                    matrix(data, 45),
                    system.bodies(),
                )?;
                bushing.neutral = frame(data, 81)?;
                bushing.preload.copy_from_slice(&data[88..94]);
                bushing.yield_force = flag(data[94])?.then(|| vector(data, 95));
                bushing.consistent_damping = flag(data[98])?;
                bushing.compiled_quirks = flag(data[99])?;
                system.add_bushing(bushing)
            })
        })
        .and_then(|id| i32::try_from(id).ok())
        .unwrap_or(-1)
}

/// One part of `ChLoadCustomMultiple::ComputeJacobian` of bushing `id` (Bushing::jacobians) at the current state, into the
/// first 12 values of the buffer: `kind` 0 is `Q` (row 0), 1 the row `row` of `K = -dQ/dx`, 2 that of `R = -dQ/dv`.
/// False, changing nothing, for another kind, a row past 11, an unknown bushing or a failed evaluation.
#[no_mangle]
pub extern "C" fn bushing_jacobian(id: usize, kind: u32, row: usize) -> bool {
    WORLD.with_borrow(|system| {
        if kind > 2 || row >= 12 || (kind == 0 && row != 0) {
            return false;
        }
        let Some(jacobians) = system
            .bushing(id)
            .and_then(|b| b.jacobians(system.bodies()))
        else {
            return false;
        };
        let values = match kind {
            0 => jacobians.q,
            1 => jacobians.stiffness[row],
            _ => jacobians.damping[row],
        };
        BUFFER.with_borrow_mut(|data| data[..12].copy_from_slice(&values));
        true
    })
}

#[no_mangle]
pub extern "C" fn bushing_query(id: usize) -> bool {
    WORLD.with_borrow(|system| {
        let Some(bushing) = system.bushing(id) else {
            return false;
        };
        let Some(response) = bushing.response(system.bodies()) else {
            return false;
        };
        let plastic = bushing.plastic;
        BUFFER.with_borrow_mut(|data| {
            data[..6].copy_from_slice(&response.displacement);
            data[6..12].copy_from_slice(&response.rate);
            data[12..18].copy_from_slice(&response.wrench);
            data[18..21].copy_from_slice(&[plastic.x, plastic.y, plastic.z]);
        });
        true
    })
}
