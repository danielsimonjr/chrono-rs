//! Shared scratch buffer for persistent rigid loads and six-axis bushings.
//! A successful bushing query overwrites the first 21 values of the buffer.

use super::{function_law::RegisteredLaw, WORLD};
use crate::{
    loads::{BodyLoad, Bushing, LoadFunction, Matrix6, Modulation},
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
    let modulation = Modulation::unpack(data[11], [data[12], data[13], data[14], data[15]])?;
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

/// The load that `load_add` would add, for the other systems.
pub(super) fn buffered_load() -> Option<(BodyLoad, bool)> {
    BUFFER.with_borrow(decode_load)
}

#[no_mangle]
pub extern "C" fn load_add() -> i32 {
    buffered_load()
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

fn put(data: &mut Buffer, at: usize, values: &[f64]) {
    data[at..at + values.len()].copy_from_slice(values);
}

fn frame_values(f: Frame) -> [f64; 7] {
    let (p, q) = (f.position, f.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

/// The registered load `id` (ChLoadBodyForce or ChLoadBodyTorque) into the first 12 values of the buffer: the kind
/// (0 force, 1 torque), the base vector (3), its local flag, `GetForce` or `GetTorque` (3), the application point (3,
/// zero for a torque) and its local flag. False, changing nothing, for an unknown load.
#[no_mangle]
pub extern "C" fn load_query(id: usize) -> bool {
    WORLD.with_borrow(|system| {
        let Some(load) = system.body_load(id) else {
            return false;
        };
        let value = match load.point {
            Some(_) => system.body_load_force(id),
            None => system.body_load_torque(id),
        };
        let Some(value) = value else {
            return false;
        };
        let (point, point_local) = system
            .body_load_application_point(id)
            .unwrap_or((Vec3::ZERO, false));
        let v = load.vector;
        BUFFER.with_borrow_mut(|data| {
            put(
                data,
                0,
                &[
                    f64::from(u8::from(load.point.is_none())),
                    v.x,
                    v.y,
                    v.z,
                    f64::from(u8::from(load.local)),
                    value.x,
                    value.y,
                    value.z,
                    point.x,
                    point.y,
                    point.z,
                    f64::from(u8::from(point_local)),
                ],
            )
        });
        true
    })
}

/// Change the registered load `id` from the first 4 values of the buffer (a vector and its local flag): `kind` 0 is
/// `ChLoadBodyForce::SetForce`, 1 `SetApplicationPoint` and 2 `ChLoadBodyTorque::SetTorque`. False, changing
/// nothing, for another kind, an unknown load, a load of the other kind, a flag other than 0 or 1 or a non-finite value.
#[no_mangle]
pub extern "C" fn load_set(id: usize, kind: u32) -> bool {
    let Some((value, local)) = BUFFER.with_borrow(|data| {
        let v = vector(data, 0);
        v.is_finite().then_some(())?;
        Some((v, flag(data[3])?))
    }) else {
        return false;
    };
    WORLD
        .with_borrow_mut(|system| match kind {
            0 => system.set_body_load_force(id, value, local),
            1 => system.set_body_load_application_point(id, value, local),
            2 => system.set_body_load_torque(id, value, local),
            _ => None,
        })
        .is_some()
}

/// `SetModulationFunction` of load `id` with a law of the first 5 values of the buffer (Modulation::unpack). False, changing
/// nothing, for an unknown load or an invalid law.
#[no_mangle]
pub extern "C" fn load_set_modulation(id: usize) -> bool {
    let law = BUFFER.with_borrow(|d| Modulation::unpack(d[0], [d[1], d[2], d[3], d[4]]));
    law.and_then(|law| WORLD.with_borrow_mut(|w| w.set_body_load_modulation(id, law)))
        .is_some()
}

/// `SetModulationFunction` of load `id` with the law `handle` of `function_law_create` (System::set_body_load_function).
/// The load reads the law at each step, so a later change of the law acts on it. False, changing nothing, for an unknown
/// load or a law without a finite value at the time of the world.
#[no_mangle]
pub extern "C" fn load_set_function(id: usize, handle: u32) -> bool {
    let law = LoadFunction::new(RegisteredLaw(handle));
    WORLD
        .with_borrow_mut(|w| w.set_body_load_function(id, law))
        .is_some()
}

/// One part of the parameters of bushing `id` into the buffer. Part 0 (36 values): `GetApplicationFrameA` and
/// `GetApplicationFrameB` (7 each, body axes), the indices of `GetBodyA` and `GetBodyB`, `NeutralDisplacement` (7),
/// the neutral force and torque (6), the yield flag and `GetYield` (4) and `GetPlasticDeformation` (3). Part 1: the
/// stiffness matrix (36, row-major, translation then rotation), part 2 the damping matrix. False, changing nothing,
/// for another part or an unknown bushing.
#[no_mangle]
pub extern "C" fn bushing_parameters(id: usize, part: u32) -> bool {
    WORLD.with_borrow(|system| {
        let Some(b) = system.bushing(id) else {
            return false;
        };
        let flat = |m: &Matrix6| -> [f64; 36] { std::array::from_fn(|i| m[i / 6][i % 6]) };
        match part {
            0 => {
                let y = b.yield_force.unwrap_or(Vec3::ZERO);
                let mut v = [0.; 36];
                v[..7].copy_from_slice(&frame_values(b.local_a));
                v[7..14].copy_from_slice(&frame_values(b.local_b));
                v[14] = b.a as f64;
                v[15] = b.b as f64;
                v[16..23].copy_from_slice(&frame_values(b.neutral));
                v[23..29].copy_from_slice(&b.preload);
                v[29..33].copy_from_slice(&[
                    f64::from(u8::from(b.yield_force.is_some())),
                    y.x,
                    y.y,
                    y.z,
                ]);
                v[33..].copy_from_slice(&[b.plastic.x, b.plastic.y, b.plastic.z]);
                BUFFER.with_borrow_mut(|data| put(data, 0, &v));
            }
            1 => BUFFER.with_borrow_mut(|data| put(data, 0, &flat(&b.stiffness))),
            2 => BUFFER.with_borrow_mut(|data| put(data, 0, &flat(&b.damping))),
            _ => return false,
        }
        true
    })
}

/// `GetAbsoluteFrameA` and `GetAbsoluteFrameB` of bushing `id` (Bushing::absolute_frames) into the first 14 values of
/// the buffer. False, changing nothing, for an unknown bushing or an invalid state.
#[no_mangle]
pub extern "C" fn bushing_frames(id: usize) -> bool {
    WORLD.with_borrow(|system| {
        let Some([a, b]) = system
            .bushing(id)
            .and_then(|m| m.absolute_frames(system.bodies()))
        else {
            return false;
        };
        BUFFER.with_borrow_mut(|data| {
            put(data, 0, &frame_values(a));
            put(data, 7, &frame_values(b));
        });
        true
    })
}

/// `SetApplicationFrameA` and `SetApplicationFrameB` of bushing `id` from the first 14 values of the buffer (position
/// and unit quaternion in the axes of A, then of B). False, changing nothing, for an unknown bushing or an invalid frame.
#[no_mangle]
pub extern "C" fn bushing_set_frames(id: usize) -> bool {
    let Some((a, b)) = BUFFER.with_borrow(|data| {
        data[..14].iter().all(|v| v.is_finite()).then_some(())?;
        Some((frame(data, 0)?, frame(data, 7)?))
    }) else {
        return false;
    };
    WORLD
        .with_borrow_mut(|system| system.set_bushing_application_frames(id, a, b))
        .is_some()
}

/// The law of bushing `id` (System::set_bushing_law) from the first 89 values of the buffer: the stiffness and the damping
/// matrix (36 each, row-major, translation then rotation), the neutral frame (7), the neutral force and torque (6), the
/// yield flag (0 or 1) and the yield force (3). False, changing nothing, for an unknown bushing or an invalid value.
#[no_mangle]
pub extern "C" fn bushing_set_law(id: usize) -> bool {
    BUFFER
        .with_borrow(|data| {
            data[..89].iter().all(|v| v.is_finite()).then_some(())?;
            let preload = std::array::from_fn(|i| data[79 + i]);
            let yield_force = flag(data[85])?.then(|| vector(data, 86));
            WORLD.with_borrow_mut(|system| {
                system.set_bushing_law(
                    id,
                    matrix(data, 0),
                    matrix(data, 36),
                    frame(data, 72)?,
                    preload,
                    yield_force,
                )
            })
        })
        .is_some()
}
