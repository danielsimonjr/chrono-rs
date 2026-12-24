//! Independent scalar, position and rotation histories per Wasm instance.
use super::geometry::DATA;
use crate::{
    math::{Quat, Vec3},
    setpoint::{PositionSetpoint, RotationSetpoint, Setpoint, SetpointMode},
};
use std::cell::RefCell;

#[derive(Default)]
struct Setpoints {
    scalar: Setpoint,
    position: PositionSetpoint,
    rotation: RotationSetpoint,
}

thread_local! {
    static STATE: RefCell<Setpoints> = RefCell::new(Setpoints::default());
}

const MODES: [SetpointMode; 4] = [
    SetpointMode::ZeroOrderHold,
    SetpointMode::FirstOrderHold,
    SetpointMode::SecondOrderHold,
    SetpointMode::Override,
];

#[no_mangle]
pub extern "C" fn setpoint_mode(kind: u32) -> i32 {
    STATE.with_borrow(|s| {
        let mode = match kind {
            0 => SetpointMode::ZeroOrderHold,
            1 => s.position.mode(),
            2 => s.rotation.mode(),
            _ => return -1,
        };
        MODES
            .iter()
            .position(|&m| m == mode)
            .map_or(-1, |i| i as i32)
    })
}

/// Position only (`kind` 1): sample the position as the compiled C++ GetPos when `on`
/// (see `MotionSetpoint::compiled_quirks`). Other kinds return false.
#[no_mangle]
pub extern "C" fn setpoint_compiled_quirks(kind: u32, on: bool) -> bool {
    STATE.with_borrow_mut(|s| {
        kind == 1 && {
            s.position.compiled_quirks = on;
            true
        }
    })
}

#[no_mangle]
pub extern "C" fn setpoint_set_mode(kind: u32, mode: usize) -> bool {
    let Some(&mode) = MODES.get(mode) else {
        return false;
    };
    STATE.with_borrow_mut(|s| match kind {
        0 => mode == SetpointMode::ZeroOrderHold,
        1 => s.position.set_mode(mode),
        2 => s.rotation.set_mode(mode),
        _ => false,
    })
}

#[no_mangle]
pub extern "C" fn setpoint_reset(kind: u32, x: f64) -> bool {
    STATE.with_borrow_mut(|s| match kind {
        0 => s.scalar.reset(x),
        1 => s.position.reset(x),
        2 => s.rotation.reset(x),
        _ => false,
    })
}

/// Supply either a single sample at x or a value and both derivatives.
#[no_mangle]
pub extern "C" fn setpoint_set(kind: u32, x: f64) -> bool {
    STATE.with_borrow_mut(|s| {
        DATA.with_borrow(|data| match (kind, data.as_slice()) {
            (0, &[y]) => s.scalar.set(y, x),
            (0, &[y, v, a]) => s.scalar.set_with_derivatives(y, v, a),
            (1, &[a, b, c]) => s.position.set(Vec3::new(a, b, c), x),
            (1, &[a, b, c, d, e, f, g, h, i]) => s.position.set_with_derivatives(
                Vec3::new(a, b, c),
                Vec3::new(d, e, f),
                Vec3::new(g, h, i),
            ),
            (2, &[w, a, b, c]) => s.rotation.set(Quat::new(w, a, b, c), x),
            (2, &[w, a, b, c, d, e, f, g, h, i]) => s.rotation.set_with_derivatives(
                Quat::new(w, a, b, c),
                Vec3::new(d, e, f),
                Vec3::new(g, h, i),
            ),
            _ => false,
        })
    })
}

#[no_mangle]
pub extern "C" fn setpoint_sample(kind: u32, x: f64) -> i32 {
    STATE.with_borrow(|s| {
        DATA.with_borrow_mut(|out| {
            out.clear();
            match kind {
                0 => {
                    let Some(y) = s.scalar.sample(x) else {
                        return -1;
                    };
                    out.extend(y);
                }
                1 => {
                    let Some((p, v, a)) = s.position.sample(x) else {
                        return -1;
                    };
                    out.extend([p.x, p.y, p.z, v.x, v.y, v.z, a.x, a.y, a.z]);
                }
                2 => {
                    let Some((q, v, a)) = s.rotation.sample(x) else {
                        return -1;
                    };
                    out.extend([q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]);
                }
                _ => return -1,
            }
            out.len() as i32
        })
    })
}
