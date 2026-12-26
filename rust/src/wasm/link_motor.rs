//! The six motors between two bodies as standalone joints: one motor for each Wasm instance.

use super::{
    geometry::index,
    link_direct::frames,
    link_lock::{archive_bytes, body, input, BODY_VALUES, FRAME_VALUES},
    links::publish,
};
use crate::{
    joints::{LockBodyState, MotorKind, MotorLink},
    shaft::MotorFunction,
};
use std::cell::RefCell;

thread_local! {
    static LINK: RefCell<Option<MotorLink>> = const { RefCell::new(None) };
}

fn with(f: impl FnOnce(&mut MotorLink) -> bool) -> bool {
    LINK.with_borrow_mut(|link| link.as_mut().is_some_and(f))
}

/// The states of the two bodies in the shared buffer (38 values).
fn states() -> Option<[LockBodyState; 2]> {
    let v = input(2 * BODY_VALUES)?;
    Some([body(&v), body(&v[BODY_VALUES..])])
}

/// Make the motor of `kind`: 0 rotation angle, 1 rotation speed, 2 rotation torque, 3 linear position, 4 linear speed, 5
/// linear force, with the defaults of its class. False, with the last motor kept, for another kind.
#[no_mangle]
pub extern "C" fn link_motor_create(kind: f64) -> bool {
    let Some(kind) = index(kind).and_then(|k| MotorKind::ALL.get(k)) else {
        return false;
    };
    LINK.set(Some(MotorLink::new(*kind)));
    true
}

/// The law: `kind` 0 constant, 1 ramp or 2 sine with the four parameters of the shared buffer. False, unchanged, as
/// [MotorLink::set_function].
#[no_mangle]
pub extern "C" fn link_motor_function(kind: f64) -> bool {
    // The kinds of a setpoint hold a state that JavaScript does not give.
    let kind = index(kind).filter(|k| *k < 3);
    let law = kind.zip(input(4)).and_then(|(kind, v)| {
        MotorFunction::unpack(u8::try_from(kind).ok()?, [v[0], v[1], v[2], v[3]])
    });
    law.is_some_and(|law| with(|link| link.set_function(law)))
}

/// The movements that the motor holds in the bits of `held`: x, y, z, rx, ry of a rotation motor or x, y, rx, ry, rz of a
/// linear motor from the lowest bit. False, unchanged, for another number.
#[no_mangle]
pub extern "C" fn link_motor_constraint(held: f64) -> bool {
    let Some(held) = index(held).filter(|h| *h < 32) else {
        return false;
    };
    with(|link| {
        link.set_constraint(std::array::from_fn(|i| held >> i & 1 == 1));
        true
    })
}

/// `SetDisabled` (`op` 0), the compiled quirks (1), `SetUseTangentStiffness` (2) and drift avoidance (3), which only a
/// speed motor has.
#[no_mangle]
pub extern "C" fn link_motor_flag(op: f64, on: bool) -> bool {
    with(|link| {
        match index(op) {
            Some(0) => link.set_disabled(on),
            Some(1) => link.set_compiled_quirks(on),
            Some(2) => link.set_use_tangent_stiffness(on),
            Some(3) => return link.set_avoid_drift(on),
            _ => return false,
        }
        true
    })
}

/// The offset (`op` 0), the hidden variable of a speed motor (1), a step of its integration (2) and the angle with full
/// turns of `LoadInternalState` (3). False, unchanged, as the setters of [MotorLink].
#[no_mangle]
pub extern "C" fn link_motor_value(op: f64, value: f64) -> bool {
    with(|link| match index(op) {
        Some(0) => link.set_offset(value),
        Some(1) => link.set_hidden(value),
        Some(2) => link.advance(value),
        Some(3) => link.load_internal_state(value),
        _ => false,
    })
}

/// `Initialize` with the states of the two bodies (19 values each) and the two link frames (7 each) in the shared buffer,
/// on the bodies when `relative`, else in world axes. False, unchanged, as [MotorLink::initialize].
#[no_mangle]
pub extern "C" fn link_motor_initialize(relative: bool) -> bool {
    let Some(v) = input(2 * (BODY_VALUES + FRAME_VALUES)) else {
        return false;
    };
    let bodies = [body(&v), body(&v[BODY_VALUES..])];
    frames(&v[2 * BODY_VALUES..]).is_some_and(|f| with(|link| link.initialize(bodies, relative, f)))
}

/// `Update` at `time` and the states of the two bodies in the shared buffer (38 values). False, unchanged, as
/// [MotorLink::update].
#[no_mangle]
pub extern "C" fn link_motor_update(time: f64) -> bool {
    states().is_some_and(|bodies| with(|link| link.update(time, bodies).is_some()))
}

/// `IntStateScatterAcceleration` at the states of the two bodies in the shared buffer (38 values). False, unchanged, for
/// an invalid state.
#[no_mangle]
pub extern "C" fn link_motor_accelerate() -> bool {
    states()
        .is_some_and(|bodies| with(|link| link.int_state_scatter_acceleration(bodies).is_some()))
}

/// `IntStateScatterReactions` with the `len` multipliers of the shared buffer. False, unchanged, for another count.
#[no_mangle]
pub extern "C" fn link_motor_scatter(len: usize) -> bool {
    len <= 6 && input(len).is_some_and(|l| with(|link| link.int_state_scatter_reactions(&l)))
}

/// Writes 61 values, then the rows, and returns the count (zero without a motor): the active rows, the kind, the bits of
/// the held movements, disabled, compiled quirks, drift avoidance, the kind of the law and its four parameters, the
/// offset, the hidden variable and its rate, the angle or position and its two derivatives, the torque or force, the
/// wrapped angle and the full turns (zero for a linear motor), the coordinates of `GetNumCoordsPosLevel`, the link frames
/// on their bodies, then in world axes (7 each), the reactions on body 1 and 2 (force and torque in their link frame);
/// then for each active row the violation, the multiplier and the Jacobian (12).
#[no_mangle]
pub extern "C" fn link_motor_state() -> usize {
    LINK.with_borrow(|link| {
        let Some(link) = link else {
            return 0;
        };
        let held = link.constraint().into_iter().enumerate();
        let held = held.fold(0u8, |m, (i, on)| m | u8::from(on) << i);
        let mut v = vec![
            link.num_constraints() as f64,
            f64::from(link.kind() as u8),
            f64::from(held),
            f64::from(link.is_disabled()),
            f64::from(link.compiled_quirks()),
            f64::from(link.avoid_drift()),
        ];
        let (kind, values) = link.function().packed();
        v.push(f64::from(kind));
        v.extend(values);
        let load = link.motor_torque().or(link.motor_force());
        v.extend([
            link.offset(),
            link.hidden(),
            link.hidden_rate(),
            link.position(),
            link.position_dt(),
            link.position_dt2(),
            load.unwrap_or(0.),
            link.angle_wrapped().unwrap_or(0.),
            f64::from(link.num_turns().unwrap_or(0)),
            link.num_coords_pos_level() as f64,
        ]);
        for f in link.frames_rel().into_iter().chain(link.frames_abs()) {
            let (p, q) = (f.position, f.rotation);
            v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        for w in [link.reaction1(), link.reaction2()] {
            for u in [w.force, w.torque] {
                v.extend([u.x, u.y, u.z]);
            }
        }
        let l = link.int_state_gather_reactions();
        let rows = link.constraint_violation().into_iter().zip(l);
        for ((c, l), jac) in rows.zip(link.jacobians()) {
            v.extend([c, l]);
            v.extend(jac);
        }
        publish(&v)
    })
}

/// The solver terms for the `len` multipliers in the shared buffer: `IntLoadResidual_CqL` with `c_cql` (12 values),
/// `IntLoadResidual_F` with `c_f` on the bodies (12) and on the hidden variable, then for each active row
/// `IntLoadConstraint_C` with `c`, within ±`clamp` when `clamp` is not negative, and for each active row
/// `IntLoadConstraint_Ct` with `c_ct`. Zero for another count or a factor that is not finite.
#[no_mangle]
pub extern "C" fn link_motor_loads(
    len: usize,
    c_cql: f64,
    c_f: f64,
    c: f64,
    clamp: f64,
    c_ct: f64,
) -> usize {
    if len > 6 || ![c_cql, c_f, c, clamp, c_ct].iter().all(|v| v.is_finite()) {
        return 0;
    }
    let Some(l) = input(len) else {
        return 0;
    };
    LINK.with_borrow(|link| {
        let Some(link) = link else {
            return 0;
        };
        let Some(cql) = link.int_load_residual_cql(&l, c_cql) else {
            return 0;
        };
        let mut v = cql.concat();
        v.extend(link.int_load_residual_f(c_f).concat());
        v.push(link.hidden_load(c_f));
        v.extend(link.int_load_constraint_c(c, clamp >= 0., clamp));
        v.extend(link.int_load_constraint_ct(c_ct));
        publish(&v)
    })
}

/// `LoadKRMMatrices`: writes the 144 values of the stiffness by rows, or returns zero when the motor has none.
#[no_mangle]
pub extern "C" fn link_motor_krm(kfactor: f64) -> usize {
    LINK.with_borrow(|link| {
        let krm = link.as_ref().and_then(|link| link.load_krm(kfactor));
        krm.map_or(0, |k| publish(&k.concat()))
    })
}

/// `ArchiveOut`: writes the bytes of the archive, one value for each byte, and returns their count.
#[no_mangle]
pub extern "C" fn link_motor_checkpoint() -> usize {
    LINK.with_borrow(|link| {
        link.as_ref().map_or(0, |link| {
            let bytes: Vec<f64> = link.write_archive().into_iter().map(f64::from).collect();
            publish(&bytes)
        })
    })
}

/// `ArchiveIn` of the `len` bytes in the shared buffer (at most 4096). False, with the last motor kept, for a damaged
/// archive.
#[no_mangle]
pub extern "C" fn link_motor_restore(len: usize) -> bool {
    match archive_bytes(len).and_then(|b| MotorLink::read_archive(&b)) {
        Some(link) => {
            LINK.set(Some(link));
            true
        }
        None => false,
    }
}
