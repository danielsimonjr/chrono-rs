use super::{super::geometry::DATA, has_room, TRAIN};
use crate::shaft::{MotorFunction, MotorMode};

fn decode(kind: u32, values: [f64; 4]) -> Option<MotorFunction> {
    MotorFunction::unpack(u8::try_from(kind).ok()?, values)
}

#[no_mangle]
pub extern "C" fn shaft_drive_add(
    a: usize,
    b: usize,
    mode: u32,
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
) -> i32 {
    if !TRAIN.with_borrow(has_room) {
        return -1;
    }
    let mode = match mode {
        0 => MotorMode::Speed,
        1 => MotorMode::Position,
        2 => MotorMode::Torque,
        _ => return -1,
    };
    let Some(law) = decode(kind, [x, y, z, w]) else {
        return -1;
    };
    TRAIN.with_borrow_mut(|t| {
        let Ok(id) = i32::try_from(t.links.len()) else {
            return -1;
        };
        t.add_driven_motor(a, b, mode, law).map_or(-1, |_| id)
    })
}
#[no_mangle]
pub extern "C" fn shaft_drive_function(
    id: usize,
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
) -> bool {
    decode(kind, [x, y, z, w])
        .is_some_and(|law| TRAIN.with_borrow_mut(|t| t.set_motor_function(id, law)))
}
/// Command a motor that follows a setpoint for the next step.
#[no_mangle]
pub extern "C" fn shaft_drive_setpoint(id: usize, value: f64) -> bool {
    TRAIN.with_borrow_mut(|t| t.set_motor_setpoint(id, value))
}
#[no_mangle]
pub extern "C" fn shaft_drive_offset(id: usize, offset: f64) -> bool {
    TRAIN.with_borrow_mut(|t| t.set_motor_offset(id, offset))
}
#[no_mangle]
pub extern "C" fn shaft_drive_drift(id: usize, enabled: u32) -> bool {
    enabled <= 1 && TRAIN.with_borrow_mut(|t| t.set_motor_avoid_drift(id, enabled == 1))
}
#[no_mangle]
pub extern "C" fn shaft_drive_state(id: usize) -> usize {
    let Some(m) = TRAIN.with_borrow(|t| t.driven_motor_state(id)) else {
        return 0;
    };
    let mode = match m.mode {
        MotorMode::Speed => 0.,
        MotorMode::Position => 1.,
        MotorMode::Torque => 2.,
    };
    let (kind, [x, y, z, w]) = m.function.packed();
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend([
            m.shafts[0] as f64,
            m.shafts[1] as f64,
            mode,
            kind as f64,
            x,
            y,
            z,
            w,
            m.time,
            m.offset,
            m.integrated.unwrap_or_default(),
            f64::from(m.avoid_drift),
            m.command[0],
            m.command[1],
            m.angle,
            m.speed,
            f64::from(m.acceleration.is_some()),
            m.acceleration.unwrap_or_default(),
            m.turns as f64,
            m.wrapped,
            m.load,
            m.reactions[0],
            m.reactions[1],
            m.violation.unwrap_or_default(),
        ]);
        d.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_drive_reference(id: usize, dt: f64) -> usize {
    let Some(v) = TRAIN.with_borrow(|t| t.motor_reference(id, dt)) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend([
            v.phase,
            v.rate,
            v.command,
            crate::shaft::SpeedReference::MASS,
            v.increment,
            v.next_phase,
            v.next_rate,
            v.correction,
            v.target,
        ]);
        d.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_drive_reference_set(id: usize, phase: f64, rate: f64) -> bool {
    TRAIN.with_borrow_mut(|t| t.set_motor_reference(id, phase, rate))
}
