//! `ChRobotActuation` exports. The input array holds the start, cycle and stop
//! tables separated by NUL bytes. An empty start or stop field means that the
//! table does not exist. The output array holds the phase number, the old and
//! new phase of a change (-1 without one) and then the motor actuations.
use super::{
    geometry::{DATA, INPUT},
    robot_shapes::publish_text,
};
use crate::robot::{Phase, RobotActuation};
use std::cell::RefCell;

thread_local! {
    static DRIVER: RefCell<Option<RobotActuation>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn robot_actuation_init(motors: usize, repeat: bool) -> bool {
    let Some(driver) = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        let mut fields = text.split('\0');
        let (start, cycle, stop) = (fields.next()?, fields.next()?, fields.next()?);
        if fields.next().is_some() {
            return None;
        }
        RobotActuation::new(
            motors,
            (!start.is_empty()).then_some(start),
            cycle,
            (!stop.is_empty()).then_some(stop),
            repeat,
        )
        .ok()
    }) else {
        return false;
    };
    DRIVER.with(|state| state.replace(Some(driver)));
    true
}

#[no_mangle]
pub extern "C" fn robot_actuation_offsets(pose: f64, hold: f64) -> bool {
    DRIVER.with_borrow_mut(|d| d.as_mut().is_some_and(|d| d.set_time_offsets(pose, hold)))
}

#[no_mangle]
pub extern "C" fn robot_actuation_driven(driven: bool) -> bool {
    DRIVER.with_borrow_mut(|d| d.as_mut().map(|d| d.set_driving_mode(driven)).is_some())
}

#[no_mangle]
pub extern "C" fn robot_actuation_phase(phase: usize) -> bool {
    DRIVER.with_borrow_mut(|d| {
        let (Some(d), Some(phase)) = (d.as_mut(), Phase::from_index(phase)) else {
            return false;
        };
        d.set_phase(phase);
        true
    })
}

// The input array holds one value per motor.
#[no_mangle]
pub extern "C" fn robot_actuation_set() -> bool {
    DRIVER.with_borrow_mut(|d| {
        DATA.with_borrow(|v| d.as_mut().is_some_and(|d| d.set_actuation(v).is_ok()))
    })
}

#[no_mangle]
pub extern "C" fn robot_actuation_update(time: f64) -> usize {
    DRIVER.with_borrow_mut(|state| {
        let Some(d) = state.as_mut() else {
            return 0;
        };
        let Ok(change) = d.update(time) else {
            return 0;
        };
        let (old, new) = change.map_or((-1.0, -1.0), |(a, b)| (a.index() as f64, b.index() as f64));
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([d.phase().index() as f64, old, new]);
            out.extend_from_slice(d.actuation());
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn robot_actuation_verbose(verbose: bool) -> bool {
    DRIVER.with_borrow_mut(|d| d.as_mut().map(|d| d.set_verbose(verbose)).is_some())
}

// The line that a verbose C++ object prints for the last update, in the byte buffer. Returns its size, 0 without a line.
#[no_mangle]
pub extern "C" fn robot_actuation_message() -> usize {
    publish_text(DRIVER.with_borrow(|d| d.as_ref()?.message().map(str::to_string)))
}
