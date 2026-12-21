use super::geometry::{pose, DATA, INPUT};
use crate::{
    controller::{PathSteering, Pid},
    curve::BezierCurve,
};
use std::cell::RefCell;

thread_local! {
    static STEERING:RefCell<Option<PathSteering>> = const { RefCell::new(None) };
    pub(super) static PID: RefCell<Pid> = RefCell::new(Pid::default());
}

#[no_mangle]
pub extern "C" fn pid_gains(p: f64, i: f64, d: f64) -> bool {
    PID.with_borrow_mut(|pid| pid.set_gains(p, i, d))
}
#[no_mangle]
pub extern "C" fn pid_reset() {
    PID.with_borrow_mut(Pid::reset);
}
#[no_mangle]
pub extern "C" fn pid_update(error: f64, time: f64) -> f64 {
    PID.with_borrow_mut(|pid| pid.update(error, time).unwrap_or(f64::NAN))
}
#[no_mangle]
pub extern "C" fn pid_term(index: usize) -> f64 {
    PID.with_borrow(|pid| pid.terms().get(index).copied().unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn pid_update_limited(error: f64, time: f64, lower: f64, upper: f64) -> f64 {
    PID.with_borrow_mut(|pid| {
        pid.update_limited(error, time, lower, upper)
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn path_steering_init(
    closed: bool,
    rear: bool,
    lookahead: f64,
    p: f64,
    i: f64,
    d: f64,
) -> bool {
    let Some(controller) = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        PathSteering::new(
            BezierCurve::parse(text, closed)?,
            lookahead,
            [p, i, d],
            rear,
        )
    }) else {
        return false;
    };
    STEERING.with(|state| state.replace(Some(controller)));
    true
}

#[no_mangle]
pub extern "C" fn path_steering_segment() -> i32 {
    STEERING.with_borrow(|state| state.as_ref().map_or(-1, |s| s.tracked_segment() as i32))
}

#[no_mangle]
pub extern "C" fn path_steering_reset() -> bool {
    STEERING.with_borrow_mut(|state| {
        DATA.with_borrow(|v| {
            let Ok(frame) = v.as_slice().try_into() else {
                return false;
            };
            state
                .as_mut()
                .is_some_and(|controller| controller.reset(pose(frame)).is_some())
        })
    })
}

#[no_mangle]
pub extern "C" fn path_steering_advance(dt: f64) -> usize {
    STEERING
        .with_borrow_mut(|state| {
            DATA.with_borrow_mut(|v| {
                let frame = pose(v.as_slice().try_into().ok()?);
                let sample = state.as_mut()?.advance(frame, dt)?;
                let (s, t) = (sample.sentinel, sample.target);
                v.clear();
                v.extend([
                    s.x,
                    s.y,
                    s.z,
                    t.x,
                    t.y,
                    t.z,
                    sample.error,
                    sample.raw,
                    sample.steering,
                ]);
                Some(v.len())
            })
        })
        .unwrap_or(0)
}
