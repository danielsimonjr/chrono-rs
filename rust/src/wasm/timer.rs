//! A clock provided by the JavaScript host, with nanosecond timestamps.
use super::geometry::DATA;
use crate::timer::Timer;
use std::cell::RefCell;

thread_local! {
    static TIMER: RefCell<Timer> = RefCell::new(Timer::default());
}

#[no_mangle]
pub extern "C" fn timer_start(ns: u64, reset: bool) {
    TIMER.with_borrow_mut(|t| t.start_at(ns, reset));
}

#[no_mangle]
pub extern "C" fn timer_stop(ns: u64) -> bool {
    TIMER.with_borrow_mut(|t| t.stop_at(ns).is_some())
}

#[no_mangle]
pub extern "C" fn timer_reset() {
    TIMER.with_borrow_mut(Timer::reset);
}

#[no_mangle]
pub extern "C" fn timer_remaining(ns: u64, step: f64) -> f64 {
    TIMER.with_borrow(|t| t.remaining_at(ns, step).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn timer_read(ns: u64) -> i32 {
    let Some(r) = TIMER.with_borrow(|t| t.read_at(ns)) else {
        return -1;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([r.seconds, r.milliseconds as f64, r.microseconds as f64]);
    });
    3
}
