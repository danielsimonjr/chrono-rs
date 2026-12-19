use crate::controller::Pid;
use std::cell::RefCell;

thread_local! {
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
