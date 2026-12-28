//! The timers of `ChSystem`. This module has no clock: a timed step stops at each reading of its clock, and JavaScript brings
//! the time.
use super::{geometry::DATA, WORLD};
use crate::physics::{Error, System};
use crate::timer::TimedStep;
use std::cell::RefCell;

type Pending = TimedStep<System, Result<(), Error>>;

thread_local! {
    static PENDING: RefCell<Option<Pending>> = const { RefCell::new(None) };
}

/// Begin a step of `dt`: go on with [step_timed_resume], which takes the first reading. The step holds the world until its
/// end. With `count` not negative it is a `step_filtered` of the contacts of DATA at `time`. False, with nothing changed,
/// for invalid data and while a timed step is under way.
#[no_mangle]
pub extern "C" fn step_timed_begin(dt: f64, time: f64, count: i32) -> bool {
    if PENDING.with_borrow(Option::is_some) {
        return false;
    }
    let pending = match usize::try_from(count) {
        Err(_) => WORLD.take().timed_step(dt),
        Ok(count) => {
            let select = super::assembly::selection(DATA.with_borrow(Vec::clone), count);
            let now = WORLD.with_borrow_mut(|world| {
                world.step_failure = None;
                world.time()
            });
            match select {
                Some(select) if now == time => WORLD
                    .take()
                    .timed_step_selected(dt, move |hits, _, children| select(hits, children)),
                _ => return false,
            }
        }
    };
    PENDING.set(Some(pending));
    true
}

/// Go on with the step at `now`, ns: 0 when it reads its clock again, 1 at the end of an accepted step, -1 for a refused
/// one or none begun.
#[no_mangle]
pub extern "C" fn step_timed_resume(now: u64) -> i32 {
    let Some(mut step) = PENDING.take() else {
        return -1;
    };
    match step.resume(now) {
        None => {
            PENDING.set(Some(step));
            0
        }
        Some((world, report)) => {
            WORLD.set(world);
            if matches!(report, Some(Ok(()))) {
                1
            } else {
                -1
            }
        }
    }
}

/// End a step before its end: the world is as before it. False without one.
#[no_mangle]
pub extern "C" fn step_timed_cancel() -> bool {
    let world = PENDING.take().and_then(TimedStep::cancel);
    let cancelled = world.is_some();
    if let Some(world) = world {
        WORLD.set(world);
    }
    cancelled
}

/// Write `GetTimerStep`, `GetTimerAdvance`, `GetTimerLSsolve`, `GetTimerLSsetup`, `GetTimerJacobian`, `GetTimerCollision`,
/// `GetTimerSetup` and `GetTimerUpdate`, s, and `GetRTF` to DATA. Returns their number.
#[no_mangle]
pub extern "C" fn system_step_timers() -> usize {
    let (t, rtf) = WORLD.with_borrow(|w| (w.step_timers(), w.rtf()));
    let values = vec![
        t.step,
        t.advance,
        t.ls_solve,
        t.ls_setup,
        t.jacobian,
        t.collision,
        t.setup,
        t.update,
        rtf,
    ];
    let length = values.len();
    DATA.set(values);
    length
}

/// `ChSystem::SetRTF`. False, with nothing changed, unless finite and not negative.
#[no_mangle]
pub extern "C" fn system_set_rtf(rtf: f64) -> bool {
    WORLD.with_borrow_mut(|w| w.set_rtf(rtf))
}

/// `ChSystem::ResetTimers`.
#[no_mangle]
pub extern "C" fn system_reset_timers() {
    WORLD.with_borrow_mut(System::reset_timers);
}
