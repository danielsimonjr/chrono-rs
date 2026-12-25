//! The clock, the timers and the threads of the two multicore systems of
//! [`super::multicore_system`] ([`crate::multicore_contact::step_timers`]).
//! `smooth` picks the smooth-contact system.
//!
//! The module has no clock: a timed step stops at each reading and the
//! caller brings the time, [`multicore_system_begin_timed`], then
//! [`multicore_system_resume_timed`] until it returns another value than 0.
//! Between the two the system is not in its place, so that every other
//! export refuses it, and no change made by a clock can be lost. A new
//! system of the same method ends the step ([`drop_timed`]).
use super::fmi_units::input_text;
use super::matrix::text;
use super::multicore_hooks::{on_system, solve_record};
use super::multicore_system::{nsc_record, put, smc_record, SMC, SYSTEM};
use crate::multicore_contact::step_timers::TimedStep;
use crate::multicore_contact::system::{SmcReport, StepReport, SystemNsc, SystemSmc};
use std::cell::RefCell;

/// Longest name of a timer, bytes.
const MAX_NAME: usize = 256;

// A timed step, which holds its system.
enum Pending {
    // The flag tells a step from SolveSystem.
    Nsc(TimedStep<SystemNsc, StepReport>, bool),
    Smc(TimedStep<SystemSmc, SmcReport>),
}

thread_local! {
    static PENDING: RefCell<Option<Pending>> = const { RefCell::new(None) };
}

/// Begin a step of `dt` or, with `advance` false, `SolveSystem` (only the
/// NSC system has it) with the clock of the caller. False without a system
/// and while a timed step is under way.
#[no_mangle]
pub extern "C" fn multicore_system_begin_timed(smooth: bool, dt: f64, advance: bool) -> bool {
    if PENDING.with_borrow(Option::is_some) || (smooth && !advance) {
        return false;
    }
    let pending = if smooth {
        SMC.take().map(|sys| Pending::Smc(sys.timed_step(dt)))
    } else {
        SYSTEM.take().map(|sys| {
            let step = if advance {
                sys.timed_step(dt)
            } else {
                sys.timed_solve_system(dt)
            };
            Pending::Nsc(step, advance)
        })
    };
    let begun = pending.is_some();
    PENDING.set(pending);
    begun
}

/// Go on with the step at `now`, ns. Returns 0 when it reads its clock
/// again; at its end the DATA length of `multicore_nsc_step`,
/// `multicore_nsc_solve_system` or `multicore_smc_system_step`; -1, with
/// the system as before the step, for a refused step or none begun.
#[no_mangle]
pub extern "C" fn multicore_system_resume_timed(now: u64) -> i32 {
    let Some(mut pending) = PENDING.take() else {
        return -1;
    };
    let mut out = Vec::new();
    // Some at the end of the step, with whether it was accepted.
    let end = match &mut pending {
        Pending::Nsc(step, advance) => step.resume(now).map(|(sys, report)| {
            let done = report.and_then(|r| {
                if *advance {
                    nsc_record(&sys, &r, &mut out)
                } else {
                    out = solve_record(&sys, &r);
                    Some(())
                }
            });
            SYSTEM.set(Some(sys));
            done.is_some()
        }),
        Pending::Smc(step) => step.resume(now).map(|(sys, report)| {
            let done = report.and_then(|r| smc_record(&sys, &r, &mut out));
            SMC.set(Some(sys));
            done.is_some()
        }),
    };
    match end {
        None => {
            PENDING.set(Some(pending));
            0
        }
        Some(true) => put(out),
        Some(false) => -1,
    }
}

/// End a timed step before its end: the system is again as before it. False
/// without one.
#[no_mangle]
pub extern "C" fn multicore_system_cancel_timed() -> bool {
    match PENDING.take() {
        Some(Pending::Nsc(step, _)) => SYSTEM.set(step.cancel()),
        Some(Pending::Smc(step)) => SMC.set(step.cancel()),
        None => return false,
    }
    true
}

/// Drop a timed step of the replaced system with its system, which would
/// otherwise take the place of the new one at its end.
pub(super) fn drop_timed(smooth: bool) {
    PENDING.with_borrow_mut(|pending| {
        if matches!(pending, Some(Pending::Smc(_))) == smooth {
            *pending = None;
        }
    });
}

/// The times of the last step, s: DATA receives `GetTimerStep`,
/// `GetTimerAdvance`, `GetTimerLSsolve`, `GetTimerLSsetup`,
/// `GetTimerJacobian`, `GetTimerCollision`, `GetTimerCollisionBroad`,
/// `GetTimerCollisionNarrow`, `GetTimerSetup`, `GetTimerUpdate`, the
/// stabilization and `GetTimerProcessContact`; returns 12, or -1 without a
/// system.
#[no_mangle]
pub extern "C" fn multicore_system_timers(smooth: bool) -> i32 {
    on_system!(smooth, sys => {
        let c = sys.control();
        Some(put(vec![
            c.timer_step(),
            c.timer_advance(),
            c.timer_ls_solve(),
            c.timer_ls_setup(),
            c.timer_jacobian(),
            c.timer_collision(),
            c.timer_collision_broad(),
            c.timer_collision_narrow(),
            c.timer_setup(),
            c.timer_update(),
            c.timer_stabilization(),
            c.timer_process_contact(),
        ]))
    })
    .unwrap_or(-1)
}

/// `GetRuns` of the timer named in the text buffer in the last step, 0 for
/// an unknown name; -1 without a system or a name.
#[no_mangle]
pub extern "C" fn multicore_system_timer_runs(smooth: bool) -> i32 {
    input_text(MAX_NAME)
        .and_then(|name| on_system!(smooth, sys => Some(sys.control().timers().runs(&name) as i32)))
        .unwrap_or(-1)
}

/// The text of `PrintStepStats` into the text buffer; returns its length,
/// or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_system_step_stats(smooth: bool) -> i32 {
    on_system!(smooth, sys => Some(text(sys.step_stats()) as i32)).unwrap_or(-1)
}

/// `SetNumThreads`. False without a system.
#[no_mangle]
pub extern "C" fn multicore_system_set_num_threads(
    smooth: bool,
    chrono: i32,
    collision: i32,
    eigen: i32,
) -> bool {
    on_system!(smooth, sys => {
        sys.set_num_threads(chrono, collision, eigen);
        Some(())
    })
    .is_some()
}

/// `EnableThreadTuning`. False, with nothing changed, without a system or
/// for refused limits.
#[no_mangle]
pub extern "C" fn multicore_system_enable_thread_tuning(smooth: bool, min: i32, max: i32) -> bool {
    on_system!(smooth, sys => Some(sys.control_mut().enable_thread_tuning(min, max)))
        .unwrap_or(false)
}

/// `RecomputeThreads` as after a step of `seconds`. False, with nothing
/// changed, without a system, without the tuning or for a refused time.
#[no_mangle]
pub extern "C" fn multicore_system_recompute_threads(smooth: bool, seconds: f64) -> bool {
    on_system!(smooth, sys => Some(sys.control_mut().recompute_threads(seconds))).unwrap_or(false)
}

/// DATA receives the Chrono, collision and Eigen threads, the threads of
/// the next parallel loop, `current_threads` and the limits of the tuning
/// (0 and 0 while it is off); returns 7, or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_system_threads(smooth: bool) -> i32 {
    on_system!(smooth, sys => {
        let c = sys.control();
        let [min, max] = c.thread_tuning().unwrap_or([0; 2]);
        let mut out = c.num_threads().map(f64::from).to_vec();
        out.extend([c.team(), c.current_threads(), min, max].map(f64::from));
        Some(put(out))
    })
    .unwrap_or(-1)
}
