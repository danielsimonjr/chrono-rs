//! Exports for `rust/src/utils/benchmark.rs` (ChBenchmark.h): the timers of
//! the batch of one benchmark for each instance.
use super::{any_geometry, geometry::DATA};
use crate::utils::benchmark::PhaseTimers;
use std::cell::Cell;

thread_local! {
    static TIMERS: Cell<PhaseTimers> = Cell::new(PhaseTimers::default());
}

/// `ResetTimers`.
#[no_mangle]
pub extern "C" fn benchmark_reset_timers() {
    let mut timers = TIMERS.get();
    timers.reset_timers();
    TIMERS.set(timers);
}

/// `UpdateTimers` with the ten times of a step (s) in DATA, in the order of
/// the fields of `PhaseTimers`. False, unchanged, for an invalid time.
#[no_mangle]
pub extern "C" fn benchmark_update_timers() -> bool {
    let times = DATA.with_borrow(|v| <[f64; 10]>::try_from(v.as_slice()).ok());
    let Some(times) = times else { return false };
    let mut timers = TIMERS.get();
    let ok = timers
        .update_timers(&PhaseTimers::from_values(times))
        .is_some();
    TIMERS.set(timers);
    ok
}

/// Write ten numbers: the sums in s, or with `report` the counters of `Report`
/// in ms.
#[no_mangle]
pub extern "C" fn benchmark_timers(report: bool) -> usize {
    let timers = TIMERS.get();
    let values = if report {
        timers.report()
    } else {
        timers.values()
    };
    DATA.set(values.to_vec());
    values.len()
}

/// Put the names of the counters, one on each line, into the byte buffer.
#[no_mangle]
pub extern "C" fn benchmark_counters() -> usize {
    any_geometry::output(Some(PhaseTimers::COUNTERS.join("\n")))
}
