// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! `ChTimerMulticore` and `TimerData` of ChTimerMulticore.h: named timers
//! that count their runs. The clock is an argument in nanoseconds, as in
//! [`crate::timer`], so the same set works in Wasm and in a replay. A step
//! of [`super::system`] reads no clock: the caller times the calls it makes.

use crate::cxx_text::stream;
use crate::timer::Timer;
use std::collections::BTreeMap;

/// Most timers of one set.
pub const MAX_TIMERS: usize = 4096;

/// `TimerData`: a timer and the number of its starts.
#[derive(Clone, Copy, Debug, Default)]
pub struct TimerData {
    timer: Timer,
    runs: u32,
}

impl TimerData {
    /// `Reset`: clear the runs and the completed intervals. A running
    /// interval keeps its start.
    pub fn reset(&mut self) {
        self.runs = 0;
        self.timer.reset();
    }

    /// `start`: count a run and start an interval at `now`, ns.
    pub fn start(&mut self, now: u64) {
        self.runs += 1;
        self.timer.start_at(now, false);
    }

    /// `stop` at `now`, ns: add the interval. False, with nothing changed,
    /// for a time before the start.
    pub fn stop(&mut self, now: u64) -> bool {
        self.timer.stop_at(now).is_some()
    }

    /// `GetSec` at `now`, ns: the completed intervals or, while running, the
    /// current one, s. `None` for a time before the start.
    pub fn seconds(&self, now: u64) -> Option<f64> {
        Some(self.timer.read_at(now)?.seconds)
    }

    /// `GetMsec`: [`Self::seconds`] in ms, not truncated.
    pub fn milliseconds(&self, now: u64) -> Option<f64> {
        Some(self.seconds(now)? * 1000.0)
    }

    /// `runs`.
    pub fn runs(&self) -> u32 {
        self.runs
    }
}

/// `ChTimerMulticore`: timers by name, in the order of their names.
#[derive(Clone, Debug, Default)]
pub struct TimerSet {
    timers: BTreeMap<String, TimerData>,
    total: usize,
}

impl TimerSet {
    /// `AddTimer`: a new timer `name`, in place of an earlier one. The
    /// count of [`Self::total_timers`] grows either way, as in C++. False,
    /// with nothing changed, past [`MAX_TIMERS`] names.
    pub fn add_timer(&mut self, name: &str) -> bool {
        if self.timers.len() >= MAX_TIMERS && !self.timers.contains_key(name) {
            return false;
        }
        self.timers.insert(name.to_owned(), TimerData::default());
        self.total += 1;
        true
    }

    /// `total_timers`: the number of [`Self::add_timer`] calls.
    pub fn total_timers(&self) -> usize {
        self.total
    }

    /// `timer_list`: one timer.
    pub fn timer(&self, name: &str) -> Option<&TimerData> {
        self.timers.get(name)
    }

    /// `Reset` of every timer.
    pub fn reset(&mut self) {
        self.timers.values_mut().for_each(TimerData::reset);
    }

    /// `start`. False for an unknown name, which throws in C++.
    pub fn start(&mut self, name: &str, now: u64) -> bool {
        self.timers.get_mut(name).map(|t| t.start(now)).is_some()
    }

    /// `stop`. False, with nothing changed, for an unknown name, which
    /// throws in C++, or a time before the start.
    pub fn stop(&mut self, name: &str, now: u64) -> bool {
        self.timers.get_mut(name).is_some_and(|t| t.stop(now))
    }

    /// `GetTime`, s: 0 for an unknown name. `None` for a time before the
    /// start.
    pub fn time(&self, name: &str, now: u64) -> Option<f64> {
        self.timers.get(name).map_or(Some(0.), |t| t.seconds(now))
    }

    /// `GetRuns`: 0 for an unknown name.
    pub fn runs(&self, name: &str) -> u32 {
        self.timers.get(name).map_or(0, TimerData::runs)
    }

    /// The text of `PrintReport`: one line per timer with its seconds.
    /// `None` for a time before a start.
    pub fn report(&self, now: u64) -> Option<String> {
        let rule = "------------\n";
        let mut out = format!("Timer Report:\n{rule}");
        for (name, t) in &self.timers {
            out += &format!("Name:\t{name}\t{}\n", stream(t.seconds(now)?));
        }
        Some(out + rule)
    }
}
