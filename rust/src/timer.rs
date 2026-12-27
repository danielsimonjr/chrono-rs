//! ChTimer and ChRealtimeStepTimer. The interval clock is supplied in
//! nanoseconds, so both targets can also use a deterministic replay clock.

mod stepped;
pub use stepped::TimedStep;
pub(crate) use stepped::{run_now, Clock, Time};

/// All three measurements represent a single instant. Integer conversions
/// truncate. A running timer reports only its current interval.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    pub seconds: f64,
    pub milliseconds: u64,
    pub microseconds: u64,
}

/// A timer with explicit clock readings, independent of the host.
#[derive(Clone, Copy, Debug, Default)]
pub struct Timer {
    started: Option<u64>,
    accumulated: f64,
}

impl Timer {
    /// Start a new interval, abandoning any unfinished interval.
    pub fn start_at(&mut self, now: u64, reset: bool) {
        if reset {
            self.reset();
        }
        self.started = Some(now);
    }

    /// Reset completed intervals only. A running interval keeps its start.
    pub fn reset(&mut self) {
        self.accumulated = 0.;
    }

    pub fn running(&self) -> bool {
        self.started.is_some()
    }

    /// Accumulate a completed interval. Reject a reversed clock without
    /// changing the timer. Repeated calls after stopping have no effect.
    pub fn stop_at(&mut self, now: u64) -> Option<()> {
        if self.running() {
            self.accumulated += self.read_at(now)?.seconds;
            self.started = None;
        }
        Some(())
    }

    pub fn read_at(&self, now: u64) -> Option<Reading> {
        if let Some(start) = self.started {
            let ns = now.checked_sub(start)?;
            Some(Reading {
                seconds: ns as f64 / 1e9,
                milliseconds: ns / 1_000_000,
                microseconds: ns / 1000,
            })
        } else {
            // Chrono stores accumulated time in duration<double>, including
            // the final floating-to-integer conversion at read time.
            Some(Reading {
                seconds: self.accumulated,
                milliseconds: (self.accumulated * 1e3) as u64,
                microseconds: (self.accumulated * 1e6) as u64,
            })
        }
    }

    /// Seconds remaining in a real-time step. A stopped timer cannot advance.
    pub fn remaining_at(&self, now: u64, step: f64) -> Option<f64> {
        if !self.running() || !step.is_finite() || step < 0. {
            return None;
        }
        Some((step - self.read_at(now)?.seconds).max(0.))
    }

    /// Wait for a step and start the next interval. Supply a monotonic
    /// nanosecond clock that advances on its own or in the wait callback.
    pub fn spin_with(
        &mut self,
        step: f64,
        mut clock: impl FnMut() -> u64,
        mut wait: impl FnMut(f64),
    ) -> Option<()> {
        loop {
            let remaining = self.remaining_at(clock(), step)?;
            if remaining == 0. {
                self.start_at(clock(), true);
                return Some(());
            }
            wait(remaining);
        }
    }
}

/// Native convenience wrapper backed by the platform monotonic clock.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Debug)]
pub struct WallTimer {
    origin: std::time::Instant,
    timer: Timer,
}

#[cfg(not(target_arch = "wasm32"))]
impl Default for WallTimer {
    fn default() -> Self {
        Self {
            origin: std::time::Instant::now(),
            timer: Timer::default(),
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl WallTimer {
    /// Start immediately, like ChRealtimeStepTimer.
    pub fn realtime() -> Self {
        let mut timer = Self::default();
        timer.start(false);
        timer
    }

    fn now(&self) -> u64 {
        self.origin.elapsed().as_nanos() as u64
    }

    pub fn start(&mut self, reset: bool) {
        self.timer.start_at(self.now(), reset);
    }

    pub fn stop(&mut self) {
        self.timer.stop_at(self.now()).expect("monotonic clock");
    }

    pub fn reset(&mut self) {
        self.timer.reset();
    }

    pub fn read(&self) -> Reading {
        self.timer.read_at(self.now()).expect("monotonic clock")
    }

    /// Busy-wait in the calling thread until the step has elapsed.
    pub fn spin(&mut self, step: f64) -> Option<()> {
        let origin = self.origin;
        self.timer.spin_with(
            step,
            || origin.elapsed().as_nanos() as u64,
            |_| std::hint::spin_loop(),
        )
    }
}
