// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The step timers of `ChVehicle::Advance` and the vehicle tag counter.
use crate::timer::Timer;
use std::sync::atomic::{AtomicU16, Ordering};

static VEHICLES: AtomicU16 = AtomicU16::new(0);

/// `ChVehicle::SetVehicleTag`: the number of tags already given in this
/// process (of the Wasm instance), from 0. The count wraps after 65535, as
/// the C++ cast to `uint16_t` does.
pub fn next_vehicle_tag() -> u16 {
    VEHICLES.fetch_add(1, Ordering::Relaxed)
}

/// `m_sim_timer`, `m_realtime_timer` and `m_RTF` of a vehicle, on a
/// monotonic clock in ns that the caller reads.
#[derive(Clone, Debug, Default)]
pub struct StepClock {
    step: Timer,
    realtime: Option<Timer>,
    step_rtf: f64,
    rtf: f64,
}

impl StepClock {
    /// `EnableRealtime`: when `on`, restart the spin timer at `now`.
    pub fn enable_realtime(&mut self, on: bool, now: u64) {
        self.realtime = on.then(|| {
            let mut timer = Timer::default();
            timer.start_at(now, true);
            timer
        });
    }

    /// The end of `ChVehicle::Advance` over `step` s at clock `now`, with
    /// the dynamics started at clock `start`. Sets the real-time factor of
    /// the dynamics to `now - start` over `step`, sets the step factor to the time since the previous call over
    /// `step` (zero at the first call) and returns the seconds to wait
    /// before the next step, zero without soft real-time. Call
    /// [Self::restart] when the wait is over. Returns None and keeps the
    /// clock for a step that is not positive or a clock that runs backwards.
    pub fn advance(&mut self, start: u64, now: u64, step: f64) -> Option<f64> {
        if !(step > 0. && step.is_finite()) {
            return None;
        }
        let dynamics = now.checked_sub(start)? as f64 / 1e9;
        let elapsed = if self.step.running() {
            self.step.read_at(now)?.seconds
        } else {
            0.
        };
        let wait = match &self.realtime {
            Some(timer) => timer.remaining_at(now, step)?,
            None => 0.,
        };
        self.rtf = dynamics / step;
        self.step_rtf = elapsed / step;
        Some(wait)
    }

    /// Start timing the next step at `now`, the end of the wait.
    pub fn restart(&mut self, now: u64) {
        self.step.start_at(now, true);
        if let Some(timer) = &mut self.realtime {
            timer.start_at(now, true);
        }
    }

    /// `GetRTF`: seconds of computation per simulated second for the
    /// dynamics of the last step alone.
    pub fn rtf(&self) -> f64 {
        self.rtf
    }

    /// `GetStepRTF`: seconds of computation per simulated second over the
    /// whole step, without the soft real-time wait.
    pub fn step_rtf(&self) -> f64 {
        self.step_rtf
    }
}
