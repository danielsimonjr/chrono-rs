//! The step timers of SynChronoManager and the text of PrintStepStatistics.
use crate::cxx_text::stream;

/// The times of one exchange and their sums, in seconds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepStatistics {
    /// The last exchange: agent update, message generation, communication and
    /// message processing.
    pub last: [f64; 4],
    /// The sums over all exchanges, in the same order.
    pub total: [f64; 4],
}

impl StepStatistics {
    /// Add the times of one exchange. False and no change for a time that is
    /// negative or not finite, or a sum that is not finite.
    pub fn record(&mut self, times: [f64; 4]) -> bool {
        let mut total = self.total;
        for (sum, t) in total.iter_mut().zip(times) {
            *sum += t;
        }
        let ok = times
            .iter()
            .chain(&total)
            .all(|t| (0.0..f64::INFINITY).contains(t));
        if ok {
            (self.last, self.total) = (times, total);
        }
        ok
    }

    /// PrintStepStatistics: the last times in milliseconds and the sums in
    /// seconds, in the format of a C++ stream.
    pub fn text(&self) -> String {
        let labels = [
            "Agent update:    ",
            "Msg. generation: ",
            "Communication:   ",
            "Msg. processing: ",
        ];
        let mut out = String::from(" Timers (ms [s]):\n");
        for ((label, last), total) in labels.iter().zip(self.last).zip(self.total) {
            out += &format!("   {label}{}  [{}]\n", stream(1e3 * last), stream(total));
        }
        out
    }
}

/// The clock of [super::manager::SynChronoManager::synchronize]. A Wasm module
/// has no clock: its times are zero, and the host records its own.
pub(super) struct StepClock {
    #[cfg(not(target_arch = "wasm32"))]
    at: std::time::Instant,
}

impl StepClock {
    pub fn start() -> Self {
        Self {
            #[cfg(not(target_arch = "wasm32"))]
            at: std::time::Instant::now(),
        }
    }

    /// The seconds since the start or the last call.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn lap(&mut self) -> f64 {
        let now = std::time::Instant::now();
        (now - std::mem::replace(&mut self.at, now)).as_secs_f64()
    }

    #[cfg(target_arch = "wasm32")]
    pub fn lap(&mut self) -> f64 {
        0.
    }
}
