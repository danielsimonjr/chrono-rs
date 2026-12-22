//! Shared support of the SPH replays: the CSV rows, the declared tolerance and the largest error seen.
use chrono_rs::math::Vec3;
use std::sync::atomic::{AtomicU64, Ordering};

/// Comparison of a replay with its reference values. The tolerance is relative to max(1, |reference|).
pub struct Replay {
    tolerance: f64,
    worst: AtomicU64,
}

impl Replay {
    pub const fn new(tolerance: f64) -> Self {
        Self {
            tolerance,
            worst: AtomicU64::new(0),
        }
    }

    /// Check one value against its reference and keep the largest error.
    pub fn close(&self, actual: f64, expected: f64, what: &str) {
        // A non-negative double orders like its bit pattern, so fetch_max keeps the largest error.
        let error = (actual - expected).abs() / expected.abs().max(1.);
        if error.is_finite() {
            self.worst.fetch_max(error.to_bits(), Ordering::Relaxed);
        }
        assert!(
            (actual - expected).abs() <= self.tolerance * expected.abs().max(1.),
            "{what}: {actual} against {expected}"
        );
    }

    /// Largest relative error of all checks so far.
    pub fn largest(&self) -> f64 {
        f64::from_bits(self.worst.load(Ordering::Relaxed))
    }
}

/// Parse a headerless CSV of numbers.
pub fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .map(|line| line.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

pub fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}
