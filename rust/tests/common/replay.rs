//! Support of the fixture replays of the ANCF elements: records with a leading code, and a
//! comparison that judges each record as a whole. Shared by the replay tests.
//!
//! A record passes when `max|got - want| <= tol * max(1, max|want|, scale)`; `scale` lets a
//! stress-free state be judged against the load of its case.
#![allow(dead_code)]

#[path = "csv.rs"]
mod csv;

/// The records of a fixture: the leading code and the numbers that follow it.
pub fn parse(text: &str) -> Vec<(u32, Vec<f64>)> {
    csv::rows(text)
        .into_iter()
        .map(|mut r| (r.remove(0) as u32, r))
        .collect()
}

/// Largest relative error and the list of failed comparisons.
#[derive(Default)]
pub struct Report {
    pub max: f64,
    pub failures: Vec<String>,
}

impl Report {
    /// Fail the test when a comparison failed.
    pub fn finish(&self) {
        assert!(
            self.failures.is_empty(),
            "{} failures, first ones:\n{}",
            self.failures.len(),
            self.failures
                .iter()
                .take(12)
                .cloned()
                .collect::<Vec<_>>()
                .join("\n")
        );
    }
}

/// Compare one record as a whole and note the result in `worst`.
pub fn close(label: &str, got: &[f64], want: &[f64], scale: f64, tol: f64, worst: &mut Report) {
    assert_eq!(got.len(), want.len(), "{label}: length");
    let top = want.iter().fold(1f64.max(scale), |m, v| m.max(v.abs()));
    let err = got
        .iter()
        .zip(want)
        .fold(0f64, |m, (a, b)| m.max((a - b).abs()));
    if !(err.is_finite() && err <= tol * top) {
        worst
            .failures
            .push(format!("{label}: error {err:e} above {:e}", tol * top));
    }
    worst.max = worst.max.max(err / top);
}

/// The product of the row-major `n x n` matrix `m` and the vector `w`.
pub fn mat_vec(m: &[f64], w: &[f64]) -> Vec<f64> {
    let n = w.len();
    (0..n)
        .map(|i| (0..n).map(|j| m[i * n + j] * w[j]).sum())
        .collect()
}
