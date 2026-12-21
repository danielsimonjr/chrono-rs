//! The last ChTimestepperImplicit Newton convergence check.
use crate::linear::LinearError;

/// Residuals are measured before applying the current correction. The update
/// norms and rate estimate include this correction even if the residual passes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Convergence {
    pub dynamics_residual: f64,
    pub constraint_violation: f64,
    /// Weighted RMS of acceleration corrections.
    pub state_wrms: f64,
    /// Weighted RMS of reaction corrections. Zero without constraints.
    pub multiplier_wrms: f64,
    /// The state tolerance applies to both unweighted residual tests.
    pub absolute_tolerance: f64,
    /// One for the first two corrections. None for undefined log ratios.
    pub estimated_rate: Option<f64>,
}

impl Convergence {
    pub fn residual_passed(self) -> bool {
        self.dynamics_residual < self.absolute_tolerance
            && self.constraint_violation < self.absolute_tolerance
    }

    pub fn update_passed(self) -> bool {
        self.state_wrms < 1. && self.multiplier_wrms < 1.
    }

    pub fn converged(self) -> bool {
        self.residual_passed() || self.update_passed()
    }

    /// Chrono's residual test with the C++ stream's default precision.
    pub fn residual_test_report(self) -> String {
        format!(
            "residual test: |R| = {}, |C| = {}",
            compare(self.dynamics_residual, self.absolute_tolerance),
            compare(self.constraint_violation, self.absolute_tolerance)
        )
    }

    pub fn convergence_report(self) -> String {
        format!(
            "{}; update test: |Ds|_WRMS = {}, |Dl|_WRMS = {}",
            self.residual_test_report(),
            compare(self.state_wrms, 1.),
            compare(self.multiplier_wrms, 1.)
        )
    }
}

fn compare(value: f64, limit: f64) -> String {
    let op = if value < limit { "<" } else { ">=" };
    format!("{} {op} {}", general(value), general(limit))
}

// std::defaultfloat selects notation from the rounded base-10 exponent.
// Pad signed exponents to at least two digits and strip fractional zeros.
fn general(value: f64) -> String {
    let scientific = format!("{value:.5e}");
    let Some((mantissa, power)) = scientific.split_once('e') else {
        return scientific.to_ascii_lowercase();
    };
    let exponent: i32 = power.parse().unwrap();
    let trim = |s: &str| s.trim_end_matches('0').trim_end_matches('.').to_owned();
    if !(-4..6).contains(&exponent) {
        return format!("{}e{exponent:+03}", trim(mantissa));
    }
    let precision = (5 - exponent) as usize;
    let fixed = format!("{value:.precision$}");
    if precision > 0 {
        trim(&fixed)
    } else {
        fixed
    }
}

pub(crate) struct Update<'a> {
    pub delta: &'a [f64],
    pub previous: &'a [f64],
    pub absolute: f64,
}

impl Update<'_> {
    fn wrms(&self, relative: f64) -> Result<f64, LinearError> {
        if self.delta.is_empty() {
            return Ok(0.);
        }
        let mut norm = 0_f64;
        for (d, x) in self.delta.iter().zip(self.previous) {
            let scale = relative * x.abs() + self.absolute;
            if !scale.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            norm = norm.hypot(d / scale);
        }
        Ok(norm / (self.delta.len() as f64).sqrt())
    }
}

/// A new history begins at each Newton trial, including retries.
#[derive(Default)]
pub(crate) struct ConvergenceHistory {
    previous: [Option<f64>; 2],
    pub last: Option<Convergence>,
}

impl ConvergenceHistory {
    pub fn check(
        &mut self,
        dynamics_residual: f64,
        constraint_violation: f64,
        relative: f64,
        state: Update<'_>,
        multipliers: Update<'_>,
    ) -> Result<bool, LinearError> {
        let state_wrms = state.wrms(relative)?;
        let multiplier_wrms = multipliers.wrms(relative)?;
        // Estimate the order from *unweighted* state update norms only.
        let norm = state.delta.iter().fold(0_f64, |r, &x| r.hypot(x));
        let estimated_rate = if let [Some(a), Some(b)] = self.previous {
            let rate = (norm / b).ln() / (b / a).ln();
            rate.is_finite().then_some(rate)
        } else {
            Some(1.)
        };
        self.previous = [self.previous[1], Some(norm)];
        let report = Convergence {
            dynamics_residual,
            constraint_violation,
            state_wrms,
            multiplier_wrms,
            absolute_tolerance: state.absolute,
            estimated_rate,
        };
        self.last = Some(report);
        Ok(report.converged())
    }
}
