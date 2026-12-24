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
    let op = if value < limit { " < " } else { " >= " };
    let mut out = String::new();
    for (prefix, x) in [("", value), (op, limit)] {
        out.push_str(prefix);
        // Keep the existing diagnostic spelling for both signs of NaN.
        let x = if x.is_nan() { f64::NAN } else { x };
        crate::math::stream::write_number(&mut out, x, 6).unwrap();
    }
    out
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
            norm = crate::math::hypot(norm, d / scale);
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
        let norm = state
            .delta
            .iter()
            .fold(0_f64, |r, &x| crate::math::hypot(r, x));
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

#[cfg(test)]
mod tests {
    use super::compare;

    #[test]
    fn report_precision_and_notation_follow_rounded_exponents() {
        assert_eq!(compare(-0., 0.00009999995), "-0 < 0.0001");
        assert_eq!(compare(999999.5, 1e-8), "1e+06 >= 1e-08");
        assert_eq!(
            compare(f64::from_bits(1), f64::INFINITY),
            "4.94066e-324 < inf"
        );
        assert_eq!(compare(-f64::NAN, f64::NEG_INFINITY), "nan >= -inf");
    }
}
