//! Diagnostics from ChSystemDescriptor::ComputeFeasibilityViolation.
use super::{finite, Constraint, SolveError};

#[derive(Clone, Debug, PartialEq)]
pub struct DescriptorDiagnostics {
    /// Maximum absolute violation reported by a constraint.
    pub max_violation: f64,
    /// Maximum absolute product of residual and impulse for scalar
    /// unilateral rows. Chrono calls this the feasibility estimate.
    pub max_feasibility: f64,
    /// J v + CFM lambda + b, even for tangents excluded from the maximum.
    pub residuals: Vec<f64>,
}

/// Evaluate a descriptor at the supplied velocity and row multipliers.
/// Scalar locks and unilateral rows precede `contacts` sliding N/U/V triples.
/// Chrono classifies the normal in a friction triple as FRICTION, so it
/// contributes its full residual but no scalar complementarity product.
/// This diagnostic does not measure distance to the friction cone.
pub fn evaluate_descriptor(
    velocity: &[f64],
    rows: &[Constraint],
    contacts: usize,
) -> Result<DescriptorDiagnostics, SolveError> {
    if velocity.iter().any(|v| !v.is_finite()) {
        return Err(SolveError::InvalidState);
    }
    if contacts > rows.len() / 3 {
        return Err(SolveError::InvalidSettings);
    }
    let scalar = rows.len() - 3 * contacts;
    let mut seen = vec![usize::MAX; velocity.len()];
    let mut max_violation = 0_f64;
    let mut max_feasibility = 0_f64;
    let mut residuals = Vec::with_capacity(rows.len());
    for (i, row) in rows.iter().enumerate() {
        row.validate(i, &mut seen, true)?;
        let normal = i >= scalar && (i - scalar).is_multiple_of(3);
        let unilateral = i < scalar && row.unilateral;
        if row.upper != f64::INFINITY
            || if normal {
                !row.lower.is_finite() || row.lower > 0.
            } else {
                !unilateral && row.lower != f64::NEG_INFINITY
            }
        {
            return Err(SolveError::InvalidConstraint(i));
        }
        let jv: f64 = row.jacobian.iter().map(|&(k, x)| x * velocity[k]).sum();
        let residual = finite(jv + row.compliance * row.lambda + row.bias)?;
        residuals.push(residual);
        let violation = if unilateral {
            max_feasibility = max_feasibility.max(finite(residual * row.lambda)?.abs());
            residual.min(0.)
        } else if i < scalar || normal {
            residual
        } else {
            0.
        };
        max_violation = max_violation.max(violation.abs());
    }
    Ok(DescriptorDiagnostics {
        max_violation,
        max_feasibility,
        residuals,
    })
}
