//! Diagonal mass solves following ChSolverLumped and ChSolverLumpedPSOR
//! (Project Chrono, Alessandro Tasora, BSD-3-Clause).
use super::{assemble_rows, finite, ChronoPsor, Constraint, JacobiSolution, SolveError};

fn validate(mass: &[f64], rhs: &[f64]) -> Result<(), SolveError> {
    if mass.len() != rhs.len()
        || mass.iter().any(|&m| !m.is_finite() || m <= 0.)
        || rhs.iter().any(|f| !f.is_finite())
    {
        return Err(SolveError::InvalidState);
    }
    Ok(())
}

/// Divide applied forces by the strictly positive diagonal mass entries.
/// Include any penalty forces in the supplied right-hand side.
pub fn lumped_acceleration(mass: &[f64], rhs: &[f64]) -> Result<Vec<f64>, SolveError> {
    validate(mass, rhs)?;
    mass.iter().zip(rhs).map(|(m, f)| finite(f / m)).collect()
}

impl ChronoPsor {
    /// Solve scalar constraints using the lumped mass diagonal and applied RHS.
    pub fn solve_lumped(
        &self,
        mass: &[f64],
        rhs: &[f64],
        constraints: &mut [Constraint],
    ) -> Result<JacobiSolution, SolveError> {
        self.solve_lumped_resistance(mass, rhs, constraints, constraints.len(), &[])
    }

    /// Solve scalar rows followed by sliding triples with a lumped mass diagonal.
    pub fn solve_lumped_contacts(
        &self,
        mass: &[f64],
        rhs: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[f64],
    ) -> Result<JacobiSolution, SolveError> {
        if constraints.len().checked_sub(joint_rows) != Some(3 * friction.len()) {
            return Err(SolveError::InvalidSettings);
        }
        let coefficients: Vec<_> = friction.iter().map(|&mu| [mu, 0., 0.]).collect();
        self.solve_lumped_resistance(mass, rhs, constraints, joint_rows, &coefficients)
    }

    /// As in [Self::solve_resistance], with positive masses and an applied RHS.
    /// The reciprocal of each mass must be finite. On failure the caller's
    /// multipliers and Jacobian entries remain unchanged.
    pub fn solve_lumped_resistance(
        &self,
        mass: &[f64],
        rhs: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<JacobiSolution, SolveError> {
        super::cone::validate_layout(constraints, joint_rows, friction)?;
        if !self.valid() {
            return Err(SolveError::InvalidSettings);
        }
        validate(mass, rhs)?;
        let mut inverse = Vec::with_capacity(mass.len());
        let mut velocity = Vec::with_capacity(mass.len());
        for (&m, &f) in mass.iter().zip(rhs) {
            let inv = finite(m.recip())?;
            inverse.push(inv);
            velocity.push(finite(inv * f)?);
        }
        // Eigen traverses the sparse system Jacobian in column order.
        let mut sorted = Vec::new();
        let rows = if constraints
            .iter()
            .all(|c| c.jacobian.is_sorted_by_key(|j| j.0))
        {
            &mut *constraints
        } else {
            sorted = constraints.to_vec();
            for c in &mut sorted {
                c.jacobian.sort_unstable_by_key(|j| j.0);
            }
            &mut sorted
        };
        let state = assemble_rows::<true>(&inverse, velocity, rows, self.warm_start, joint_rows)?;
        let solution = self.sweep(&inverse, rows, joint_rows, friction, state, None)?;
        for (dest, src) in constraints.iter_mut().zip(sorted) {
            dest.lambda = src.lambda;
        }
        Ok(solution)
    }
}
