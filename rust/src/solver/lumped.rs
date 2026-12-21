//! Diagonal mass solves following ChSolverLumped and ChSolverLumpedPSOR
//! (Project Chrono, Alessandro Tasora, BSD-3-Clause).
use super::{
    assemble_rows, finite, ChronoPsor, Constraint, JacobiSolution, SolveError, SweepHistory,
};

/// Chrono class selection for diagonal mass solves. Both report CUSTOM.
/// ChSolverLumped performs component-wise division and is not a direct
/// sparse matrix solver according to ChSolver::IsDirect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LumpedSolver {
    Explicit,
    Psor,
}

impl LumpedSolver {
    pub const fn solver_type(self) -> &'static str {
        "CUSTOM"
    }

    pub const fn is_iterative(self) -> bool {
        matches!(self, Self::Psor)
    }

    pub const fn is_direct(self) -> bool {
        false
    }

    pub const fn solve_requires_matrix(self) -> bool {
        matches!(self, Self::Psor)
    }
}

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
        self.solve_lumped_impl(mass, rhs, constraints, joint_rows, friction, None)
    }

    /// As [Self::solve_lumped_resistance] with the ChIterativeSolverVI
    /// histories enabled. Recording is limited to 100,000 entries per vector.
    pub fn solve_lumped_recorded(
        &self,
        mass: &[f64],
        rhs: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
    ) -> Result<(JacobiSolution, SweepHistory), SolveError> {
        let mut history = self.new_history()?;
        let result = self.solve_lumped_impl(
            mass,
            rhs,
            constraints,
            joint_rows,
            friction,
            Some(&mut history),
        )?;
        Ok((result, history))
    }

    fn solve_lumped_impl(
        &self,
        mass: &[f64],
        rhs: &[f64],
        constraints: &mut [Constraint],
        joint_rows: usize,
        friction: &[[f64; 3]],
        history: Option<&mut SweepHistory>,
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
        let solution = self.sweep(&inverse, rows, joint_rows, friction, state, history)?;
        for (dest, src) in constraints.iter_mut().zip(sorted) {
            dest.lambda = src.lambda;
        }
        Ok(solution)
    }
}
