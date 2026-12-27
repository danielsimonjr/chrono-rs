//! Projected Jacobi, successive over-relaxation, Barzilai-Borwein and accelerated
//! projected gradient descent for scalar constraints.
//!
//! Based on the bilateral and unilateral updates in `src/chrono/solver/ChSolverPSOR.cpp`
//! (Alessandro Tasora and Radu Serban, Project Chrono, BSD-3-Clause).
//! Inputs are free velocities and a diagonal inverse mass matrix. ADMM
//! also supports dense inverse mass blocks. The coulomb module handles
//! grouped contact rows with a friction disk.

mod admm;
mod admm_warm;
mod apgd;
mod bb;
mod cone;
mod constraint_row;
pub(crate) use cone::project as project_cones;
pub use constraint_row::{
    project_rows, ConstraintClass, ConstraintRow, MAX_SIDES as CONSTRAINT_ROW_MAX_SIDES,
};
mod descriptor;
mod direct;
mod direct_complex;
mod eigen;
mod kinds;
mod lumped;
mod newton;
pub(crate) use direct::general as print_number;
#[cfg(target_arch = "wasm32")]
pub(crate) use direct::Prepared as PreparedSetup;
pub use direct::{
    ComputationInfo, DirectKind, DirectLs, DirectTimer, MatrixSymmetry, SetupReport,
    DIRECT_LS_MAX_ENTRIES, MAX_SINGULAR_QR,
};
pub use direct_complex::ComplexDirectLs;
pub use eigen::{
    count_nonzeros_per_row, count_nonzeros_per_row_transposed, max_residual_damped,
    max_residual_undamped, permutation_order, place_matrix, sort_ritz_pairs, sort_ritz_pairs_by,
    EigenMethod, EigenPencil, EigenSolver, EigenTimer, RigidBodySummary, ShiftInvertOperator,
};
#[cfg(target_arch = "wasm32")]
pub(crate) use eigen::{EigenSearch, EigenTask};
pub use kinds::{check_solution, write_matrices, MatrixDump, SolverType, MAX_DUMP};
pub use lumped::{lumped_acceleration, LumpedSolver};
pub use newton::{
    newton_raphson, numerical_jacobian, NewtonIteration, NewtonReport, NewtonRequest,
    NewtonSettings, DIFFERENCE_STEP, MAX_NEWTON,
};
mod pjacobi;
mod refine;
pub use pjacobi::{ChronoPsor, JacobiSolution, PJacobi, ProjectedSweep, SweepHistory};
pub use refine::{refine, MAX_DENSE_ROWS as REFINE_MAX_ROWS};
pub mod coulomb;
pub use admm::{Admm, AdmmHistory, AdmmMass, AdmmOptions, AdmmSolution, AdmmStepPolicy, AdmmSteps};
pub use admm_warm::{AdmmContactKey, AdmmRowKeys, AdmmWarmStart};
pub use apgd::{Apgd, ApgdDiagnostics, ApgdSolution};
pub use bb::{Bb, BbContactSolution, BbContactTrace, BbHistory, BbOptions};
pub use descriptor::{evaluate_descriptor, DescriptorDiagnostics};

/// A sparse row with residual `J * velocity + bias + compliance * lambda`.
#[derive(Clone, Debug)]
pub struct Constraint {
    jacobian: Vec<(usize, f64)>,
    // A boxed lower bound of zero projects like a unilateral row, but
    // Chrono measures violations differently for the two row types.
    unilateral: bool,
    lower: f64,
    upper: f64,
    pub bias: f64,
    pub compliance: f64,
    /// Solved impulse, also used as an initial guess when warm starting.
    pub lambda: f64,
    // The impulse is a known load of the step, so Chrono has no constraint for it.
    load: bool,
    // Replaces the diagonal inverse mass of the solver for this row.
    response: Option<Box<Response>>,
}

/// Velocity change per unit impulse of a row, `H⁻¹ Jᵀ`, for a system matrix `H` that is not diagonal. ChConstraint stores the
/// same column as `Eq`. `H` can be unsymmetric: the residual of a row uses `J` and the update uses this column.
#[derive(Clone, Debug)]
struct Response {
    column: Vec<(usize, f64)>,
    /// `J H⁻¹ Jᵀ`, without the compliance of the row.
    diagonal: f64,
}

impl Constraint {
    /// Sparse Jacobian entries as (variable index, coefficient).
    pub fn jacobian(&self) -> &[(usize, f64)] {
        &self.jacobian
    }

    /// A row that only pushes.
    pub(crate) fn is_unilateral(&self) -> bool {
        self.unilateral
    }

    /// A scalar row without limits on its impulse.
    pub(crate) fn is_bilateral(&self) -> bool {
        !self.unilateral && self.lower == f64::NEG_INFINITY && self.upper == f64::INFINITY
    }

    /// Give the row its own column `H⁻¹ Jᵀ` with the Schur diagonal `J H⁻¹ Jᵀ`. The solvers then ignore the diagonal inverse
    /// mass for this row.
    pub(crate) fn set_response(&mut self, column: Vec<(usize, f64)>, diagonal: f64) {
        self.response = Some(Box::new(Response { column, diagonal }));
    }

    /// Velocity change per unit impulse, as (degree of freedom, value).
    pub(crate) fn column(&self, inverse_mass: &[f64]) -> Vec<(usize, f64)> {
        match &self.response {
            Some(response) => response.column.clone(),
            None => {
                let mass = |&(i, j): &(usize, f64)| (i, inverse_mass[i] * j);
                self.jacobian.iter().map(mass).collect()
            }
        }
    }

    /// This row when other rows hold its direction, so that no impulse changes its `residual`: an equal row without a
    /// Jacobian. A row with two finite bounds gets the impulse of the bound that it reaches. `diagonal` is a positive step
    /// size for the solvers. Returns None when a one-sided row is violated by more than `tolerance`.
    pub(crate) fn held(&self, residual: f64, diagonal: f64, tolerance: f64) -> Option<Self> {
        let bias = if residual.abs() <= tolerance {
            0.
        } else {
            residual
        };
        let mut row = Self {
            jacobian: Vec::new(),
            bias,
            ..self.clone()
        };
        match (self.lower.is_finite(), self.upper.is_finite()) {
            (true, true) => {
                let impulse = match bias {
                    0. => self.project(0.),
                    _ if bias > 0. => self.lower,
                    _ => self.upper,
                };
                (row.lower, row.upper) = (impulse, impulse);
            }
            (true, false) if bias < 0. => return None,
            (false, true) if bias > 0. => return None,
            _ => {}
        }
        row.set_response(Vec::new(), diagonal);
        Some(row)
    }

    /// A known impulse of the step along the row. Chrono adds it to the forces: it has no constraint, so that it is not part
    /// of the vectors of ChSolverBB.
    pub(crate) fn load(jacobian: Vec<(usize, f64)>, impulse: f64) -> Self {
        Self {
            load: true,
            ..Self::bounded(jacobian, 0., impulse, impulse)
        }
    }

    /// Replace the last entry of the row by the entries that `entries` gives for its coefficient.
    pub(crate) fn move_last_entry(&mut self, entries: impl FnOnce(f64) -> Vec<(usize, f64)>) {
        if let Some((_, value)) = self.jacobian.pop() {
            self.jacobian.extend(entries(value));
        }
    }

    pub(crate) fn shifted(&self, offset: usize) -> Self {
        let mut row = self.clone();
        for (index, _) in &mut row.jacobian {
            *index += offset;
        }
        row
    }

    /// Enforce zero residual. Each (degree of freedom, coefficient) index must be unique.
    pub fn bilateral(jacobian: Vec<(usize, f64)>, bias: f64) -> Self {
        Self {
            jacobian,
            unilateral: false,
            load: false,
            lower: f64::NEG_INFINITY,
            upper: f64::INFINITY,
            bias,
            compliance: 0.0,
            lambda: 0.0,
            response: None,
        }
    }

    /// Enforce nonnegative residual and impulse, with at least one equal to zero.
    pub fn unilateral(jacobian: Vec<(usize, f64)>, bias: f64) -> Self {
        Self {
            unilateral: true,
            load: false,
            lower: 0.0,
            ..Self::bilateral(jacobian, bias)
        }
    }

    /// Bound the impulse, as in ChConstraintTwoGenericBoxed. At the
    /// lower bound a positive residual is allowed and vice versa.
    pub fn bounded(jacobian: Vec<(usize, f64)>, bias: f64, lower: f64, upper: f64) -> Self {
        Self {
            lower,
            upper,
            ..Self::bilateral(jacobian, bias)
        }
    }

    // Validate each sparse row once before using its DOF indices.
    fn validate(&self, k: usize, seen: &mut [usize], warm_start: bool) -> Result<(), SolveError> {
        let valid_bounds = self.lower <= self.upper
            && self.lower < f64::INFINITY
            && self.upper > f64::NEG_INFINITY;
        if !valid_bounds
            || !self.bias.is_finite()
            || !self.compliance.is_finite()
            || self.compliance < 0.0
            || (warm_start && !self.lambda.is_finite())
        {
            return Err(SolveError::InvalidConstraint(k));
        }
        for &(i, j) in &self.jacobian {
            if i >= seen.len() || seen[i] == k || !j.is_finite() {
                return Err(SolveError::InvalidConstraint(k));
            }
            seen[i] = k;
        }
        Ok(())
    }

    pub(crate) fn project(&self, lambda: f64) -> f64 {
        lambda.clamp(self.lower, self.upper)
    }

    fn violation(&self, residual: f64, diagonal: f64, lambda: f64) -> f64 {
        residual
            .clamp(
                diagonal * (lambda - self.upper),
                diagonal * (lambda - self.lower),
            )
            .abs()
    }

    pub(crate) fn residual(&self, velocity: &[f64], lambda: f64) -> Result<f64, SolveError> {
        let jv: f64 = self.jacobian.iter().map(|&(i, j)| j * velocity[i]).sum();
        finite(jv + self.bias + self.compliance * lambda)
    }

    pub(crate) fn increment(
        &self,
        velocity: &mut [f64],
        inverse_mass: &[f64],
        delta: f64,
    ) -> Result<(), SolveError> {
        if let Some(response) = &self.response {
            for &(i, x) in &response.column {
                velocity[i] = finite(velocity[i] + x * delta)?;
            }
            return Ok(());
        }
        for &(i, j) in &self.jacobian {
            velocity[i] = finite(velocity[i] + inverse_mass[i] * j * delta)?;
        }
        Ok(())
    }

    /// Set to zero every entry that [Self::increment] can change.
    fn clear_increment(&self, velocity: &mut [f64]) {
        match &self.response {
            Some(response) => response.column.iter().for_each(|&(i, _)| velocity[i] = 0.),
            None => self.jacobian.iter().for_each(|&(i, _)| velocity[i] = 0.),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Psor {
    pub max_iterations: usize,
    /// Absolute projected residual tolerance. Zero requests a fixed iteration count.
    pub tolerance: f64,
    /// Relaxation factor in (0, 2).
    pub omega: f64,
    /// Weight of the projected update in (0, 1].
    pub sharpness: f64,
    pub warm_start: bool,
}

impl Default for Psor {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            tolerance: 0.0,
            omega: 1.0,
            sharpness: 1.0,
            warm_start: false,
        }
    }
}

#[derive(Debug)]
pub struct Solution {
    pub velocity: Vec<f64>,
    pub iterations: usize,
    pub max_violation: f64,
    pub converged: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolveError {
    InvalidSettings,
    InvalidState,
    InvalidConstraint(usize),
    SingularConstraint(usize),
    NumericalOverflow,
}

// Eigen reduces a dynamic double vector in two alternating pairs on the
// reference SSE2 build. Preserve that order even on Wasm. A one-bit change
// in the BB2 denominator can change a later single-precision support point.
use crate::utils_validation::eigen_dot as dot;

// Each rigid body contributes a fixed-size six-component row. Eigen
// reduces these in pairs with a different order from a dynamic vector.
fn rigid_product(c: &Constraint, velocity: &[f64]) -> f64 {
    rigid_sum(c, |(i, j)| velocity[i] * j)
}

fn rigid_sum(c: &Constraint, product: impl Fn((usize, f64)) -> f64) -> f64 {
    let (blocks, tail) = c.jacobian.as_chunks::<6>();
    let mut result = 0.;
    for block in blocks {
        let [a, b, c, d, e, f] = block.map(&product);
        result += (a + (c + e)) + (b + (d + f));
    }
    result + tail.iter().copied().map(product).sum::<f64>()
}

fn finite(value: f64) -> Result<f64, SolveError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(SolveError::NumericalOverflow)
    }
}

struct InitialState {
    velocity: Vec<f64>,
    // Schur diagonal and initial impulse for each row.
    rows: Vec<(f64, f64)>,
}

fn average_contact_diagonals(rows: &mut [(f64, f64)], joint_rows: usize) -> Result<(), SolveError> {
    // Chrono averages the three Schur entries including compliance in
    // SchurComplementUpdateConstraints(true). An individual tangent may have zero inverse mass.
    for (group, block) in rows[joint_rows..]
        .as_chunks_mut::<3>()
        .0
        .iter_mut()
        .enumerate()
    {
        let start = joint_rows + 3 * group;
        let average = finite((block[0].0 + block[1].0 + block[2].0) * (1. / 3.))?;
        if average <= 0. {
            return Err(SolveError::SingularConstraint(start));
        }
        for (diagonal, _) in block {
            *diagonal = average;
        }
    }
    Ok(())
}

fn initialize(
    inverse_mass: &[f64],
    free_velocity: &[f64],
    constraints: &[Constraint],
    warm_start: bool,
) -> Result<InitialState, SolveError> {
    let mut state = prepare_rows(
        inverse_mass,
        free_velocity,
        constraints,
        warm_start,
        constraints.len(),
    )?;
    for (c, (_, lambda)) in constraints.iter().zip(&mut state.rows) {
        *lambda = c.project(*lambda);
        c.increment(&mut state.velocity, inverse_mass, *lambda)?;
    }
    Ok(state)
}

// ChSolverPJacobi starts from the free velocity even with seeded multipliers.
fn prepare_rows(
    inverse_mass: &[f64],
    free_velocity: &[f64],
    constraints: &[Constraint],
    warm_start: bool,
    scalar_rows: usize,
) -> Result<InitialState, SolveError> {
    if inverse_mass.len() != free_velocity.len()
        || inverse_mass.iter().any(|&m| !m.is_finite() || m < 0.0)
        || free_velocity.iter().any(|v| !v.is_finite())
    {
        return Err(SolveError::InvalidState);
    }

    assemble_rows::<false>(
        inverse_mass,
        free_velocity.to_vec(),
        constraints,
        warm_start,
        scalar_rows,
    )
}

fn assemble_rows<const LUMPED: bool>(
    inverse_mass: &[f64],
    velocity: Vec<f64>,
    constraints: &[Constraint],
    warm_start: bool,
    scalar_rows: usize,
) -> Result<InitialState, SolveError> {
    let mut rows = Vec::with_capacity(constraints.len());
    let mut seen = vec![usize::MAX; inverse_mass.len()];
    for (k, c) in constraints.iter().enumerate() {
        c.validate(k, &mut seen, warm_start)?;
        // Schur diagonal J M^-1 J^T + compliance.
        let mut diagonal = c.compliance;
        if let Some(response) = &c.response {
            diagonal = finite(diagonal + response.diagonal)?;
        } else {
            for &(i, j) in &c.jacobian {
                // ChSolverLumpedPSOR squares each sparse entry before scaling.
                let term = if LUMPED {
                    j * j * inverse_mass[i]
                } else {
                    j * inverse_mass[i] * j
                };
                diagonal = finite(diagonal + term)?;
            }
        }
        // Grouped Jacobi contacts check the averaged diagonal instead. A response
        // column of an indefinite system matrix can give a negative one.
        if k < scalar_rows && diagonal <= 0.0 {
            return Err(SolveError::SingularConstraint(k));
        }
        let lambda = if warm_start { c.lambda } else { 0.0 };
        rows.push((diagonal, lambda));
    }

    Ok(InitialState { velocity, rows })
}

impl Psor {
    /// Solve without changing the input velocities. Zero inverse mass fixes a
    /// degree of freedom. On error all input multipliers are preserved.
    pub fn solve(
        &self,
        inverse_mass: &[f64],
        free_velocity: &[f64],
        constraints: &mut [Constraint],
    ) -> Result<Solution, SolveError> {
        if self.max_iterations == 0
            || !self.tolerance.is_finite()
            || self.tolerance < 0.0
            || !(0.0 < self.omega && self.omega < 2.0)
            || !(0.0 < self.sharpness && self.sharpness <= 1.0)
        {
            return Err(SolveError::InvalidSettings);
        }
        let InitialState {
            mut velocity,
            mut rows,
        } = initialize(inverse_mass, free_velocity, constraints, self.warm_start)?;
        let mut iterations = 0;
        let mut max_violation = 0.0_f64;
        while !rows.is_empty() && iterations < self.max_iterations {
            for (c, (diagonal, lambda)) in constraints.iter().zip(&mut rows) {
                let residual = c.residual(&velocity, *lambda)?;
                let projected = c.project(finite(*lambda - self.omega * residual / *diagonal)?);
                let next = finite(self.sharpness * projected + (1.0 - self.sharpness) * *lambda)?;
                c.increment(&mut velocity, inverse_mass, next - *lambda)?;
                *lambda = next;
            }
            iterations += 1;
            // Measure the returned state after the full sweep. A later row
            // may have changed an earlier row's residual. A separating contact
            // must also release any remaining positive impulse.
            max_violation = 0.0;
            for (c, &(diagonal, lambda)) in constraints.iter().zip(&rows) {
                let residual = c.residual(&velocity, lambda)?;
                max_violation = max_violation.max(c.violation(residual, diagonal, lambda));
            }
            if max_violation < self.tolerance {
                break;
            }
        }
        for (c, (_, lambda)) in constraints.iter_mut().zip(rows) {
            c.lambda = lambda;
        }
        Ok(Solution {
            velocity,
            iterations,
            max_violation,
            converged: max_violation <= self.tolerance,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coupled_rows_equalize_three_velocities_and_conserve_momentum() {
        let mut rows = [
            Constraint::bilateral(vec![(0, 1.0), (1, -1.0)], 0.0),
            Constraint::bilateral(vec![(1, 1.0), (2, -1.0)], 0.0),
        ];
        let solver = Psor {
            tolerance: 1e-10,
            ..Psor::default()
        };
        let result = solver
            .solve(&[1.0, 0.5, 1.0], &[4.0, 0.0, 0.0], &mut rows)
            .unwrap();
        assert!(result.converged && result.iterations > 1 && result.iterations < 50);
        for v in result.velocity {
            assert!((v - 1.0).abs() < 1e-10);
        }
        assert!((rows[0].lambda + 3.0).abs() < 1e-10);
        assert!((rows[1].lambda + 1.0).abs() < 1e-10);
    }

    #[test]
    fn contact_stops_closing_and_releases_warm_impulse_on_separation() {
        let mut rows = [Constraint::unilateral(vec![(0, 1.0), (1, -1.0)], 0.0)];
        let solver = Psor {
            warm_start: true,
            tolerance: 1e-10,
            ..Psor::default()
        };
        let masses = [0.5, 0.0];
        let impact = solver.solve(&masses, &[-2.0, 1.0], &mut rows).unwrap();
        assert_eq!(impact.velocity, [1.0, 1.0]);
        assert_eq!(rows[0].lambda, 6.0);
        let release = solver.solve(&masses, &[3.0, 1.0], &mut rows).unwrap();
        assert_eq!(release.velocity, [3.0, 1.0]);
        assert_eq!(rows[0].lambda, 0.0);
    }

    #[test]
    fn compliant_row_with_smoothing_reports_residual_at_iteration_limit() {
        let mut rows = [Constraint::bilateral(vec![(0, 1.0)], -4.0)];
        rows[0].compliance = 1.0;
        let solver = Psor {
            max_iterations: 1,
            sharpness: 0.5,
            ..Psor::default()
        };
        let result = solver.solve(&[1.0], &[0.0], &mut rows).unwrap();
        assert_eq!(rows[0].lambda, 1.0);
        assert_eq!(result.max_violation, 2.0);
        assert!(!result.converged);
    }

    #[test]
    fn rejects_invalid_rows_without_changing_impulses() {
        let mut rows = [Constraint::bilateral(vec![(0, 1.0)], 0.0)];
        rows[0].lambda = 5.0;
        let solver = Psor::default();
        assert_eq!(
            solver.solve(&[0.0], &[0.0], &mut rows).unwrap_err(),
            SolveError::SingularConstraint(0)
        );
        rows[0].jacobian.push((0, 1.0));
        assert_eq!(
            solver.solve(&[1.0], &[0.0], &mut rows).unwrap_err(),
            SolveError::InvalidConstraint(0)
        );
        assert_eq!(rows[0].lambda, 5.0);
    }

    #[test]
    fn bounded_rows_limit_the_impulse_and_reject_inverted_bounds() {
        let solver = Psor {
            tolerance: 1e-10,
            ..Psor::default()
        };
        let mut rows = [Constraint::bounded(vec![(0, 1.0)], 0.0, -1.0, 2.0)];
        let result = solver.solve(&[1.0], &[-5.0], &mut rows).unwrap();
        assert!(result.converged);
        assert_eq!(result.velocity, [-3.0]);
        assert_eq!(rows[0].lambda, 2.0);
        rows[0].upper = -2.0;
        assert_eq!(
            solver.solve(&[1.0], &[0.0], &mut rows).unwrap_err(),
            SolveError::InvalidConstraint(0)
        );
    }
}
