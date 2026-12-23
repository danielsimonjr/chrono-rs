//! ChNonlinearSolver: the finite-difference Jacobian and the Newton-Raphson iteration for `n` equations `f(x) = 0`
//! (Alessandro Tasora, Project Chrono, BSD-3-Clause).
use crate::linear::LinearError;

/// Step of the finite differences when none is given, in the units of the unknowns.
pub const DIFFERENCE_STEP: f64 = 1e-7;
/// Largest number of unknowns of [NewtonIteration].
pub const MAX_NEWTON: usize = 1024;

/// JacobianCompute: the Jacobian by rows from forward differences of `f` with the step `step` ([DIFFERENCE_STEP] if it is not
/// positive). `residual` is `f(x)`. The number of equations can differ from the number of unknowns.
pub fn numerical_jacobian(
    mut f: impl FnMut(&[f64]) -> Vec<f64>,
    x: &[f64],
    residual: &[f64],
    step: f64,
) -> Result<Vec<f64>, LinearError> {
    let step = if step > 0. { step } else { DIFFERENCE_STEP };
    if !step.is_finite() || x.iter().chain(residual).any(|v| !v.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let n = x.len();
    let mut jacobian = vec![0.; residual.len() * n];
    let mut point = x.to_vec();
    for i in 0..n {
        point[i] = x[i] + step;
        let moved = f(&point);
        difference_column(&mut jacobian, n, i, &moved, residual, step)?;
        point[i] = x[i];
    }
    Ok(jacobian)
}

fn difference_column(
    jacobian: &mut [f64],
    n: usize,
    i: usize,
    moved: &[f64],
    residual: &[f64],
    step: f64,
) -> Result<(), LinearError> {
    if moved.len() != residual.len() {
        return Err(LinearError::InvalidInput);
    }
    for (j, (a, b)) in moved.iter().zip(residual).enumerate() {
        jacobian[j * n + i] = (a - b) / step;
    }
    if moved.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(LinearError::NumericalBreakdown)
    }
}

/// Settings of [newton_raphson]. C++ takes the limits as arguments without defaults; these are 10 iterations and 1e-9.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NewtonSettings {
    pub max_iterations: usize,
    /// Limit of the largest residual, in the units of the equations.
    pub tolerance: f64,
    /// Return the residual as compiled: the one before the last correction when the iterations run out, and 0 without
    /// iterations. The default evaluates the equations at the returned unknowns.
    pub compiled_quirks: bool,
}

impl Default for NewtonSettings {
    fn default() -> Self {
        Self {
            max_iterations: 10,
            tolerance: 1e-9,
            compiled_quirks: false,
        }
    }
}

/// End of an iteration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NewtonReport {
    /// Largest absolute residual.
    pub residual: f64,
    /// Corrections made.
    pub iterations: usize,
    pub converged: bool,
}

/// What [NewtonIteration::advance] needs next.
#[derive(Clone, Debug, PartialEq)]
pub enum NewtonRequest {
    /// The residuals at this point.
    Residual(Vec<f64>),
    /// The Jacobian by rows at this point.
    Jacobian(Vec<f64>),
    Done(NewtonReport),
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Stage {
    Start,
    Residual,
    // The column that is perturbed.
    Difference(usize),
    Jacobian,
    Done(NewtonReport),
}

/// NewtonRaphson as a sequence of requests, for functions that the caller evaluates.
#[derive(Clone, Debug)]
pub struct NewtonIteration {
    settings: NewtonSettings,
    analytic: bool,
    x: Vec<f64>,
    residual: Vec<f64>,
    jacobian: Vec<f64>,
    norm: f64,
    iterations: usize,
    stage: Stage,
}

impl NewtonIteration {
    /// Start from `x`. With `analytic` the caller supplies the Jacobian; otherwise it comes from differences.
    pub fn new(x: &[f64], analytic: bool, settings: NewtonSettings) -> Result<Self, LinearError> {
        let n = x.len();
        if n == 0
            || n > MAX_NEWTON
            || x.iter().any(|v| !v.is_finite())
            || !settings.tolerance.is_finite()
            || settings.tolerance < 0.
        {
            return Err(LinearError::InvalidInput);
        }
        Ok(Self {
            settings,
            analytic,
            x: x.to_vec(),
            residual: vec![],
            jacobian: vec![0.; n * n],
            norm: 0.,
            iterations: 0,
            stage: Stage::Start,
        })
    }

    /// The current unknowns.
    pub fn unknowns(&self) -> &[f64] {
        &self.x
    }

    fn finish(&mut self, converged: bool) -> NewtonRequest {
        let report = NewtonReport {
            residual: self.norm,
            iterations: self.iterations,
            converged,
        };
        self.stage = Stage::Done(report);
        NewtonRequest::Done(report)
    }

    fn difference(&mut self, column: usize) -> NewtonRequest {
        let mut x = self.x.clone();
        x[column] += DIFFERENCE_STEP;
        self.stage = Stage::Difference(column);
        NewtonRequest::Residual(x)
    }

    fn correct(&mut self) -> Result<NewtonRequest, LinearError> {
        let n = self.x.len();
        // jac * delta = res by colPivHouseholderQr, as in C++: a singular Jacobian gives the basic solution, zero at the
        // dependent columns.
        let delta =
            crate::dense::col_piv_householder_solve(&self.jacobian, n, n, &self.residual, n * n)?;
        let next: Vec<f64> = self.x.iter().zip(&delta).map(|(x, d)| x - d).collect();
        if next.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        self.x = next;
        self.iterations += 1;
        Ok(self.evaluate())
    }

    fn evaluate(&mut self) -> NewtonRequest {
        if self.settings.compiled_quirks && self.iterations >= self.settings.max_iterations {
            return self.finish(false);
        }
        self.stage = Stage::Residual;
        NewtonRequest::Residual(self.x.clone())
    }

    /// Supply the values of the last request (none for the first call) and get the next one. After an error the unknowns are
    /// those of the last correction.
    pub fn advance(&mut self, values: &[f64]) -> Result<NewtonRequest, LinearError> {
        let n = self.x.len();
        let expected = match self.stage {
            Stage::Done(report) => return Ok(NewtonRequest::Done(report)),
            Stage::Start => 0,
            Stage::Jacobian => n * n,
            _ => n,
        };
        if values.len() != expected {
            return Err(LinearError::InvalidInput);
        }
        if values.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        match self.stage {
            Stage::Start => Ok(self.evaluate()),
            Stage::Residual => {
                self.residual = values.to_vec();
                self.norm = values.iter().fold(0., |m, v| m.max(v.abs()));
                if self.norm <= self.settings.tolerance {
                    return Ok(self.finish(true));
                }
                if self.iterations >= self.settings.max_iterations {
                    return Ok(self.finish(false));
                }
                if self.analytic {
                    self.stage = Stage::Jacobian;
                    Ok(NewtonRequest::Jacobian(self.x.clone()))
                } else {
                    Ok(self.difference(0))
                }
            }
            Stage::Difference(i) => {
                difference_column(
                    &mut self.jacobian,
                    n,
                    i,
                    values,
                    &self.residual,
                    DIFFERENCE_STEP,
                )?;
                if i + 1 < n {
                    Ok(self.difference(i + 1))
                } else {
                    self.correct()
                }
            }
            Stage::Jacobian => {
                self.jacobian.copy_from_slice(values);
                self.correct()
            }
            Stage::Done(report) => Ok(NewtonRequest::Done(report)),
        }
    }
}

/// NewtonRaphson: solve `f(x) = 0` from the start `x`, which gets the last iterate. `jacobian` gives the matrix by rows; without
/// it the matrix comes from forward differences. `x` stays unchanged after an error: a wrong size, a value that is not finite,
/// more than [MAX_NEWTON] unknowns.
#[allow(clippy::type_complexity)]
pub fn newton_raphson(
    mut f: impl FnMut(&[f64]) -> Vec<f64>,
    mut jacobian: Option<&mut dyn FnMut(&[f64]) -> Vec<f64>>,
    x: &mut [f64],
    settings: NewtonSettings,
) -> Result<NewtonReport, LinearError> {
    let mut iteration = NewtonIteration::new(x, jacobian.is_some(), settings)?;
    let mut values = vec![];
    loop {
        values = match iteration.advance(&values)? {
            NewtonRequest::Residual(x) => f(&x),
            NewtonRequest::Jacobian(x) => jacobian.as_mut().map_or(vec![], |j| j(&x)),
            NewtonRequest::Done(report) => {
                x.copy_from_slice(iteration.unknowns());
                return Ok(report);
            }
        };
    }
}
