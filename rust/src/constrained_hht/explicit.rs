//! ChIntegrableIIorder::StateSolveA with direct bilateral acceleration
//! constraints, or ChSolverLumped and a compliant constraint force.
use super::{correction, dot, schur_factor, Constraint, LinearError, Model, State, MAX_DOF};
use crate::solver::Constraint as SolverRow;
use crate::timestepper::{ExplicitStepper, Projection, State as Phase};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExplicitReport {
    /// One acceleration solve per stage.
    pub solve_calls: u64,
    pub lumping_error: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProjectedReport {
    /// Acceleration solves plus the final velocity projection.
    pub solve_calls: u64,
    pub lumping_error: f64,
    pub iterations: usize,
    pub max_violation: f64,
}

fn finite<const N: usize>(v: &[f64; N]) -> bool {
    v.iter().all(|x| x.is_finite())
}

impl<const N: usize, const M: usize> State<N, M> {
    /// ChIntegrableIIorder::LoadConstraint_Bias for position constraints.
    /// Differentiate Cq*v + Ct along fixed v. A nonpositive interval
    /// selects 1e-6. Use the representable increment at the current time.
    pub fn constraint_bias(
        &self,
        model: &impl Model<N, M>,
        interval: f64,
        look_ahead: bool,
    ) -> Result<[f64; M], LinearError> {
        if !interval.is_finite() || !self.finite() {
            return Err(LinearError::InvalidInput);
        }
        let step = if interval > 0. { interval } else { 1e-6 };
        let delta = (self.time + step.max(1e-12 * self.time.abs())) - self.time;
        if !delta.is_finite() || delta <= 0. {
            return Err(LinearError::NumericalBreakdown);
        }
        let residual = |k: f64| -> Result<[f64; M], LinearError> {
            let t = self.time + k * delta;
            let x = std::array::from_fn(|i| self.position[i] + k * delta * self.velocity[i]);
            if !t.is_finite() || !finite(&x) {
                return Err(LinearError::NumericalBreakdown);
            }
            let rows = model.constraints(t, &x);
            let ct = model.constraint_time_derivatives(t, &x);
            Ok(std::array::from_fn(|i| {
                dot(&rows[i].jacobian, &self.velocity) + ct[i]
            }))
        };
        let scale = 1. / (2. * delta);
        let result = if look_ahead {
            let two = residual(2.)?;
            let one = residual(1.)?;
            let zero = residual(0.)?;
            std::array::from_fn(|i| scale * (4. * (one[i] - zero[i]) - (two[i] - zero[i])))
        } else {
            let plus = residual(1.)?;
            let minus = residual(-1.)?;
            std::array::from_fn(|i| scale * (plus[i] - minus[i]))
        };
        if !finite(&result) {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(result)
    }

    /// Advance with the selected explicit method. Without penalty data
    /// solve the acceleration-level saddle system. With penalty data use
    /// diagonal mass and -Ck*C. Chrono carries Cr but does not use it in
    /// the default ChIntegrableIIorder force calculation.
    pub fn step_explicit(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        stepper: ExplicitStepper,
    ) -> Result<ExplicitReport, LinearError> {
        self.explicit_trial(model, dt, stepper, false, &mut None)
    }

    pub(super) fn explicit_trial(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        mut stepper: ExplicitStepper,
        defer_projection: bool,
        loaded: &mut Option<[Constraint<N>; M]>,
    ) -> Result<ExplicitReport, LinearError> {
        let mass = model.inertia();
        if M == 0
            || M > N
            || N > MAX_DOF
            || !self.finite()
            || mass.iter().any(|&x| !x.is_finite() || x <= 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        let inv = mass.map(|x| 1. / x);
        let mut gram = if stepper.penalty.is_none() && !defer_projection {
            vec![0.; M * M]
        } else {
            Vec::new()
        };
        let mut solve_calls = 0;
        let mut multipliers = [0.; M];
        let initial = Phase {
            position: self.position,
            velocity: self.velocity,
            acceleration: self.acceleration,
        };
        let next = stepper.step(
            self.time,
            initial,
            dt,
            |time, position, velocity, penalty| {
                let stage = Self {
                    time,
                    position,
                    velocity,
                    ..*self
                };
                let rows = model.constraints(time, &position);
                if !rows
                    .iter()
                    .all(|r| r.value.is_finite() && finite(&r.jacobian))
                {
                    return Err(LinearError::NumericalBreakdown);
                }
                solve_calls += 1;
                let acceleration = if let Some(p) = penalty {
                    multipliers = rows.map(|r| -p.stiffness * r.value);
                    let stage = Self {
                        multipliers,
                        ..stage
                    };
                    // LinkLock refreshes Cq only during StateSolveCorrection,
                    // after loading penalty reactions from the previous setup.
                    let jacobian = if model.lagged_reactions() {
                        loaded.as_ref().unwrap_or(&rows)
                    } else {
                        &rows
                    };
                    let forces = stage.net_force(model, jacobian);
                    std::array::from_fn(|i| forces[i] / mass[i])
                } else if defer_projection {
                    // The wrapper temporarily sets the solver limit to zero.
                    let forces = model.forces(time, &position, &velocity);
                    std::array::from_fn(|i| inv[i] * forces[i])
                } else {
                    let forces = model.forces(time, &position, &velocity);
                    let bias = stage.constraint_bias(model, dt / 100., false)?;
                    let factor = schur_factor(&inv, &rows, &mut gram)?;
                    let (a, l) = correction(&inv, &rows, &factor, forces, bias)?;
                    multipliers = l;
                    a
                };
                *loaded = Some(rows);
                Ok(acceleration)
            },
        )?;
        let result = Self {
            time: self.time + dt,
            position: next.position,
            velocity: next.velocity,
            acceleration: next.acceleration,
            multipliers,
        };
        if !result.finite()
            || model
                .constraints(result.time, &result.position)
                .iter()
                .any(|r| !r.value.is_finite() || !finite(&r.jacobian))
        {
            return Err(LinearError::NumericalBreakdown);
        }
        *self = result;
        Ok(ExplicitReport {
            solve_calls,
            lumping_error: stepper.lumping_error(),
        })
    }

    /// ChTimestepperExplicitProjected with ChSolverLumpedPSOR. Only the
    /// inner explicit stepper's penalty terms affect the prediction.
    pub fn step_projected(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        stepper: ExplicitStepper,
        projection: Projection,
    ) -> Result<ProjectedReport, LinearError> {
        self.projected_trial(model, dt, stepper, projection, &mut None)
    }

    pub(super) fn projected_trial(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        stepper: ExplicitStepper,
        projection: Projection,
        loaded: &mut Option<[Constraint<N>; M]>,
    ) -> Result<ProjectedReport, LinearError> {
        if !projection.valid() || projection.solver.max_iterations > 100_000 {
            return Err(LinearError::InvalidInput);
        }
        let mut next = *self;
        let prediction = next.explicit_trial(model, dt, stepper, true, loaded)?;
        let rows = model.constraints(next.time, &next.position);
        let ct = model.constraint_time_derivatives(next.time, &next.position);
        let mass = model.inertia();
        let momentum: [f64; N] = std::array::from_fn(|i| mass[i] * next.velocity[i]);
        let scale = projection.stabilization / dt;
        let limit = projection.max_recovery_speed;
        let mut constraints = Vec::with_capacity(M);
        for (i, row) in rows.iter().enumerate() {
            let jacobian = row
                .jacobian
                .iter()
                .copied()
                .enumerate()
                .filter(|&(_, value)| value != 0.)
                .collect();
            let bias = (scale * row.value).clamp(-limit, limit) + ct[i];
            let mut c = SolverRow::bilateral(jacobian, bias);
            // The projection warm start uses the inner step's reactions,
            // not those from the previous timestep.
            c.lambda = dt * next.multipliers[i];
            constraints.push(c);
        }
        let solution = projection
            .solver
            .solve_lumped(&mass, &momentum, &mut constraints)
            .map_err(|_| LinearError::NumericalBreakdown)?;
        for (i, v) in solution.velocity.into_iter().enumerate() {
            let dv = v - next.velocity[i];
            next.position[i] += dv * dt;
            next.acceleration[i] += dv / dt;
            next.velocity[i] = v;
        }
        for (l, impulse) in next.multipliers.iter_mut().zip(constraints) {
            *l += impulse.lambda / dt;
        }
        if !next.finite()
            || model
                .constraints(next.time, &next.position)
                .iter()
                .any(|r| !r.value.is_finite() || !finite(&r.jacobian))
        {
            return Err(LinearError::NumericalBreakdown);
        }
        *loaded = Some(rows);
        *self = next;
        Ok(ProjectedReport {
            solve_calls: prediction.solve_calls + 1,
            lumping_error: prediction.lumping_error,
            iterations: solution.iterations,
            max_violation: solution.max_violation,
        })
    }
}
