//! Explicit ChTimestepper stages on a rigid system. Orientations are advanced
//! by local angular increments, so the state and its tangent differ in size.
use super::{applied::Applied, Error, System};
use crate::{
    constrained_hht::{ExplicitReport, ProjectedReport},
    solver::Constraint,
    timestepper::{ExplicitMethod, ExplicitStepper, Projection, StateLayout},
};

fn advance(layout: &StateLayout, y: &[f64], derivative: &[f64], h: f64) -> Result<Vec<f64>, Error> {
    let increment = derivative.iter().map(|v| v * h).collect::<Vec<_>>();
    layout
        .increment(y, &increment)
        .map_err(|_| Error::InvalidBody)
}

impl System {
    /// Advance free or rod-connected rigid bodies with one of the six explicit
    /// methods. Each stage re-evaluates loads. Failed stages restore all
    /// bodies, queued loads and the clock. The general step path is unchanged.
    pub fn step_explicit(
        &mut self,
        dt: f64,
        stepper: ExplicitStepper,
    ) -> Result<ExplicitReport, Error> {
        self.step_failure = None;
        let report = self.with_step_hooks(|s| s.advance_explicit(dt, stepper, None))?;
        Ok(ExplicitReport {
            solve_calls: report.solve_calls,
            lumping_error: report.lumping_error,
        })
    }

    /// ChTimestepperExplicitProjected on rods and unilateral distance limits.
    /// The inner explicit stepper contributes any penalty forces and a
    /// velocity projection adds impulses from a lumped PSOR solve.
    pub fn step_projected(
        &mut self,
        dt: f64,
        stepper: ExplicitStepper,
        projection: Projection,
    ) -> Result<ProjectedReport, Error> {
        self.step_failure = None;
        let limit = projection.solver.max_iterations;
        if !projection.valid()
            || limit > 100_000
            || self.joints.len().saturating_mul(limit) > 100_000_000
        {
            return Err(Error::InvalidStep);
        }
        self.with_step_hooks(|s| s.advance_explicit(dt, stepper, Some(projection)))
    }

    pub(super) fn advance_explicit(
        &mut self,
        dt: f64,
        stepper: ExplicitStepper,
        projection: Option<Projection>,
    ) -> Result<ProjectedReport, Error> {
        let end = self.time + dt;
        if self.sleeping_in_use() || !self.custom_contacts().is_empty() {
            return Err(Error::InvalidEnvironment);
        }
        if !end.is_finite() || end <= self.time || stepper.penalty.is_some_and(|p| !p.valid()) {
            return Err(Error::InvalidStep);
        }
        self.check_rigid_solve(projection.is_some())?;
        let external = self.external_trial(
            dt,
            super::external_dynamics::StepMethod::Explicit {
                method: stepper.method,
                penalty: stepper.penalty,
                projected: projection.is_some(),
            },
        )?;
        let start = self.time;
        let previous = self.bodies.clone();
        let applied = Applied::start(&previous, self.gravity, self.nsc.is_none());
        let report = match self.explicit_stages(dt, stepper, projection) {
            Ok(report) => report,
            Err(error) => {
                self.time = start;
                self.bodies = previous;
                return Err(error);
            }
        };
        self.applied = Some(applied);
        self.external_commit(external);
        for body in &mut self.bodies {
            body.clear_loads();
        }
        for (mount, &plastic) in self.bushings.iter_mut().zip(&self.trial_plastic) {
            mount.plastic = plastic;
        }
        for link in &mut self.torsion {
            link.track(&self.bodies);
        }
        Ok(report)
    }

    fn explicit_stages(
        &mut self,
        dt: f64,
        stepper: ExplicitStepper,
        projection: Option<Projection>,
    ) -> Result<ProjectedReport, Error> {
        let state = self.state_gather()?;
        let layout = self.state_layout()?;
        let t = state.time;
        let (x, v) = (&state.x, &state.v);
        let mut calls = 1;
        let method = stepper.method;
        let mut reactions = vec![];
        let mut solve_a = |system: &mut Self, x: &[f64], v: &[f64], time, scatter| {
            let (a, lambda) = system.rigid_acceleration(
                (x, v, time),
                dt,
                scatter,
                stepper.penalty,
                projection.is_some(),
            )?;
            reactions = lambda;
            Ok::<_, Error>(a)
        };
        match method {
            ExplicitMethod::EulerII | ExplicitMethod::SemiImplicitEuler => {
                let a = solve_a(self, x, v, t, false)?;
                let next: Vec<_> = v.iter().zip(&a).map(|(v, a)| v + a * dt).collect();
                let rate = if method == ExplicitMethod::EulerII {
                    v
                } else {
                    &next
                };
                let pos = advance(&layout, x, rate, dt)?;
                self.scatter_motion(&pos, &next, t + dt)?;
                self.state_scatter_acceleration(&a)?;
            }
            ExplicitMethod::Leapfrog => {
                let old = self.state_gather_acceleration()?;
                // ChState applies two increments in succession. Combining
                // these two rotations would change their noncommuting product.
                let pred = advance(&layout, x, v, dt)?;
                let pos = advance(&layout, &pred, &old, 0.5 * dt * dt)?;
                let a = solve_a(self, &pos, v, t, true)?;
                let next: Vec<_> = (0..v.len())
                    .map(|i| v[i] + (old[i] + a[i]) * (0.5 * dt))
                    .collect();
                self.scatter_motion(&pos, &next, t + dt)?;
                self.state_scatter_acceleration(&a)?;
            }
            ExplicitMethod::EulerI | ExplicitMethod::RungeKutta | ExplicitMethod::Heun => {
                let mut solve = |system: &mut Self, y: &[f64], time, scatter| {
                    let (x, v) = layout.split(y).map_err(|_| Error::InvalidBody)?;
                    let a = solve_a(system, x, v, time, scatter)?;
                    Ok::<_, Error>([v, a.as_slice()].concat())
                };
                let y = state.packed();
                let k1 = solve(self, &y, t, false)?;
                let (next, last) = if method == ExplicitMethod::EulerI {
                    (advance(&layout, &y, &k1, dt)?, k1)
                } else if method == ExplicitMethod::Heun {
                    let pred = advance(&layout, &y, &k1, dt)?;
                    let k2 = solve(self, &pred, t + dt, true)?;
                    calls = 2;
                    let sum: Vec<_> = k1.iter().zip(&k2).map(|(a, b)| a + b).collect();
                    (advance(&layout, &y, &sum, 0.5 * dt)?, k2)
                } else {
                    let half = 0.5 * dt;
                    let p2 = advance(&layout, &y, &k1, half)?;
                    let k2 = solve(self, &p2, t + half, true)?;
                    let p3 = advance(&layout, &y, &k2, half)?;
                    let k3 = solve(self, &p3, t + half, true)?;
                    let p4 = advance(&layout, &y, &k3, dt)?;
                    let k4 = solve(self, &p4, t + dt, true)?;
                    calls = 4;
                    let mean: Vec<_> = (0..k1.len())
                        .map(|i| (k1[i] + k2[i] * 2. + k3[i] * 2. + k4[i]) * (1. / 6.))
                        .collect();
                    (advance(&layout, &y, &mean, dt)?, k4)
                };
                let (pos, speed) = layout.split(&next).map_err(|_| Error::InvalidBody)?;
                self.scatter_motion(pos, speed, t + dt)?;
                // The last evaluated derivative supplies the final acceleration.
                self.state_scatter_derivative(&last)?;
            }
        }
        let (iterations, max_violation) = if let Some(projection) = projection {
            calls += 1;
            self.project_velocity(dt, &layout, &mut reactions, projection)?
        } else {
            (0, 0.)
        };
        self.trial_plastic.clear();
        if !self.bushings.is_empty() {
            self.next.clone_from(&self.bodies);
            for mount in &self.bushings {
                self.trial_plastic
                    .push(mount.apply(&mut self.next).ok_or(Error::InvalidBody)?);
            }
        }
        // As for acceleration, use the last stage's multipliers at the
        // newly scattered anchors. Commit only after all stages succeed.
        if !reactions.is_empty() {
            self.state_scatter_reactions(&reactions)?;
        }
        Ok(ProjectedReport {
            solve_calls: calls,
            lumping_error: stepper.lumping_error(),
            iterations,
            max_violation,
        })
    }

    fn project_velocity(
        &mut self,
        dt: f64,
        layout: &StateLayout,
        reactions: &mut [f64],
        projection: Projection,
    ) -> Result<(usize, f64), Error> {
        let predicted = self.state_gather()?;
        let mut acceleration = self.state_gather_acceleration()?;
        let mut momentum = vec![0.; predicted.v.len()];
        self.load_residual_mv(&mut momentum, &predicted.v, 1.)?;
        let mass = self.mass_diagonal(&momentum, 1.)?;
        let scale = projection.stabilization / dt;
        let mut constraints = Vec::with_capacity(reactions.len());
        for (row, force) in self
            .load_constraint_jacobians()?
            .into_iter()
            .zip(reactions.iter())
        {
            // Autonomous links have zero Ct. Limit rows only cap recovery
            // from the infeasible side of the interval.
            let bias = row.scaled_gap(scale, Some(projection.max_recovery_speed));
            let mut constraint = if row.unilateral {
                Constraint::unilateral(row.jacobian, bias)
            } else {
                Constraint::bilateral(row.jacobian, bias)
            };
            // Warm starts use the inner predictor's reactions in impulse
            // units. Previous accepted forces are not reused.
            constraint.lambda = force * dt;
            constraints.push(constraint);
        }
        let solution = projection
            .solver
            .solve_lumped(&mass, &momentum, &mut constraints)
            .map_err(|_| Error::ConstraintFailure)?;
        let delta: Vec<_> = solution
            .velocity
            .iter()
            .zip(&predicted.v)
            .map(|(end, v)| end - v)
            .collect();
        let position = advance(layout, &predicted.x, &delta, dt)?;
        let inv_dt = dt.recip();
        for (a, dv) in acceleration.iter_mut().zip(delta) {
            *a += dv * inv_dt;
        }
        for (force, row) in reactions.iter_mut().zip(constraints) {
            *force += row.lambda * inv_dt;
        }
        self.scatter_motion(&position, &solution.velocity, predicted.time)?;
        self.state_scatter_acceleration(&acceleration)?;
        Ok((solution.iterations, solution.max_violation))
    }
}
