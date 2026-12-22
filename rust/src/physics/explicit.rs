//! Explicit ChTimestepper stages on a rigid system. Orientations are advanced
//! by local angular increments, so the state and its tangent differ in size.
use super::{applied::Applied, Error, System};
use crate::{
    constrained_hht::ExplicitReport,
    timestepper::{ExplicitMethod, ExplicitStepper, StateLayout},
};

fn advance(layout: &StateLayout, y: &[f64], derivative: &[f64], h: f64) -> Result<Vec<f64>, Error> {
    let increment = derivative.iter().map(|v| v * h).collect::<Vec<_>>();
    layout
        .increment(y, &increment)
        .map_err(|_| Error::InvalidBody)
}

impl System {
    /// Advance an unconstrained rigid system with one of the six explicit
    /// methods. Each stage re-evaluates loads. Failed stages restore all
    /// bodies, queued loads and the clock. The general step path is unchanged.
    pub fn step_explicit(
        &mut self,
        dt: f64,
        stepper: ExplicitStepper,
    ) -> Result<ExplicitReport, Error> {
        let end = self.time + dt;
        if !end.is_finite() || end <= self.time || stepper.penalty.is_some_and(|p| !p.valid()) {
            return Err(Error::InvalidStep);
        }
        self.check_free_solve()?;
        let start = self.time;
        let previous = self.bodies.clone();
        let applied = Applied::start(&previous, self.gravity, self.nsc.is_none());
        let solve_calls = match self.explicit_stages(dt, stepper.method) {
            Ok(count) => count,
            Err(error) => {
                self.time = start;
                self.bodies = previous;
                return Err(error);
            }
        };
        self.applied = Some(applied);
        for body in &mut self.bodies {
            body.clear_loads();
        }
        for (mount, &plastic) in self.bushings.iter_mut().zip(&self.trial_plastic) {
            mount.plastic = plastic;
        }
        for link in &mut self.torsion {
            link.track(&self.bodies);
        }
        Ok(ExplicitReport {
            solve_calls,
            lumping_error: stepper.lumping_error(),
        })
    }

    fn explicit_stages(&mut self, dt: f64, method: ExplicitMethod) -> Result<u64, Error> {
        let state = self.state_gather()?;
        let layout = self.state_layout()?;
        let t = state.time;
        let (x, v) = (&state.x, &state.v);
        let mut calls = 1;
        match method {
            ExplicitMethod::EulerII | ExplicitMethod::SemiImplicitEuler => {
                let a = self.state_solve_a(x, v, t, dt, false)?;
                let next: Vec<_> = v.iter().zip(&a).map(|(v, a)| v + a * dt).collect();
                let rate = if method == ExplicitMethod::EulerII {
                    v
                } else {
                    &next
                };
                let pos = advance(&layout, x, rate, dt)?;
                self.state_scatter(&pos, &next, t + dt)?;
                self.state_scatter_acceleration(&a)?;
            }
            ExplicitMethod::Leapfrog => {
                let old = self.state_gather_acceleration()?;
                // ChState applies two increments in succession. Combining
                // these two rotations would change their noncommuting product.
                let pred = advance(&layout, x, v, dt)?;
                let pos = advance(&layout, &pred, &old, 0.5 * dt * dt)?;
                let a = self.state_solve_a(&pos, v, t, dt, true)?;
                let next: Vec<_> = (0..v.len())
                    .map(|i| v[i] + (old[i] + a[i]) * (0.5 * dt))
                    .collect();
                self.state_scatter(&pos, &next, t + dt)?;
                self.state_scatter_acceleration(&a)?;
            }
            ExplicitMethod::EulerI | ExplicitMethod::RungeKutta | ExplicitMethod::Heun => {
                let y = state.packed();
                let k1 = self.state_solve(&y, t, dt, false)?;
                let (next, last) = if method == ExplicitMethod::EulerI {
                    (advance(&layout, &y, &k1, dt)?, k1)
                } else if method == ExplicitMethod::Heun {
                    let pred = advance(&layout, &y, &k1, dt)?;
                    let k2 = self.state_solve(&pred, t + dt, dt, true)?;
                    calls = 2;
                    let sum: Vec<_> = k1.iter().zip(&k2).map(|(a, b)| a + b).collect();
                    (advance(&layout, &y, &sum, 0.5 * dt)?, k2)
                } else {
                    let half = 0.5 * dt;
                    let p2 = advance(&layout, &y, &k1, half)?;
                    let k2 = self.state_solve(&p2, t + half, dt, true)?;
                    let p3 = advance(&layout, &y, &k2, half)?;
                    let k3 = self.state_solve(&p3, t + half, dt, true)?;
                    let p4 = advance(&layout, &y, &k3, dt)?;
                    let k4 = self.state_solve(&p4, t + dt, dt, true)?;
                    calls = 4;
                    let mean: Vec<_> = (0..k1.len())
                        .map(|i| (k1[i] + k2[i] * 2. + k3[i] * 2. + k4[i]) * (1. / 6.))
                        .collect();
                    (advance(&layout, &y, &mean, dt)?, k4)
                };
                self.state_scatter_packed(&next, t + dt)?;
                // The last evaluated derivative supplies the final acceleration.
                self.state_scatter_derivative(&last)?;
            }
        }
        self.trial_plastic.clear();
        if !self.bushings.is_empty() {
            self.next.clone_from(&self.bodies);
            for mount in &self.bushings {
                self.trial_plastic
                    .push(mount.apply(&mut self.next).ok_or(Error::InvalidBody)?);
            }
        }
        Ok(calls)
    }
}
