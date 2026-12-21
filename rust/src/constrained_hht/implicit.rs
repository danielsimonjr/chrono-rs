//! ChTimestepperImplicit fixed-step velocity formulations. These methods
//! share the diagonal mass Schur solve with HHT and Newmark.
use super::{correction, schur_factor, Constraint, HhtCounts, LinearError, Model, State, MAX_DOF};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ImplicitMethod {
    #[default]
    Euler,
    EulerLinearized,
    EulerProjected,
    /// Chrono's modified trapezoidal rule with first-order reactions.
    Trapezoidal,
    /// One trapezoidal correction at the Euler predictor.
    TrapezoidalLinearized,
}

impl ImplicitMethod {
    pub(crate) const ALL: [Self; 5] = [
        Self::Euler,
        Self::EulerLinearized,
        Self::EulerProjected,
        Self::Trapezoidal,
        Self::TrapezoidalLinearized,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::Euler => "EULER_IMPLICIT",
            Self::EulerLinearized => "EULER_IMPLICIT_LINEARIZED",
            Self::EulerProjected => "EULER_IMPLICIT_PROJECTED",
            Self::Trapezoidal => "TRAPEZOIDAL",
            Self::TrapezoidalLinearized => "TRAPEZOIDAL_LINEARIZED",
        }
    }

    pub(crate) const fn class(self) -> &'static str {
        match self {
            Self::Euler => "ChTimestepperEulerImplicit",
            Self::EulerLinearized => "ChTimestepperEulerImplicitLinearized",
            Self::EulerProjected => "ChTimestepperEulerImplicitProjected",
            Self::Trapezoidal => "ChTimestepperTrapezoidal",
            Self::TrapezoidalLinearized => "ChTimestepperTrapezoidalLinearized",
        }
    }
}

/// The nonlinear variants use the absolute state tolerance for both
/// residuals. The other tolerances are carried for ChArchiveJSON.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImplicitSettings {
    pub max_iterations: usize,
    pub relative_tolerance: f64,
    pub state_tolerance: f64,
    pub multiplier_tolerance: f64,
    pub accept_terminated: bool,
    /// Linearized Euler only. Set None for an unclamped standalone step.
    /// The ChSystem default bilateral recovery speed is 0.6.
    pub max_recovery_speed: Option<f64>,
}

impl Default for ImplicitSettings {
    fn default() -> Self {
        Self {
            max_iterations: 6,
            relative_tolerance: 1e-4,
            state_tolerance: 1e-10,
            multiplier_tolerance: 1e-10,
            accept_terminated: true,
            max_recovery_speed: Some(0.6),
        }
    }
}

impl ImplicitSettings {
    pub(crate) fn valid(self) -> bool {
        (1..=i32::MAX as usize).contains(&self.max_iterations)
            && self.relative_tolerance.is_finite()
            && self.relative_tolerance >= 0.
            && self
                .max_recovery_speed
                .is_none_or(|v| v.is_finite() && v >= 0.)
            && [self.state_tolerance, self.multiplier_tolerance]
                .iter()
                .all(|&x| x.is_finite() && x > 0.)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImplicitReport<const M: usize> {
    pub counts: HhtCounts,
    pub terminated: bool,
    /// ChTimestepper::GetLagrangeMultipliers. For projected Euler these are
    /// the position correction multipliers. State::multipliers always holds
    /// the physical reaction forces from the velocity solve.
    pub multipliers: [f64; M],
}

fn valid<const N: usize, const M: usize>(rows: &[Constraint<N>; M]) -> bool {
    rows.iter()
        .all(|r| r.value.is_finite() && r.jacobian.iter().all(|v| v.is_finite()))
}

impl<const N: usize, const M: usize> State<N, M> {
    /// Advance a diagonal-mass system with independent bilateral position
    /// constraints. No force tangent is assembled. On failure, preserve all
    /// incoming coordinates and reactions.
    pub fn step_implicit(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        method: ImplicitMethod,
        settings: ImplicitSettings,
    ) -> Result<ImplicitReport<M>, LinearError> {
        let mass = model.inertia();
        let time = self.time + dt;
        if M == 0
            || M > N
            || N > MAX_DOF
            || !self.finite()
            || !settings.valid()
            || !time.is_finite()
            || time <= self.time
            || mass.iter().any(|&x| !x.is_finite() || x <= 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        let inv = mass.map(|m| 1. / m);
        let mut gram = vec![0.; M * M];
        let mut rows = model.constraints(self.time, &self.position);
        if !valid(&rows) {
            return Err(LinearError::NumericalBreakdown);
        }
        let mut next = Self {
            time,
            multipliers: [0.; M],
            ..*self
        };
        let mut scatter = next;
        let mut terminated = false;
        let mut projection = None;
        let mut acceleration_update = None;
        let mut counts = HhtCounts::default();
        match method {
            ImplicitMethod::Euler
            | ImplicitMethod::Trapezoidal
            | ImplicitMethod::TrapezoidalLinearized => {
                let trapezoidal = method != ImplicitMethod::Euler;
                let single = method == ImplicitMethod::TrapezoidalLinearized;
                let weight = if trapezoidal { 0.5 * dt } else { dt };
                // The modified DAE rule averages force samples but omits
                // old reactions. Work with twice the physical multiplier
                // during Newton corrections and halve it before scatter.
                let old_force = if trapezoidal {
                    model.forces(self.time, &self.position, &self.velocity)
                } else {
                    [0.; N]
                };
                next.position = std::array::from_fn(|i| self.position[i] + dt * self.velocity[i]);
                let mut converged = false;
                for _ in 0..settings.max_iterations {
                    if !next.finite() {
                        return Err(LinearError::NumericalBreakdown);
                    }
                    scatter = next;
                    let current = model.constraints(time, &next.position);
                    if !valid(&current) {
                        return Err(LinearError::NumericalBreakdown);
                    }
                    let force = next.net_force(
                        model,
                        if model.lagged_reactions() {
                            &rows
                        } else {
                            &current
                        },
                    );
                    let residual = std::array::from_fn(|i| {
                        weight * (old_force[i] + force[i])
                            + mass[i] * (self.velocity[i] - next.velocity[i])
                    });
                    if residual.iter().any(|x| !x.is_finite()) {
                        return Err(LinearError::NumericalBreakdown);
                    }
                    rows = current;
                    if !single
                        && residual.iter().all(|x| x.abs() < settings.state_tolerance)
                        && rows
                            .iter()
                            .all(|row| row.value.abs() < settings.state_tolerance)
                    {
                        converged = true;
                        break;
                    }
                    let factor = schur_factor(&inv, &rows, &mut gram)?;
                    let (dv, impulse) =
                        correction(&inv, &rows, &factor, residual, rows.map(|r| r.value / dt))?;
                    counts.iterations += 1;
                    for (l, dl) in next.multipliers.iter_mut().zip(impulse) {
                        *l += dl / weight;
                    }
                    for (v, dv) in next.velocity.iter_mut().zip(dv) {
                        *v += dv;
                    }
                    next.position = std::array::from_fn(|i| {
                        let velocity = if trapezoidal {
                            next.velocity[i] + self.velocity[i]
                        } else {
                            next.velocity[i]
                        };
                        self.position[i] + weight * velocity
                    });
                    if single {
                        // Linearized trapezoidal scatters acceleration after
                        // updating position and uses the correction directly.
                        scatter = next;
                        acceleration_update = Some(dv);
                        converged = true;
                        break;
                    }
                }
                if trapezoidal {
                    next.multipliers = next.multipliers.map(|x| 0.5 * x);
                }
                if !converged && !settings.accept_terminated {
                    return Err(LinearError::NoConvergence);
                }
                terminated = !converged;
                counts.setup_calls = counts.iterations;
                counts.solve_calls = counts.iterations;
            }
            ImplicitMethod::EulerLinearized | ImplicitMethod::EulerProjected => {
                let forces = model.forces(self.time, &self.position, &self.velocity);
                let momentum = std::array::from_fn(|i| mass[i] * self.velocity[i] + dt * forces[i]);
                let ct = model.constraint_time_derivatives(self.time, &self.position);
                let violation = std::array::from_fn(|i| {
                    let mut speed = rows[i].value / dt;
                    if method == ImplicitMethod::EulerLinearized {
                        if let Some(limit) = settings.max_recovery_speed {
                            speed = speed.clamp(-limit, limit);
                        }
                    }
                    speed + ct[i]
                });
                let factor = schur_factor(&inv, &rows, &mut gram)?;
                let (velocity, impulse) = correction(&inv, &rows, &factor, momentum, violation)?;
                next.velocity = velocity;
                next.position = std::array::from_fn(|i| self.position[i] + dt * velocity[i]);
                next.multipliers = impulse.map(|x| x / dt);
                counts = HhtCounts {
                    iterations: 1,
                    setup_calls: 1,
                    solve_calls: 1,
                };
                scatter = next;
                if method == ImplicitMethod::EulerProjected {
                    if !next.finite() {
                        return Err(LinearError::NumericalBreakdown);
                    }
                    let rows = model.constraints(time, &next.position);
                    if !valid(&rows) {
                        return Err(LinearError::NumericalBreakdown);
                    }
                    let factor = schur_factor(&inv, &rows, &mut gram)?;
                    let (dx, l) = correction(&inv, &rows, &factor, [0.; N], rows.map(|r| r.value))?;
                    for (x, dx) in next.position.iter_mut().zip(dx) {
                        *x += dx;
                    }
                    projection = Some(l);
                    counts.setup_calls += 1;
                    counts.solve_calls += 1;
                }
            }
        }
        let delta = acceleration_update
            .unwrap_or_else(|| std::array::from_fn(|i| next.velocity[i] - self.velocity[i]));
        let acceleration = delta.map(|v| v / dt);
        next.acceleration = model.gather_acceleration(&scatter, &next, acceleration);
        if !next.finite() || !valid(&model.constraints(time, &next.position)) {
            return Err(LinearError::NumericalBreakdown);
        }
        *self = next;
        Ok(ImplicitReport {
            counts,
            terminated,
            multipliers: projection.unwrap_or(next.multipliers),
        })
    }
}
