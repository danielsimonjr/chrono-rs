//! Common ChTimestepperExplicit dispatch for second-order models. Methods
//! with first-order state use the pair (x,v) as the integrated variable.
use super::{Method, SecondOrderMethod, State};
use crate::linear::LinearError;
use crate::solver::ChronoPsor;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ExplicitMethod {
    EulerI,
    #[default]
    EulerII,
    SemiImplicitEuler,
    RungeKutta,
    Heun,
    Leapfrog,
}

impl ExplicitMethod {
    pub(crate) const ALL: [Self; 6] = [
        Self::EulerI,
        Self::EulerII,
        Self::SemiImplicitEuler,
        Self::RungeKutta,
        Self::Heun,
        Self::Leapfrog,
    ];
    pub const fn name(self) -> &'static str {
        match self {
            Self::EulerI => "EULER_EXPLICIT_I",
            Self::EulerII => "EULER_EXPLICIT_II",
            Self::SemiImplicitEuler => "EULER_SEMI_IMPLICIT",
            Self::RungeKutta => "RUNGE_KUTTA",
            Self::Heun => "HEUN",
            Self::Leapfrog => "LEAPFROG",
        }
    }
    pub(crate) const fn class(self) -> &'static str {
        match self {
            Self::EulerI => "ChTimestepperEulerExplicitIorder",
            Self::EulerII => "ChTimestepperEulerExplicitIIorder",
            Self::SemiImplicitEuler => "ChTimestepperEulerSemiImplicit",
            Self::RungeKutta => "ChTimestepperRungeKutta",
            Self::Heun => "ChTimestepperHeun",
            Self::Leapfrog => "ChTimestepperLeapfrog",
        }
    }
}

/// ChConstrParms values passed to the model at each acceleration solve.
/// Only stiffness and damping are archived. The model supplies the error.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConstraintPenalty {
    pub stiffness: f64,
    pub damping: f64,
    pub error: f64,
}

impl Default for ConstraintPenalty {
    fn default() -> Self {
        Self {
            stiffness: 1000.,
            damping: 0.,
            error: 0.,
        }
    }
}

impl ConstraintPenalty {
    pub(crate) fn valid(self) -> bool {
        [self.stiffness, self.damping]
            .iter()
            .all(|&v| v.is_finite() && v >= 0.)
            && self.error.is_finite()
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExplicitStepper {
    pub method: ExplicitMethod,
    pub penalty: Option<ConstraintPenalty>,
}

impl ExplicitStepper {
    /// Set stiffness and damping, resetting the reported error. Pass None
    /// to turn off constraint penalties.
    pub fn set_constraints_as_penalty(
        &mut self,
        values: Option<(f64, f64)>,
    ) -> Result<(), LinearError> {
        let penalty = values.map(|(stiffness, damping)| ConstraintPenalty {
            stiffness,
            damping,
            error: 0.,
        });
        if penalty.is_some_and(|x| !x.valid()) {
            return Err(LinearError::InvalidInput);
        }
        self.penalty = penalty;
        Ok(())
    }

    pub fn lumping_error(&self) -> f64 {
        self.penalty.map_or(0., |p| p.error)
    }
    pub fn reset_lumping_error(&mut self) {
        if let Some(p) = &mut self.penalty {
            p.error = 0.;
        }
    }

    /// Compute one step. The callback receives stage time, coordinates,
    /// velocities and optional penalty data. It may update penalty.error.
    /// Store the last evaluated acceleration as in StateScatterDerivative.
    /// Errors leave the stepper unchanged. Caller-owned callback side effects
    /// are outside this transaction.
    pub fn step<const N: usize>(
        &mut self,
        time: f64,
        state: State<N>,
        dt: f64,
        mut solve: impl FnMut(
            f64,
            [f64; N],
            [f64; N],
            Option<&mut ConstraintPenalty>,
        ) -> Result<[f64; N], LinearError>,
    ) -> Result<State<N>, LinearError> {
        let valid = |s: &State<N>| {
            s.position
                .iter()
                .chain(&s.velocity)
                .chain(&s.acceleration)
                .all(|x| x.is_finite())
        };
        if N == 0
            || !time.is_finite()
            || !(time + dt).is_finite()
            || time + dt <= time
            || !valid(&state)
            || self.penalty.is_some_and(|p| !p.valid())
        {
            return Err(LinearError::InvalidInput);
        }
        let mut penalty = self.penalty;
        let mut acceleration = |t: f64, x: [f64; N], v: [f64; N]| {
            if !x.iter().chain(&v).all(|a| a.is_finite()) {
                return Err(LinearError::NumericalBreakdown);
            }
            let a = solve(t, x, v, penalty.as_mut())?;
            if !a.iter().all(|a| a.is_finite()) || penalty.is_some_and(|p| !p.valid()) {
                return Err(LinearError::NumericalBreakdown);
            }
            Ok(a)
        };
        let next = match self.method {
            ExplicitMethod::EulerII => {
                SecondOrderMethod::Euler.try_step(time, state, dt, acceleration)?
            }
            ExplicitMethod::SemiImplicitEuler => {
                SecondOrderMethod::SemiImplicitEuler.try_step(time, state, dt, acceleration)?
            }
            ExplicitMethod::Leapfrog => {
                SecondOrderMethod::Leapfrog.try_step(time, state, dt, acceleration)?
            }
            method => {
                let first = match method {
                    ExplicitMethod::EulerI => Method::Euler,
                    ExplicitMethod::Heun => Method::Heun,
                    _ => Method::RungeKutta4,
                };
                let mut last = [0.; N];
                let [position, velocity] = first.step_blocks(
                    time,
                    [state.position, state.velocity],
                    dt,
                    |t, [x, v]| {
                        last = acceleration(t, x, v)?;
                        Ok::<_, LinearError>([v, last])
                    },
                )?;
                State {
                    position,
                    velocity,
                    acceleration: last,
                }
            }
        };
        if !valid(&next) {
            return Err(LinearError::NumericalBreakdown);
        }
        self.penalty = penalty;
        Ok(next)
    }
}

/// Velocity projection after an explicit step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    /// Fraction of the predicted separation to recover, in [0, 1].
    pub stabilization: f64,
    /// Absolute recovery limit on each axis (m/s). Zero disables gap recovery.
    pub max_recovery_speed: f64,
    /// Lumped PSOR parameters. Structural mesh projections use cold starts.
    pub solver: ChronoPsor,
}

impl Default for Projection {
    fn default() -> Self {
        Self {
            stabilization: 0.8,
            max_recovery_speed: 0.,
            solver: ChronoPsor::default(),
        }
    }
}

impl Projection {
    pub const fn timestepper_type(&self) -> &'static str {
        "CUSTOM"
    }

    pub(crate) fn valid(&self) -> bool {
        self.max_recovery_speed.is_finite()
            && self.max_recovery_speed >= 0.
            && (0. ..=1.).contains(&self.stabilization)
            && self.solver.valid()
    }
}
