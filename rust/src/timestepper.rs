//! Fixed-step integrators from `src/chrono/timestepper/ChTimestepperExplicit.cpp`.
//!
//! The caller supplies the derivative or acceleration, including any constraint
//! forces, and advances the clock after each step. State increments are additive
//! in Euclidean coordinates. Arrays keep small systems allocation-free.

mod explicit;
mod integrable;
mod network;
mod state;
mod statics;
mod stepper;
pub use explicit::{ConstraintPenalty, ExplicitMethod, ExplicitStepper, Projection};
pub use integrable::{load_constraint_bias, state_solve_a, Correction, Integrable};
pub use network::{Network, NetworkConstraint, NetworkLink, NetworkLoad, MAX_NETWORK};
pub use state::{StateDelta, StateLayout, StateVector};
pub use statics::{StaticEvent, StaticKind, StaticSolver};
use std::array::from_fn;
use std::convert::Infallible;
pub use stepper::{ImplicitControls, StepError, Timestepper, TimestepperKind};

/// `ChTimestepper::Type`, in the order of its declaration (ChTimestepper.h:38-53), so that
/// [Type::id] is the C++ enumerator value.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Type {
    EulerExplicitI,
    EulerExplicitII,
    EulerSemiImplicit,
    RungeKutta,
    Heun,
    Leapfrog,
    EulerImplicit,
    /// The default of a ChSystem (ChSystem.cpp, constructor).
    #[default]
    EulerImplicitLinearized,
    EulerImplicitProjected,
    Trapezoidal,
    TrapezoidalLinearized,
    Newmark,
    Hht,
    Custom,
}

impl Type {
    pub const ALL: [Self; 14] = [
        Self::EulerExplicitI,
        Self::EulerExplicitII,
        Self::EulerSemiImplicit,
        Self::RungeKutta,
        Self::Heun,
        Self::Leapfrog,
        Self::EulerImplicit,
        Self::EulerImplicitLinearized,
        Self::EulerImplicitProjected,
        Self::Trapezoidal,
        Self::TrapezoidalLinearized,
        Self::Newmark,
        Self::Hht,
        Self::Custom,
    ];

    /// The C++ enumerator value.
    pub const fn id(self) -> usize {
        self as usize
    }

    /// The type with the C++ enumerator value `id`.
    pub fn from_id(id: usize) -> Option<Self> {
        Self::ALL.get(id).copied()
    }

    /// The enumerator name, as `ChTimestepper::GetTypeAsString` spells it.
    pub const fn name(self) -> &'static str {
        match self {
            Self::EulerExplicitI => "EULER_EXPLICIT_I",
            Self::EulerExplicitII => "EULER_EXPLICIT_II",
            Self::EulerSemiImplicit => "EULER_SEMI_IMPLICIT",
            Self::RungeKutta => "RUNGE_KUTTA",
            Self::Heun => "HEUN",
            Self::Leapfrog => "LEAPFROG",
            Self::EulerImplicit => "EULER_IMPLICIT",
            Self::EulerImplicitLinearized => "EULER_IMPLICIT_LINEARIZED",
            Self::EulerImplicitProjected => "EULER_IMPLICIT_PROJECTED",
            Self::Trapezoidal => "TRAPEZOIDAL",
            Self::TrapezoidalLinearized => "TRAPEZOIDAL_LINEARIZED",
            Self::Newmark => "NEWMARK",
            Self::Hht => "HHT",
            Self::Custom => "CUSTOM",
        }
    }

    /// The explicit method of the four explicit types that `ChSystem::SetTimestepperType` accepts.
    pub const fn explicit(self) -> Option<ExplicitMethod> {
        match self {
            Self::EulerExplicitII => Some(ExplicitMethod::EulerII),
            Self::RungeKutta => Some(ExplicitMethod::RungeKutta),
            Self::Heun => Some(ExplicitMethod::Heun),
            Self::Leapfrog => Some(ExplicitMethod::Leapfrog),
            _ => None,
        }
    }
}

/// First-order methods for `dy/dt = f(t, y)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    Euler,
    /// Explicit trapezoidal method using an Euler predictor.
    Heun,
    /// Classical four-stage Runge–Kutta method.
    RungeKutta4,
}

impl Method {
    /// Return the state at `time + dt`, evaluating the derivative at each stage.
    ///
    /// Integrate a unit spring with initial displacement 1 and zero velocity.
    ///
    /// ```
    /// use chrono_rs::timestepper::Method;
    /// let mut state = [1., 0.];
    /// for i in 0..100 {
    ///     state = Method::RungeKutta4.step(i as f64 * 0.01, state, 0.01, |_, [x, v]| [v, -x]);
    /// }
    /// assert!((state[0] - 1_f64.cos()).abs() < 1e-9);
    /// ```
    pub fn step<const N: usize>(
        self,
        time: f64,
        y: [f64; N],
        dt: f64,
        mut derivative: impl FnMut(f64, [f64; N]) -> [f64; N],
    ) -> [f64; N] {
        let Ok([next]) = self.step_blocks(time, [y], dt, |t, [y]| {
            Ok::<_, Infallible>([derivative(t, y)])
        });
        next
    }

    // The same first-order integrator can operate on a concatenated
    // position/velocity state without a heap allocation or a 2*N array.
    fn step_blocks<const N: usize, const B: usize, E>(
        self,
        time: f64,
        y: [[f64; N]; B],
        dt: f64,
        mut derivative: impl FnMut(f64, [[f64; N]; B]) -> Result<[[f64; N]; B], E>,
    ) -> Result<[[f64; N]; B], E> {
        let advance = |k: &[[f64; N]; B], h: f64| from_fn(|b| from_fn(|i| y[b][i] + h * k[b][i]));
        let k1 = derivative(time, y)?;
        Ok(match self {
            Self::Euler => advance(&k1, dt),
            Self::Heun => {
                let k2 = derivative(time + dt, advance(&k1, dt))?;
                from_fn(|b| from_fn(|i| y[b][i] + (k1[b][i] + k2[b][i]) * (dt / 2.)))
            }
            Self::RungeKutta4 => {
                let half = dt / 2.;
                let k2 = derivative(time + half, advance(&k1, half))?;
                let k3 = derivative(time + half, advance(&k2, half))?;
                let k4 = derivative(time + dt, advance(&k3, dt))?;
                from_fn(|b| {
                    from_fn(|i| {
                        y[b][i] + (k1[b][i] + 2. * k2[b][i] + 2. * k3[b][i] + k4[b][i]) / 6. * dt
                    })
                })
            }
        })
    }
}

/// Second-order system state. Leapfrog requires the current acceleration,
/// which the caller should initialize before the first step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State<const N: usize> {
    pub position: [f64; N],
    pub velocity: [f64; N],
    pub acceleration: [f64; N],
}

/// Integrators for `dx/dt = v`, `dv/dt = a(t, x, v)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SecondOrderMethod {
    /// Advance position using the old velocity.
    Euler,
    /// Advance position using the updated velocity.
    SemiImplicitEuler,
    /// Reuse the previous acceleration. Second-order accurate for
    /// position-only forces.
    Leapfrog,
}

impl SecondOrderMethod {
    /// Return the updated state including the last evaluated acceleration.
    /// As in Chrono, leapfrog evaluates acceleration at the updated position
    /// with the old velocity and time. Reinitialize acceleration when switching
    /// from an Euler method to leapfrog.
    pub fn step<const N: usize>(
        self,
        time: f64,
        state: State<N>,
        dt: f64,
        acceleration: impl FnOnce(f64, [f64; N], [f64; N]) -> [f64; N],
    ) -> State<N> {
        let Ok(next) = self.try_step(time, state, dt, |t, x, v| {
            Ok::<_, Infallible>(acceleration(t, x, v))
        });
        next
    }

    fn try_step<const N: usize, E>(
        self,
        time: f64,
        state: State<N>,
        dt: f64,
        acceleration: impl FnOnce(f64, [f64; N], [f64; N]) -> Result<[f64; N], E>,
    ) -> Result<State<N>, E> {
        let State {
            position: x,
            velocity: v,
            acceleration: old,
        } = state;
        if self == Self::Leapfrog {
            let position = from_fn(|i| x[i] + v[i] * dt + old[i] * (0.5 * dt * dt));
            let a = acceleration(time, position, v)?;
            return Ok(State {
                position,
                velocity: from_fn(|i| v[i] + (old[i] + a[i]) * (0.5 * dt)),
                acceleration: a,
            });
        }
        let a = acceleration(time, x, v)?;
        let velocity = from_fn(|i| v[i] + a[i] * dt);
        let drift = if self == Self::Euler { v } else { velocity };
        Ok(State {
            position: from_fn(|i| x[i] + drift[i] * dt),
            velocity,
            acceleration: a,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn expected_convergence_for_exponential_growth() {
        for (method, order) in [
            (Method::Euler, 1),
            (Method::Heun, 2),
            (Method::RungeKutta4, 4),
        ] {
            let error = |steps: u32| {
                let dt = 1. / f64::from(steps);
                let mut y = [1.];
                for i in 0..steps {
                    y = method.step(f64::from(i) * dt, y, dt, |_, y| y);
                }
                (y[0] - std::f64::consts::E).abs()
            };
            let ratio = error(20) / error(40);
            assert!(
                (ratio / 2_f64.powi(order) - 1.).abs() < 0.05,
                "{method:?}: {ratio}"
            );
        }
    }

    #[test]
    fn stage_times_for_time_dependent_derivatives() {
        for method in [Method::Heun, Method::RungeKutta4] {
            // y(t) = t²
            assert_eq!(method.step(2., [4.], 1., |t, _| [2. * t]), [9.]);
        }
        // y(t) = t⁴
        assert_eq!(
            Method::RungeKutta4.step(1., [1.], 1., |t, _| [4. * t.powi(3)]),
            [16.]
        );
    }

    #[test]
    fn euler_update_order_and_leapfrog_exact_free_fall() {
        let state = State {
            position: [10.],
            velocity: [1.],
            acceleration: [-10.],
        };
        for (method, height) in [
            (SecondOrderMethod::Euler, 10.5),
            (SecondOrderMethod::SemiImplicitEuler, 8.),
            (SecondOrderMethod::Leapfrog, 9.25),
        ] {
            let next = method.step(0., state, 0.5, |_, _, _| [-10.]);
            assert_eq!(next.position, [height]);
            assert_eq!(next.velocity, [-4.]);
        }
    }

    #[test]
    fn leapfrog_carries_forward_updated_spring_acceleration() {
        let mut state = State {
            position: [1.],
            velocity: [0.],
            acceleration: [-1.],
        };
        for i in 0..100 {
            state =
                SecondOrderMethod::Leapfrog
                    .step(f64::from(i) * 0.01, state, 0.01, |_, [x], _| [-x]);
            assert_eq!(state.acceleration[0], -state.position[0]);
        }
        assert!((state.position[0] - 1_f64.cos()).abs() < 1e-5);
        assert!((state.velocity[0] + 1_f64.sin()).abs() < 1e-5);
    }
}
