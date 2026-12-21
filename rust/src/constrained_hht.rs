//! Fixed-step Hilber–Hughes–Taylor integration of small, constrained systems.
//!
//! Like Chrono's ChTimestepperHHT, the correction solves for accelerations
//! and constraint multipliers at the end of the step. Coordinates here are
//! additive, with constant diagonal inertia. Re-evaluate forces and the
//! constraint Jacobian each iteration without forming their derivatives.
//! Stiff or strongly nonlinear loads can require smaller steps.

use crate::{
    dense::{Cholesky, MAX_DOF},
    linear::LinearError,
};

/// Position constraint C(q,t) = 0 and its row of partial derivatives dC/dq.
/// The reaction applied to the coordinates is the row times its multiplier.
#[derive(Clone, Copy, Debug)]
pub struct Constraint<const N: usize> {
    pub value: f64,
    pub jacobian: [f64; N],
}

/// A system of N second-order scalar coordinates with M independent
/// bilateral constraints. Functions may be evaluated repeatedly during a
/// trial step, including for states that are ultimately rejected.
pub trait Model<const N: usize, const M: usize> {
    fn inertia(&self) -> [f64; N];
    fn forces(&self, time: f64, position: &[f64; N], velocity: &[f64; N]) -> [f64; N];
    fn constraints(&self, time: f64, position: &[f64; N]) -> [Constraint<N>; M];
}

/// State at a time boundary. Provide the actual initial accelerations and
/// multipliers for a consistent start, or zero to reproduce cold startup.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State<const N: usize, const M: usize> {
    pub time: f64,
    pub position: [f64; N],
    pub velocity: [f64; N],
    pub acceleration: [f64; N],
    pub multipliers: [f64; M],
}

#[derive(Clone, Copy, Debug)]
pub struct Hht {
    /// Numerical damping in [-1/3, 0]. Zero gives average acceleration.
    pub alpha: f64,
    /// Absolute tolerance for each force residual.
    pub force_tolerance: f64,
    /// Absolute tolerance for each position constraint.
    pub constraint_tolerance: f64,
    pub max_iterations: usize,
}

impl Default for Hht {
    fn default() -> Self {
        Self {
            alpha: -0.2,
            force_tolerance: 1e-10,
            constraint_tolerance: 1e-13,
            max_iterations: 25,
        }
    }
}

fn dot<const N: usize>(a: &[f64; N], b: &[f64; N]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl<const N: usize, const M: usize> State<N, M> {
    fn net_force(&self, model: &impl Model<N, M>, rows: &[Constraint<N>; M]) -> [f64; N] {
        let mut f = model.forces(self.time, &self.position, &self.velocity);
        for (lambda, row) in self.multipliers.iter().zip(rows) {
            for (force, j) in f.iter_mut().zip(row.jacobian) {
                *force += lambda * j;
            }
        }
        f
    }

    fn finite(&self) -> bool {
        self.time.is_finite()
            && self
                .position
                .iter()
                .chain(&self.velocity)
                .chain(&self.acceleration)
                .chain(&self.multipliers)
                .all(|x| x.is_finite())
    }

    /// Return a new state only on convergence. Position constraints are
    /// enforced at the new time. No separate velocity projection is applied.
    pub fn step(
        &self,
        model: &impl Model<N, M>,
        dt: f64,
        settings: Hht,
    ) -> Result<Self, LinearError> {
        let time = self.time + dt;
        let Hht {
            alpha,
            force_tolerance,
            constraint_tolerance,
            max_iterations,
        } = settings;
        let mass = model.inertia();
        if M == 0
            || M > N
            || N > MAX_DOF
            || !self.finite()
            || !time.is_finite()
            || time <= self.time
            || !(-1. / 3.0..=0.).contains(&alpha)
            || max_iterations == 0
            || ![force_tolerance, constraint_tolerance]
                .iter()
                .chain(&mass)
                .all(|&x| x.is_finite() && x > 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        let beta = 0.25 * (1. - alpha).powi(2);
        let gamma = 0.5 - alpha;
        let scale = dt * dt * beta;
        if scale <= 0. || !scale.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        let old = model.constraints(self.time, &self.position);
        let previous = self.net_force(model, &old);
        let inv = mass.map(|m| (1. + alpha) / m);
        let mut next = Self { time, ..*self };
        let mut gram = vec![0.; M * M];
        for iteration in 0..=max_iterations {
            for i in 0..N {
                let a = self.acceleration[i];
                next.position[i] = self.position[i]
                    + dt * self.velocity[i]
                    + dt * dt * (0.5 - beta) * a
                    + scale * next.acceleration[i];
                next.velocity[i] =
                    self.velocity[i] + dt * (1. - gamma) * a + dt * gamma * next.acceleration[i];
            }
            if !next.finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            let rows = model.constraints(time, &next.position);
            let mut residual = next.net_force(model, &rows);
            for i in 0..N {
                residual[i] -=
                    (mass[i] * next.acceleration[i] + alpha * previous[i]) / (1. + alpha);
            }
            if residual.iter().any(|x| !x.is_finite()) || rows.iter().any(|r| !r.value.is_finite())
            {
                return Err(LinearError::NumericalBreakdown);
            }
            // Eliminate acceleration from the saddle point system. Solve
            // J W Jᵀ Δλ = −C/(β h²) − J W R, W = (1+α) M⁻¹.
            let mut rhs = [0.; M];
            for (i, row) in rows.iter().enumerate() {
                let jw = std::array::from_fn(|k| row.jacobian[k] * inv[k]);
                rhs[i] = -row.value / scale - dot(&jw, &residual);
                for (j, column) in rows[..=i].iter().enumerate() {
                    let value = dot(&jw, &column.jacobian);
                    gram[i * M + j] = value;
                    gram[j * M + i] = value;
                }
            }
            let factor = Cholesky::new(&gram)?;
            if residual.iter().all(|r| r.abs() <= force_tolerance)
                && rows.iter().all(|r| r.value.abs() <= constraint_tolerance)
            {
                return Ok(next);
            }
            if iteration == max_iterations {
                break;
            }
            let dl = factor.solve(&rhs)?;
            for (i, row) in rows.iter().enumerate() {
                next.multipliers[i] += dl[i];
                for (r, j) in residual.iter_mut().zip(row.jacobian) {
                    *r += j * dl[i];
                }
            }
            for i in 0..N {
                next.acceleration[i] += inv[i] * residual[i];
            }
        }
        Err(LinearError::NoConvergence)
    }
}

/// Sliding cart attached to a spring at x = 0. A pendulum pivots on the
/// cart. Its angle runs counterclockwise from +X and gravity points down.
#[derive(Clone, Copy, Debug)]
pub struct SliderPendulum {
    pub cart_mass: f64,
    pub pendulum_mass: f64,
    /// Pendulum moment of inertia at its mass center.
    pub inertia: f64,
    /// Pivot to mass center distance.
    pub arm: f64,
    pub stiffness: f64,
    pub gravity: f64,
}

impl Default for SliderPendulum {
    fn default() -> Self {
        Self {
            cart_mass: 1.,
            pendulum_mass: 1.,
            inertia: 1.,
            arm: 0.5,
            stiffness: 10.,
            gravity: 10.,
        }
    }
}

impl Model<4, 2> for SliderPendulum {
    fn inertia(&self) -> [f64; 4] {
        [
            self.cart_mass,
            self.pendulum_mass,
            self.pendulum_mass,
            self.inertia,
        ]
    }
    fn forces(&self, _: f64, q: &[f64; 4], _: &[f64; 4]) -> [f64; 4] {
        [
            -self.stiffness * q[0],
            0.,
            -self.pendulum_mass * self.gravity,
            0.,
        ]
    }
    fn constraints(&self, _: f64, q: &[f64; 4]) -> [Constraint<4>; 2] {
        let (sin, cos) = q[3].sin_cos();
        [
            Constraint {
                value: q[1] - q[0] - self.arm * cos,
                jacobian: [-1., 1., 0., self.arm * sin],
            },
            Constraint {
                value: q[2] - self.arm * sin,
                jacobian: [0., 0., 1., -self.arm * cos],
            },
        ]
    }
}

impl SliderPendulum {
    /// Rest state with zero acceleration and reactions, as in
    /// utest_CH_slider_pend. Coordinates are cart x, bob x, bob y, angle.
    pub fn initial(&self, cart_x: f64, angle: f64) -> Option<State<4, 2>> {
        if ![self.cart_mass, self.pendulum_mass, self.inertia, self.arm]
            .iter()
            .all(|&x| x.is_finite() && x > 0.)
            || ![self.stiffness, self.gravity]
                .iter()
                .all(|&x| x.is_finite() && x >= 0.)
        {
            return None;
        }
        let state = State {
            time: 0.,
            position: [
                cart_x,
                cart_x + self.arm * angle.cos(),
                self.arm * angle.sin(),
                angle,
            ],
            velocity: [0.; 4],
            acceleration: [0.; 4],
            multipliers: [0.; 2],
        };
        state.finite().then_some(state)
    }

    pub fn energy(&self, state: &State<4, 2>) -> f64 {
        let q = state.position;
        let twice_ke: f64 = self
            .inertia()
            .iter()
            .zip(state.velocity)
            .map(|(m, v)| m * v * v)
            .sum();
        0.5 * (twice_ke + self.stiffness * q[0] * q[0]) + self.pendulum_mass * self.gravity * q[2]
    }
}
