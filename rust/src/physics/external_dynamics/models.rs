//! Built-in models of the external-dynamics items, for the browser (where a model cannot be a Rust callback) and
//! for the C++ replays: a forced Van der Pol oscillator and a forced linear system ([OdeModel]), a pendulum on a rod
//! of varying length in Cartesian coordinates and a rotor with a unit-complex angle ([DaeModel]).
use super::{DaeModel, OdeModel};

/// Forced Van der Pol oscillator `x'' - mu (1 - x²) x' + x = A sin(w t)` as the ODE `y = (x, x')`.
#[derive(Clone, Debug, PartialEq)]
pub struct VanDerPolOde {
    /// Damping parameter (1/s).
    pub mu: f64,
    /// Forcing amplitude `A` and circular frequency `w` (rad/s).
    pub amplitude: f64,
    pub omega: f64,
    /// Initial position and speed.
    pub initial: [f64; 2],
    /// `IsStiff`, and whether `CalculateJac` gives the analytic Jacobian (else finite differences).
    pub stiff: bool,
    pub analytic: bool,
}

impl VanDerPolOde {
    /// `None` for values that are not finite.
    pub fn new(
        mu: f64,
        forcing: [f64; 2],
        initial: [f64; 2],
        stiff: bool,
        analytic: bool,
    ) -> Option<Self> {
        [mu, forcing[0], forcing[1], initial[0], initial[1]]
            .iter()
            .all(|v| v.is_finite())
            .then_some(Self {
                mu,
                amplitude: forcing[0],
                omega: forcing[1],
                initial,
                stiff,
                analytic,
            })
    }
}

impl OdeModel for VanDerPolOde {
    fn clone_model(&self) -> Box<dyn OdeModel> {
        Box::new(self.clone())
    }
    fn num_states(&self) -> usize {
        2
    }
    fn is_stiff(&self) -> bool {
        self.stiff
    }
    fn initial_conditions(&self, y0: &mut [f64]) {
        y0.copy_from_slice(&self.initial);
    }
    fn rhs(&mut self, t: f64, y: &[f64], rhs: &mut [f64]) -> Option<()> {
        rhs[0] = y[1];
        // The finite-difference Jacobian amplifies a one-ulp change in
        // the drive. Use the same forcing for all three oscillator modes.
        let forcing = self.amplitude * crate::math::turn_sin_cos(self.omega * t).0;
        rhs[1] = self.mu * (1. - y[0] * y[0]) * y[1] - y[0] + forcing;
        Some(())
    }
    fn jacobian(&mut self, _t: f64, y: &[f64], _rhs: &[f64], j: &mut [f64]) -> Option<bool> {
        if !self.analytic {
            return Some(false);
        }
        j[1] = 1.;
        j[2] = -2. * self.mu * y[0] * y[1] - 1.;
        j[3] = self.mu * (1. - y[0] * y[0]);
        Some(true)
    }
}

/// Forced linear system `y' = b + c sin(w t) + A y` of `n` states (matrices row-major).
#[derive(Clone, Debug, PartialEq)]
pub struct LinearOde {
    a: Vec<f64>,
    b: Vec<f64>,
    c: Vec<f64>,
    omega: f64,
    initial: Vec<f64>,
    stiff: bool,
    analytic: bool,
}

impl LinearOde {
    /// `None` unless `b`, `c` and the initial states have the same length `n` (1 to [super::MAX_STATES]), `a`
    /// has `n²` entries and all values are finite.
    pub fn new(
        a: &[f64],
        b: &[f64],
        c: &[f64],
        omega: f64,
        initial: &[f64],
        (stiff, analytic): (bool, bool),
    ) -> Option<Self> {
        let n = b.len();
        if !super::valid_count(n, 1) || c.len() != n || initial.len() != n || a.len() != n * n {
            return None;
        }
        let all = a.iter().chain(b).chain(c).chain(initial).chain([&omega]);
        if !all.into_iter().all(|v| v.is_finite()) {
            return None;
        }
        Some(Self {
            a: a.to_vec(),
            b: b.to_vec(),
            c: c.to_vec(),
            omega,
            initial: initial.to_vec(),
            stiff,
            analytic,
        })
    }
}

impl OdeModel for LinearOde {
    fn clone_model(&self) -> Box<dyn OdeModel> {
        Box::new(self.clone())
    }
    fn num_states(&self) -> usize {
        self.b.len()
    }
    fn is_stiff(&self) -> bool {
        self.stiff
    }
    fn initial_conditions(&self, y0: &mut [f64]) {
        y0.copy_from_slice(&self.initial);
    }
    fn rhs(&mut self, t: f64, y: &[f64], rhs: &mut [f64]) -> Option<()> {
        let n = self.b.len();
        let s = (self.omega * t).sin();
        for i in 0..n {
            rhs[i] = self.b[i] + self.c[i] * s;
            for j in 0..n {
                rhs[i] += self.a[i * n + j] * y[j];
            }
        }
        Some(())
    }
    fn jacobian(&mut self, _t: f64, _y: &[f64], _rhs: &[f64], j: &mut [f64]) -> Option<bool> {
        if !self.analytic {
            return Some(false);
        }
        j.copy_from_slice(&self.a);
        Some(true)
    }
}

/// Pendulum of mass `m` in the x-z plane on a rod of length `L(t) = L0 + a sin(w t)`: states `(x, z)`, the
/// constraint `x² + z² - L² = 0`, and the force `F = (-c ẋ - d |ẋ| ẋ - k x³, -g m - c ż - d |ż| ż)` of a viscous
/// damping `c`, a quadratic drag `d` and a cubic spring `k`. In explicit form the mass matrix is the identity;
/// otherwise it is `[[m, e], [e, m]]` with the coupling `e`.
#[derive(Clone, Debug, PartialEq)]
pub struct PendulumDae {
    pub mass: f64,
    pub coupling: f64,
    pub length: f64,
    /// Amplitude (m) and circular frequency (rad/s) of the length, used when rheonomous.
    pub amplitude: f64,
    pub omega: f64,
    pub damping: f64,
    pub drag: f64,
    pub spring: f64,
    pub gravity: f64,
    /// Initial angle from the downward vertical (rad) and angular speed (rad/s).
    pub theta: f64,
    pub spin: f64,
    pub explicit: bool,
    pub stiff: bool,
    pub rheonomous: bool,
    /// Analytic force Jacobians, `Ct` and mass-times-vector (else finite differences and the stored mass).
    pub analytic: bool,
}

impl PendulumDae {
    // The acceleration bias differences Ct, itself a finite difference
    // of this length. Keep its time dependence identical across hosts.
    fn length_at(&self, t: f64) -> f64 {
        self.length
            + if self.rheonomous {
                self.amplitude * crate::math::turn_sin_cos(self.omega * t).0
            } else {
                0.
            }
    }

    /// The fixture pendulum: 1.2 m, 0.1 m at 3 rad/s, damping 0.3, drag 0.05, spring 4, g 9.81, 0.6 rad and
    /// 0.5 rad/s; in implicit form mass 2 and coupling 0.3, in explicit form mass 1.
    pub fn standard(explicit: bool, stiff: bool, rheonomous: bool, analytic: bool) -> Self {
        Self {
            mass: if explicit { 1. } else { 2. },
            coupling: 0.3,
            length: 1.2,
            amplitude: 0.1,
            omega: 3.,
            damping: 0.3,
            drag: 0.05,
            spring: 4.,
            gravity: 9.81,
            theta: 0.6,
            spin: 0.5,
            explicit,
            stiff,
            rheonomous,
            analytic,
        }
    }

    /// `true` if all values are finite and the mass matrix (when used) is positive definite.
    pub fn valid(&self) -> bool {
        let values = [
            self.mass,
            self.coupling,
            self.length,
            self.amplitude,
            self.omega,
            self.damping,
            self.drag,
            self.spring,
            self.gravity,
            self.theta,
            self.spin,
        ];
        values.iter().all(|v| v.is_finite())
            && (self.explicit
                || (self.mass > 0. && self.mass * self.mass > self.coupling * self.coupling))
    }
}

impl DaeModel for PendulumDae {
    fn clone_model(&self) -> Box<dyn DaeModel> {
        Box::new(self.clone())
    }
    fn in_explicit_form(&self) -> bool {
        self.explicit
    }
    fn is_stiff(&self) -> bool {
        self.stiff
    }
    fn is_rheonomous(&self) -> bool {
        self.rheonomous
    }
    fn num_states(&self) -> usize {
        2
    }
    fn num_constraints(&self) -> usize {
        1
    }
    fn initial_conditions(&self, y0: &mut [f64], yd0: &mut [f64]) {
        let l = self.length_at(0.);
        let (sine, cosine) = crate::math::turn_sin_cos(self.theta);
        y0[0] = l * sine;
        y0[1] = -l * cosine;
        yd0[0] = self.spin * l * cosine;
        yd0[1] = self.spin * l * sine;
    }
    fn mass_matrix(&self, m: &mut [f64]) -> Option<()> {
        m.copy_from_slice(&[self.mass, self.coupling, self.coupling, self.mass]);
        Some(())
    }
    fn mass_times_vector(&self, v: &[f64], mv: &mut [f64]) -> Option<bool> {
        if !self.analytic {
            return Some(false);
        }
        mv[0] = self.mass * v[0] + self.coupling * v[1];
        mv[1] = self.coupling * v[0] + self.mass * v[1];
        Some(true)
    }
    fn force(&mut self, _t: f64, y: &[f64], yd: &[f64], f: &mut [f64]) -> Option<()> {
        let (c, d, k) = (self.damping, self.drag, self.spring);
        f[0] = -c * yd[0] - d * yd[0].abs() * yd[0] - k * y[0] * y[0] * y[0];
        f[1] = -self.gravity * self.mass - c * yd[1] - d * yd[1].abs() * yd[1];
        Some(())
    }
    fn force_jacobians(
        &mut self,
        _t: f64,
        y: &[f64],
        yd: &[f64],
        _f: &[f64],
        alpha: f64,
        beta: f64,
        j: &mut [f64],
    ) -> Option<bool> {
        if !self.analytic {
            return Some(false);
        }
        let (c, d) = (self.damping, 2. * self.drag);
        j[0] = alpha * (-3. * self.spring * y[0] * y[0]) + beta * (-c - d * yd[0].abs());
        j[3] = beta * (-c - d * yd[1].abs());
        Some(true)
    }
    fn constraint_violation(&mut self, t: f64, y: &[f64], c: &mut [f64]) -> Option<()> {
        let l = self.length_at(t);
        c[0] = y[0] * y[0] + y[1] * y[1] - l * l;
        Some(())
    }
    fn constraint_derivative(
        &mut self,
        t: f64,
        _y: &[f64],
        _c: &[f64],
        ct: &mut [f64],
    ) -> Option<bool> {
        if !self.analytic {
            return Some(false);
        }
        ct[0] = -2.
            * self.length_at(t)
            * (self.amplitude * self.omega)
            * crate::math::turn_sin_cos(self.omega * t).1;
        Some(true)
    }
    fn constraint_jacobian(&mut self, _t: f64, y: &[f64], _c: &[f64], j: &mut [f64]) -> Option<()> {
        j[0] = 2. * y[0];
        j[1] = 2. * y[1];
        Some(())
    }
}

/// Rotor with the states `(cos θ, sin θ)` and the speed `ω`: `ω' = -k sin θ - c ω + τ sin t` (unit inertia),
/// stiff with the analytic Jacobian. Its increments rotate the unit complex number.
#[derive(Clone, Debug, PartialEq)]
pub struct RotorDae {
    pub stiffness: f64,
    pub damping: f64,
    pub torque: f64,
    /// Initial angle (rad) and speed (rad/s).
    pub angle: f64,
    pub speed: f64,
}

impl RotorDae {
    /// `true` if all values are finite.
    pub fn valid(&self) -> bool {
        [
            self.stiffness,
            self.damping,
            self.torque,
            self.angle,
            self.speed,
        ]
        .iter()
        .all(|v| v.is_finite())
    }
}

impl DaeModel for RotorDae {
    fn clone_model(&self) -> Box<dyn DaeModel> {
        Box::new(self.clone())
    }
    fn in_explicit_form(&self) -> bool {
        true
    }
    fn is_stiff(&self) -> bool {
        true
    }
    fn num_states(&self) -> usize {
        2
    }
    fn num_state_derivatives(&self) -> usize {
        1
    }
    fn initial_conditions(&self, y0: &mut [f64], yd0: &mut [f64]) {
        y0[0] = self.angle.cos();
        y0[1] = self.angle.sin();
        yd0[0] = self.speed;
    }
    fn force(&mut self, t: f64, y: &[f64], yd: &[f64], f: &mut [f64]) -> Option<()> {
        f[0] = -self.stiffness * y[1] - self.damping * yd[0] + self.torque * t.sin();
        Some(())
    }
    fn force_jacobians(
        &mut self,
        _t: f64,
        y: &[f64],
        _yd: &[f64],
        _f: &[f64],
        alpha: f64,
        beta: f64,
        j: &mut [f64],
    ) -> Option<bool> {
        j[0] = alpha * (-self.stiffness * y[0]) + beta * (-self.damping);
        Some(true)
    }
    fn increment_state(&self, x: &[f64], dv: &[f64], x_new: &mut [f64]) -> Option<()> {
        let (c, s) = (dv[0].cos(), dv[0].sin());
        x_new[0] = x[0] * c - x[1] * s;
        x_new[1] = x[1] * c + x[0] * s;
        Some(())
    }
    fn state_increment(&self, x: &[f64], x_new: &[f64], dv: &mut [f64]) -> Option<()> {
        dv[0] = (x[0] * x_new[1] - x[1] * x_new[0]).atan2(x[0] * x_new[0] + x[1] * x_new[1]);
        Some(())
    }
}
