//! Fixed-step implicit Newmark and Hilber–Hughes–Taylor integration for linear dynamics.
//!
//! The default average-acceleration method follows `ChTimestepperNewmark`.
//! [Newmark::with_hht] adds numerical damping as in `ChTimestepperHHT.cpp`.
//! Matrices are dense, symmetric and row-major. Eliminate constrained degrees
//! of freedom before constructing the system.

use crate::{
    dense::{validate, Cholesky},
    linear::LinearError,
};

/// ChTimestepperNewmark parameters. Constrained Newton iterations test
/// only the absolute state tolerance. The other tolerances are inherited
/// controls and persist through ChArchiveJSON.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NewmarkSettings {
    pub gamma: f64,
    pub beta: f64,
    pub max_iterations: usize,
    pub relative_tolerance: f64,
    pub state_tolerance: f64,
    pub multiplier_tolerance: f64,
    pub accept_terminated: bool,
}

impl Default for NewmarkSettings {
    fn default() -> Self {
        Self {
            gamma: 0.6,
            beta: 0.3,
            max_iterations: 6,
            relative_tolerance: 1e-4,
            state_tolerance: 1e-10,
            multiplier_tolerance: 1e-10,
            accept_terminated: true,
        }
    }
}

impl NewmarkSettings {
    pub fn timestepper_type(&self) -> &'static str {
        "NEWMARK"
    }

    /// Clamp finite parameters exactly as ChTimestepperNewmark::SetGammaBeta.
    /// A zero beta is usable only without position constraints.
    pub fn set_gamma_beta(&mut self, gamma: f64, beta: f64) -> Result<(), LinearError> {
        if !gamma.is_finite() || !beta.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        self.gamma = gamma.clamp(0.5, 1.);
        self.beta = beta.clamp(0., 1.);
        Ok(())
    }

    pub(crate) fn valid(self) -> bool {
        (0.5..=1.).contains(&self.gamma)
            && (0.0..=1.).contains(&self.beta)
            && (1..=i32::MAX as usize).contains(&self.max_iterations)
            && self.relative_tolerance.is_finite()
            && self.relative_tolerance >= 0.
            && [self.state_tolerance, self.multiplier_tolerance]
                .iter()
                .all(|&x| x.is_finite() && x > 0.)
    }
}

#[derive(Clone, Debug)]
pub struct Newmark {
    stiffness: Vec<f64>,
    damping: Vec<f64>,
    mass_factor: Cholesky,
    effective_factor: Cholesky,
    dt: f64,
    hht_alpha: f64,
    // Coefficients multiplying old and new accelerations in the updates.
    predict_x: f64,
    predict_v: f64,
    correct_x: f64,
    correct_v: f64,
    // F_n = load_n − K x_n − C v_n. Empty for average acceleration.
    previous_force: Vec<f64>,
    time: f64,
    displacement: Vec<f64>,
    velocity: Vec<f64>,
    acceleration: Vec<f64>,
    // Staging buffers keep the committed state intact on numerical failure.
    next_x: Vec<f64>,
    next_v: Vec<f64>,
    rhs: Vec<f64>,
}

impl Newmark {
    /// Construct a system at rest with zero initial load. The parameters
    /// alpha and beta specify Rayleigh damping C = alpha M + beta K. Both
    /// must be nonnegative. M and the effective matrix must be positive
    /// definite. The fixed step and constant matrices allow factor reuse.
    pub fn new(
        stiffness: Vec<f64>,
        mass: Vec<f64>,
        alpha: f64,
        beta: f64,
        dt: f64,
    ) -> Result<Self, LinearError> {
        Self::with_hht(stiffness, mass, alpha, beta, dt, 0.)
    }

    /// Construct a fixed-step Hilber–Hughes–Taylor integrator at rest.
    /// As in [Self::new], `alpha` and `beta` are Rayleigh damping coefficients.
    /// The separate numerical damping parameter `hht_alpha` must be in
    /// [−1/3, 0]. Zero gives the average-acceleration Newmark method.
    ///
    /// For α = `hht_alpha`, the Newmark weights are γ = 1/2 − α and
    /// β = (1 − α)²/4. With F = load − K x − C v, the linear equilibrium
    /// at each step is M aₙ₊₁ = (1 + α) Fₙ₊₁ − α Fₙ.
    pub fn with_hht(
        stiffness: Vec<f64>,
        mass: Vec<f64>,
        alpha: f64,
        beta: f64,
        dt: f64,
        hht_alpha: f64,
    ) -> Result<Self, LinearError> {
        Self::build(stiffness, mass, alpha, beta, dt, hht_alpha, None)
    }

    /// Fixed-step Newmark with explicitly selected integration weights.
    /// Rayleigh damping parameters are independent of gamma and beta.
    pub fn with_coefficients(
        stiffness: Vec<f64>,
        mass: Vec<f64>,
        rayleigh_alpha: f64,
        rayleigh_beta: f64,
        dt: f64,
        gamma: f64,
        beta: f64,
    ) -> Result<Self, LinearError> {
        if !(0.5..=1.).contains(&gamma) || !(0.0..=1.).contains(&beta) {
            return Err(LinearError::InvalidInput);
        }
        Self::build(
            stiffness,
            mass,
            rayleigh_alpha,
            rayleigh_beta,
            dt,
            0.,
            Some((gamma, beta)),
        )
    }

    fn build(
        stiffness: Vec<f64>,
        mass: Vec<f64>,
        alpha: f64,
        beta: f64,
        dt: f64,
        hht_alpha: f64,
        newmark: Option<(f64, f64)>,
    ) -> Result<Self, LinearError> {
        if mass.len() != stiffness.len()
            || !(-1.0 / 3.0..=0.0).contains(&hht_alpha)
            || ![alpha, beta, dt]
                .into_iter()
                .all(|v| v.is_finite() && v >= 0.)
            || dt == 0.
        {
            return Err(LinearError::InvalidInput);
        }
        let n = validate(&stiffness)?;
        let mass_factor = Cholesky::new(&mass)?;
        let mut damping = Vec::with_capacity(mass.len());
        let mut effective = Vec::with_capacity(mass.len());
        // Express the position weights using (dt / 2)² to retain the
        // original average-acceleration arithmetic when hht_alpha is zero.
        let half = dt * 0.5;
        let (velocity_weight, four_beta) = match newmark {
            Some((gamma, beta)) => (gamma, 4. * beta),
            None => (0.5 - hht_alpha, (1. - hht_alpha).powi(2)),
        };
        let predict_x = half * half * (2. - four_beta);
        let predict_v = dt * newmark.map_or(0.5 + hht_alpha, |(gamma, _)| 1. - gamma);
        let correct_x = half * half * four_beta;
        let correct_v = dt * velocity_weight;
        let weight = 1. + hht_alpha;
        for (&m, &k) in mass.iter().zip(&stiffness) {
            let c = alpha * m + beta * k;
            damping.push(c);
            effective.push(m + weight * correct_v * c + weight * correct_x * k);
        }
        let effective_factor = Cholesky::new(&effective)?;
        Ok(Self {
            stiffness,
            damping,
            mass_factor,
            effective_factor,
            dt,
            hht_alpha,
            predict_x,
            predict_v,
            correct_x,
            correct_v,
            previous_force: if hht_alpha == 0. {
                Vec::new()
            } else {
                vec![0.; n]
            },
            time: 0.,
            displacement: vec![0.; n],
            velocity: vec![0.; n],
            acceleration: vec![0.; n],
            next_x: vec![0.; n],
            next_v: vec![0.; n],
            rhs: vec![0.; n],
        })
    }

    /// Reset the clock and compute the initial acceleration from
    /// M a₀ = load₀ − K x₀ − C v₀.
    pub fn initialize(
        &mut self,
        displacement: &[f64],
        velocity: &[f64],
        load: &[f64],
    ) -> Result<(), LinearError> {
        self.check(displacement)?;
        self.check(velocity)?;
        self.check(load)?;
        self.next_x.copy_from_slice(displacement);
        self.next_v.copy_from_slice(velocity);
        self.assemble_rhs(load)?;
        let acceleration = self.mass_factor.solve(&self.rhs)?;
        self.commit(0., acceleration);
        Ok(())
    }

    /// Advance one fixed step. Supply the applied force at the end of the
    /// step. An invalid load or failed solve leaves the state, clock and
    /// previous endpoint force unchanged.
    pub fn step(&mut self, load: &[f64]) -> Result<(), LinearError> {
        self.check(load)?;
        let time = self.time + self.dt;
        if !time.is_finite() || time <= self.time {
            return Err(LinearError::NumericalBreakdown);
        }
        for i in 0..self.displacement.len() {
            self.next_x[i] = self.displacement[i]
                + self.dt * self.velocity[i]
                + self.predict_x * self.acceleration[i];
            self.next_v[i] = self.velocity[i] + self.predict_v * self.acceleration[i];
        }
        // The effective matrix includes the weighted K and C corrections.
        // Only the predicted endpoint and committed force enter the RHS.
        self.assemble_rhs(load)?;
        for (force, old) in self.rhs.iter_mut().zip(&self.previous_force) {
            *force = (1. + self.hht_alpha) * *force - self.hht_alpha * old;
            if !force.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        let acceleration = self.effective_factor.solve(&self.rhs)?;
        for (i, &a) in acceleration.iter().enumerate() {
            self.next_x[i] += self.correct_x * a;
            self.next_v[i] += self.correct_v * a;
            if !self.next_x[i].is_finite() || !self.next_v[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        // The new history is the actual endpoint force, not the weighted
        // RHS or M times the algorithmic acceleration.
        if self.hht_alpha != 0. {
            self.assemble_rhs(load)?;
        }
        self.commit(time, acceleration);
        Ok(())
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn displacement(&self) -> &[f64] {
        &self.displacement
    }

    pub fn velocity(&self) -> &[f64] {
        &self.velocity
    }

    pub fn acceleration(&self) -> &[f64] {
        &self.acceleration
    }

    fn check(&self, values: &[f64]) -> Result<(), LinearError> {
        if values.len() != self.displacement.len() || values.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        Ok(())
    }

    fn assemble_rhs(&mut self, load: &[f64]) -> Result<(), LinearError> {
        let n = load.len();
        for (i, &force) in load.iter().enumerate() {
            let mut residual = force;
            for j in 0..n {
                let index = i * n + j;
                residual -=
                    self.stiffness[index] * self.next_x[j] + self.damping[index] * self.next_v[j];
            }
            if !residual.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            self.rhs[i] = residual;
        }
        Ok(())
    }

    fn commit(&mut self, time: f64, acceleration: Vec<f64>) {
        if self.hht_alpha != 0. {
            std::mem::swap(&mut self.previous_force, &mut self.rhs);
        }
        std::mem::swap(&mut self.displacement, &mut self.next_x);
        std::mem::swap(&mut self.velocity, &mut self.next_v);
        self.acceleration = acceleration;
        self.time = time;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hht_uses_committed_endpoint_forces_with_variable_loads() {
        let mut system = Newmark::with_hht(vec![8.], vec![2.], 0.5, 0.25, 0.1, -0.2).unwrap();
        system.initialize(&[1.], &[2.], &[3.]).unwrap();
        let mut old_force = 3. - 8. - 3. * 2.;
        for load in [7., -2., 4.] {
            system.step(&[load]).unwrap();
            let force = load - 8. * system.displacement()[0] - 3. * system.velocity()[0];
            let balance = 2. * system.acceleration()[0] - 0.8 * force - 0.2 * old_force;
            assert!(balance.abs() < 1e-13);
            old_force = force;
        }
    }

    #[test]
    fn hht_endpoint_overflow_preserves_history_for_retry() {
        // Negative stiffness gives a positive effective pivot of 0.712.
        // The trial acceleration and displacement remain finite while the
        // force evaluated at the corrected endpoint overflows.
        let mut system = Newmark::with_hht(vec![-1.], vec![1.], 0., 0., 1., -0.2).unwrap();
        system.initialize(&[0.], &[0.], &[1.]).unwrap();
        let mut reference = system.clone();
        assert_eq!(
            system.step(&[0.8 * f64::MAX]),
            Err(LinearError::NumericalBreakdown)
        );
        assert_eq!(system.time(), 0.);
        system.step(&[2.]).unwrap();
        reference.step(&[2.]).unwrap();
        assert_eq!(system.displacement(), reference.displacement());
        assert_eq!(system.velocity(), reference.velocity());
        assert_eq!(system.acceleration(), reference.acceleration());
    }

    #[test]
    fn coupled_undamped_modes_conserve_total_energy() {
        let mut s =
            Newmark::new(vec![5., -2., -2., 2.], vec![2., 0.5, 0.5, 1.], 0., 0., 0.05).unwrap();
        s.initialize(&[1., 0.], &[0., 1.], &[0., 0.]).unwrap();
        for _ in 0..2000 {
            s.step(&[0., 0.]).unwrap();
            let x = s.displacement();
            let v = s.velocity();
            let kinetic = 0.5 * (2. * v[0] * v[0] + v[0] * v[1] + v[1] * v[1]);
            let elastic = 1.5 * x[0].powi(2) + (x[0] - x[1]).powi(2);
            assert!((kinetic + elastic - 3.).abs() < 1e-10);
        }
    }

    #[test]
    fn rayleigh_damping_dissipates_midpoint_work() {
        // M=2, K=8, C=0.5 M + 0.25 K = 3.
        let mut s = Newmark::new(vec![8.], vec![2.], 0.5, 0.25, 0.02).unwrap();
        s.initialize(&[1.], &[2.], &[0.]).unwrap();
        assert!((s.acceleration()[0] + 7.).abs() < 1e-12);
        let energy = |s: &Newmark| 4. * s.displacement()[0].powi(2) + s.velocity()[0].powi(2);
        for _ in 0..500 {
            let before = energy(&s);
            let v = s.velocity()[0];
            s.step(&[0.]).unwrap();
            let avg_v = 0.5 * (v + s.velocity()[0]);
            assert!((before - energy(&s) - 0.02 * 3. * avg_v.powi(2)).abs() < 1e-12);
        }
        assert!(energy(&s) < 1e-5);
    }

    #[test]
    fn free_mass_uses_initial_and_endpoint_loads() {
        let mut s = Newmark::new(vec![0.], vec![1.], 0., 0., 0.5).unwrap();
        assert_eq!(s.acceleration(), [0.]);
        s.initialize(&[1.], &[2.], &[4.]).unwrap();
        s.step(&[8.]).unwrap();
        assert_eq!(s.time(), 0.5);
        assert_eq!(s.acceleration(), [8.]);
        assert_eq!(s.velocity(), [5.]);
        assert_eq!(s.displacement(), [2.75]);
        s.initialize(&[0.], &[0.], &[0.]).unwrap();
        assert_eq!(s.time(), 0.);
    }

    #[test]
    fn invalid_input_and_numerical_failure_leave_state_intact() {
        assert!(Newmark::new(vec![1.], vec![0.], 0., 0., 0.1).is_err());
        assert!(Newmark::new(vec![1.], vec![1.], -1., 0., 0.1).is_err());
        assert!(Newmark::new(vec![1.], vec![1.], 0., 0., 0.).is_err());
        assert!(Newmark::new(vec![1., 2., 0., 1.], vec![1., 0., 0., 1.], 0., 0., 0.1).is_err());
        let mut s = Newmark::new(vec![8.], vec![1.], 0., 0., 0.1).unwrap();
        s.step(&[1.]).unwrap();
        let before = s.clone();
        assert_eq!(s.step(&[]), Err(LinearError::InvalidInput));
        assert_eq!(s.step(&[f64::NAN]), Err(LinearError::InvalidInput));
        assert_eq!(
            s.initialize(&[f64::MAX], &[0.], &[0.]),
            Err(LinearError::NumericalBreakdown)
        );
        assert_eq!(s.time(), before.time());
        assert_eq!(s.displacement(), before.displacement());
        assert_eq!(s.velocity(), before.velocity());
        assert_eq!(s.acceleration(), before.acceleration());
    }
}
