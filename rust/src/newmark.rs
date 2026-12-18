//! Implicit average-acceleration Newmark integration for linear dynamics.
//!
//! Uses the predictors and acceleration solve of `ChTimestepperNewmark` in
//! `src/chrono/timestepper/ChTimestepperImplicit.cpp` with γ = 1/2 and β = 1/4.
//! Matrices are dense, symmetric and row-major. Eliminate constrained degrees
//! of freedom before constructing the system.

use crate::{
    dense::{validate, Cholesky},
    linear::LinearError,
};

#[derive(Clone, Debug)]
pub struct Newmark {
    stiffness: Vec<f64>,
    damping: Vec<f64>,
    mass_factor: Cholesky,
    effective_factor: Cholesky,
    dt: f64,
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
        if mass.len() != stiffness.len()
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
        let half = dt * 0.5;
        for (&m, &k) in mass.iter().zip(&stiffness) {
            let c = alpha * m + beta * k;
            damping.push(c);
            effective.push(m + half * c + half * half * k);
        }
        let effective_factor = Cholesky::new(&effective)?;
        Ok(Self {
            stiffness,
            damping,
            mass_factor,
            effective_factor,
            dt,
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
    /// step. An invalid load or failed solve leaves state and clock unchanged.
    pub fn step(&mut self, load: &[f64]) -> Result<(), LinearError> {
        self.check(load)?;
        let time = self.time + self.dt;
        if !time.is_finite() || time <= self.time {
            return Err(LinearError::NumericalBreakdown);
        }
        let half = self.dt * 0.5;
        for i in 0..self.displacement.len() {
            self.next_x[i] = self.displacement[i]
                + self.dt * self.velocity[i]
                + half * half * self.acceleration[i];
            self.next_v[i] = self.velocity[i] + half * self.acceleration[i];
        }
        // Substitute x_new = x_predict + dt² a_new / 4 and
        // v_new = v_predict + dt a_new / 2 into the endpoint equilibrium.
        self.assemble_rhs(load)?;
        let acceleration = self.effective_factor.solve(&self.rhs)?;
        for (i, &a) in acceleration.iter().enumerate() {
            self.next_x[i] += half * half * a;
            self.next_v[i] += half * a;
            if !self.next_x[i].is_finite() || !self.next_v[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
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
