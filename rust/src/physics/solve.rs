//! Unconstrained ChIntegrableIIorder solves in rigid-body coordinates.
//! Principal axes make the acceleration matrix diagonal, including under
//! rotations. Springs and other explicit force laws enter through the RHS.
use super::{nonnegative, Error, System};
use crate::solver::lumped_acceleration;

impl System {
    /// Require an empty constraint block and no coupled contact or actuator
    /// state. A single collision shape has no possible body pair.
    pub(super) fn check_free_solve(&self) -> Result<(), Error> {
        if !self.joints.is_empty()
            || !self.hydraulics.is_empty()
            || !self.wheels.is_empty()
            || self.scm.is_some()
            || !self.contact_reports.is_empty()
            || self
                .bodies
                .iter()
                .filter(|b| {
                    b.radius > 0.
                        || b.cuboid.is_some()
                        || b.capsule.is_some()
                        || b.cylinder.is_some()
                        || b.mesh.is_some()
                })
                .nth(1)
                .is_some()
        {
            return Err(Error::ConstraintFailure);
        }
        Ok(())
    }

    /// Solve (c_a M) dv = r with positive c_a, no stiffness/damping
    /// Jacobian and no constraint rows. The current bodies are unchanged.
    pub fn state_solve_correction(&self, r: &[f64], c_a: f64) -> Result<Vec<f64>, Error> {
        self.check_free_solve()?;
        if r.len() != self.active_count() * 6 || !c_a.is_finite() || c_a <= 0. {
            return Err(Error::InvalidBody);
        }
        let mut diagonal = vec![0.; r.len()];
        self.load_lumped_mass_md(&mut diagonal, 0., c_a)?;
        lumped_acceleration(&diagonal, r).map_err(|_| Error::InvalidBody)
    }

    fn free_acceleration(&self) -> Result<Vec<f64>, Error> {
        let mut rhs = vec![0.; self.active_count() * 6];
        self.load_residual_f(&mut rhs, 1.)?;
        self.state_solve_correction(&rhs, 1.)
    }

    /// Compute acceleration from current loads. With scatter enabled the
    /// supplied pose, velocities and time become current only on success.
    /// This returns acceleration without storing it. For free bodies,
    /// the input time step has no effect on the acceleration.
    pub fn state_solve_a(
        &mut self,
        x: &[f64],
        v: &[f64],
        time: f64,
        dt: f64,
        scatter: bool,
    ) -> Result<Vec<f64>, Error> {
        self.check_free_solve()?;
        let count = self.active_count();
        if x.len() != 7 * count
            || v.len() != 6 * count
            || !nonnegative(time)
            || !dt.is_finite()
            || !x.iter().chain(v).all(|q| q.is_finite())
        {
            return Err(Error::InvalidBody);
        }
        if !scatter {
            return self.free_acceleration();
        }
        let previous_time = self.time;
        self.state_scatter(x, v, time)?;
        // state_scatter leaves the prior bodies in next. The force and mass
        // evaluations read the committed system without touching next.
        let result = self.free_acceleration();
        if result.is_err() {
            std::mem::swap(&mut self.bodies, &mut self.next);
            self.time = previous_time;
        }
        result
    }

    /// First-order derivative of `y = [x,v]`. The first half is the input
    /// velocity even when scattering clamps the stored body speeds, or when
    /// the acceleration is evaluated at a previously scattered state.
    pub fn state_solve(
        &mut self,
        y: &[f64],
        time: f64,
        dt: f64,
        scatter: bool,
    ) -> Result<Vec<f64>, Error> {
        let (x, v) = self
            .state_layout()?
            .split(y)
            .map_err(|_| Error::InvalidBody)?;
        let a = self.state_solve_a(x, v, time, dt, scatter)?;
        Ok([v, a.as_slice()].concat())
    }
}
