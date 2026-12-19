//! Explicit WCSPH stability estimates from CfdCalcRHS_D and
//! SphFluidDynamics::computeTimeStep.
use super::{Error, Evaluation, Fluid, Integrator, Marker, Vec3};

/// Global time step estimates, in seconds, evaluated at the current state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepLimits {
    /// Acoustic and relative particle speed limit.
    pub courant: f64,
    /// Force limit, infinite when all fluid accelerations are zero.
    pub acceleration: f64,
    /// 0.3 times the smaller of the two limits.
    pub recommended: f64,
}

impl Fluid {
    /// Estimate the next explicit step without advancing the fluid.
    /// Requires at least one fluid particle.
    pub fn time_step_limits(&mut self) -> Result<StepLimits, Error> {
        self.time_step_limits_with_markers(&[])
    }

    /// Include Adami marker reactions in fluid acceleration. Only fluid
    /// pairs contribute relative speeds to the Courant denominator.
    pub fn time_step_limits_with_markers(
        &mut self,
        markers: &[Marker],
    ) -> Result<StepLimits, Error> {
        self.estimate(markers, &mut vec![Vec3::ZERO; markers.len()])
    }

    fn estimate(
        &mut self,
        markers: &[Marker],
        reactions: &mut [Vec3],
    ) -> Result<StepLimits, Error> {
        if self.particles.is_empty() {
            return Err(Error::InvalidState);
        }
        let model = self.model;
        let speed = self.workspace.evaluate(
            model,
            &self.particles,
            markers,
            Evaluation::Estimate,
            reactions,
        )?;
        let mut maximum: f64 = 0.;
        for rate in &self.workspace.rates {
            let magnitude = rate.acceleration.norm();
            if !magnitude.is_finite()
                || !rate.velocity.is_finite()
                || !rate.density_rate.is_finite()
            {
                return Err(Error::InvalidState);
            }
            maximum = maximum.max(magnitude);
        }
        let courant = model.h / (model.sound_speed + speed);
        let acceleration = if maximum == 0. {
            f64::INFINITY
        } else {
            model.h.sqrt() / maximum.sqrt()
        };
        let recommended = 0.3 * courant.min(acceleration);
        if !recommended.is_finite() || recommended <= 0. {
            return Err(Error::InvalidStep);
        }
        Ok(StepLimits {
            courant,
            acceleration,
            recommended,
        })
    }

    /// Take one step no longer than `max_dt` using midpoint RK2 when
    /// `midpoint` is true or forward Euler otherwise. Returns the actual
    /// duration. The estimate is a heuristic and does not guarantee stability.
    pub fn step_adaptive(&mut self, max_dt: f64, midpoint: bool) -> Result<f64, Error> {
        let method = if midpoint {
            Integrator::Midpoint
        } else {
            Integrator::Euler
        };
        self.step_adaptive_with(max_dt, method)
    }

    /// Estimate and take one capped step with the selected scheme.
    pub fn step_adaptive_with(&mut self, max_dt: f64, method: Integrator) -> Result<f64, Error> {
        self.step_markers_adaptive_with(max_dt, &[], method)
            .map(|(dt, _)| dt)
    }

    /// Advance with prescribed Adami markers using adaptive midpoint RK2.
    /// Returns the accepted duration and the midpoint force on each marker
    /// in input order. Advance the marker kinematics by that same duration.
    pub fn step_markers_adaptive(
        &mut self,
        max_dt: f64,
        markers: &[Marker],
    ) -> Result<(f64, Vec<Vec3>), Error> {
        self.step_markers_adaptive_with(max_dt, markers, Integrator::Midpoint)
    }

    /// Adaptive version of [Self::step_markers_with]. Returns the duration
    /// and the corresponding marker reactions in input order.
    pub fn step_markers_adaptive_with(
        &mut self,
        max_dt: f64,
        markers: &[Marker],
        method: Integrator,
    ) -> Result<(f64, Vec<Vec3>), Error> {
        if !max_dt.is_finite() || max_dt <= 0. {
            return Err(Error::InvalidStep);
        }
        let mut reactions = vec![Vec3::ZERO; markers.len()];
        let dt = self
            .estimate(markers, &mut reactions)?
            .recommended
            .min(max_dt);
        self.finish_step(dt, method, markers, &mut reactions)?;
        Ok((dt, reactions))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sph::{Eos, Kernel};

    fn pair() -> Fluid {
        let mut f = Fluid::new(0.1, 1., 1000., 20., 0.01, Vec3::ZERO).unwrap();
        f.add_particle(Vec3::ZERO, Vec3::Y, 1000.).unwrap();
        f.add_particle(Vec3::X * 0.1, -Vec3::Y, 1000.).unwrap();
        f
    }

    #[test]
    fn pure_shear_can_switch_back_to_laminar_without_losing_settings() {
        let mut fluid = pair();
        let initial = fluid.time_step_limits().unwrap();
        assert_eq!(initial.courant, 0.1 / 20.);
        assert!(initial.acceleration.is_finite());
        assert!(fluid.set_artificial_viscosity(Some(0.02)));
        for invalid in [f64::NAN, f64::INFINITY, -0.1] {
            assert!(!fluid.set_artificial_viscosity(Some(invalid)));
        }
        assert_eq!(
            fluid.time_step_limits().unwrap().acceleration,
            f64::INFINITY
        );
        assert!(fluid.set_artificial_viscosity(None));
        assert_eq!(fluid.time_step_limits().unwrap(), initial);
        assert_eq!(fluid.particles(), pair().particles());
        assert_eq!(fluid.time(), 0.);
    }

    #[test]
    fn kernel_and_domain_must_be_compatible_in_both_configuration_orders() {
        let make = || Fluid::new(0.125, 1., 1000., 20., 0., Vec3::ZERO).unwrap();
        let mut fluid = make();
        let axes = [true, false, false];
        let span = Vec3::new(0.75, 0.1, 0.2);
        assert!(fluid.set_periodic_domain(Vec3::ZERO, span, axes));
        assert_eq!(
            fluid.configure(Kernel::QuinticSpline, Eos::Tait, 1.),
            Err(Error::InvalidState)
        );
        assert!(!fluid.set_periodic_domain(Vec3::ZERO, span, [true; 3]));
        let id = fluid
            .add_particle(Vec3::new(0.75, -1., 1.), Vec3::new(-10., 2., 0.), 1000.)
            .unwrap();
        assert_eq!(fluid.particle(id).unwrap().position, Vec3::new(0., -1., 1.));
        fluid.step(1.).unwrap();
        assert_eq!(fluid.particle(id).unwrap().position, Vec3::new(0.5, 1., 1.));
        let mut other = make();
        other
            .configure(Kernel::QuinticSpline, Eos::Tait, 1.)
            .unwrap();
        assert!(!other.set_periodic_domain(Vec3::ZERO, span, axes));
        assert!(other.set_periodic_domain(Vec3::ZERO, span * 1.5, axes));
    }

    #[test]
    fn adaptive_rejection_preserves_the_state_for_a_shorter_retry() {
        // A deliberately oversized particle mass drives density negative
        // even with a small Courant number. The estimate is not a guarantee.
        let mut f = Fluid::new(0.1, 100., 1000., 1., 0., Vec3::ZERO).unwrap();
        assert_eq!(f.time_step_limits(), Err(Error::InvalidState));
        assert_eq!(f.step_adaptive(0.1, true), Err(Error::InvalidState));
        f.add_particle(Vec3::ZERO, -Vec3::X, 1000.).unwrap();
        f.add_particle(Vec3::X * 0.1, Vec3::X, 1000.).unwrap();
        let mut reference = f.clone();
        for dt in [0., -1., f64::NAN, f64::INFINITY] {
            assert_eq!(f.step_adaptive(dt, true), Err(Error::InvalidStep));
        }
        for midpoint in [true, false] {
            assert_eq!(f.step_adaptive(0.1, midpoint), Err(Error::InvalidState));
            assert_eq!(f.particles(), reference.particles());
            assert_eq!(f.time(), 0.);
        }
        let used = f.step_adaptive(1e-5, true).unwrap();
        assert_eq!(used, 1e-5);
        reference.step(used).unwrap();
        assert_eq!(f.particles(), reference.particles());
    }

    #[test]
    fn marker_estimate_and_adaptive_step_match_manual_integration() {
        let mut f = pair();
        let markers = [Marker {
            position: Vec3::Y * 0.05,
            velocity: -Vec3::Y,
            ..Marker::default()
        }];
        assert!(f.set_artificial_viscosity(Some(0.1)));
        let mut reference = f.clone();
        let limits = f.time_step_limits_with_markers(&markers).unwrap();
        let (dt, forces) = f.step_markers_adaptive(1., &markers).unwrap();
        assert_eq!(dt, limits.recommended);
        assert!(forces[0].norm() > 0.);
        assert_eq!(forces, reference.step_markers(dt, &markers).unwrap());
        assert_eq!(f.particles(), reference.particles());
    }
}
