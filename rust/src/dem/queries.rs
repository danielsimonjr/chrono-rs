//! Occupancy queries of `ChSystemDem`: `GetMaxParticleZ` and
//! `GetNumParticleAboveZ` with their X counterpart, on the f64 positions of
//! the CPU solver. [SimulationUnits](super::units::SimulationUnits) gives the
//! same queries on the integer positions of the C++ solver.
use super::Dem;

impl Dem {
    /// Largest translational grain speed in m/s, including fixed grains with
    /// prescribed velocities. Like `compute_absv` and `get_max_vel`, this
    /// ignores angular velocity. The CPU solver stores velocities in f64.
    /// Returns `None` without grains (the C++ query returns NaN without launching a kernel)
    /// or when the maximum cannot be represented as a finite speed.
    pub fn max_particle_speed(&self) -> Option<f64> {
        let speed = self
            .particles
            .iter()
            .map(|p| p.velocity.norm())
            .reduce(f64::max)?;
        speed.is_finite().then_some(speed)
    }

    /// The lowest and highest grain centre along an axis (0 is X), in m.
    /// Returns `None` without grains, where C++ stops with an error, or for
    /// an axis above 2.
    pub fn particle_range(&self, axis: usize) -> Option<[f64; 2]> {
        if axis > 2 {
            return None;
        }
        let mut range: Option<[f64; 2]> = None;
        for p in &self.particles {
            let x = p.position[axis];
            let [low, high] = range.unwrap_or([x, x]);
            range = Some([low.min(x), high.max(x)]);
        }
        range
    }

    /// `GetNumContacts`: the grain pairs that touched in the last step, pairs
    /// of two fixed grains excluded. The C++ solver counts its partner lists,
    /// which it fills only with friction. Zero before the first step and
    /// after a checkpoint is loaded.
    pub fn contact_count(&self) -> usize {
        self.pair_contacts
    }

    /// The grains whose centre lies at or above `value` (m) along an axis.
    /// Returns `None` without grains, for an axis above 2 or a NaN value.
    pub fn count_at_or_above(&self, axis: usize, value: f64) -> Option<usize> {
        if axis > 2 || value.is_nan() || self.particles.is_empty() {
            return None;
        }
        Some(
            self.particles
                .iter()
                .filter(|p| p.position[axis] >= value)
                .count(),
        )
    }
}

#[cfg(test)]
mod tests {
    use crate::{dem::Dem, math::Vec3};

    #[test]
    fn ranges_and_counts_include_the_threshold() {
        let corner = Vec3::new(1., 1., 1.);
        let mut d = Dem::new(0.05, 0.1, 1e4, 0., Vec3::ZERO, -corner, corner).unwrap();
        assert_eq!(d.particle_range(2), None);
        assert_eq!(d.count_at_or_above(2, 0.), None);
        for z in [-0.5, 0.25, 0.75] {
            d.add_particle(Vec3::new(-z, 0., z), Vec3::ZERO).unwrap();
        }
        assert_eq!(d.particle_range(2), Some([-0.5, 0.75]));
        assert_eq!(d.particle_range(0), Some([-0.75, 0.5]));
        assert_eq!(d.count_at_or_above(2, 0.25), Some(2));
        assert_eq!(d.count_at_or_above(2, 0.2500001), Some(1));
        assert_eq!(d.count_at_or_above(0, -0.75), Some(3));
        assert_eq!(d.count_at_or_above(3, 0.), None);
        assert_eq!(d.count_at_or_above(2, f64::NAN), None);
        assert_eq!(d.particle_range(3), None);
    }

    #[test]
    fn contacts_count_touching_pairs_of_the_last_step() {
        let corner = Vec3::new(1., 1., 1.);
        let mut d = Dem::new(0.05, 0.1, 1e4, 0., Vec3::ZERO, -corner, corner).unwrap();
        for x in [0., 0.09, 0.18, 0.5] {
            d.add_particle(Vec3::new(x, 0., 0.), Vec3::ZERO).unwrap();
        }
        assert_eq!(d.contact_count(), 0);
        d.step(1e-4).unwrap();
        assert_eq!(d.contact_count(), 2);
        // Two fixed grains do not interact.
        assert!(d.set_fixed(0, true) && d.set_fixed(1, true));
        d.step(1e-4).unwrap();
        assert_eq!(d.contact_count(), 1);
    }
}
