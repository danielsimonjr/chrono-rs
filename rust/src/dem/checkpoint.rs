//! Restart the DEM solver from the last published state. The spatial grid,
//! force accumulators and trial particles are rebuilt on the next step.

use super::Dem;
use crate::archive::{Reader, Writer};
use crate::math::Vec3;

const TAG: [u8; 4] = *b"DEMS";
const PARTICLE_BYTES: usize = 6 * size_of::<f64>();

impl Dem {
    /// Save parameters, time, wall reactions and particles in stable ID order.
    pub fn checkpoint(&self) -> Option<Vec<u8>> {
        let mut w = Writer::new(TAG);
        w.f64(self.radius)?;
        w.f64(self.mass)?;
        w.f64(self.stiffness)?;
        w.f64(self.damping)?;
        w.vec3(self.gravity)?;
        w.vec3(self.min)?;
        w.vec3(self.max)?;
        w.f64(self.time)?;
        for force in self.wall_forces {
            w.vec3(force)?;
        }
        w.usize(self.particles.len())?;
        for p in &self.particles {
            w.vec3(p.position)?;
            w.vec3(p.velocity)?;
        }
        Some(w.finish())
    }

    /// Restore a complete DEM checkpoint. Particle overlap is legal, including
    /// overlap with a wall. Wall reactions can reverse under signed damping.
    pub fn from_checkpoint(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, TAG)?;
        let mut dem = Self::new(
            r.f64()?,
            r.f64()?,
            r.f64()?,
            r.f64()?,
            r.vec3()?,
            r.vec3()?,
            r.vec3()?,
        )?;
        dem.time = r.f64()?;
        if dem.time < 0.0 {
            return None;
        }
        for (i, force) in dem.wall_forces.iter_mut().enumerate() {
            *force = r.vec3()?;
            // Each frictionless wall can exert only a normal reaction.
            let axis = [Vec3::X, Vec3::Y, Vec3::Z][i / 2];
            if force.cross(axis) != Vec3::ZERO {
                return None;
            }
        }
        let count = r.count(PARTICLE_BYTES)?;
        if (count == 0 || dem.time == 0.0) && dem.wall_forces.iter().any(|&f| f != Vec3::ZERO) {
            return None;
        }
        dem.particles.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            dem.add_particle(r.vec3()?, r.vec3()?)?;
        }
        r.done().then_some(dem)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CORNER: Vec3 = Vec3::new(5., 5., 5.);

    fn setup() -> Dem {
        Dem::new(1., 2., 100., 4., -Vec3::Z, -CORNER, CORNER).unwrap()
    }

    #[test]
    fn resumes_particle_contacts_and_signed_wall_reactions() {
        let mut original = setup();
        original
            .add_particle(Vec3::X * 4.25, -4. * Vec3::X)
            .unwrap();
        original.add_particle(Vec3::X * 2.5, Vec3::Y).unwrap();
        original
            .add_particle(Vec3::new(-4.25, 4.25, -4.25), Vec3::ZERO)
            .unwrap();
        original.step(0.001).unwrap();
        assert_eq!(original.wall_forces()[1], -3.5 * Vec3::X);

        let bytes = original.checkpoint().unwrap();
        let mut restored = Dem::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.time(), original.time());
        assert_eq!(restored.wall_forces(), original.wall_forces());
        assert_eq!(restored.particles(), original.particles());
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        for _ in 0..20 {
            original.step(0.001).unwrap();
            restored.step(0.001).unwrap();
        }
        assert_eq!(restored.checkpoint(), original.checkpoint());
    }

    #[test]
    fn empty_and_failed_steps_have_no_trial_state() {
        let mut dem = setup();
        let empty = dem.checkpoint().unwrap();
        assert_eq!(Dem::from_checkpoint(&empty).unwrap().particles().len(), 0);
        dem.add_particle(Vec3::ZERO, Vec3::X * 10.).unwrap();
        let before = dem.checkpoint().unwrap();
        assert!(dem.step(f64::MAX).is_err());
        assert_eq!(dem.checkpoint().unwrap(), before);
    }

    #[test]
    fn rejects_corrupt_records_and_invalid_parameters() {
        let mut dem = setup();
        dem.add_particle(Vec3::ZERO, Vec3::X).unwrap();
        let mut bytes = dem.checkpoint().unwrap();
        for end in 0..bytes.len() {
            assert!(Dem::from_checkpoint(&bytes[..end]).is_none());
        }
        bytes.push(0);
        assert!(Dem::from_checkpoint(&bytes).is_none());
        bytes.pop();
        bytes[0] ^= 1;
        assert!(Dem::from_checkpoint(&bytes).is_none());

        // Write syntactically complete records with impossible physical states.
        dem.time = -1.;
        assert!(Dem::from_checkpoint(&dem.checkpoint().unwrap()).is_none());
        dem.time = 0.;
        dem.wall_forces[0] = Vec3::X;
        assert!(Dem::from_checkpoint(&dem.checkpoint().unwrap()).is_none());
        dem.time = 1.;
        dem.wall_forces[0] = Vec3::Z;
        assert!(Dem::from_checkpoint(&dem.checkpoint().unwrap()).is_none());
        dem.wall_forces[0] = Vec3::ZERO;
        dem.radius = 0.;
        assert!(Dem::from_checkpoint(&dem.checkpoint().unwrap()).is_none());
    }
}
