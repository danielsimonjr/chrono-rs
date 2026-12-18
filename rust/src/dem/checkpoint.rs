//! Restart the DEM solver from the last published state. The spatial grid,
//! force accumulators and trial particles are rebuilt on the next step.

use super::{Dem, Friction};
use crate::archive::{Reader, Writer};
use crate::math::Vec3;

const TAG: [u8; 4] = *b"DEMS";
// Optional extension. Legacy records end immediately after the particles.
const FRICTION_TAG: [u8; 4] = *b"DF01";
const FRICTION: u8 = 1;
const SPINS: u8 = 2;
const PARTICLE_BYTES: usize = 6 * size_of::<f64>();

impl Dem {
    /// Save parameters, time, wall reactions and particles in stable ID order.
    /// Without friction and with zero angular velocities, the original
    /// frictionless format is preserved byte for byte.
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
        if self.spins.len() != self.particles.len() {
            return None;
        }
        let has_spins = self.spins.iter().any(|&spin| spin != Vec3::ZERO);
        if self.friction.is_some() || has_spins {
            for byte in FRICTION_TAG {
                w.u8(byte)?;
            }
            let flags =
                (u8::from(self.friction.is_some()) * FRICTION) | (u8::from(has_spins) * SPINS);
            w.u8(flags)?;
            if let Some(friction) = self.friction {
                w.f64(friction.coefficient)?;
                w.f64(friction.stiffness)?;
                w.f64(friction.damping)?;
            }
            if has_spins {
                for &spin in &self.spins {
                    w.vec3(spin)?;
                }
            }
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
        for force in &mut dem.wall_forces {
            *force = r.vec3()?;
        }
        let count = r.count(PARTICLE_BYTES)?;
        if (count == 0 || dem.time == 0.0) && dem.wall_forces.iter().any(|&f| f != Vec3::ZERO) {
            return None;
        }
        dem.particles.try_reserve_exact(count).ok()?;
        dem.spins.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            dem.add_particle(r.vec3()?, r.vec3()?)?;
        }
        if !r.done() {
            if [r.u8()?, r.u8()?, r.u8()?, r.u8()?] != FRICTION_TAG {
                return None;
            }
            let flags = r.u8()?;
            if flags == 0 || flags & !(FRICTION | SPINS) != 0 {
                return None;
            }
            if flags & FRICTION != 0
                && !dem.set_friction(Friction {
                    coefficient: r.f64()?,
                    stiffness: r.f64()?,
                    damping: r.f64()?,
                })
            {
                return None;
            }
            if flags & SPINS != 0 {
                let mut nonzero = false;
                for id in 0..count {
                    let spin = r.vec3()?;
                    nonzero |= spin != Vec3::ZERO;
                    if !dem.set_angular_velocity(id, spin) {
                        return None;
                    }
                }
                if !nonzero {
                    return None;
                }
            }
        }
        // Reactions are accumulated across contacts with signed normal
        // damping. Opposing normal terms can cancel while shear remains.
        if dem.friction.is_none() {
            for (i, force) in dem.wall_forces.iter().enumerate() {
                let axis = [Vec3::X, Vec3::Y, Vec3::Z][i / 2];
                if force.cross(axis) != Vec3::ZERO {
                    return None;
                }
            }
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

    const CONTACT: Friction = Friction {
        coefficient: 0.5,
        stiffness: 50.,
        damping: 5.,
    };

    fn legacy_particle() -> Writer {
        let mut w = Writer::new(TAG);
        for value in [1., 2., 100., 4.] {
            w.f64(value).unwrap();
        }
        w.vec3(-Vec3::Z).unwrap();
        w.vec3(-CORNER).unwrap();
        w.vec3(CORNER).unwrap();
        w.f64(0.).unwrap();
        for _ in 0..6 {
            w.vec3(Vec3::ZERO).unwrap();
        }
        w.usize(1).unwrap();
        w.vec3(Vec3::X).unwrap();
        w.vec3(Vec3::Y).unwrap();
        w
    }

    #[test]
    fn legacy_bytes_and_independent_friction_or_spin_records() {
        let legacy = legacy_particle().finish();
        let dem = Dem::from_checkpoint(&legacy).unwrap();
        assert_eq!(dem.spins, [Vec3::ZERO]);
        assert!(dem.friction.is_none());
        assert_eq!(dem.checkpoint().unwrap(), legacy);

        for friction in [false, true] {
            let mut dem = setup();
            dem.add_particle(Vec3::X, Vec3::Y).unwrap();
            if friction {
                assert!(dem.set_friction(CONTACT));
            } else {
                assert!(dem.set_angular_velocity(0, -Vec3::Z));
            }
            let bytes = dem.checkpoint().unwrap();
            assert_eq!(&bytes[..legacy.len() - 4], &legacy[..legacy.len() - 4]);
            let restored = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.spins, dem.spins);
            assert_eq!(restored.friction.is_some(), friction);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
        }
    }

    #[test]
    fn frictional_wall_reaction_and_rotating_particles_replay() {
        let mut dem = setup();
        assert!(dem.set_friction(CONTACT));
        dem.add_particle(Vec3::X * 4.25, Vec3::Y).unwrap();
        dem.add_particle(Vec3::X * 2.5, Vec3::ZERO).unwrap();
        assert!(dem.set_angular_velocity(1, Vec3::Z * 2.));
        dem.step(0.001).unwrap();
        assert_ne!(dem.wall_forces[1].y, 0.);
        let saved = dem.checkpoint().unwrap();
        let mut restored = Dem::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.wall_forces, dem.wall_forces);
        assert_eq!(restored.spins, dem.spins);
        for _ in 0..10 {
            dem.step(0.001).unwrap();
            restored.step(0.001).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    #[test]
    fn rejects_empty_partial_and_invalid_extensions() {
        for (flags, data) in [
            (0, &[][..]),
            (4, &[]),
            (FRICTION, &[-1., 1., 1.]),
            (FRICTION, &[1., 1.]),
            (SPINS, &[1., 1.]),
            (SPINS, &[0., 0., 0.]),
            (SPINS, &[1., 2., 3., 4.]),
            (FRICTION | SPINS, &[1., 2., 3.]),
        ] {
            let mut w = legacy_particle();
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(flags).unwrap();
            for &value in data {
                w.f64(value).unwrap();
            }
            assert!(Dem::from_checkpoint(&w.finish()).is_none());
        }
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
