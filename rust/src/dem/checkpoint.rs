//! Restart the DEM solver from the last published state. The spatial grid,
//! force accumulators and trial particles are rebuilt on the next step.

use super::{Contact, Dem, Friction, Material};
use crate::archive::{Reader, Writer};
use crate::math::Vec3;

const TAG: [u8; 4] = *b"DEMS";
// Optional extension. Legacy records end immediately after the particles.
const FRICTION_TAG: [u8; 4] = *b"DF01";
const FRICTION: u8 = 1;
const SPINS: u8 = 2;
const HISTORY: u8 = 4;
const ROLLING: u8 = 8;
const MATERIALS: u8 = 16;
const ATTRACTION: u8 = 32;
// Contact kind, two u32 indices and the world-space tangential displacement.
const CONTACT_BYTES: usize = 1 + 2 * 4 + 3 * 8;
const PARTICLE_BYTES: usize = 6 * size_of::<f64>();

impl Dem {
    /// Save parameters, time, wall reactions and particles in stable ID order.
    /// Multi-step friction also preserves the previous contact displacements.
    /// Rolling resistance and attraction ratios are stored only when enabled.
    /// Material mode stores sphere and wall properties independently.
    /// The default coefficient model with no friction, rolling resistance, attraction
    /// or spin preserves the original format byte for byte.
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
        if self.spins.len() != self.particles.len()
            || (self.multi_step && self.friction.is_none() && self.materials.is_none())
            || (!self.multi_step && !self.history.is_empty())
        {
            return None;
        }
        let mut flags = 0;
        if self.friction.is_some() {
            flags |= FRICTION;
        }
        if let Some((_, coefficient)) = self.materials {
            if self.friction.is_some() || self.multi_step != (coefficient > 0.) {
                return None;
            }
            flags |= MATERIALS;
        }
        if self.spins.iter().any(|&spin| spin != Vec3::ZERO) {
            flags |= SPINS;
        }
        if self.multi_step {
            flags |= HISTORY;
        }
        if self.rolling != [0.; 2] {
            flags |= ROLLING;
        }
        if self.attraction != [0.; 2] {
            flags |= ATTRACTION;
        }
        if flags != 0 {
            for byte in FRICTION_TAG {
                w.u8(byte)?;
            }
            w.u8(flags)?;
            if let Some(friction) = self.friction {
                w.f64(friction.coefficient)?;
                w.f64(friction.stiffness)?;
                w.f64(friction.damping)?;
            } else if let Some((materials, coefficient)) = self.materials {
                for material in materials {
                    w.f64(material.young)?;
                    w.f64(material.poisson)?;
                    w.f64(material.restitution)?;
                }
                w.f64(coefficient)?;
            }
            if flags & SPINS != 0 {
                for &spin in &self.spins {
                    w.vec3(spin)?;
                }
            }
            if self.multi_step {
                w.usize(self.history.len())?;
                for (contact, &displacement) in &self.history {
                    let (kind, a, b) = match contact {
                        Contact::Pair(i, j) => (0, *i, *j),
                        Contact::Wall(i, wall) => (1, *i, *wall),
                    };
                    w.u8(kind)?;
                    w.usize(a)?;
                    w.usize(b)?;
                    w.vec3(displacement)?;
                }
            }
            if flags & ROLLING != 0 {
                w.f64(self.rolling[0])?;
                w.f64(self.rolling[1])?;
            }
            if flags & ATTRACTION != 0 {
                w.f64(self.attraction[0])?;
                w.f64(self.attraction[1])?;
            }
        }
        Some(w.finish())
    }

    /// Restore a complete DEM checkpoint. Particle overlap is legal, including
    /// overlap with a wall. Signed damping or adhesion can reverse wall reactions.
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
            let multi_step = flags & HISTORY != 0;
            if flags == 0
                || flags & !(FRICTION | SPINS | HISTORY | ROLLING | MATERIALS | ATTRACTION) != 0
                || (multi_step && flags & (FRICTION | MATERIALS) == 0)
                || (flags & FRICTION != 0 && flags & MATERIALS != 0)
            {
                return None;
            }
            if flags & FRICTION != 0 {
                let friction = Friction {
                    coefficient: r.f64()?,
                    stiffness: r.f64()?,
                    damping: r.f64()?,
                };
                let valid = if multi_step {
                    dem.set_multi_step_friction(friction)
                } else {
                    dem.set_friction(friction)
                };
                if !valid {
                    return None;
                }
            } else if flags & MATERIALS != 0 {
                let mut material = || {
                    Some(Material {
                        young: r.f64()?,
                        poisson: r.f64()?,
                        restitution: r.f64()?,
                    })
                };
                let sphere = material()?;
                let wall = material()?;
                let coefficient = r.f64()?;
                // Selecting a contact model resets shear history. Restore it
                // only after validating and applying the material parameters.
                if (coefficient > 0.) != multi_step || !dem.set_materials(sphere, wall, coefficient)
                {
                    return None;
                }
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
            if multi_step {
                dem.read_history(&mut r)?;
            }
            if flags & ROLLING != 0 {
                let pair = r.f64()?;
                let wall = r.f64()?;
                if (pair == 0. && wall == 0.) || !dem.set_rolling_resistance(pair, wall) {
                    return None;
                }
            }
            if flags & ATTRACTION != 0 {
                let pair = r.f64()?;
                let wall = r.f64()?;
                if (pair == 0. && wall == 0.) || !dem.set_attraction(pair, wall) {
                    return None;
                }
            }
        }
        // Reactions are accumulated across contacts with signed normal
        // damping. Opposing normal terms can cancel while shear remains.
        if dem.friction.is_none() && dem.materials.is_none() {
            for (i, force) in dem.wall_forces.iter().enumerate() {
                let axis = [Vec3::X, Vec3::Y, Vec3::Z][i / 2];
                if force.cross(axis) != Vec3::ZERO {
                    return None;
                }
            }
        }
        r.done().then_some(dem)
    }

    fn read_history(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let count = r.count(CONTACT_BYTES)?;
        let n = self.particles.len();
        // At most n(n-1)/2 particle pairs and six wall contacts per particle.
        // Archive counts are u32. Widen before multiplying on wasm32.
        let particles = n as u64;
        let limit = particles * particles.saturating_sub(1) / 2 + 6 * particles;
        if count as u64 > limit || (self.time == 0. && count != 0) {
            return None;
        }
        for _ in 0..count {
            let kind = r.u8()?;
            let a = r.usize()?;
            let b = r.usize()?;
            let contact = match kind {
                0 if a < b && b < n => Contact::Pair(a, b),
                1 if a < n && b < self.wall_forces.len() => Contact::Wall(a, b),
                _ => return None,
            };
            // Require the writer's strict BTreeMap order, including across
            // contact kinds. Geometry may already have separated this step.
            if self
                .history
                .last_key_value()
                .is_some_and(|(last, _)| last >= &contact)
            {
                return None;
            }
            self.history.insert(contact, r.vec3()?);
        }
        Some(())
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
        legacy(1, 0.)
    }

    fn legacy(count: usize, time: f64) -> Writer {
        let mut w = Writer::new(TAG);
        for value in [1., 2., 100., 4.] {
            w.f64(value).unwrap();
        }
        w.vec3(-Vec3::Z).unwrap();
        w.vec3(-CORNER).unwrap();
        w.vec3(CORNER).unwrap();
        w.f64(time).unwrap();
        for _ in 0..6 {
            w.vec3(Vec3::ZERO).unwrap();
        }
        w.usize(count).unwrap();
        for i in 0..count {
            w.vec3(Vec3::X * (1. - 3. * i as f64)).unwrap();
            w.vec3(Vec3::Y).unwrap();
        }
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

    const SPHERE: Material = Material {
        young: 1e5,
        poisson: 0.25,
        restitution: 0.8,
    };
    const WALL: Material = Material {
        young: 2e5,
        poisson: 0.3,
        restitution: 0.9,
    };

    #[test]
    fn material_mode_replays_with_and_without_friction() {
        for coefficient in [0., 0.45] {
            let mut dem = setup();
            assert!(dem.set_materials(SPHERE, WALL, coefficient));
            assert!(dem.set_rolling_resistance(0.02, 0.03));
            dem.add_particle(Vec3::X * 4.05, Vec3::Y).unwrap();
            dem.add_particle(Vec3::X * 2.1, Vec3::ZERO).unwrap();
            dem.step(1e-5).unwrap();
            let bytes = dem.checkpoint().unwrap();
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert!(restored.friction.is_none());
            let ([sphere, wall], mu) = restored.materials.unwrap();
            assert_eq!(
                (sphere.young, wall.young, mu),
                (SPHERE.young, WALL.young, coefficient)
            );
            assert_eq!(restored.multi_step, coefficient > 0.);
            assert_eq!(restored.history, dem.history);
            assert_eq!(restored.history.is_empty(), coefficient == 0.);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            for _ in 0..4 {
                dem.step(1e-5).unwrap();
                restored.step(1e-5).unwrap();
                assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
            }
        }
    }

    #[test]
    fn changing_to_frictionless_material_preserves_last_shear_reaction() {
        let mut dem = setup();
        assert!(dem.set_friction(CONTACT));
        dem.add_particle(Vec3::X * 4.25, Vec3::Y).unwrap();
        dem.step(0.001).unwrap();
        assert_ne!(dem.wall_forces[1].y, 0.);
        assert!(dem.set_materials(SPHERE, WALL, 0.));
        let restored = Dem::from_checkpoint(&dem.checkpoint().unwrap()).unwrap();
        assert_eq!(restored.wall_forces, dem.wall_forces);
    }

    #[test]
    fn rejects_conflicting_material_flags_and_invalid_values() {
        let record = |flags, young, poisson, mu| {
            let mut w = legacy_particle();
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(flags).unwrap();
            for x in [young, 0.25, 0.8, 2e5, poisson, 0.9, mu] {
                w.f64(x).unwrap();
            }
            if flags & HISTORY != 0 {
                w.usize(0).unwrap();
            }
            w.finish()
        };
        let valid = record(MATERIALS, 1e5, 0.3, 0.);
        assert_eq!(
            Dem::from_checkpoint(&valid).unwrap().checkpoint().unwrap(),
            valid
        );
        for bytes in [
            record(MATERIALS | FRICTION, 1e5, 0.3, 0.),
            record(MATERIALS | HISTORY, 1e5, 0.3, 0.),
            record(MATERIALS, 1e5, 0.3, 0.5),
            record(MATERIALS, 1e5, 0.3, -1.),
            record(MATERIALS, 0., 0.3, 0.),
            record(MATERIALS, 1e5, 2., 0.),
        ] {
            assert!(Dem::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn rolling_only_extension_can_be_removed_without_changing_legacy_bytes() {
        let legacy = legacy_particle().finish();
        for [pair, wall] in [[0.12, 0.], [0., 0.34]] {
            let mut dem = Dem::from_checkpoint(&legacy).unwrap();
            assert!(dem.set_rolling_resistance(pair, wall));
            let bytes = dem.checkpoint().unwrap();
            assert_eq!(&bytes[legacy.len() - 4..legacy.len() + 1], b"DF01\x08");
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert!(restored.friction.is_none());
            assert_eq!(restored.rolling, [pair, wall]);
            assert!(restored.set_rolling_resistance(0., 0.));
            assert_eq!(restored.checkpoint().unwrap(), legacy);
        }
    }

    #[test]
    fn attraction_extension_is_optional_and_changes_are_atomic() {
        let legacy = legacy_particle().finish();
        for [pair, wall] in [[2., 0.], [0., 3.], [2., 3.]] {
            let mut dem = Dem::from_checkpoint(&legacy).unwrap();
            assert!(dem.set_attraction(pair, wall));
            let bytes = dem.checkpoint().unwrap();
            assert_eq!(&bytes[legacy.len() - 4..legacy.len() + 1], b"DF01\x20");
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.attraction, [pair, wall]);
            for invalid in [-1., f64::INFINITY, f64::NAN] {
                assert!(!restored.set_attraction(invalid, 0.));
                assert!(!restored.set_attraction(0., invalid));
            }
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            assert!(restored.set_attraction(0., 0.));
            assert_eq!(restored.checkpoint().unwrap(), legacy);
        }
    }

    #[test]
    fn attraction_replays_with_material_friction_and_rolling() {
        let mut dem = setup();
        assert!(dem.set_materials(SPHERE, WALL, 0.4));
        assert!(dem.set_rolling_resistance(0.02, 0.03));
        dem.add_particle(Vec3::X * 4.05, Vec3::Y).unwrap();
        dem.add_particle(Vec3::X * 2.1, Vec3::ZERO).unwrap();
        assert!(dem.set_angular_velocity(0, Vec3::Z));
        let mut plain = dem.clone();
        assert!(dem.set_attraction(2., 3.));
        let dt = 1e-5;
        dem.step(dt).unwrap();
        plain.step(dt).unwrap();
        // Particle 1 is pulled towards particle 0. The upper wall
        // reaction drops by three weights. Neither changes contact torque.
        let change = dem.particles()[1].velocity - plain.particles()[1].velocity;
        assert!((change - 2. * dt * Vec3::X).norm() < 1e-12);
        assert!((dem.wall_forces()[1] - plain.wall_forces()[1] + 6. * Vec3::X).norm() < 1e-12);
        assert_eq!(dem.spins, plain.spins);
        assert_eq!(dem.history, plain.history);
        let saved = dem.checkpoint().unwrap();
        let mut copy = Dem::from_checkpoint(&saved).unwrap();
        for _ in 0..5 {
            dem.step(dt).unwrap();
            copy.step(dt).unwrap();
            assert_eq!(copy.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    #[test]
    fn rolling_replays_with_and_without_tangential_history() {
        for history in [false, true] {
            let mut dem = setup();
            if history {
                assert!(dem.set_multi_step_friction(CONTACT));
            }
            assert!(dem.set_rolling_resistance(0.02, 0.03));
            dem.add_particle(Vec3::X * 4.25, Vec3::Y).unwrap();
            dem.add_particle(Vec3::X * 2.5, Vec3::ZERO).unwrap();
            assert!(dem.set_angular_velocity(0, Vec3::Z));
            dem.step(0.001).unwrap();
            let bytes = dem.checkpoint().unwrap();
            let mut restored = Dem::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.rolling, [0.02, 0.03]);
            assert_eq!(restored.multi_step, history);
            assert_eq!(!restored.history.is_empty(), history);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            for _ in 0..5 {
                dem.step(0.001).unwrap();
                restored.step(0.001).unwrap();
                assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
            }
        }
    }

    #[test]
    fn multi_step_replays_particle_and_wall_contacts() {
        let mut dem = setup();
        assert!(dem.set_multi_step_friction(CONTACT));
        let initial = dem.checkpoint().unwrap();
        let mut dem = Dem::from_checkpoint(&initial).unwrap();
        assert!(dem.multi_step);
        assert!(dem.history.is_empty());
        dem.add_particle(Vec3::X * 4.25, Vec3::Y * 0.1).unwrap();
        dem.add_particle(Vec3::X * 2.5, Vec3::ZERO).unwrap();
        dem.step(0.001).unwrap();
        assert_ne!(dem.history[&Contact::Pair(0, 1)], Vec3::ZERO);
        assert_ne!(dem.history[&Contact::Wall(0, 1)], Vec3::ZERO);
        let saved = dem.checkpoint().unwrap();
        let mut restored = Dem::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.history, dem.history);
        assert_eq!(restored.checkpoint().unwrap(), saved);
        for _ in 0..10 {
            dem.step(0.001).unwrap();
            restored.step(0.001).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), dem.checkpoint().unwrap());
        }
    }

    #[test]
    fn history_accepts_separated_contacts_and_rejects_invalid_records() {
        let archive = |stiffness, count, keys: &[(u8, usize, usize)]| {
            let mut w = legacy(2, 1.);
            for byte in FRICTION_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(FRICTION | HISTORY).unwrap();
            for value in [0., stiffness, 1.] {
                w.f64(value).unwrap();
            }
            w.usize(count).unwrap();
            for &(kind, a, b) in keys {
                w.u8(kind).unwrap();
                w.usize(a).unwrap();
                w.usize(b).unwrap();
                w.vec3(Vec3::ZERO).unwrap();
            }
            w.finish()
        };
        let pair = (0, 0, 1);
        let wall = (1, 1, 5);
        let bytes = archive(1., 2, &[pair, wall]);
        let restored = Dem::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.history.len(), 2);
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        for bytes in [
            archive(0., 0, &[]),
            archive(1., u32::MAX as usize, &[]),
            archive(1., 1, &[]),
            archive(1., 1, &[(0, 0, 0)]),
            archive(1., 1, &[(0, 1, 0)]),
            archive(1., 1, &[(0, 0, 2)]),
            archive(1., 1, &[(1, 2, 0)]),
            archive(1., 1, &[(1, 0, 6)]),
            archive(1., 1, &[(2, 0, 1)]),
            archive(1., 2, &[pair, pair]),
            archive(1., 2, &[wall, pair]),
        ] {
            assert!(Dem::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn rejects_empty_partial_and_invalid_extensions() {
        for (flags, data) in [
            (0, &[][..]),
            (HISTORY, &[]),
            (64, &[]),
            (ATTRACTION, &[]),
            (ATTRACTION, &[1.]),
            (ATTRACTION, &[0., 0.]),
            (ATTRACTION, &[-1., 0.]),
            (ATTRACTION, &[0., -1.]),
            (ATTRACTION, &[0., 1., 2.]),
            (MATERIALS, &[]),
            (ROLLING, &[]),
            (ROLLING, &[0.1]),
            (ROLLING, &[0., 0.]),
            (ROLLING, &[-0.1, 0.]),
            (ROLLING, &[0., -0.1]),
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
