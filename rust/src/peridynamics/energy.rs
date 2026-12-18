//! Mechanical energy of a peridynamic solid and its rigid obstacles.
use super::*;

// Neumaier summation preserves small terms even when a later contribution
// cancels a much larger running total (notably for gravitational energy).
#[derive(Default)]
struct Sum {
    value: f64,
    correction: f64,
}

impl Sum {
    fn add(&mut self, x: f64) {
        let next = self.value + x;
        self.correction += if self.value.abs() >= x.abs() {
            (self.value - next) + x
        } else {
            (x - next) + self.value
        };
        self.value = next;
    }

    fn kinetic(&mut self, mass: f64, velocity: Vec3) {
        for speed in [velocity.x, velocity.y, velocity.z] {
            self.add(0.5 * mass * speed * speed);
        }
    }

    fn gravity(&mut self, mass: f64, g: Vec3, position: Vec3) {
        self.add(-g.x * position.x * mass);
        self.add(-g.y * position.y * mass);
        self.add(-g.z * position.z * mass);
    }

    fn result(&self) -> Result<f64, Error> {
        let result = self.value + self.correction;
        if result.is_finite() {
            Ok(result)
        } else {
            Err(Error::NumericalFailure)
        }
    }
}

impl System {
    /// Current mechanical energy in joules. Gravitational potential is zero
    /// at the world origin. Fixed nodes contribute a constant potential.
    /// Fixed boxes have no mass. Dissipated energy and external work are
    /// excluded, and the bond energy uses the current damage state.
    pub fn energy(&self) -> Result<Energy, Error> {
        let mut translation = Sum::default();
        let mut rotation = Sum::default();
        let mut potential = Sum::default();
        for node in &self.nodes {
            let mass = node.volume * self.material.density;
            translation.kinetic(mass, node.velocity);
            potential.gravity(mass, self.gravity, node.position);
        }
        for &obstacle in &self.obstacles {
            if let Obstacle::Sphere {
                mass,
                position,
                velocity,
                spin,
                radius,
            } = obstacle
            {
                translation.kinetic(mass, velocity);
                rotation.kinetic(0.4 * mass * radius * radius, spin);
                potential.gravity(mass, self.gravity, position);
            }
        }
        let elastic = self.response.elastic_energy;
        let mut total = Sum::default();
        total.add(elastic);
        // Keep the corrections through the final sum in case the component
        // totals also nearly cancel.
        for part in [&translation, &rotation, &potential] {
            total.add(part.value);
            total.add(part.correction);
        }
        Ok(Energy {
            translation: translation.result()?,
            rotation: rotation.result()?,
            potential: potential.result()?,
            elastic,
            total: total.result()?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn node(position: Vec3, velocity: Vec3) -> Node {
        Node {
            position,
            velocity,
            volume: 1.,
            fixed: false,
            boundary: false,
        }
    }
    fn model(nodes: Vec<Node>, gravity: Vec3) -> System {
        System::new(
            nodes,
            Material {
                young: 10.,
                density: 2.,
                damping: 0.,
                max_stretch: 0.1,
            },
            1.,
            gravity,
        )
        .unwrap()
    }

    #[test]
    fn includes_sphere_spin_and_gravity_but_ignores_fixed_boxes() {
        let mut fixed = node(2. * Vec3::Z, 7. * Vec3::X);
        fixed.fixed = true;
        let mut system = model(
            vec![fixed, node(Vec3::X + 2. * Vec3::Z, Vec3::X)],
            -8. * Vec3::Z,
        );
        system
            .set_contact(
                Contact {
                    radius: 0.5,
                    material: crate::physics::Nsc::default(),
                },
                &[],
            )
            .unwrap();
        system
            .set_obstacles(vec![
                Obstacle::Sphere {
                    position: 4. * Vec3::Z,
                    velocity: 3. * Vec3::Y,
                    spin: 2. * Vec3::Z,
                    radius: 0.5,
                    mass: 5.,
                },
                Obstacle::Box {
                    position: 30. * Vec3::Z,
                    lengths: Vec3::new(1., 1., 1.),
                    rotation: crate::math::Quat::IDENTITY,
                },
            ])
            .unwrap();
        let energy = system.energy().unwrap();
        assert_eq!(energy.translation, 23.5);
        assert_eq!(energy.rotation, 1.);
        assert_eq!(energy.potential, 224.);
        assert_eq!(energy.elastic, 0.);
        assert_eq!(energy.total, 248.5);
    }

    #[test]
    fn stored_bond_energy_tracks_the_accepted_fracture_state() {
        let mut fixed = node(Vec3::ZERO, Vec3::ZERO);
        fixed.fixed = true;
        let mut system = model(vec![fixed, node(Vec3::X, Vec3::X)], Vec3::ZERO);
        assert_eq!(system.step(0.125, &[]).unwrap(), 0);
        let loaded = system.energy().unwrap();
        // Before the next step breaks the bond, k=60 and extension=1/8.
        assert_eq!(loaded.elastic, 0.46875);
        assert_eq!(loaded.total, 1.46875);
        assert_eq!(system.step(0.01, &[]).unwrap(), 1);
        let broken = system.energy().unwrap();
        assert_eq!(broken.elastic, 0.);
        assert_eq!(broken.total, broken.translation);
    }

    #[test]
    fn opposing_potentials_preserve_small_terms_and_overflow_is_reported() {
        let nodes = [1e20, 1., -1e20].map(|z| node(z * Vec3::Z, Vec3::ZERO));
        let system = model(nodes.to_vec(), -Vec3::Z);
        assert_eq!(system.energy().unwrap().total, 2.);
        let fast = model(vec![node(Vec3::ZERO, f64::MAX * Vec3::X)], Vec3::ZERO);
        assert!(matches!(fast.energy(), Err(Error::NumericalFailure)));
    }
}
