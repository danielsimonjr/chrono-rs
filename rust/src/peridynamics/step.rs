//! Transactional explicit and implicit advancement of a particle system.
use super::*;

impl System {
    /// Advance by `dt` seconds and return the number of newly broken bonds.
    /// Supply either no external loads or one world-space force (N) per node.
    /// Gravity is applied separately. Explicit micro-brittle bonds contribute one final force
    /// before breaking. Implicit damage changes the current constraint:
    /// fractured bonds carry only compression and broken bonds are omitted.
    ///
    /// Failed steps preserve all positions, velocities, fracture and boundary
    /// flags, and the clock.
    pub fn step(&mut self, dt: f64, loads: &[Vec3]) -> Result<usize, Error> {
        if !dt.is_finite()
            || dt <= 0.
            || (!loads.is_empty() && loads.len() != self.nodes.len())
            || !loads.iter().all(|f| f.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::NumericalFailure);
        }

        let response = &self.response;
        let Motion {
            nodes: mut next,
            impacts,
            obstacles,
        } = if self.implicit.is_some() || self.contact.is_some() {
            implicit::advance(self, self.implicit, dt, loads)?
        } else {
            Motion {
                nodes: self.explicit_motion(dt, loads)?,
                impacts: Vec::new(),
                obstacles: Vec::new(),
            }
        };
        let accelerations: Vec<Vec3> = next
            .iter()
            .zip(&self.nodes)
            .map(|(new, old)| (new.velocity - old.velocity) / dt)
            .collect();
        if accelerations.iter().any(|a| !a.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        let colliding = self.sync_collision_models();
        let grown = self.grown_leaks();
        let leaks = std::mem::replace(&mut self.leaks, grown);
        for &index in &response.fractures {
            self.bonds[index].fractured = true;
        }
        for &index in &response.breaks {
            let bond = &mut self.bonds[index];
            bond.broken = true;
            next[bond.a].boundary = true;
            next[bond.b].boundary = true;
        }
        // Validate forces and energy before accepting motion or damage.
        // Cache the endpoint response for the next step and state queries.
        std::mem::swap(&mut self.nodes, &mut next);
        let endpoint = match forces::evaluate(self) {
            Ok(value) => value,
            Err(error) => {
                self.nodes = next;
                self.leaks = leaks;
                for &index in &response.fractures {
                    self.bonds[index].fractured = false;
                }
                for &index in &response.breaks {
                    self.bonds[index].broken = false;
                }
                return Err(error);
            }
        };
        if !response.fractures.is_empty() {
            self.damage.first_fracture_time.get_or_insert(time);
            self.damage.fractured += response.fractures.len();
            self.damage.intact -= response.fractures.len();
        }
        let count = response.breaks.len();
        if count > 0 {
            self.damage.first_break_time.get_or_insert(time);
            self.damage.broken += count;
        }
        self.obstacles = obstacles;
        self.impacts = impacts;
        self.accelerations = accelerations;
        self.colliding = colliding;
        let last = std::mem::replace(&mut self.response, endpoint);
        self.fresh_breaks = last.breaks;
        self.fresh_fractures = last.fractures;
        self.applied = last.forces;
        self.time = time;
        Ok(count)
    }

    fn explicit_motion(&self, dt: f64, loads: &[Vec3]) -> Result<Vec<Node>, Error> {
        let mut next = self.nodes.clone();
        for (i, node) in next.iter_mut().enumerate() {
            if node.fixed {
                node.velocity = Vec3::ZERO;
                continue;
            }
            let mass = self.node_mass(i);
            if !mass.is_finite() || mass <= 0. {
                return Err(Error::NumericalFailure);
            }
            let force = self.response.forces[i] + loads.get(i).copied().unwrap_or(Vec3::ZERO);
            node.velocity += (self.gravity + force / mass) * dt;
            node.position += node.velocity * dt;
            if !node.velocity.is_finite() || !node.position.is_finite() {
                return Err(Error::NumericalFailure);
            }
        }

        Ok(next)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture() -> System {
        let node = |x: f64| Node {
            position: Vec3::X * x,
            velocity: Vec3::ZERO,
            volume: 1.,
            fixed: false,
            boundary: false,
        };
        let mut nodes = vec![node(0.), node(1.), node(4.), node(5.)];
        nodes[0].fixed = true;
        let material = Material {
            young: 1.,
            density: 2.,
            damping: 0.,
            max_stretch: 0.25,
        };
        let mut model = System::new(nodes, material, 1., Vec3::ZERO).unwrap();
        model.nodes[1].position = Vec3::X * 1.5;
        model.response = forces::evaluate(&model).unwrap();
        model
    }

    #[test]
    fn invalid_inputs_and_overflow_leave_system_unchanged() {
        let mut model = fixture();
        let before = model.clone();
        assert_eq!(model.step(0., &[]), Err(Error::InvalidInput));
        assert_eq!(model.step(1., &[Vec3::ZERO]), Err(Error::InvalidInput));
        let mut loads = [Vec3::ZERO; 4];
        loads[0].z = f64::NAN;
        assert_eq!(model.step(1., &loads), Err(Error::InvalidInput));
        assert_eq!(model.step(f64::MAX, &[]), Err(Error::NumericalFailure));
        assert_eq!(model, before);
        // Finite endpoint coordinates, but overflowing elastic energy.
        loads[0] = Vec3::ZERO;
        loads[3] = Vec3::X * 1e200;
        assert_eq!(model.step(1., &loads), Err(Error::NumericalFailure));
        assert_eq!(model, before);
    }

    #[test]
    fn fracture_force_is_used_once_and_boundary_follows_both_endpoints() {
        let mut model = fixture();
        model.gravity = -Vec3::Z;
        let force = model.response().forces[1];
        assert!(force.x < 0.);
        let mut loads = [Vec3::ZERO; 4];
        loads[1] = Vec3::Y * 4.;
        let velocity = ((force + loads[1]) / 2. - Vec3::Z) * 0.25;
        assert_eq!(model.step(0.25, &loads), Ok(1));
        assert_eq!(model.nodes[0].position, Vec3::ZERO);
        assert_eq!(model.nodes[1].velocity, velocity);
        assert_eq!(model.nodes[1].position, Vec3::X * 1.5 + velocity * 0.25);
        assert!(model.nodes[0].boundary && model.nodes[1].boundary);
        assert!(!model.nodes[2].boundary && !model.nodes[3].boundary);
        assert_eq!(model.step(0.25, &[]), Ok(0));
        assert_eq!(model.nodes[1].velocity, velocity - Vec3::Z * 0.25);
        assert_eq!(model.time, 0.5);
    }

    #[test]
    fn surviving_collapse_rolls_back_motion_and_pending_break() {
        let mut model = fixture();
        model.nodes[3].velocity = -Vec3::X;
        assert_eq!(model.step(1., &[]), Err(Error::NumericalFailure));
        assert_eq!(model.time, 0.);
        assert_eq!(model.nodes[1].position, Vec3::X * 1.5);
        assert_eq!(model.nodes[1].velocity, Vec3::ZERO);
        assert!(!model.bonds[0].broken);
        assert!(model.nodes.iter().all(|node| !node.boundary));
        // The first bond also reaches zero length but no longer survives.
        model.nodes[3].velocity = Vec3::ZERO;
        assert_eq!(model.step(1., &[]), Ok(1));
        assert_eq!(model.nodes[1].position, model.nodes[0].position);
        assert!(model.response().fractures.is_empty());
    }
}
