//! Explicit two-way coupling of a rigid system and equal-mass SPH particles.
//! Boundary markers are attached in body-local coordinates. Their reaction
//! forces act at the attachment points, including the associated torque.
use crate::{
    bce::MAX_MARKERS,
    fluid::{self, Fluid, Integrator, Marker},
    math::Vec3,
    physics::{self, System},
};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidAttachment,
    ClockMismatch,
    Fluid(fluid::Error),
    Rigid(physics::Error),
}

#[derive(Clone, Copy, Default, Debug)]
pub struct Load {
    pub force: Vec3,
    pub torque: Vec3,
}

#[derive(Clone, Debug, Default)]
struct Boundary {
    points: Vec<Vec3>,
    acceleration: Vec3,
    angular_acceleration: Vec3,
    load: Load,
}

#[derive(Clone, Debug, Default)]
pub struct Coupling {
    boundaries: BTreeMap<usize, Boundary>,
    markers: Vec<Marker>,
    arms: Vec<Vec3>,
}

impl Coupling {
    /// Use a fixed body to model a stationary wall. Points must be finite.
    /// All bodies together hold at most [MAX_MARKERS] markers.
    pub fn attach(&mut self, system: &System, id: usize, points: &[Vec3]) -> Result<(), Error> {
        let held: usize = self.boundaries.values().map(|b| b.points.len()).sum();
        if system.body(id).is_none()
            || points.is_empty()
            || points.len() > MAX_MARKERS - held
            || points.iter().any(|p| !p.is_finite())
        {
            return Err(Error::InvalidAttachment);
        }
        let mut new = None;
        let list = match self.boundaries.get_mut(&id) {
            Some(boundary) => &mut boundary.points,
            None => &mut new.insert(Boundary::default()).points,
        };
        list.try_reserve(points.len())
            .map_err(|_| Error::InvalidAttachment)?;
        list.extend_from_slice(points);
        if let Some(boundary) = new {
            self.boundaries.insert(id, boundary);
        }
        Ok(())
    }

    /// Resultant world-space fluid force and torque about the body center
    /// during the most recent successful step. Initially zero.
    pub fn load(&self, id: usize) -> Option<Load> {
        self.boundaries.get(&id).map(|b| b.load)
    }

    /// Use previous-step accelerations for the Adami pressure extrapolation.
    /// Integrate fluid and rigid bodies on a common clock, rolling both back
    /// if either update fails. Keep the same systems attached between calls.
    pub fn step(&mut self, fluid: &mut Fluid, system: &mut System, dt: f64) -> Result<(), Error> {
        self.advance(fluid, system, dt, false, Integrator::Midpoint)
            .map(|_| ())
    }

    /// Recompute particle densities and pressures using the attached
    /// boundary markers. Neither clock advances.
    pub fn reinitialize_density(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
        method: fluid::DensityMethod,
    ) -> Result<usize, Error> {
        self.prepare(fluid, system)?;
        fluid
            .reinitialize_density_with_markers(method, &self.markers)
            .map_err(Error::Fluid)
    }

    /// Evaluate particle diagnostics with the current boundary kinematics.
    /// The last accepted interface loads are unchanged.
    pub fn fluid_diagnostics(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
        spacing: f64,
        threshold: f64,
    ) -> Result<Vec<fluid::Diagnostic>, Error> {
        self.prepare(fluid, system)?;
        fluid
            .diagnostics_with_markers(spacing, threshold, &self.markers)
            .map_err(Error::Fluid)
    }

    /// Estimate the fluid limits with the current moving boundary markers.
    /// This does not advance either system or bound the rigid system's step.
    pub fn fluid_time_step_limits(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
    ) -> Result<fluid::StepLimits, Error> {
        self.prepare(fluid, system)?;
        fluid
            .time_step_limits_with_markers(&self.markers)
            .map_err(Error::Fluid)
    }

    /// Advance both systems by the recommended fluid step capped at `max_dt`.
    /// Choose the cap to respect the rigid system's stability requirements.
    /// Returns the accepted duration, with the same rollback as [Self::step].
    pub fn step_adaptive(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        max_dt: f64,
    ) -> Result<f64, Error> {
        self.advance(fluid, system, max_dt, true, Integrator::Midpoint)
    }

    /// Like [Self::step], using the symplectic integrator for the fluid.
    pub fn step_symplectic(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        dt: f64,
    ) -> Result<(), Error> {
        self.advance(fluid, system, dt, false, Integrator::Symplectic)
            .map(|_| ())
    }

    /// Like [Self::step_adaptive], using the symplectic fluid integrator.
    /// Both systems advance by the returned duration or remain unchanged.
    pub fn step_symplectic_adaptive(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        max_dt: f64,
    ) -> Result<f64, Error> {
        self.advance(fluid, system, max_dt, true, Integrator::Symplectic)
    }

    fn prepare(&mut self, fluid: &Fluid, system: &System) -> Result<Vec<(Vec3, Vec3)>, Error> {
        if fluid.time() != system.time() {
            return Err(Error::ClockMismatch);
        }
        self.markers.clear();
        self.arms.clear();
        let mut motion = Vec::with_capacity(self.boundaries.len());
        for (&id, wall) in &self.boundaries {
            let b = system.body(id).ok_or(Error::InvalidAttachment)?;
            let (v, w) = if b.fixed {
                (Vec3::ZERO, Vec3::ZERO)
            } else {
                (b.velocity, b.angular_velocity)
            };
            motion.push((v, w));
            let q = b.orientation.normalized();
            for p in &wall.points {
                let r = q.rotate(*p);
                let acceleration = if b.fixed {
                    Vec3::ZERO
                } else {
                    wall.acceleration + wall.angular_acceleration.cross(r) + w.cross(w.cross(r))
                };
                // A periodic image can be several box lengths away from
                // the body. Preserve the actual rotated arm for the torque.
                self.arms.push(r);
                self.markers.push(Marker {
                    position: fluid.marker_position(b.position, r),
                    velocity: v + w.cross(r),
                    acceleration,
                });
            }
        }
        Ok(motion)
    }

    fn advance(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        dt: f64,
        adaptive: bool,
        integrator: Integrator,
    ) -> Result<f64, Error> {
        let motion = self.prepare(fluid, system)?;
        let time = fluid.time();
        let (dt, forces) = if adaptive {
            fluid.step_markers_adaptive_with(dt, &self.markers, integrator)
        } else {
            fluid
                .step_markers_with(dt, &self.markers, integrator)
                .map(|forces| (dt, forces))
        }
        .map_err(Error::Fluid)?;
        let mut offset = 0;
        let mut loads = Vec::with_capacity(motion.len());
        for (&id, wall) in &self.boundaries {
            let mut load = Load::default();
            for _ in &wall.points {
                let f = forces[offset];
                load.force += f;
                load.torque += self.arms[offset].cross(f);
                offset += 1;
            }
            loads.push((id, load));
        }
        let result = system.step_with_loads(dt, |bodies| {
            for &(id, load) in &loads {
                bodies[id].apply_force(load.force);
                bodies[id].apply_torque(load.torque);
            }
        });
        if let Err(e) = result {
            fluid.undo_step(time);
            return Err(Error::Rigid(e));
        }
        for ((id, load), (v, w)) in loads.into_iter().zip(motion) {
            let b = system.body(id).unwrap();
            let wall = self.boundaries.get_mut(&id).unwrap();
            wall.acceleration = (b.velocity - v) / dt;
            wall.angular_acceleration = (b.angular_velocity - w) / dt;
            wall.load = load;
        }
        Ok(dt)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{joints::Joint, physics::Body};

    fn setup() -> (Fluid, System, Coupling) {
        let mut f = Fluid::new(0.1, 1., 1000., 20., 0.001, Vec3::ZERO).unwrap();
        f.add_particle(Vec3::new(0.1, 0.2, 0.), Vec3::ZERO, 1001.)
            .unwrap();
        let mut s = System::default();
        s.add_body(Body::new(2., Vec3::ZERO).unwrap());
        let mut c = Coupling::default();
        c.attach(&s, 0, &[Vec3::Y * 0.2]).unwrap();
        (f, s, c)
    }

    #[test]
    fn all_bodies_share_one_marker_limit() {
        let (_, mut s, mut c) = setup();
        let wall = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let points = vec![Vec3::X; MAX_MARKERS / 2];
        c.attach(&s, 0, &points).unwrap();
        // One marker of the first call leaves no room for a second half.
        assert_eq!(c.attach(&s, wall, &points), Err(Error::InvalidAttachment));
        assert!(c.load(wall).is_none());
        c.attach(&s, wall, &points[1..]).unwrap();
        assert_eq!(c.attach(&s, 0, &[Vec3::X]), Err(Error::InvalidAttachment));
    }

    #[test]
    fn action_reaction_and_moment_arm() {
        let (mut f, mut s, mut c) = setup();
        let dt = 1e-4;
        c.step(&mut f, &mut s, dt).unwrap();
        let load = c.load(0).unwrap();
        assert!(load.force.x < 0.);
        assert!((load.torque.z + 0.2 * load.force.x).abs() < 1e-12);
        assert!((s.body(0).unwrap().angular_velocity.z - load.torque.z * dt).abs() < 1e-12);
        for _ in 0..50 {
            c.step(&mut f, &mut s, dt).unwrap();
            let momentum = f.particle(0).unwrap().velocity + s.body(0).unwrap().velocity * 2.;
            assert!(momentum.norm() < 1e-10);
        }
        assert_eq!(f.time(), s.time());
    }

    #[test]
    fn failed_projection_restores_both_systems_and_loads() {
        let (mut f, mut s, mut c) = setup();
        let initial = *f.particle(0).unwrap();
        s.body_mut(0).unwrap().apply_force(Vec3::Z * 2.);
        s.joints.push(Joint::Guide {
            body: 42,
            origin: Vec3::ZERO,
            axis: Vec3::X,
        });
        assert_eq!(
            c.step(&mut f, &mut s, 1e-4),
            Err(Error::Rigid(physics::Error::ConstraintFailure))
        );
        assert_eq!(f.particle(0), Some(&initial));
        assert_eq!(f.time(), 0.);
        assert_eq!(s.time(), 0.);
        assert_eq!(c.load(0).unwrap().force, Vec3::ZERO);
        s.joints.clear();
        c.step(&mut f, &mut s, 1e-4).unwrap();
        assert_eq!(s.body(0).unwrap().velocity.z, 1e-4);
        s.step(1e-4).unwrap();
        assert_eq!(c.step(&mut f, &mut s, 1e-4), Err(Error::ClockMismatch));
    }
}
