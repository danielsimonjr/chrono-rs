//! Seeded rigid particle emission and event processing based on Chrono's
//! particlefactory. A batch is integrated before testing detector crossings.
pub mod event;
pub mod flow;
pub mod random;
pub mod shape;

use crate::{
    kinematics::MovingFrame,
    math::{Frame, Vec3},
    physics::{Body, System},
};
use event::{Stats, Trigger};
use flow::Flow;
use random::{Alignment, Position, Rng, Velocity};
use shape::Family;

/// Bound the worst-case contact pair buffer even for coincident point sources.
pub const MAX_ACTIVE: usize = 2048;

#[derive(Clone, Debug)]
pub struct Config {
    pub gravity: Vec3,
    pub frame: Frame,
    pub position: Position,
    pub velocity: Velocity,
    pub angular_velocity: Velocity,
    pub alignment: Alignment,
    pub jitter: bool,
    pub flow: Flow,
    pub trigger: Option<Trigger>,
    pub remove: bool,
    pub families: Vec<Family>,
    /// World velocities inherited at birth. The source pose stays fixed.
    pub owner_velocity: Vec3,
    pub owner_angular_velocity: Vec3,
}

/// Prescribed owner state at the start of an emission interval.
/// Velocities are in world axes, measured at the origin of `frame`.
#[derive(Clone, Copy, Debug)]
pub struct SourceMotion {
    pub frame: Frame,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub inherit_speed: bool,
}

impl From<MovingFrame> for SourceMotion {
    /// Attach the outlet to a moving frame, inheriting its point velocity.
    fn from(owner: MovingFrame) -> Self {
        Self {
            frame: owner.frame,
            velocity: owner.velocity,
            angular_velocity: owner.angular_velocity,
            inherit_speed: true,
        }
    }
}

impl Config {
    fn stationary_outlet(&self) -> SourceMotion {
        SourceMotion {
            frame: self.frame,
            velocity: self.owner_velocity,
            angular_velocity: self.owner_angular_velocity,
            inherit_speed: true,
        }
    }

    fn generate(&self, rng: &mut Rng, dt: f64, source: SourceMotion) -> Option<Body> {
        let q = source.frame.rotation;
        let offset = q.rotate(self.position.sample(rng)?);
        let orientation = q * self.alignment.sample(rng)?;
        let mut body = shape::sample(&self.families, rng)?;
        body.orientation = orientation;
        body.position = source.frame.position + offset;
        let owner = source.velocity + source.angular_velocity.cross(offset);
        body.velocity = q.rotate(self.velocity.sample(rng)?);
        body.angular_velocity = q.rotate(self.angular_velocity.sample(rng)?);
        if source.inherit_speed {
            body.velocity += owner;
            body.angular_velocity += source.angular_velocity;
        }
        // C++ subtracts the owner jitter even when inheritance is off.
        if self.jitter {
            body.position += body.velocity * (rng.uniform() * dt) - owner * (rng.uniform() * dt);
        }
        (body.position.is_finite()
            && body.velocity.is_finite()
            && body.angular_velocity.is_finite())
        .then_some(body)
    }
}

#[derive(Clone, Debug)]
pub struct Emitter {
    config: Config,
    rng: Rng,
    particles: Vec<Body>,
    time: f64,
    events: Stats,
}

impl Emitter {
    pub fn new(mut config: Config, seed: u32) -> Option<Self> {
        let norm = config.frame.rotation.norm();
        if !config.gravity.is_finite()
            || !norm.is_finite()
            || norm == 0.
            || (config.remove && config.trigger.is_none())
        {
            return None;
        }
        config.frame.rotation = config.frame.rotation.normalized();
        if let Some(trigger) = config.trigger {
            trigger.matches(Vec3::ZERO, Vec3::ZERO)?;
        }
        // Check material bounds and all distributions without consuming a draw.
        config.generate(&mut Rng::new(seed), 0., config.stationary_outlet())?;
        Some(Self {
            config,
            rng: Rng::new(seed),
            particles: Vec::new(),
            time: 0.,
            events: Stats::default(),
        })
    }

    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn bodies(&self) -> &[Body] {
        &self.particles
    }
    pub fn flow(&self) -> &Flow {
        &self.config.flow
    }
    pub fn events(&self) -> Stats {
        self.events
    }

    /// Advance the complete batch or leave particles, counters, time and
    /// random stream unchanged. The active limit applies before removals.
    pub fn step(&mut self, dt: f64) -> Option<()> {
        self.advance(dt, self.config.stationary_outlet())
    }

    /// Advance with a ChParticleEmitter-style owner pre-transform. The
    /// configured outlet frame is local to this owner. This call replaces
    /// the configured owner speeds only for this step. Existing particles
    /// continue their own trajectories. On failure the entire step rolls back.
    pub fn step_moving(&mut self, dt: f64, mut owner: SourceMotion) -> Option<()> {
        let norm = owner.frame.rotation.norm();
        if !norm.is_finite()
            || norm < f64::MIN_POSITIVE
            || !owner.frame.position.is_finite()
            || !owner.velocity.is_finite()
            || !owner.angular_velocity.is_finite()
        {
            return None;
        }
        owner.frame.rotation = owner.frame.rotation.normalized();
        // Transport the reference speed to the outlet origin first. Each
        // sampled particle then contributes its own additional moment arm.
        let arm = owner.frame.rotation.rotate(self.config.frame.position);
        owner.velocity += owner.angular_velocity.cross(arm);
        owner.frame = owner.frame * self.config.frame;
        if !owner.frame.position.is_finite() || !owner.velocity.is_finite() {
            return None;
        }
        self.advance(dt, owner)
    }

    fn advance(&mut self, dt: f64, source: SourceMotion) -> Option<()> {
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return None;
        }
        let mut flow = self.config.flow.clone();
        flow.advance(dt)?;
        let mut rng = self.rng.clone();
        let mut trial = System::new(self.config.gravity);
        for body in &self.particles {
            trial.add_body(body.clone());
        }
        while flow.due() {
            if trial.bodies().len() >= MAX_ACTIVE {
                return None;
            }
            let body = self.config.generate(&mut rng, dt, source)?;
            flow.record(body.mass())?;
            trial.add_body(body);
        }
        let previous: Vec<_> = trial.bodies().iter().map(|b| b.position).collect();
        trial.step(dt).ok()?;
        let mut particles = trial.into_bodies();
        let mut events = self.events;
        if let Some(trigger) = self.config.trigger {
            let mut keep = 0;
            for (i, start) in previous.into_iter().enumerate() {
                if trigger.matches(start, particles[i].position)? {
                    events.record(particles[i].mass())?;
                    if self.config.remove {
                        continue;
                    }
                }
                particles.swap(keep, i);
                keep += 1;
            }
            particles.truncate(keep);
        }
        self.time = time;
        self.config.flow = flow;
        self.events = events;
        self.particles = particles;
        self.rng = rng;
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use flow::Rate;
    use shape::Shape;

    fn source() -> Config {
        Config {
            frame: Frame::new(Vec3::Z, Quat::IDENTITY),
            gravity: Vec3::ZERO,
            position: Position::Point,
            velocity: Velocity::Constant(-Vec3::Z),
            angular_velocity: Velocity::Constant(Vec3::ZERO),
            alignment: Alignment::Uniform,
            jitter: false,
            flow: Flow::new(Rate::Count(4.), Some(3), None).unwrap(),
            trigger: Some(Trigger::Rectangle {
                frame: Frame::IDENTITY,
                width: 1.,
                height: 1.,
            }),
            remove: true,
            families: vec![Family {
                shape: Shape::Sphere(0.01),
                density: 1000.,
                weight: 1.,
                min_scale: 1.,
                max_scale: 1.,
            }],
            owner_velocity: Vec3::ZERO,
            owner_angular_velocity: Vec3::ZERO,
        }
    }

    #[test]
    fn collection_preserves_survivor_order_and_mass() {
        let mut model = Emitter::new(source(), 7).unwrap();
        for _ in 0..3 {
            model.step(0.25).unwrap();
        }
        let second = model.bodies()[1].orientation;
        model.step(0.25).unwrap();
        assert_eq!(model.events().count, 1);
        assert_eq!(model.bodies().len(), 2);
        let first = model.bodies()[0].orientation;
        assert!((first.w - second.w).abs() < 1e-12);
        assert!((first.vector() - second.vector()).norm() < 1e-12);
        for _ in 0..2 {
            model.step(0.25).unwrap();
        }
        assert_eq!(model.events().count, 3);
        assert!(model.bodies().is_empty());
        assert!((model.events().mass - model.flow().mass()).abs() < 1e-14);
    }

    #[test]
    fn spin_of_owner_changes_birth_velocity() {
        let mut config = source();
        config.position = Position::Rectangle {
            width: 2.,
            height: 2.,
        };
        config.owner_angular_velocity = Vec3::Z * 2.;
        let mut model = Emitter::new(config, 17).unwrap();
        model.step(0.25).unwrap();
        let b = &model.bodies()[0];
        let start = b.position - b.velocity * 0.25;
        let expected = (Vec3::Z * 2.).cross(start - Vec3::Z) - Vec3::Z;
        assert!((b.velocity - expected).norm() < 1e-12);
        assert!((b.angular_velocity - Vec3::Z * 2.).norm() < 1e-12);
    }
}
