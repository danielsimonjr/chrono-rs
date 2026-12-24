//! Seeded rigid particle emission and event processing based on Chrono's
//! particlefactory. A batch is integrated before testing detector crossings
//! unless the separate box remover and rectangle processor are enabled.
pub mod creator;
pub mod event;
pub mod flow;
pub mod processor;
pub mod random;
pub mod shape;
pub mod source;

use crate::{
    kinematics::MovingFrame,
    math::{Frame, Vec3},
    physics::{Body, ContactLoad, MeshContactMode, Nsc, System},
};
use event::{Stats, Trigger};
use flow::Flow;
use random::{Alignment, Position, Rng, Velocity};
pub use shape::FamilyMode;
use shape::{Balance, Family};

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

    fn generate(
        &self,
        rng: &mut Rng,
        balance: Option<&mut Balance>,
        dt: f64,
        source: SourceMotion,
    ) -> Option<(usize, Body)> {
        let q = source.frame.rotation;
        let offset = q.rotate(self.position.sample(rng)?);
        let orientation = q * self.alignment.sample(rng)?;
        let (index, mut body) = match balance {
            Some(mix) => mix.sample(&self.families, rng)?,
            None => shape::sample_indexed(&self.families, rng)?,
        };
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
        .then_some((index, body))
    }
}

#[derive(Clone, Debug)]
struct BoxProcessor {
    remover: Trigger,
    detector: Trigger,
    margin: f64,
    removed: Stats,
    // Only previously observed survivors have a sample. The pending batch
    // is appended after these bodies and first observed on the next step.
    sampled: Vec<Vec3>,
}

impl BoxProcessor {
    fn process(
        &mut self,
        bodies: &[Body],
        ids: &[usize],
        trial: &mut System,
        events: &mut Stats,
    ) -> Option<Vec<usize>> {
        let mut retained = Vec::with_capacity(ids.len());
        let mut next = Vec::with_capacity(bodies.len());
        for (i, body) in bodies.iter().enumerate() {
            let current = body.position;
            if self.remover.matches(current, current)? {
                self.removed.record(body.mass())?;
                continue;
            }
            if let Some(&previous) = self.sampled.get(i) {
                if self
                    .detector
                    .crossing(previous, current, Some(self.margin))?
                    .is_some()
                {
                    events.record(body.mass())?;
                }
            }
            trial.add_body(body.clone());
            retained.push(ids[i]);
            next.push(current);
        }
        self.sampled = next;
        Some(retained)
    }
}

/// Counts and kilograms by creator, independent of the shape or mass it produced.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FamilyStats {
    pub emitted: Stats,
    pub active: Stats,
}

#[derive(Clone, Debug)]
struct Collector {
    body: Body,
    material: Nsc,
    load: ContactLoad,
}

#[derive(Clone, Debug)]
pub struct Emitter {
    collector: Option<Collector>,
    family_ids: Vec<usize>,
    stats: Vec<FamilyStats>,
    config: Config,
    rng: Rng,
    balance: Option<Balance>,
    processor: Option<BoxProcessor>,
    particles: Vec<Body>,
    time: f64,
    events: Stats,
    // Envelope and suggested safe margin of each new particle, in metres.
    particle_collision: (f64, f64),
}

impl Emitter {
    /// Independent draws with per-particle weights and the SplitMix64 stream.
    pub fn new(config: Config, seed: u32) -> Option<Self> {
        Self::init(config, Rng::new(seed), None)
    }

    /// Balance accumulated births by count or mass as in
    /// `ChRandomShapeCreatorFromFamilies`. All weights must be positive.
    /// This selection is independent of the emission rate and reservoirs.
    ///
    /// Reproduce the Linux GCC/libstdc++ ChRandom stream locally, including
    /// the rectangular outlet, approximate uniform alignment, normalized
    /// cube direction, constant creators and two jitter draws. Variable
    /// scale or speed uses this same stream as a reproducible extension.
    /// C++ distributions with their own random_device seed are independent.
    pub fn from_families(config: Config, seed: u32, mode: FamilyMode) -> Option<Self> {
        let balance = Balance::new(&config.families, mode)?;
        Self::init(config, Rng::chrono(seed), Some(balance))
    }

    fn init(mut config: Config, rng: Rng, balance: Option<Balance>) -> Option<Self> {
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
        config.generate(
            &mut rng.clone(),
            balance.clone().as_mut(),
            0.,
            config.stationary_outlet(),
        )?;
        Some(Self {
            collector: None,
            family_ids: Vec::new(),
            stats: vec![FamilyStats::default(); config.families.len()],
            config,
            rng,
            balance,
            processor: None,
            particles: Vec::new(),
            time: 0.,
            events: Stats::default(),
            particle_collision: (Body::NSC_ENVELOPE, Body::SAFE_MARGIN),
        })
    }

    /// Collision envelope and suggested safe margin in metres of the
    /// particles created from now on, as the defaults of ChCollisionModel
    /// (`SetDefaultSuggestedEnvelope`, `SetDefaultSuggestedMargin`) when
    /// ChRandomShapeCreator builds a body. They start at
    /// [Body::NSC_ENVELOPE] and [Body::SAFE_MARGIN]; the margin follows
    /// [Body::set_safe_margin]. Returns false, unchanged, for a negative or
    /// non-finite value.
    pub fn set_particle_collision(&mut self, envelope: f64, margin: f64) -> bool {
        let valid = |x: f64| x.is_finite() && x >= 0.;
        if !valid(envelope) || !valid(margin) {
            return false;
        }
        self.particle_collision = (envelope, margin);
        true
    }

    /// Configure a free rigid box before the first step. It participates in
    /// gravity and all collisions but is excluded from detector, removal and
    /// emission counters. This switches the whole batch to scalar NSC contacts
    /// with Chrono PSOR (50 cold sweeps). Contact history is rebuilt each step.
    pub fn set_collector(&mut self, mut body: Body, material: Nsc) -> bool {
        if self.time != 0.
            || body.fixed
            || body.cuboid.is_none()
            || body.validate().is_err()
            || !body.orientation.norm().is_normal()
            || !material.valid()
        {
            return false;
        }
        body.orientation = body.orientation.normalized();
        self.collector = Some(Collector {
            body,
            material,
            load: ContactLoad::default(),
        });
        true
    }

    /// Collector state and last world-space contact wrench about its current COM.
    pub fn collector(&self) -> Option<(&Body, ContactLoad)> {
        self.collector.as_ref().map(|c| (&c.body, c.load))
    }

    /// Zero-based family indices aligned with [Self::bodies].
    pub fn family_ids(&self) -> &[usize] {
        &self.family_ids
    }

    /// Cumulative births and current survivors in configuration order.
    pub fn family_stats(&self) -> &[FamilyStats] {
        &self.stats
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

    /// Before the first step, enable the processor order from
    /// `demo_MBS_emit_processor`. Requires a non-removing rectangle trigger.
    /// Each step first discards existing bodies matched by the box, then
    /// records crossings among survivors, then integrates them and the new
    /// births together. A crossing requires two consecutive observations
    /// within the positive detector margin (metres). A particle can miss
    /// detection if it advances farther than the margin in one step.
    /// Removal frees capacity but never refunds the emission reservoirs.
    pub fn set_box_remover(&mut self, remover: Trigger, margin: f64) -> bool {
        let Some(detector @ Trigger::Rectangle { .. }) = self.config.trigger else {
            return false;
        };
        if self.time != 0.
            || self.config.remove
            || !matches!(remover, Trigger::Box { .. })
            || remover.matches(Vec3::ZERO, Vec3::ZERO).is_none()
            || !margin.is_finite()
            || margin <= 0.
        {
            return false;
        }
        self.processor = Some(BoxProcessor {
            remover,
            detector,
            margin,
            removed: Stats::default(),
            sampled: Vec::new(),
        });
        true
    }

    /// Cumulative removals by the separate box processor, if configured.
    pub fn removals(&self) -> Option<Stats> {
        self.processor.as_ref().map(|p| p.removed)
    }

    /// Advance the complete batch or leave particles, counters, time and
    /// random stream unchanged. The active limit applies at integration.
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
        let mut balance = self.balance.clone();
        let mut trial = System::new(self.config.gravity);
        let mut processor = self.processor.clone();
        let mut events = self.events;
        let mut collector = self.collector.clone();
        let offset = usize::from(collector.is_some());
        if let Some(c) = &collector {
            trial.mesh_contact_mode = MeshContactMode::Scalar;
            trial.joint_solver = crate::joints::Solver::ChronoPsor;
            if !trial.set_nsc(Some(c.material)) {
                return None;
            }
            trial.add_body(c.body.clone());
        }
        let mut stats = self.stats.clone();
        let mut family_ids = if let Some(processor) = &mut processor {
            processor.process(&self.particles, &self.family_ids, &mut trial, &mut events)?
        } else {
            for body in &self.particles {
                trial.add_body(body.clone());
            }
            self.family_ids.clone()
        };
        while flow.due() {
            if family_ids.len() >= MAX_ACTIVE {
                return None;
            }
            let (family, mut body) =
                self.config
                    .generate(&mut rng, balance.as_mut(), dt, source)?;
            let (envelope, margin) = self.particle_collision;
            body.collision_envelope = envelope;
            body.set_safe_margin(margin);
            flow.record(body.mass())?;
            stats[family].emitted.record(body.mass())?;
            family_ids.push(family);
            trial.add_body(body);
        }
        let post = self.config.trigger.filter(|_| processor.is_none());
        let previous = post.map(|trigger| {
            (
                trigger,
                trial.bodies()[offset..]
                    .iter()
                    .map(|b| b.position)
                    .collect::<Vec<_>>(),
            )
        });
        trial.step(dt).ok()?;
        if let Some(c) = &mut collector {
            c.load = trial.contact_load_at(0, trial.body(0)?.position)?;
        }
        let mut particles = trial.into_bodies();
        if let Some(c) = &mut collector {
            c.body = particles.remove(0);
        }
        if let Some((trigger, previous)) = previous {
            let mut keep = 0;
            for (i, start) in previous.into_iter().enumerate() {
                if trigger.matches(start, particles[i].position)? {
                    events.record(particles[i].mass())?;
                    if self.config.remove {
                        continue;
                    }
                }
                particles.swap(keep, i);
                family_ids.swap(keep, i);
                keep += 1;
            }
            particles.truncate(keep);
            family_ids.truncate(keep);
        }
        for s in &mut stats {
            s.active = Stats::default();
        }
        for (body, &index) in particles.iter().zip(&family_ids) {
            stats[index].active.record(body.mass())?;
        }
        self.stats = stats;
        self.family_ids = family_ids;
        self.collector = collector;
        self.time = time;
        self.config.flow = flow;
        self.events = events;
        self.processor = processor;
        self.particles = particles;
        self.rng = rng;
        self.balance = balance;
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
