//! ChParticleEmitter with any creator of [super::creator], and the random
//! positions, velocities and alignments that it combines. The source returns
//! the new particles; the caller adds them to its model. All draws come from
//! one ChRandom stream, in the order of the C++ code compiled by GCC, which
//! evaluates the arguments of a constructor from right to left.

use super::creator::{AddBodyCallback, Creator, Kind, Particle, Shared, Spheres};
use crate::{
    distribution::{Distribution, Random},
    geometry::Cuboid,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};
use std::rc::Rc;

/// Most particles of one [Source::emit] call.
pub const MAX_BIRTHS: usize = 4096;

pub(super) fn rectangle(rng: &mut Random, width: f64, height: f64) -> Vec3 {
    let y = height * rng.get() - 0.5 * height;
    let x = width * rng.get() - 0.5 * width;
    Vec3::new(x, y, 0.)
}

/// Direction of a random point of a centered cube, not uniform on the sphere.
pub(super) fn cube_direction(rng: &mut Random) -> Vec3 {
    let z = rng.get() - 0.5;
    let y = rng.get() - 0.5;
    let x = rng.get() - 0.5;
    unit(Vec3::new(x, y, z))
}

/// ChRandomParticleAlignmentUniform, not uniform over the rotations.
pub(super) fn cube_alignment(rng: &mut Random) -> Quat {
    let mut draw = || 1. - rng.get() * 2.;
    let (z, y, x, w) = (draw(), draw(), draw(), draw());
    Quat::new(w, x, y, z).normalized()
}

/// ChVector3::GetNormalized: X for a zero vector.
fn unit(v: Vec3) -> Vec3 {
    let length = v.norm();
    if length < f64::MIN_POSITIVE {
        Vec3::X
    } else {
        v * (1. / length)
    }
}

/// Geometry sampled by [OnGeometry] at uniform parameters in `[0, 1)`.
#[derive(Clone)]
pub enum OutletGeometry {
    /// ChLine::Evaluate(u).
    Line(Rc<dyn Fn(f64) -> Vec3>),
    /// ChSurface::Evaluate(u, v).
    Surface(Rc<dyn Fn(f64, f64) -> Vec3>),
    /// ChVolume::Evaluate(u, v, w).
    Volume(Rc<dyn Fn(f64, f64, f64) -> Vec3>),
    Box(Cuboid),
    /// Any other ChGeometry: the origin of the frame, without a draw.
    Other,
}

impl OutletGeometry {
    /// ChLineSegment from `a` to `b`.
    pub fn segment(a: Vec3, b: Vec3) -> Self {
        Self::Line(Rc::new(move |u| a * (1. - u) + b * u))
    }
}

/// ChRandomParticlePositionOnGeometry: a box of 0.1 m sides by default.
#[derive(Clone)]
pub struct OnGeometry {
    geometry: OutletGeometry,
    frame: Frame,
    compiled: bool,
}

impl Default for OnGeometry {
    fn default() -> Self {
        let side = Vec3::new(0.1, 0.1, 0.1);
        Self {
            geometry: OutletGeometry::Box(Cuboid::new(side).expect("valid box")),
            frame: Frame::IDENTITY,
            compiled: false,
        }
    }
}

impl OnGeometry {
    /// Sample `geometry`, placed at `frame`.
    pub fn set_geometry(&mut self, geometry: OutletGeometry, frame: Frame) {
        self.geometry = geometry;
        self.frame = frame;
    }

    /// With true, the points of the compiled C++: it overwrites the frame
    /// given to SetGeometry without using it, and ChBox::Evaluate covers only
    /// the central half of each side.
    pub fn set_compiled(&mut self, on: bool) {
        self.compiled = on;
    }

    pub fn sample(&self, rng: &mut Random) -> Option<Vec3> {
        let local = match &self.geometry {
            OutletGeometry::Line(f) => f(rng.get()),
            OutletGeometry::Surface(f) => {
                let v = rng.get();
                f(rng.get(), v)
            }
            OutletGeometry::Volume(f) => {
                let (w, v) = (rng.get(), rng.get());
                f(rng.get(), v, w)
            }
            OutletGeometry::Box(cuboid) => {
                let (w, v) = (rng.get(), rng.get());
                cuboid.evaluate(Vec3::new(rng.get(), v, w), self.compiled)?
            }
            OutletGeometry::Other => return Some(self.frame.position),
        };
        let p = if self.compiled {
            local
        } else {
            self.frame.transform_point(local)
        };
        p.is_finite().then_some(p)
    }
}

/// The classes derived from ChRandomParticlePosition.
#[derive(Clone)]
pub enum RandomPosition {
    /// The base class: the origin.
    Origin,
    /// ChRandomParticlePositionRectangleOutlet, in the XY plane of `outlet`.
    Rectangle {
        outlet: Frame,
        width: f64,
        height: f64,
    },
    OnGeometry(OnGeometry),
}

impl Default for RandomPosition {
    /// The default outlet of 0.1 m by 0.1 m.
    fn default() -> Self {
        Self::Rectangle {
            outlet: Frame::IDENTITY,
            width: 0.1,
            height: 0.1,
        }
    }
}

impl RandomPosition {
    /// RandomPosition(), in the frame of the emitter.
    pub fn sample(&self, rng: &mut Random) -> Option<Vec3> {
        let p = match self {
            Self::Origin => Vec3::ZERO,
            Self::Rectangle {
                outlet,
                width,
                height,
            } => outlet.transform_point(rectangle(rng, *width, *height)),
            Self::OnGeometry(g) => g.sample(rng)?,
        };
        p.is_finite().then_some(p)
    }
}

/// ChRandomParticleVelocityConstantDirection: 0.1 along X by default.
#[derive(Clone, Debug)]
pub struct ConstantDirection {
    direction: Vec3,
    modulus: Distribution,
}

impl Default for ConstantDirection {
    fn default() -> Self {
        Self {
            direction: Vec3::X,
            modulus: Distribution::constant(0.1).expect("finite constant"),
        }
    }
}

impl ConstantDirection {
    /// Normalized; a zero vector gives X. Returns None, unchanged, for a
    /// vector that is not finite.
    pub fn set_direction(&mut self, direction: Vec3) -> Option<()> {
        direction
            .is_finite()
            .then(|| self.direction = unit(direction))
    }

    /// Law of the signed speed. A constant law is the C++ overload for a
    /// number.
    pub fn set_modulus_distribution(&mut self, law: Distribution) {
        self.modulus = law;
    }
}

/// ChRandomParticleVelocityAnyDirection: speed 0.1 by default.
#[derive(Clone, Debug)]
pub struct AnyDirection {
    modulus: Distribution,
}

impl Default for AnyDirection {
    fn default() -> Self {
        Self {
            modulus: Distribution::constant(0.1).expect("finite constant"),
        }
    }
}

impl AnyDirection {
    /// Law of the signed speed. A constant law is the C++ overload for a
    /// number.
    pub fn set_modulus_distribution(&mut self, law: Distribution) {
        self.modulus = law;
    }
}

/// The classes derived from ChRandomParticleVelocity, for linear and for
/// angular velocities.
#[derive(Clone, Debug, Default)]
pub enum RandomVelocity {
    /// The base class.
    #[default]
    Zero,
    ConstantDirection(ConstantDirection),
    AnyDirection(AnyDirection),
}

impl RandomVelocity {
    /// RandomVelocity(), in the axes of the emitter.
    pub fn sample(&self, rng: &mut Random) -> Option<Vec3> {
        match self {
            Self::Zero => Some(Vec3::ZERO),
            Self::ConstantDirection(v) => Some(v.direction * v.modulus.sample(rng)?),
            Self::AnyDirection(v) => {
                let direction = cube_direction(rng);
                Some(direction * v.modulus.sample(rng)?)
            }
        }
    }
}

/// The classes derived from ChRandomParticleAlignment.
#[derive(Clone, Copy, Debug, Default)]
pub enum RandomAlignment {
    /// The base class: no rotation.
    Identity,
    /// ChRandomParticleAlignmentUniform.
    #[default]
    Uniform,
}

impl RandomAlignment {
    pub fn sample(self, rng: &mut Random) -> Quat {
        match self {
            Self::Identity => Quat::IDENTITY,
            Self::Uniform => cube_alignment(rng),
        }
    }
}

/// ChParticleEmitter::eChFlowMode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlowMode {
    ParticlesPerSecond,
    MassPerSecond,
}

/// ChParticleEmitter: 100 spheres of 0.02 m per second from an outlet of
/// 0.1 m by 0.1 m, with random alignment and no velocity, by default.
pub struct Source {
    pub creator: Shared,
    pub position: RandomPosition,
    pub alignment: RandomAlignment,
    pub velocity: RandomVelocity,
    pub angular_velocity: RandomVelocity,
    pub particles_per_second: f64,
    /// kg/s.
    pub mass_per_second: f64,
    /// Particles that may still be created if `use_particle_reservoir`.
    /// Always counts down.
    pub particle_reservoir: i64,
    pub use_particle_reservoir: bool,
    /// Mass in kg that may still be created if `use_mass_reservoir`. Always
    /// counts down, below zero with the last particle.
    pub mass_reservoir: f64,
    pub use_mass_reservoir: bool,
    /// Add the velocity of the owner at the outlet.
    pub inherit_speed: bool,
    /// Spread the births over the step.
    pub jitter: bool,
    mode: FlowMode,
    callback: Option<AddBodyCallback>,
    created: u64,
    created_mass: f64,
    // Flow above the quota of the last step.
    excess_count: f64,
    excess_mass: f64,
}

impl Default for Source {
    fn default() -> Self {
        Self {
            creator: Creator::new(Kind::Spheres(Spheres::default())).shared(),
            position: RandomPosition::default(),
            alignment: RandomAlignment::default(),
            velocity: RandomVelocity::default(),
            angular_velocity: RandomVelocity::default(),
            particles_per_second: 100.,
            mass_per_second: 1.,
            particle_reservoir: 1000,
            use_particle_reservoir: false,
            mass_reservoir: 1.,
            use_mass_reservoir: false,
            inherit_speed: true,
            jitter: true,
            mode: FlowMode::ParticlesPerSecond,
            callback: None,
            created: 0,
            created_mass: 0.,
            excess_count: 0.,
            excess_mass: 0.,
        }
    }
}

impl Source {
    /// Callback after the velocity and the jitter of each particle, before
    /// the counters read its mass. The callback of the creator runs earlier.
    pub fn register_add_body_callback(&mut self, callback: Option<AddBodyCallback>) {
        self.callback = callback;
    }

    /// Restarts the flow control.
    pub fn set_flow_control_mode(&mut self, mode: FlowMode) {
        self.mode = mode;
        self.excess_count = 0.;
        self.excess_mass = 0.;
    }

    pub fn flow_control_mode(&self) -> FlowMode {
        self.mode
    }

    pub fn created_particles(&self) -> u64 {
        self.created
    }

    pub fn created_mass(&self) -> f64 {
        self.created_mass
    }

    /// EmitParticles: append the births of a step of `dt` seconds to `out`,
    /// from an outlet that moves with `owner`. Like the C++ code, a step
    /// reaches its quota inclusively, so a step without excess creates a
    /// particle even at rate zero.
    ///
    /// Returns None for an invalid step, rate or owner, without a draw. Also
    /// returns None if a particle cannot be made or the step needs more than
    /// [MAX_BIRTHS]; the births before it stay in `out` and in the counters.
    pub fn emit(
        &mut self,
        rng: &mut Random,
        dt: f64,
        owner: MovingFrame,
        out: &mut Vec<Particle>,
    ) -> Option<()> {
        let count_quota = dt * self.particles_per_second;
        let mass_quota = dt * self.mass_per_second;
        let norm = owner.frame.rotation.norm();
        if !(dt.is_finite() && dt >= 0. && count_quota.is_finite() && mass_quota.is_finite())
            || !owner.is_finite()
            || !norm.is_finite()
            || norm < f64::MIN_POSITIVE
        {
            return None;
        }
        let base = Frame::new(owner.frame.position, owner.frame.rotation);
        let (mut count, mut mass) = (self.excess_count, self.excess_mass);
        for births in 0..=MAX_BIRTHS {
            if (self.use_particle_reservoir && self.particle_reservoir <= 0)
                || (self.use_mass_reservoir && self.mass_reservoir <= 0.)
            {
                return Some(());
            }
            match self.mode {
                FlowMode::ParticlesPerSecond if count > count_quota => {
                    self.excess_count = count - count_quota;
                    return Some(());
                }
                FlowMode::MassPerSecond if mass > mass_quota => {
                    self.excess_mass = mass - mass_quota;
                    return Some(());
                }
                _ if births == MAX_BIRTHS => return None,
                _ => {}
            }
            let particle = self.birth(rng, dt, owner, base)?;
            self.particle_reservoir -= 1;
            self.mass_reservoir -= particle.mass;
            self.created += 1;
            self.created_mass += particle.mass;
            count += 1.;
            mass += particle.mass;
            out.push(particle);
        }
        None
    }

    fn birth(
        &mut self,
        rng: &mut Random,
        dt: f64,
        owner: MovingFrame,
        base: Frame,
    ) -> Option<Particle> {
        let position = self.position.sample(rng)?;
        let pose = base * Frame::new(position, self.alignment.sample(rng));
        let mut creator = self.creator.try_borrow_mut().ok()?;
        let mut particle = creator.generate(rng, pose)?;
        let outlet = owner.velocity + owner.angular_velocity.cross(base.rotation.rotate(position));
        particle.velocity = base.rotation.rotate(self.velocity.sample(rng)?);
        particle.angular_velocity = base.rotation.rotate(self.angular_velocity.sample(rng)?);
        if self.inherit_speed {
            particle.velocity += outlet;
            particle.angular_velocity += owner.angular_velocity;
        }
        if self.jitter {
            // The motion of the outlet counts even without inherited speed.
            let forward = particle.velocity * (rng.get() * dt);
            particle.frame.position += forward - outlet * (rng.get() * dt);
        }
        if let Some(callback) = &self.callback {
            (callback.try_borrow_mut().ok()?)(&mut particle, pose, &creator.kind);
        }
        (particle.mass.is_finite()
            && particle.frame.position.is_finite()
            && particle.velocity.is_finite()
            && particle.angular_velocity.is_finite())
        .then_some(particle)
    }
}
