//! `ChParticleCloud` and `ChIndexedParticles`: a cloud of rigid particles that share one mass, one inertia
//! tensor, one collision shape and one set of flags.
//!
//! Each particle is a [Body] of the [System] with its reference frame at the center of mass, as `ChParticle` is.
//! The bodies take part in the collision detection, the smooth and non-smooth contacts and every timestepper of the
//! system, so the solver hooks of `ChParticleCloud` (state gather and scatter, residuals, descriptor variables) are
//! the body ones. The cloud keeps the shared settings and writes them into its bodies when they change: a mass,
//! an inertia, a fixed flag, a collision flag or a speed limit set on the cloud reaches every particle at once.
//!
//! A product of inertia makes the principal axes of a particle differ from its frame: the body then stores its
//! principal axes in [Body::orientation] and the particle frame in [Body::reference_to_com], and
//! [ParticleCloud::particle_frame] returns the particle frame that `ChParticle::GetRot` gives.
//!
//! `ChParticleCloud::ResizeNparticles` deletes every particle and creates new ones at rest at the origin. A system
//! does not remove bodies, so [ParticleCloud::resize] resets the bodies it keeps and parks the bodies beyond the new
//! count as fixed bodies without collision, which it takes again before adding bodies when the cloud grows.
//!
//! A fixed cloud keeps its particles as fixed bodies. A contact with a fixed particle then pushes the other object
//! only, as a contact with a fixed body does (`ChParticle::IsContactActive` returns true for a fixed cloud, whose
//! particles have no state offset: the C++ loads that contact force in the slot of another item).
pub(super) mod archive;

pub use archive::CloudRecord;
use std::fmt;
use std::sync::Arc;

use super::{Body, Error, System};
use crate::math::{Frame, Vec3};

/// Largest number of particles of one cloud, live and parked. A body takes about 1.5 KiB and its collision data in a
/// step about 3 KiB more, so a cloud at this bound stays below 96 MiB.
pub const MAX_PARTICLES: usize = 1 << 14;

/// `ChParticleCloud::ColorCallback::get`: color (red, green, blue in 0..=1) of particle `n`.
pub type ColorCallback = Arc<dyn Fn(usize, &ParticleCloud, &System) -> [f32; 3] + Send + Sync>;
/// `ChParticleCloud::VisibilityCallback::get`: whether particle `n` is drawn.
pub type VisibilityCallback = Arc<dyn Fn(usize, &ParticleCloud, &System) -> bool + Send + Sync>;

/// One particle: a body of the system, the identifier that proves the body is still the same object, and the
/// accumulator that carries the user force and torque.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Slot {
    body: usize,
    identifier: u32,
    accumulator: usize,
    /// `ChParticle::UserForce`, in world axes (N), applied at the particle center.
    force: Vec3,
    /// `ChParticle::UserTorque`, in particle axes (N m).
    torque: Vec3,
}

/// `ChParticleCloud`: particles of mass [ParticleCloud::mass] kg with the inertia tensor of
/// [ParticleCloud::inertia_xx] and [ParticleCloud::inertia_xy] (kg m²) in particle axes, the collision shape and
/// contact materials of a template body, and the flags of `ChParticleCloud`. The defaults are those of the C++
/// constructor: mass 1 kg, inertia diagonal (1, 1, 1), no collision, not fixed, no speed limit, maximum speeds
/// 0.5 m/s and 2π rad/s, sleep time 0.6 s and sleep speeds 0.1 m/s and 0.04 rad/s (stored only: a particle does
/// not fall asleep, as `ChParticleCloud::Update` does not try).
#[derive(Clone)]
pub struct ParticleCloud {
    particles: Vec<Slot>,
    parked: Vec<Slot>,
    template: Body,
    mass: f64,
    inertia_xx: Vec3,
    inertia_xy: Vec3,
    collide: bool,
    fixed: bool,
    limit_speed: bool,
    max_speed: f32,
    max_wvel: f32,
    sleep_time: f32,
    sleep_min_speed: f32,
    sleep_min_wvel: f32,
    color: Option<ColorCallback>,
    visibility: Option<VisibilityCallback>,
}

impl fmt::Debug for ParticleCloud {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ParticleCloud")
            .field("particles", &self.particles)
            .field("parked", &self.parked)
            .field("mass", &self.mass)
            .field("inertia_xx", &self.inertia_xx)
            .field("inertia_xy", &self.inertia_xy)
            .field("collide", &self.collide)
            .field("fixed", &self.fixed)
            .field("limit_speed", &self.limit_speed)
            .field("max_speed", &self.max_speed)
            .field("max_wvel", &self.max_wvel)
            .field("color", &self.color.is_some())
            .field("visibility", &self.visibility.is_some())
            .finish_non_exhaustive()
    }
}

impl ParticleCloud {
    /// `ChParticleCloud()` with `AddCollisionShape`: the collision shape, envelope, family, mask and contact
    /// materials of `template` become those of every particle. Its mass, inertia, pose, speeds, loads and flags are
    /// not used. A template that is not a valid body is refused.
    pub fn new(template: &Body) -> Result<Self, Error> {
        template.validate()?;
        Ok(Self {
            particles: Vec::new(),
            parked: Vec::new(),
            template: template.clone(),
            mass: 1.,
            inertia_xx: Vec3::new(1., 1., 1.),
            inertia_xy: Vec3::ZERO,
            collide: false,
            fixed: false,
            limit_speed: false,
            max_speed: 0.5,
            max_wvel: std::f32::consts::TAU,
            sleep_time: 0.6,
            sleep_min_speed: 0.1,
            sleep_min_wvel: 0.04,
            color: None,
            visibility: None,
        })
    }

    /// `ChParticleCloud::AddCollisionShape`: replace the collision shape and materials of the template, and of every
    /// particle (which keep pose, speeds, mass and inertia). A template that is not a valid body is refused with the
    /// cloud unchanged.
    pub fn set_template(&mut self, world: &mut System, template: &Body) -> Result<(), Error> {
        template.validate()?;
        self.check(world)?;
        self.template = template.clone();
        for slot in self.particles.iter().chain(&self.parked) {
            let body = world.body_mut(slot.body).ok_or(Error::InvalidBody)?;
            copy_shape(&self.template, body);
            world.set_collision_filter(slot.body, template.family, template.mask);
        }
        Ok(())
    }

    /// The bodies of the cloud in the system: its particles and its parked bodies.
    pub fn num_bodies(&self) -> usize {
        self.particles.len() + self.parked.len()
    }

    /// `ChIndexedParticles::GetNumParticles`.
    pub fn num_particles(&self) -> usize {
        self.particles.len()
    }

    /// `ChIndexedParticles::GetNumCoordsPosLevel`: 7 per particle (position and quaternion).
    pub fn num_coords_pos_level(&self) -> usize {
        7 * self.particles.len()
    }

    /// `ChIndexedParticles::GetNumCoordsVelLevel`: 6 per particle.
    pub fn num_coords_vel_level(&self) -> usize {
        6 * self.particles.len()
    }

    /// `ChParticleCloud::Particle(n)`: index in [System::bodies] of particle `n`.
    pub fn particle(&self, n: usize) -> Option<usize> {
        self.particles.get(n).map(|s| s.body)
    }

    /// `ChParticleCloud::GetParticles`: body indices of the particles in order.
    pub fn particles(&self) -> Vec<usize> {
        self.particles.iter().map(|s| s.body).collect()
    }

    /// `ChParticleCloud::GetParticlePos`, in m.
    pub fn particle_pos(&self, world: &System, n: usize) -> Option<Vec3> {
        Some(self.particle_frame(world, n)?.position)
    }

    /// `ChParticleCloud::GetParticleVel`, in m/s.
    pub fn particle_vel(&self, world: &System, n: usize) -> Option<Vec3> {
        Some(self.live(world, n)?.velocity)
    }

    /// `ChParticle::GetRot` with `GetPos`: the particle frame in world axes (the reference frame of its body).
    pub fn particle_frame(&self, world: &System, n: usize) -> Option<Frame> {
        Some(self.live(world, n)?.reference_moving_frame().frame)
    }

    /// `ChParticle::GetAngVelParent`, in rad/s.
    pub fn particle_angular_velocity(&self, world: &System, n: usize) -> Option<Vec3> {
        Some(self.live(world, n)?.angular_velocity)
    }

    fn live<'a>(&self, world: &'a System, n: usize) -> Option<&'a Body> {
        let slot = self.particles.get(n)?;
        world
            .body(slot.body)
            .filter(|b| b.identifier() == slot.identifier)
    }

    /// Every particle and parked body must still be the body the cloud made: a system replaced or restored from an
    /// older snapshot is refused.
    fn check(&self, world: &System) -> Result<(), Error> {
        let fresh = self.particles.iter().chain(&self.parked).all(|s| {
            world.body(s.body).is_some_and(|b| {
                b.identifier() == s.identifier && b.accumulator_count() > s.accumulator
            })
        });
        if fresh {
            Ok(())
        } else {
            Err(Error::InvalidBody)
        }
    }

    /// A body of the cloud at `pose`, at rest.
    fn make(&self, pose: Frame) -> Result<Body, Error> {
        let mut body = Body::from_local_inertia(self.mass, pose, self.inertia_xx, self.inertia_xy)?;
        copy_shape(&self.template, &mut body);
        self.copy_flags(&mut body);
        body.validate()?;
        Ok(body)
    }

    fn copy_flags(&self, body: &mut Body) {
        body.fixed = self.fixed;
        body.collide = self.collide;
        body.limit_speed = self.limit_speed;
        body.max_linear_speed = self.max_speed;
        body.max_angular_speed = self.max_wvel;
        body.use_gyro_torque = true;
        body.sleep.allowed = false;
        body.sleep.asleep = false;
        body.sleep.time = self.sleep_time;
        body.sleep.min_speed = self.sleep_min_speed;
        body.sleep.min_angular_speed = self.sleep_min_wvel;
    }

    /// `ChParticleCloud::AddParticle(initial_state)`: a particle at `pose` (frame in world axes, m), at rest, with
    /// no user load. Returns its index in the cloud. The rotation is normalized. A non-finite pose or a cloud at
    /// [MAX_PARTICLES] is refused with the system and the cloud unchanged.
    pub fn add_particle(&mut self, world: &mut System, pose: Frame) -> Result<usize, Error> {
        self.check(world)?;
        self.push_particle(world, pose)
    }

    /// [Self::add_particle] after the check of the bodies, which [Self::resize] makes once for all its particles.
    fn push_particle(&mut self, world: &mut System, pose: Frame) -> Result<usize, Error> {
        if self.particles.len() + self.parked.len() >= MAX_PARTICLES {
            return Err(Error::InvalidBody);
        }
        let body = self.make(pose)?;
        let slot = if let Some(slot) = self.parked.pop() {
            install(world, slot, body, self.collide)?;
            Slot {
                force: Vec3::ZERO,
                torque: Vec3::ZERO,
                ..slot
            }
        } else {
            let mut body = body;
            let accumulator = body.add_accumulator().ok_or(Error::InvalidBody)?;
            let identifier = body.identifier();
            let id = world.add_body(body);
            Slot {
                body: id,
                identifier,
                accumulator,
                force: Vec3::ZERO,
                torque: Vec3::ZERO,
            }
        };
        self.particles.push(slot);
        Ok(self.particles.len() - 1)
    }

    /// `ChParticleCloud::ResizeNparticles`: `count` particles, all at rest at the origin with a unit rotation and no
    /// user load, as the C++ deletes and recreates every particle. Bodies beyond the count are parked as fixed
    /// bodies without collision. A count above [MAX_PARTICLES] is refused with the system and the cloud unchanged.
    pub fn resize(&mut self, world: &mut System, count: usize) -> Result<(), Error> {
        self.check(world)?;
        if count > MAX_PARTICLES {
            return Err(Error::InvalidBody);
        }
        let fresh = self.make(Frame::IDENTITY)?;
        let mut all: Vec<Slot> = std::mem::take(&mut self.particles);
        all.append(&mut self.parked);
        for (i, slot) in all.into_iter().enumerate() {
            let slot = Slot {
                force: Vec3::ZERO,
                torque: Vec3::ZERO,
                ..slot
            };
            if i < count {
                install(world, slot, fresh.clone(), self.collide)?;
                self.particles.push(slot);
            } else {
                install(world, slot, fresh.clone(), false)?;
                world.body_mut(slot.body).ok_or(Error::InvalidBody)?.fixed = true;
                self.parked.push(slot);
            }
        }
        while self.particles.len() < count {
            self.push_particle(world, Frame::IDENTITY)?;
        }
        Ok(())
    }

    /// `ChParticleCloud::SetParticlePositions(const double*, count)`: `positions` holds x, y, z (m) of the first
    /// particles; extra positions are ignored, as the C++ takes the smaller count. A length that is not a multiple
    /// of 3 or a non-finite value is refused with every particle unchanged.
    pub fn set_particle_positions(
        &self,
        world: &mut System,
        positions: &[f64],
    ) -> Result<(), Error> {
        self.check(world)?;
        if !positions.len().is_multiple_of(3) || !positions.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidBody);
        }
        for (slot, xyz) in self.particles.iter().zip(positions.as_chunks::<3>().0) {
            let body = world.body_mut(slot.body).ok_or(Error::InvalidBody)?;
            // REF and COM share their origin, so the center moves with the particle frame.
            body.position = Vec3::new(xyz[0], xyz[1], xyz[2]);
        }
        Ok(())
    }

    /// `ChParticleCloud::SetParticlePositions(const float*, count)`: as the double version, each value promoted.
    pub fn set_particle_positions_f32(
        &self,
        world: &mut System,
        positions: &[f32],
    ) -> Result<(), Error> {
        let promoted: Vec<f64> = positions.iter().map(|&v| f64::from(v)).collect();
        self.set_particle_positions(world, &promoted)
    }

    /// `ChParticle::UserForce` (N, world axes, at the center) and `UserTorque` (N m, particle axes) of particle `n`.
    /// Both stay until changed. A non-finite load or a missing particle is refused with the load unchanged.
    pub fn set_user_load(
        &mut self,
        world: &mut System,
        n: usize,
        force: Vec3,
        torque: Vec3,
    ) -> Result<(), Error> {
        self.check(world)?;
        if !force.is_finite() || !torque.is_finite() {
            return Err(Error::InvalidBody);
        }
        let slot = self.particles.get_mut(n).ok_or(Error::InvalidBody)?;
        slot.force = force;
        slot.torque = torque;
        let slot = *slot;
        write_load(world, &slot)
    }

    /// `ChParticle::UserForce` and `UserTorque` of particle `n`.
    pub fn user_load(&self, n: usize) -> Option<(Vec3, Vec3)> {
        self.particles.get(n).map(|s| (s.force, s.torque))
    }

    /// `ChParticleCloud::ForceToRest`: zero linear and angular speeds and accelerations of every particle.
    pub fn force_to_rest(&self, world: &mut System) -> Result<(), Error> {
        self.check(world)?;
        for slot in &self.particles {
            let body = world.body_mut(slot.body).ok_or(Error::InvalidBody)?;
            body.velocity = Vec3::ZERO;
            body.angular_velocity = Vec3::ZERO;
            body.acceleration = Vec3::ZERO;
            body.angular_acceleration = Vec3::ZERO;
            body.rotation_state = None;
        }
        Ok(())
    }

    /// `ChParticleCloud::ClampSpeed`: with the limit on, scale down a linear speed above [Self::max_lin_vel] and an
    /// angular speed above [Self::max_ang_vel]. The bodies also clamp in each update, as `ChParticleCloud::Update`.
    pub fn clamp_speed(&self, world: &mut System) -> Result<(), Error> {
        self.check(world)?;
        if !self.limit_speed {
            return Ok(());
        }
        for slot in &self.particles {
            let body = world.body_mut(slot.body).ok_or(Error::InvalidBody)?;
            let w = body.angular_velocity.norm();
            if w > f64::from(self.max_wvel) {
                body.angular_velocity = body.angular_velocity * f64::from(self.max_wvel) / w;
                body.rotation_state = None;
            }
            let v = body.velocity.norm();
            if v > f64::from(self.max_speed) {
                body.velocity = body.velocity * f64::from(self.max_speed) / v;
                body.rotation_state = None;
            }
        }
        Ok(())
    }

    /// `ChParticleCloud::SetMass`, in kg. A mass that is not positive and finite is refused with every particle
    /// unchanged.
    pub fn set_mass(&mut self, world: &mut System, mass: f64) -> Result<(), Error> {
        self.check(world)?;
        if !mass.is_finite() || mass <= 0. {
            return Err(Error::InvalidBody);
        }
        self.mass = mass;
        for slot in &self.particles {
            world
                .body_mut(slot.body)
                .ok_or(Error::InvalidBody)?
                .set_mass(mass);
        }
        Ok(())
    }

    /// `ChParticleCloud::GetMass`, in kg.
    pub fn mass(&self) -> f64 {
        self.mass
    }

    /// `ChParticleCloud::SetInertia`: the symmetric tensor in particle axes (kg m²). An asymmetric tensor or one that
    /// is not positive definite is refused with every particle unchanged.
    pub fn set_inertia(&mut self, world: &mut System, tensor: [[f64; 3]; 3]) -> Result<(), Error> {
        let [[xx, xy, xz], [yx, yy, yz], [zx, zy, zz]] = tensor;
        if xy != yx || xz != zx || yz != zy {
            return Err(Error::InvalidBody);
        }
        self.set_tensor(world, Vec3::new(xx, yy, zz), Vec3::new(xy, xz, yz))
    }

    /// `ChParticleCloud::SetInertiaXX`: moments of inertia in particle axes (kg m²), the products kept.
    pub fn set_inertia_xx(&mut self, world: &mut System, moments: Vec3) -> Result<(), Error> {
        self.set_tensor(world, moments, self.inertia_xy)
    }

    /// `ChParticleCloud::SetInertiaXY`: products of inertia xy, xz, yz in particle axes (kg m²).
    pub fn set_inertia_xy(&mut self, world: &mut System, products: Vec3) -> Result<(), Error> {
        self.set_tensor(world, self.inertia_xx, products)
    }

    /// `ChParticleCloud::GetInertiaXX`, in kg m².
    pub fn inertia_xx(&self) -> Vec3 {
        self.inertia_xx
    }

    /// `ChParticleCloud::GetInertiaXY`: xy, xz, yz in kg m².
    pub fn inertia_xy(&self) -> Vec3 {
        self.inertia_xy
    }

    fn set_tensor(&mut self, world: &mut System, xx: Vec3, xy: Vec3) -> Result<(), Error> {
        self.check(world)?;
        // The tensor must give a valid body even for an empty cloud; then shape every particle before changing one.
        Body::from_local_inertia(self.mass, Frame::IDENTITY, xx, xy)?;
        let shaped = self
            .particles
            .iter()
            .map(|slot| {
                let body = world.body(slot.body).ok_or(Error::InvalidBody)?;
                Body::from_local_inertia(self.mass, body.reference_moving_frame().frame, xx, xy)
            })
            .collect::<Result<Vec<_>, _>>()?;
        for (slot, shaped) in self.particles.iter().zip(shaped) {
            let body = world.body_mut(slot.body).ok_or(Error::InvalidBody)?;
            body.inertia = shaped.inertia;
            body.reference_to_com = shaped.reference_to_com;
            body.position = shaped.position;
            body.orientation = shaped.orientation;
            body.rotation_state = None;
        }
        self.inertia_xx = xx;
        self.inertia_xy = xy;
        for slot in self.particles.clone() {
            write_load(world, &slot)?;
        }
        Ok(())
    }

    /// `ChParticleCloud::EnableCollision`.
    pub fn enable_collision(&mut self, world: &mut System, state: bool) -> Result<(), Error> {
        self.check(world)?;
        self.collide = state;
        for slot in &self.particles {
            world.set_collision_enabled(slot.body, state);
        }
        Ok(())
    }

    /// `ChParticleCloud::IsCollisionEnabled`.
    pub fn is_collision_enabled(&self) -> bool {
        self.collide
    }

    /// `ChParticleCloud::SetFixed`: every particle keeps its pose and stored speeds.
    pub fn set_fixed(&mut self, world: &mut System, state: bool) -> Result<(), Error> {
        self.check(world)?;
        self.fixed = state;
        for slot in &self.particles {
            world.body_mut(slot.body).ok_or(Error::InvalidBody)?.fixed = state;
        }
        Ok(())
    }

    /// `ChParticleCloud::IsActive`: not fixed.
    pub fn is_active(&self) -> bool {
        !self.fixed
    }

    /// `ChParticleCloud::SetLimitSpeed`.
    pub fn set_limit_speed(&mut self, world: &mut System, state: bool) -> Result<(), Error> {
        self.check(world)?;
        self.limit_speed = state;
        self.write_flags(world)
    }

    /// Whether the speed limit is on.
    pub fn limit_speed(&self) -> bool {
        self.limit_speed
    }

    /// `ChParticleCloud::SetMaxLinVel`, in m/s, stored as a float. A negative or non-finite speed is refused.
    pub fn set_max_lin_vel(&mut self, world: &mut System, speed: f32) -> Result<(), Error> {
        self.check(world)?;
        if !speed.is_finite() || speed < 0. {
            return Err(Error::InvalidBody);
        }
        self.max_speed = speed;
        self.write_flags(world)
    }

    /// `ChParticleCloud::GetMaxLinVel`, in m/s.
    pub fn max_lin_vel(&self) -> f32 {
        self.max_speed
    }

    /// `ChParticleCloud::SetMaxAngVel`, in rad/s, stored as a float. A negative or non-finite speed is refused.
    pub fn set_max_ang_vel(&mut self, world: &mut System, speed: f32) -> Result<(), Error> {
        self.check(world)?;
        if !speed.is_finite() || speed < 0. {
            return Err(Error::InvalidBody);
        }
        self.max_wvel = speed;
        self.write_flags(world)
    }

    /// `ChParticleCloud::GetMaxAngVel`, in rad/s.
    pub fn max_ang_vel(&self) -> f32 {
        self.max_wvel
    }

    /// `ChParticleCloud::SetSleepTime`, in s. Stored only: particles do not sleep.
    pub fn set_sleep_time(&mut self, time: f32) {
        self.sleep_time = time;
    }

    /// `ChParticleCloud::GetSleepTime`, in s.
    pub fn sleep_time(&self) -> f32 {
        self.sleep_time
    }

    /// `ChParticleCloud::SetSleepMinLinVel`, in m/s. Stored only.
    pub fn set_sleep_min_lin_vel(&mut self, speed: f32) {
        self.sleep_min_speed = speed;
    }

    /// `ChParticleCloud::GetSleepMinLinVel`, in m/s.
    pub fn sleep_min_lin_vel(&self) -> f32 {
        self.sleep_min_speed
    }

    /// `ChParticleCloud::SetSleepMinAngVel`, in rad/s. Stored only.
    pub fn set_sleep_min_ang_vel(&mut self, speed: f32) {
        self.sleep_min_wvel = speed;
    }

    /// `ChParticleCloud::GetSleepMinAngVel`, in rad/s.
    pub fn sleep_min_ang_vel(&self) -> f32 {
        self.sleep_min_wvel
    }

    fn write_flags(&self, world: &mut System) -> Result<(), Error> {
        for slot in &self.particles {
            let body = world.body_mut(slot.body).ok_or(Error::InvalidBody)?;
            body.limit_speed = self.limit_speed;
            body.max_linear_speed = self.max_speed;
            body.max_angular_speed = self.max_wvel;
        }
        Ok(())
    }

    /// `ChParticleCloud::RegisterColorCallback`.
    pub fn register_color_callback(&mut self, callback: Option<ColorCallback>) {
        self.color = callback;
    }

    /// `ChParticleCloud::UseDynamicColors`: a color callback is registered.
    pub fn use_dynamic_colors(&self) -> bool {
        self.color.is_some()
    }

    /// `ChParticleCloud::GetVisualColor`: the callback color, or white (`ChColor()`).
    pub fn visual_color(&self, world: &System, n: usize) -> [f32; 3] {
        match &self.color {
            Some(f) => f(n, self, world),
            None => [1., 1., 1.],
        }
    }

    /// `ChParticleCloud::RegisterVisibilityCallback`.
    pub fn register_visibility_callback(&mut self, callback: Option<VisibilityCallback>) {
        self.visibility = callback;
    }

    /// `ChParticleCloud::IsVisible`: the callback answer, or true.
    pub fn is_visible(&self, world: &System, n: usize) -> bool {
        match &self.visibility {
            Some(f) => f(n, self, world),
            None => true,
        }
    }
}

/// The collision shape, envelope, filter and materials of the template.
fn copy_shape(template: &Body, body: &mut Body) {
    body.radius = template.radius;
    body.cuboid = template.cuboid;
    body.capsule = template.capsule;
    body.cylinder = template.cylinder;
    body.mesh = template.mesh.clone();
    body.shapes = template.shapes.clone();
    body.mesh_sweep_radius = template.mesh_sweep_radius;
    body.collision_envelope = template.collision_envelope;
    body.mesh_box_margin = template.mesh_box_margin;
    body.mesh_cylinder_margin = template.mesh_cylinder_margin;
    body.material = template.material;
    body.resistance = template.resistance;
    body.compliance = template.compliance;
    body.cohesion_impulse = template.cohesion_impulse;
    body.hertz_material = template.hertz_material;
    body.smc_material = template.smc_material;
    body.family = template.family;
    body.mask = template.mask;
}

/// Put `fresh` at rest in place of the body of `slot`, keeping its identity and its accumulators, with an empty load
/// and the collision state `collide`.
fn install(world: &mut System, slot: Slot, fresh: Body, collide: bool) -> Result<(), Error> {
    let target = world.body_mut(slot.body).ok_or(Error::InvalidBody)?;
    let mass = fresh.mass();
    target.set_mass(mass);
    target.position = fresh.position;
    target.orientation = fresh.orientation;
    target.reference_to_com = fresh.reference_to_com;
    target.velocity = Vec3::ZERO;
    target.angular_velocity = Vec3::ZERO;
    target.acceleration = Vec3::ZERO;
    target.angular_acceleration = Vec3::ZERO;
    target.rotation_state = None;
    target.inertia = fresh.inertia;
    target.fixed = fresh.fixed;
    target.limit_speed = fresh.limit_speed;
    target.max_linear_speed = fresh.max_linear_speed;
    target.max_angular_speed = fresh.max_angular_speed;
    target.use_gyro_torque = true;
    target.sleep = fresh.sleep;
    copy_shape(&fresh, target);
    target.empty_accumulator(slot.accumulator);
    if world.set_collision_enabled(slot.body, collide) {
        Ok(())
    } else {
        Err(Error::InvalidBody)
    }
}

/// Write the user load of a particle into its accumulator: the force in world axes at the center, the torque turned
/// from particle axes into the principal axes that the body accumulates in.
fn write_load(world: &mut System, slot: &Slot) -> Result<(), Error> {
    let body = world.body_mut(slot.body).ok_or(Error::InvalidBody)?;
    let torque: Vec3 = body.reference_to_com.rotation.rotate(slot.torque);
    let previous = body
        .accumulator(slot.accumulator)
        .ok_or(Error::InvalidBody)?;
    body.empty_accumulator(slot.accumulator);
    let center = body.position;
    if !(body.accumulate_force(slot.accumulator, slot.force, center, false)
        && body.accumulate_torque(slot.accumulator, torque, true))
    {
        body.empty_accumulator(slot.accumulator);
        let _ = body.accumulate_force(slot.accumulator, previous.force, center, false);
        let _ = body.accumulate_torque(slot.accumulator, previous.torque, true);
        return Err(Error::InvalidBody);
    }
    Ok(())
}
