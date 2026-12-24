//! Contact information of `ChSystemDem`: `SetRecordingContactInfo`,
//! `GetContacts` (`ChSystemDem::Contact`), `getNormalForce`,
//! `getSlidingFrictionForce`, `getRollingFrictionTorque`, `getRollingVrot`,
//! `getRollingCharContactTime`, `getNeighbors` and `GetParticleLinAcc`, and
//! the delay of rolling resistance of the material-based law
//! (`evaluateRollingFriction` of `ChDemSMC.cuh` and
//! `EvaluateRollingFriction` of `ChDemBoundaryConditions.cuh`).
use super::{json::FrictionMode, Contact, Dem, Vec3};

/// `PI_F` of `ChDemSMC.cuh`, the value of pi in the pair delay, kept
/// truncated as the compiled code has it.
#[allow(clippy::approx_constant)]
pub const PAIR_PI: f64 = 3.1415926;
/// `GPU_PI_F` of `chrono/gpu/ChGpuRuntime.h`, the value of pi in the
/// boundary delay, kept truncated as the compiled code has it.
#[allow(clippy::approx_constant)]
pub const BOUNDARY_PI: f64 = 3.141592654;

/// `ChSystemDem::Contact` with the values of the per-contact getters. All
/// vectors act on `particle`, in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactRecord {
    /// `particle`: index of the grain.
    pub particle: usize,
    /// `partner`: the other grain, or the boundary ID when `boundary`.
    pub partner: usize,
    /// `boundary`: whether the partner is a boundary condition.
    pub boundary: bool,
    /// `normal_force` (N), cohesion and adhesion excluded.
    pub normal_force: Vec3,
    /// `tangential_force` (N).
    pub tangential_force: Vec3,
    /// `tangential_displacement` (m), zero without multi-step friction.
    pub tangential_displacement: Vec3,
    /// `rolling_friction_torque` (N m), zero without rolling resistance.
    pub rolling_torque: Vec3,
    /// `v_rot` (m/s): relative spin times the arm from the contact point to
    /// the grain centre, for grain pairs while rolling resistance acts.
    pub rolling_velocity: Vec3,
    /// `char_collision_time` (s) of the material-based law, else zero.
    pub collision_time: f64,
}

/// The other side of a contact for the per-contact getters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactPartner {
    /// Another grain by index.
    Particle(usize),
    /// A boundary by ID.
    Boundary(usize),
}

/// `t_collision` (s) of `evaluateRollingFriction`: the contact time of the
/// linear spring-damper with the stiffness `4/3 E sqrt(R)` and the damping
/// `-2 sqrt(5/3 m E) beta R^(1/4)` of an effective modulus `young` (Pa),
/// radius (m), restitution factor `beta` and mass (kg), with the value of pi
/// given. None when the damping ratio reaches one: rolling then acts at
/// once.
pub fn collision_time(young: f64, radius: f64, beta: f64, mass: f64, pi: f64) -> Option<f64> {
    let stiffness = 4. / 3. * young * radius.sqrt();
    let damping = -2. * (5. / 3. * mass * young).sqrt() * beta * radius.powf(0.25);
    let ratio = damping / (2. * (stiffness * mass).sqrt());
    (ratio < 1.).then(|| pi * (mass / (stiffness * (1. - ratio * ratio))).sqrt())
}

/// `evaluateRollingFriction` and `EvaluateRollingFriction`: whether rolling
/// resistance acts after a contact has lasted `duration` (s). It waits for
/// one collision time, as both C++ functions do with a length unit of 1 m.
pub fn rolling_acts(young: f64, radius: f64, beta: f64, mass: f64, duration: f64, pi: f64) -> bool {
    collision_time(young, radius, beta, mass, pi).is_none_or(|t| duration > t)
}

impl Dem {
    /// `SetRecordingContactInfo`. Off by default. Changing it clears the
    /// records of the last step.
    pub fn set_recording_contact_info(&mut self, record: bool) {
        self.recording = record;
        self.records.clear();
    }

    /// Whether contacts are recorded.
    pub fn recording_contact_info(&self) -> bool {
        self.recording
    }

    /// `CHDEM_FRICTION_MODE` of the current contact law: multi-step with a
    /// shear history, single-step with friction, otherwise frictionless.
    pub fn friction_mode(&self) -> FrictionMode {
        let coefficients = match self.surfaces {
            Some(surfaces) => surfaces.iter().any(|c| c.friction > 0.),
            None => self.friction.is_some_and(|f| f.coefficient > 0.),
        };
        let friction = coefficients || self.materials.is_some_and(|(_, mu)| mu > 0.);
        match (self.multi_step, friction) {
            (true, _) => FrictionMode::MultiStep,
            (false, true) => FrictionMode::SingleStep,
            (false, false) => FrictionMode::Frictionless,
        }
    }

    /// `GetContacts`: the contacts of the last accepted step, each grain
    /// pair once with the forces on the grain of the smaller index. None,
    /// where C++ returns false, without recording or friction. Boundary
    /// contacts come only with the material-based law, as documented in
    /// `ChSystemDem.h`; mesh contacts are not reported.
    pub fn contacts(&self) -> Option<&[ContactRecord]> {
        (self.recording && self.friction_mode() != FrictionMode::Frictionless)
            .then_some(&self.records[..])
    }

    fn record(&self, particle: usize, partner: ContactPartner) -> Option<(ContactRecord, f64)> {
        if !self.recording {
            return None;
        }
        let (a, b, boundary, sign) = match partner {
            ContactPartner::Particle(j) if j < particle => (j, particle, false, -1.),
            ContactPartner::Particle(j) => (particle, j, false, 1.),
            ContactPartner::Boundary(id) => (particle, id, true, 1.),
        };
        let found = self
            .records
            .iter()
            .find(|r| r.particle == a && r.partner == b && r.boundary == boundary);
        Some(found.map_or(
            (
                ContactRecord {
                    particle,
                    partner: b,
                    boundary,
                    normal_force: Vec3::ZERO,
                    tangential_force: Vec3::ZERO,
                    tangential_displacement: Vec3::ZERO,
                    rolling_torque: Vec3::ZERO,
                    rolling_velocity: Vec3::ZERO,
                    collision_time: 0.,
                },
                1.,
            ),
            |r| (*r, sign),
        ))
    }

    /// `getNormalForce` (N) on `particle`, zero when they do not touch.
    /// None, where C++ exits, without recording.
    pub fn normal_force(&self, particle: usize, partner: ContactPartner) -> Option<Vec3> {
        self.record(particle, partner)
            .map(|(r, s)| r.normal_force * s)
    }

    /// `getSlidingFrictionForce` (N) on `particle`.
    pub fn sliding_friction_force(&self, particle: usize, partner: ContactPartner) -> Option<Vec3> {
        self.record(particle, partner)
            .map(|(r, s)| r.tangential_force * s)
    }

    /// `getRollingFrictionTorque` (N m) on `particle`.
    pub fn rolling_friction_torque(
        &self,
        particle: usize,
        partner: ContactPartner,
    ) -> Option<Vec3> {
        self.record(particle, partner)
            .map(|(r, s)| r.rolling_torque * s)
    }

    /// `getRollingVrot` (m/s) as seen from `particle`.
    pub fn rolling_velocity(&self, particle: usize, partner: ContactPartner) -> Option<Vec3> {
        self.record(particle, partner)
            .map(|(r, _)| r.rolling_velocity)
    }

    /// `getRollingCharContactTime` (s). Zero while every rolling
    /// coefficient is zero, the `NO_RESISTANCE` mode in which the C++
    /// returns 0 (`ChSystemDem_impl.cpp:512`).
    pub fn rolling_collision_time(&self, particle: usize, partner: ContactPartner) -> Option<f64> {
        let resistance = self.rolling_resistance();
        self.record(particle, partner)
            .map(|(r, _)| if resistance { r.collision_time } else { 0. })
    }

    // CHDEM_ROLLING_MODE other than NO_RESISTANCE.
    pub(super) fn rolling_resistance(&self) -> bool {
        self.rolling != [0.; 2] || self.mesh_rolling.is_some_and(|c| c != 0.)
    }

    /// `getNeighbors`: the partners of a grain in the last accepted step,
    /// grains and then boundaries by ID, mesh and cone contacts excluded.
    /// None for an unknown grain.
    pub fn neighbors(&self, particle: usize) -> Option<Vec<ContactPartner>> {
        if particle >= self.particles.len() {
            return None;
        }
        let mut list = Vec::new();
        for &key in &self.contact_keys {
            let partner = match key {
                Contact::Pair(i, j) if i == particle => ContactPartner::Particle(j),
                Contact::Pair(i, j) if j == particle => ContactPartner::Particle(i),
                Contact::Pair(..) => continue,
                other => match self.boundary_of(other) {
                    Some((i, id)) if i == particle => ContactPartner::Boundary(id),
                    _ => continue,
                },
            };
            list.push(partner);
        }
        list.sort_by_key(|p| match *p {
            ContactPartner::Particle(j) => (0, j),
            ContactPartner::Boundary(id) => (1, id),
        });
        Some(list)
    }

    /// `GetParticleLinAcc` (m/s^2): gravity plus the contact force over the
    /// mass in the last accepted step, fixed grains included. Zero before the
    /// first step.
    pub fn particle_acceleration(&self, particle: usize) -> Option<Vec3> {
        if particle >= self.particles.len() {
            return None;
        }
        Some(
            self.accelerations
                .get(particle)
                .copied()
                .unwrap_or(Vec3::ZERO),
        )
    }

    // The grain and boundary ID of a boundary contact key.
    pub(super) fn boundary_of(&self, key: Contact) -> Option<(usize, usize)> {
        use super::BoundaryKind as B;
        let walls = self.wall_forces.len();
        match key {
            Contact::Wall(i, side) if side < walls => Some((i, side)),
            Contact::Wall(i, k) => Some((i, self.boundary_id(B::Plane(k - walls))?)),
            Contact::Cylinder(i, k) => Some((i, self.boundary_id(B::Cylinder(k))?)),
            Contact::Sphere(i, k) => Some((i, self.boundary_id(B::Sphere(k))?)),
            Contact::Pair(..) | Contact::Mesh(..) => None,
        }
    }
}
