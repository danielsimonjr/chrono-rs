//! Rigid bodies with principal-axis inertia, translational spring dampers and
//! sphere, capsule, cylinder, cuboid and triangle mesh contacts with optional
//! sliding friction. Quantities are in world coordinates unless noted.

mod accumulator;
mod applied;
pub use accumulator::BodyAccumulator;
mod callbacks;
mod collision_draw;
pub use collision_draw::{
    CollisionLine, VisualizationCallback, VIS_AABB, VIS_CONTACTS, VIS_SHAPES,
};
mod collision_bounds;
mod contact;

/// A material key follows its witness through every solver veto, even for coincident contacts.
pub(crate) fn retain_hits(
    hits: &mut Vec<Hit>,
    children: &mut Vec<u64>,
    mut keep: impl FnMut(&Hit) -> bool,
) {
    if children.is_empty() {
        hits.retain(keep);
        return;
    }
    let mut read = 0;
    let mut write = 0;
    hits.retain(|hit| {
        let accepted = keep(hit);
        if accepted && read < children.len() {
            children[write] = children[read];
            write += 1;
        }
        read += 1;
        accepted
    });
    children.truncate(write);
}

mod contact_work;
mod copy;
mod external_dynamics;
pub use external_dynamics::{
    DaeModel, External, ExternalDae, ExternalOde, LinearOde, OdeModel, PendulumDae, RotorDae,
    VanDerPolOde, FD_DELTA as EXTERNAL_FD_DELTA, MAX_ITEMS as MAX_EXTERNAL_ITEMS,
    MAX_STATES as MAX_EXTERNAL_STATES, MAX_TOTAL_STATES as MAX_EXTERNAL_TOTAL,
};
mod conveyor;
mod feeder;
pub(crate) use feeder::feed;
pub use feeder::{Feeder, MAX_FEEDERS};
mod hydraulic_implicit;
pub use conveyor::{Conveyor, ConveyorRecord, CONVEYOR_PLATE_MASS};
mod particle_cloud;
pub use particle_cloud::{
    CloudRecord, ColorCallback, ParticleCloud, VisibilityCallback, MAX_PARTICLES,
};
mod manifolds;
pub use hydraulic_implicit::{HydraulicMarkers, HydraulicWrench};
pub use manifolds::ContactManifold;
mod impact;
mod proximity;
mod remove;
pub use callbacks::{BroadphaseCallback, NarrowphaseCallback};
pub use proximity::AddProximityCallback;
pub use remove::{BodyCounts, ShaftCounts};
mod ray;
pub use ray::{RayFilter, RayHit};
mod mesh_step;
pub use impact::{ImpactWitness, MeshImpactPrediction};
pub use mesh_step::{
    LoadedMeshBalance, LoadedMeshGroupStep, MeshBodyImpulse, MeshGroupImpact, MeshGroupStep,
    MeshPairStep, MeshStepError, MeshStepImpulse,
};
pub(crate) mod smc;
mod tracked;
pub use smc::{HertzMaterial, Smc, SmcAdhesion, SmcMaterial, SmcModel};
pub mod contact_material;
pub mod link_mask;
mod physical_smc;
pub use physical_smc::{
    physical_smc_force, PhysicalSmcError, PhysicalSmcLaw, PhysicalSmcSettings, TangentialModel,
};
mod material;
pub mod object;
mod sleep;
pub use material::{ContactCompliance, ContactResistance, Material};
pub use sleep::Sleep;

use crate::broadphase::Sweep;
use crate::geometry::{Capsule, CollisionMesh, Cuboid, Cylinder};
use crate::hydraulic::{Actuator, Mount, Response, State};
use crate::links::LinkTsda;
use crate::loads::{BodyLoad, Bushing};
use crate::math::{Frame, Quat, Vec3};
use crate::solver::{Apgd, ChronoPsor, PJacobi};
use crate::tsda::ForceLaw;
pub use contact::{ContactLoad, ContactReport, ContactWrench, Hit, MeshContactMode};
pub use contact_work::{ContactPower, ContactWork};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidBody,
    InvalidSpring,
    InvalidHydraulic,
    InvalidStep,
    InvalidEnvironment,
    ConstraintFailure,
    InvalidExternal,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidBody => "invalid body state or load",
            Self::InvalidHydraulic => "invalid hydraulic actuator state or mounting geometry",
            Self::InvalidSpring => "invalid spring endpoints or coefficients",
            Self::InvalidStep => "time step must advance time by a finite positive amount",
            Self::InvalidEnvironment => "invalid gravity or contact coefficients",
            Self::ConstraintFailure => "joint or contact constraint projection failed",
            Self::InvalidExternal => {
                "external dynamics item refused its state or has a singular block"
            }
        })
    }
}

impl std::error::Error for Error {}

fn nonnegative(value: f64) -> bool {
    value.is_finite() && value >= 0.0
}

pub(crate) fn valid_nsc_coefficient(x: f64) -> bool {
    nonnegative(x) && (x as f32).is_finite() && (x == 0. || x as f32 > 0.)
}

/// A rigid body. `Clone` follows the copy constructor of ChBodyFrame: the
/// copy starts with no force accumulators. A [System] clone keeps them, as
/// a state snapshot must.
#[derive(Debug)]
pub struct Body {
    mass: f64,
    pub position: Vec3,
    pub velocity: Vec3,
    /// Rotation from local principal axes to world axes.
    pub orientation: Quat,
    // ChFrame::SetRot(matrix) stores both the matrix and the extracted
    // quaternion. They can differ after a round trip by a few ulps.
    assigned_basis: Option<std::sync::Arc<(Quat, crate::mbd_matrix::Matrix33)>>,
    /// Rigid pose of the collision reference frame in mass-center axes.
    /// Use a unit rotation. Identity makes REF and COM coincide.
    pub reference_to_com: Frame,
    pub angular_velocity: Vec3,
    // Unrounded ChFrameMoving state after a sliding contact. A spin edit
    // invalidates only the derivative, while a pose edit invalidates both.
    pub(crate) rotation_state: Option<(Quat, Option<Quat>)>,
    // Pose-only scatter keeps ChFrameMoving's previous second derivative.
    scatter_qddot: Option<Quat>,
    // The part `s` of q̇ = (0, ω/2) q + s q that a frame setter left along q, with the q and ω that it belongs to.
    rate_along: Option<(Quat, Vec3, f64)>,
    /// Center acceleration in world axes (m/s²), updated on each accepted step.
    pub acceleration: Vec3,
    /// Angular acceleration in world axes (rad/s²) at the updated pose.
    pub angular_acceleration: Vec3,
    /// Apply linear and angular speed limits when updating the body.
    pub limit_speed: bool,
    /// Linear speed limit in m/s, stored as a float as in ChBody.
    pub max_linear_speed: f32,
    /// Angular speed limit in rad/s.
    pub max_angular_speed: f32,
    /// Include the gyroscopic term in the rigid-body equations of motion.
    pub use_gyro_torque: bool,
    /// Positive moments of inertia in the local frame.
    pub inertia: Vec3,
    /// ChBody::SetFixed: the body is inactive and keeps its pose and stored
    /// velocities, which SMC contacts and springs read (a conveyor surface).
    pub fixed: bool,
    /// ChBody sleeping state and thresholds.
    pub sleep: Sleep,
    /// Radius of a sphere centered at REF. Zero disables the sphere.
    pub radius: f64,
    /// Collision box centered and aligned with REF. Requires zero radius.
    pub cuboid: Option<Cuboid>,
    /// Capsule centered on REF along its Z axis. Exclusive with other shapes.
    pub capsule: Option<Capsule>,
    /// Flat-ended cylinder centered on REF along its Z axis. Exclusive with other shapes.
    pub cylinder: Option<Cylinder>,
    /// Two-sided surface in the local reference frame. Supports contact
    /// with every primitive. Exclusive with other shapes.
    pub mesh: Option<CollisionMesh>,
    /// Sweep radius in metres against spheres, boxes, capsules, cylinders and other meshes. A zero sum
    /// leaves two triangle surfaces without a penetrating contact band.
    pub mesh_sweep_radius: f64,
    /// Additional NSC collision detection distance in metres. A new body
    /// takes [Body::NSC_ENVELOPE]; SMC contacts ignore it, as the zero
    /// envelope of ChSystemSMC.
    pub collision_envelope: f64,
    /// Internal Bullet rounding margin in metres for box contacts with
    /// triangle meshes and direct pairs in the scalar BB mesh tree.
    /// Must be smaller than every box half-length. [Body::cuboid] sets
    /// [Body::SAFE_MARGIN].
    /// Zero disables rounding and is required on other shapes.
    pub mesh_box_margin: f64,
    /// Internal Bullet rounding margin in metres for cylinder contacts with
    /// triangle meshes and direct pairs in the scalar BB mesh tree.
    /// Must be smaller than the radius and half-height. [Body::cylinder]
    /// sets [Body::SAFE_MARGIN].
    /// Zero disables rounding and is required on other shapes.
    pub mesh_cylinder_margin: f64,
    /// Per-surface overrides of the world's contact parameters.
    pub material: Material,
    /// Rolling and spinning resistance for non-smooth rigid contact.
    pub resistance: ContactResistance,
    /// Optional deformation of non-smooth contacts. Zero is rigid.
    pub compliance: ContactCompliance,
    /// Cohesion per detected NSC contact in N s. For a given tensile
    /// force, multiply by the step duration. The smaller surface value wins.
    pub cohesion_impulse: f64,
    /// Elastic constants used by the Hertz smooth contact law.
    pub hertz_material: HertzMaterial,
    /// Prescribed smooth contact coefficients and adhesion parameters.
    pub smc_material: SmcMaterial,
    /// Collision family in 0..=15.
    pub family: u8,
    /// The pose in mass-center axes of the Bullet collision object that holds the primitive shape as the child of a
    /// compound, as ChCollisionModelBullet does for a shape with a frame of its own. None for a centered shape.
    pub(crate) compound: Option<Frame>,
    /// The shapes of [Self::set_collision_model] when they are more than one shape at REF. Exclusive with other shapes.
    pub(crate) shapes: Option<std::sync::Arc<crate::geometry::shape_list::ShapeList>>,
    /// Allowed partner families, one bit per family. Both masks must admit a pair.
    pub mask: u16,
    /// ChBody::EnableCollision: a disabled body keeps its shape and its filter, but it has no contacts and no ray
    /// hits. A new body is enabled, unlike a new ChBody, and collides as soon as it has a shape.
    /// [System::set_collision_enabled] also keeps the order of calls between two steps.
    pub collide: bool,
    // Taken out by [System::remove_body]: a fixed placeholder that keeps the indices of the other bodies.
    pub(crate) removed: bool,
    /// The ChObj identity: identifier, name and tag.
    info: object::ObjectInfo,
    accumulators: Vec<BodyAccumulator>,
    force: Vec3,
    torque: Vec3,
    /// The arbitrary data of ChContactable::SetUserData, see [Body::set_user_data].
    user_data: Option<UserData>,
}

impl Body {
    /// Every field, the accumulators included: the copy that a state
    /// snapshot or a rollback needs.
    pub(crate) fn snapshot(&self) -> Self {
        let Self {
            mass,
            position,
            velocity,
            orientation,
            assigned_basis,
            reference_to_com,
            angular_velocity,
            rotation_state,
            scatter_qddot,
            rate_along,
            acceleration,
            angular_acceleration,
            limit_speed,
            max_linear_speed,
            max_angular_speed,
            use_gyro_torque,
            inertia,
            fixed,
            sleep,
            radius,
            cuboid,
            capsule,
            cylinder,
            mesh,
            mesh_sweep_radius,
            collision_envelope,
            mesh_box_margin,
            mesh_cylinder_margin,
            material,
            resistance,
            compliance,
            cohesion_impulse,
            hertz_material,
            smc_material,
            compound,
            shapes,
            family,
            mask,
            collide,
            removed,
            info,
            accumulators,
            force,
            torque,
            user_data,
        } = self;
        Self {
            mass: *mass,
            position: *position,
            velocity: *velocity,
            orientation: *orientation,
            assigned_basis: assigned_basis.clone(),
            reference_to_com: *reference_to_com,
            angular_velocity: *angular_velocity,
            rotation_state: *rotation_state,
            scatter_qddot: *scatter_qddot,
            rate_along: *rate_along,
            acceleration: *acceleration,
            angular_acceleration: *angular_acceleration,
            limit_speed: *limit_speed,
            max_linear_speed: *max_linear_speed,
            max_angular_speed: *max_angular_speed,
            use_gyro_torque: *use_gyro_torque,
            inertia: *inertia,
            fixed: *fixed,
            sleep: *sleep,
            radius: *radius,
            cuboid: *cuboid,
            capsule: *capsule,
            cylinder: *cylinder,
            mesh: mesh.clone(),
            mesh_sweep_radius: *mesh_sweep_radius,
            collision_envelope: *collision_envelope,
            mesh_box_margin: *mesh_box_margin,
            mesh_cylinder_margin: *mesh_cylinder_margin,
            material: *material,
            resistance: *resistance,
            compliance: *compliance,
            cohesion_impulse: *cohesion_impulse,
            hertz_material: *hertz_material,
            smc_material: *smc_material,
            compound: *compound,
            shapes: shapes.clone(),
            family: *family,
            mask: *mask,
            collide: *collide,
            removed: *removed,
            info: info.snapshot(),
            accumulators: accumulators.clone(),
            force: *force,
            torque: *torque,
            user_data: user_data.clone(),
        }
    }
}

impl Body {
    /// `ChObj::GetIdentifier`: unique among the objects of the process (of the Wasm instance).
    pub fn identifier(&self) -> u32 {
        self.info.identifier()
    }

    /// `ChObj::GetTag`, -1 until set.
    pub fn tag(&self) -> i32 {
        self.info.tag()
    }

    /// `ChObj::SetTag`.
    pub fn set_tag(&mut self, tag: i32) {
        self.info.set_tag(tag);
    }

    /// `ChObj::GetName`, `_obj_<identifier>` until set.
    pub fn name(&self) -> std::borrow::Cow<'_, str> {
        self.info.name()
    }

    /// `ChObj::SetName`. A name longer than [object::MAX_NAME] bytes is rejected and the old one kept.
    pub fn set_name(&mut self, name: &str) -> bool {
        self.info.set_name(name)
    }
}

impl Clone for Body {
    /// `ChBody(const ChBody&)`: the accumulators are not copied, and the
    /// copy takes a new identifier and tag -1 with the same name, as
    /// `ChObj(const ChObj&)` does. The one-step loads of [Body::apply_force]
    /// are copied.
    fn clone(&self) -> Self {
        Self {
            accumulators: Vec::new(),
            user_data: None,
            info: self.info.duplicate(),
            ..self.snapshot()
        }
    }
}

/// The bodies of a [System]. Cloning it snapshots every body with its
/// accumulators, unlike `Body::clone`.
#[derive(Debug, Default)]
pub(crate) struct Bodies(Vec<Body>);

impl Clone for Bodies {
    fn clone(&self) -> Self {
        Self(self.0.iter().map(Body::snapshot).collect())
    }
}

impl core::ops::Deref for Bodies {
    type Target = Vec<Body>;
    fn deref(&self) -> &Vec<Body> {
        &self.0
    }
}

impl core::ops::DerefMut for Bodies {
    fn deref_mut(&mut self) -> &mut Vec<Body> {
        &mut self.0
    }
}

impl<'a> IntoIterator for &'a Bodies {
    type Item = &'a Body;
    type IntoIter = core::slice::Iter<'a, Body>;
    fn into_iter(self) -> Self::IntoIter {
        self.0.iter()
    }
}

impl<'a> IntoIterator for &'a mut Bodies {
    type Item = &'a mut Body;
    type IntoIter = core::slice::IterMut<'a, Body>;
    fn into_iter(self) -> Self::IntoIter {
        self.0.iter_mut()
    }
}

impl From<Vec<Body>> for Bodies {
    fn from(bodies: Vec<Body>) -> Self {
        Self(bodies)
    }
}

impl Body {
    /// Collision envelope in metres that ChSystemNSC suggests to every new
    /// collision model (`ChCollisionModel::SetDefaultSuggestedEnvelope(0.03)`,
    /// ChSystemNSC.cpp:41).
    pub const NSC_ENVELOPE: f64 = 0.03;
    /// Inward safe margin in metres that ChSystemNSC and ChSystemSMC suggest
    /// (`SetDefaultSuggestedMargin(0.01)`, ChSystemNSC.cpp:42). Bullet rounds
    /// boxes and cylinders by the envelope plus this value, computed before
    /// ChCollisionModelBullet::Populate clamps the model margin; the clamped
    /// value only sets the reporting distance (ChCollisionSystemBullet.cpp:252).
    pub const SAFE_MARGIN: f64 = 0.01;

    /// Set the Bullet rounding of a box or cylinder from a suggested safe
    /// margin in metres, as `ChCollisionModel::SetSafeMargin` before the
    /// shape is added. The rounding is the suggested value; when it is not
    /// below the shortest half-extent, where Bullet's core box or cylinder
    /// vanishes, it takes the clamp of ChCollisionModelBullet::Populate: a
    /// tenth of the shortest box side, a fifth of the smaller of cylinder
    /// radius and half-height. Other shapes are left as they are. Returns
    /// false, with the body unchanged, for a negative or non-finite margin.
    pub fn set_safe_margin(&mut self, suggested: f64) -> bool {
        if !nonnegative(suggested) {
            return false;
        }
        let rounding = |half_extent: f64, clamp: f64| {
            if suggested < half_extent {
                suggested
            } else {
                clamp
            }
        };
        if let Some(shape) = self.cuboid {
            let lengths = shape.lengths();
            let shortest = lengths.x.min(lengths.y).min(lengths.z);
            self.mesh_box_margin = rounding(0.5 * shortest, 0.1 * shortest);
        } else if let Some(shape) = self.cylinder {
            let smaller = shape.radius().min(0.5 * shape.height());
            self.mesh_cylinder_margin = rounding(smaller, 0.2 * smaller);
        }
        true
    }

    /// Create a stationary body with unit principal moments and no collision
    /// shape. The envelope is [Self::NSC_ENVELOPE].
    pub fn new(mass: f64, position: Vec3) -> Result<Self, Error> {
        if !mass.is_finite() || mass <= 0.0 || !position.is_finite() {
            return Err(Error::InvalidBody);
        }
        Ok(Self {
            mass,
            position,
            velocity: Vec3::ZERO,
            orientation: Quat::IDENTITY,
            assigned_basis: None,
            reference_to_com: Frame::IDENTITY,
            angular_velocity: Vec3::ZERO,
            rotation_state: None,
            scatter_qddot: None,
            rate_along: None,
            acceleration: Vec3::ZERO,
            angular_acceleration: Vec3::ZERO,
            limit_speed: false,
            max_linear_speed: 0.5,
            max_angular_speed: std::f32::consts::TAU,
            use_gyro_torque: true,
            inertia: Vec3::new(1.0, 1.0, 1.0),
            fixed: false,
            sleep: Sleep::default(),
            radius: 0.0,
            cuboid: None,
            capsule: None,
            cylinder: None,
            mesh: None,
            mesh_sweep_radius: 0.,
            collision_envelope: Self::NSC_ENVELOPE,
            mesh_box_margin: 0.,
            mesh_cylinder_margin: 0.,
            material: Material::default(),
            resistance: ContactResistance::default(),
            compliance: ContactCompliance::default(),
            cohesion_impulse: 0.,
            hertz_material: HertzMaterial::default(),
            smc_material: SmcMaterial::default(),
            compound: None,
            shapes: None,
            family: 0,
            mask: u16::MAX,
            collide: true,
            removed: false,
            info: object::ObjectInfo::new(),
            accumulators: Vec::new(),
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            user_data: None,
        })
    }

    /// Homogeneous solid with full local side lengths. Sphere–box contacts
    /// require the sphere center to be outside the solid. The Bullet margin is
    /// [Self::SAFE_MARGIN]; a box whose shortest half-side is not larger takes
    /// the clamp of ChCollisionModelBullet.cpp:137, a tenth of that side.
    pub fn cuboid(mass: f64, position: Vec3, lengths: Vec3) -> Result<Self, Error> {
        let shape = Cuboid::new(lengths).ok_or(Error::InvalidBody)?;
        let mut body = Self::new(mass, position)?;
        body.cuboid = Some(shape);
        body.set_safe_margin(Self::SAFE_MARGIN);
        body.inertia = shape.gyration() * mass;
        body.validate()?;
        Ok(body)
    }

    /// Uniform-density solid with hemispherical ends. Height measures the
    /// straight portion between the centers of the two caps.
    pub fn capsule(mass: f64, position: Vec3, radius: f64, height: f64) -> Result<Self, Error> {
        let shape = Capsule::new(radius, height).ok_or(Error::InvalidBody)?;
        let mut body = Self::new(mass, position)?;
        body.inertia = shape.gyration() * mass;
        body.capsule = Some(shape);
        body.validate()?;
        Ok(body)
    }

    /// Rigid body with a full local inertia tensor at its mass center.
    /// `reference` places the supplied centroidal axes in world coordinates.
    /// `off_diagonal` holds the signed xy, xz and yz matrix entries.
    /// Principal axes become the internal COM axes. Collision geometry remains
    /// in the supplied reference axes. Use [Self::reference_moving_frame] to
    /// recover the pose and [Self::set_reference_to_world] to move it.
    pub fn from_local_inertia(
        mass: f64,
        reference: Frame,
        diagonal: Vec3,
        off_diagonal: Vec3,
    ) -> Result<Self, Error> {
        let Vec3 { x, y, z } = diagonal;
        let Vec3 {
            x: xy,
            y: xz,
            z: yz,
        } = off_diagonal;
        let properties = crate::composite::MassProperties {
            mass,
            com: reference.position,
            inertia: [[x, xy, xz], [xy, y, yz], [xz, yz, z]],
        };
        let mut body = properties.principal_body().ok_or(Error::InvalidBody)?;
        if ![mass, body.inertia.x, body.inertia.y, body.inertia.z]
            .iter()
            .all(|v| v.recip().is_finite())
        {
            return Err(Error::InvalidBody);
        }
        body.reference_to_com.rotation = body.orientation.conjugate();
        body.set_reference_to_world(reference)?;
        Ok(body)
    }

    /// Homogeneous cylinder with two flat faces at ±height/2 on local Z.
    /// The Bullet margin is [Self::SAFE_MARGIN]; when the radius or the
    /// half-height is not larger, it takes the clamp of
    /// ChCollisionModelBullet.cpp:147, a fifth of the smaller one.
    pub fn cylinder(mass: f64, position: Vec3, radius: f64, height: f64) -> Result<Self, Error> {
        let shape = Cylinder::new(radius, height).ok_or(Error::InvalidBody)?;
        let mut body = Self::new(mass, position)?;
        body.inertia = shape.gyration() * mass;
        body.cylinder = Some(shape);
        body.set_safe_margin(Self::SAFE_MARGIN);
        body.validate()?;
        Ok(body)
    }

    pub(crate) fn retain_basis(&mut self, basis: crate::mbd_matrix::Matrix33) {
        // Frame::new normalizes the extracted quaternion. Keep that exact
        // orientation key, including when normalization changes the last bit.
        debug_assert_eq!(
            basis.raw_quaternion().map(Quat::normalized),
            Some(self.orientation)
        );
        self.assigned_basis = Some(std::sync::Arc::new((self.orientation, basis)));
    }

    pub(crate) fn assigned_basis(&self) -> Option<crate::mbd_matrix::Matrix33> {
        let &(q, basis) = self.assigned_basis.as_deref()?;
        (q == self.orientation).then_some(basis)
    }

    pub(crate) fn frame(&self) -> Frame {
        Frame::new(self.position, self.orientation)
    }

    /// The partner families that collision detection admits: [Self::mask], or none while [Self::collide] is off.
    pub(crate) fn partners(&self) -> u16 {
        if self.collide && !self.removed {
            self.mask
        } else {
            0
        }
    }

    pub fn mass(&self) -> f64 {
        self.mass
    }

    /// ChBody::SetMass, in kg. The inertia is unchanged. A mass that is not positive and finite is refused with the
    /// body unchanged.
    pub fn set_mass(&mut self, mass: f64) -> bool {
        if !mass.is_finite() || mass <= 0. {
            return false;
        }
        self.mass = mass;
        true
    }

    /// Add inertia in this body's principal axes, leaving its frame unchanged.
    pub(crate) fn add_mass_properties(&mut self, mass: f64, inertia: Vec3) -> Option<()> {
        self.validate().ok()?;
        let total = self.mass + mass;
        let moments = self.inertia + inertia;
        if !total.is_finite()
            || mass <= 0.
            || !moments.is_finite()
            || inertia.x <= 0.
            || inertia.y <= 0.
            || inertia.z <= 0.
        {
            return None;
        }
        self.mass = total;
        self.inertia = moments;
        Some(())
    }

    /// Accumulate a force through the center of mass for the next successful step.
    pub fn apply_force(&mut self, force: Vec3) {
        self.force += force;
    }

    /// Reject a nonfinite force sum without changing the load.
    pub fn try_apply_force(&mut self, force: Vec3) -> bool {
        let total = self.force + force;
        if !total.is_finite() {
            return false;
        }
        self.force = total;
        true
    }

    pub fn apply_torque(&mut self, torque: Vec3) {
        self.torque += torque;
    }

    /// Force and torque accumulated for this step, both in world axes.
    pub(crate) fn accumulated_loads(&self) -> (Vec3, Vec3) {
        (self.force, self.torque)
    }

    pub fn apply_force_at(&mut self, force: Vec3, world_point: Vec3) {
        self.apply_force(force);
        self.apply_torque((world_point - self.position).cross(force));
    }

    /// ChBody::ForceToRest: no velocity and no acceleration, at the same pose. Loads are kept.
    pub fn force_to_rest(&mut self) {
        self.velocity = Vec3::ZERO;
        self.angular_velocity = Vec3::ZERO;
        self.acceleration = Vec3::ZERO;
        self.angular_acceleration = Vec3::ZERO;
        self.scatter_qddot = None;
    }

    /// Clear one-step loads. Indexed accumulators persist until emptied.
    pub fn clear_loads(&mut self) {
        self.force = Vec3::ZERO;
        self.torque = Vec3::ZERO;
    }

    pub(crate) fn valid_mesh_box_margin(&self, margin: f64) -> bool {
        margin == 0.
            || (nonnegative(margin)
                && self.cuboid.is_some_and(|shape| {
                    let lengths = shape.lengths();
                    margin < 0.5 * lengths.x.min(lengths.y).min(lengths.z)
                }))
    }

    pub(crate) fn valid_mesh_cylinder_margin(&self, margin: f64) -> bool {
        margin == 0.
            || (nonnegative(margin)
                && self
                    .cylinder
                    .is_some_and(|shape| margin < shape.radius().min(0.5 * shape.height())))
    }

    fn valid_speeds(&self) -> bool {
        self.velocity.is_finite()
            && self.angular_velocity.is_finite()
            && nonnegative(self.max_linear_speed.into())
            && nonnegative(self.max_angular_speed.into())
    }

    /// Apply enabled limits to vector magnitudes without changing directions.
    /// Returns false without mutation on invalid velocities or limits.
    pub fn clamp_speed(&mut self) -> bool {
        if !self.valid_speeds() {
            return false;
        }
        if self.limit_speed {
            self.limit_velocities();
        }
        true
    }

    fn limit_velocities(&mut self) {
        (self.velocity, self.angular_velocity) = self.limited_velocities();
    }

    // NSC restitution reads the committed state, so it needs the same
    // incoming speeds as the trial body without mutating that state.
    pub(crate) fn limited_velocities(&self) -> (Vec3, Vec3) {
        let limit = |v: Vec3, cap: f32| {
            if self.limit_speed && v.norm() > f64::from(cap) {
                v.normalized() * f64::from(cap)
            } else {
                v
            }
        };
        (
            limit(self.velocity, self.max_linear_speed),
            limit(self.angular_velocity, self.max_angular_speed),
        )
    }

    pub(crate) fn validate(&self) -> Result<(), Error> {
        let norm = self.orientation.norm();
        if self.position.is_finite()
            && self.reference_to_com.position.is_finite()
            && (self.reference_to_com.rotation.norm() - 1.).abs() <= 1e-12
            && self.valid_speeds()
            && self.acceleration.is_finite()
            && self.angular_acceleration.is_finite()
            && self.inertia.is_finite()
            && self.inertia.x > 0.0
            && self.inertia.y > 0.0
            && self.inertia.z > 0.0
            && norm.is_finite()
            && norm > 0.0
            && self.force.is_finite()
            && self.torque.is_finite()
            && self.family < 16
            && self.material.valid()
            && self.resistance.valid()
            && self.compliance.valid()
            && valid_nsc_coefficient(self.cohesion_impulse)
            && self.hertz_material.valid()
            && self.smc_material.valid()
            && nonnegative(self.radius)
            && nonnegative(self.mesh_sweep_radius)
            && nonnegative(self.collision_envelope)
            && self.sleep.is_valid()
            && self.valid_mesh_box_margin(self.mesh_box_margin)
            && self.valid_mesh_cylinder_margin(self.mesh_cylinder_margin)
            && (self.mesh_sweep_radius == 0. || self.mesh.is_some())
            && u8::from(self.radius > 0.)
                + u8::from(self.cuboid.is_some())
                + u8::from(self.capsule.is_some())
                + u8::from(self.cylinder.is_some())
                + u8::from(self.mesh.is_some())
                + u8::from(self.shapes.is_some())
                <= 1
        {
            Ok(())
        } else {
            Err(Error::InvalidBody)
        }
    }

    fn advance(
        &mut self,
        gravity: Vec3,
        dt: f64,
        local_spin: Option<(&Body, &mut Vec3)>,
    ) -> Result<(), Error> {
        if !self.fixed {
            // ChBody::IntLoadResidual_F sums world forces and local torques.
            let q = self.orientation;
            let mut force = self.force;
            let mut torque = q.conjugate().rotate(self.torque);
            for slot in &self.accumulators {
                force += slot.force;
                torque += slot.torque;
            }
            if let Some((old, out)) = local_spin {
                *out = old.free_contact_spin(self.angular_velocity, torque, dt);
            }
            self.velocity += (gravity + force / self.mass) * dt;
            self.position += self.velocity * dt;

            // ChBody::ComputeGyro and IntLoadResidual_F evaluate Euler's equation
            // in the body frame, where the inertia tensor stays constant.
            let w = q.conjugate().rotate(self.angular_velocity);
            let i = self.inertia;
            if self.use_gyro_torque {
                torque -= self.gyro(w);
            }
            let alpha = Vec3::new(torque.x / i.x, torque.y / i.y, torque.z / i.z);
            self.angular_velocity += q.rotate(alpha) * dt;
            let speed = self.angular_velocity.norm();
            let angle = speed * dt;
            if !angle.is_finite() {
                return Err(Error::InvalidBody);
            }
            if angle > 0.0 {
                let delta = Quat::from_axis_angle(self.angular_velocity / speed, angle);
                self.orientation = (delta * q).normalized();
            }
        }
        self.validate()?;
        self.clear_loads();
        Ok(())
    }
}

/// ChLinkTSDA with linear stiffness, viscous damping and no preload.
#[derive(Clone, Debug)]
pub struct Spring {
    pub a: usize,
    pub b: usize,
    /// Attachment points in the respective body frames.
    pub local_a: Vec3,
    pub local_b: Vec3,
    pub rest_length: f64,
    pub stiffness: f64,
    pub damping: f64,
}

// Keep the public linear Spring API and the common anchor geometry.
// A configured force law replaces the linear stiffness and damping terms.
#[derive(Clone, Debug)]
struct SpringLink {
    geometry: Spring,
    law: Option<ForceLaw>,
    /// The force and the states of [System::set_spring_ode], in place of `law` and the linear terms.
    ode: Option<LinkTsda>,
}

/// Instantaneous state of a translational spring and damper at its two anchors.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpringState {
    /// Distance between the anchors in metres.
    pub length: f64,
    /// Rate of change of length in m/s, positive during extension.
    pub velocity: f64,
    /// Total axial force in N, positive in compression and negative in tension.
    pub force: f64,
}

impl SpringLink {
    // Step already normalizes all body rotations. A query normalizes just
    // the two endpoint orientations, which may have been edited by the user.
    // `stored` holds the committed bodies, whose velocities an inactive body keeps.
    fn evaluate(
        &self,
        bodies: &[Body],
        stored: &[Body],
        [qa, qb]: [Quat; 2],
        time: f64,
        exact: bool,
    ) -> (SpringState, [Vec3; 2], Vec3) {
        if self.ode.is_some() {
            return spring_ode::evaluate(self, bodies, stored, [qa, qb], time);
        }
        let a = &bodies[self.geometry.a];
        let b = &bodies[self.geometry.b];
        let off = |q: Quat, l: Vec3| {
            if exact {
                crate::mbd_matrix::Matrix(crate::rotation::raw_quat_matrix(q)) * l
            } else {
                q.rotate(l)
            }
        };
        let ra = off(qa, self.geometry.local_a);
        let rb = off(qb, self.geometry.local_b);
        let pa = a.position + ra;
        let pb = b.position + rb;
        let length = if exact {
            (pb - pa).norm_squared().sqrt()
        } else {
            (pb - pa).norm()
        };
        if length == 0.0 {
            return (SpringState::default(), [pa, pb], Vec3::ZERO);
        }
        let axis = if exact {
            (pb - pa) * length.recip()
        } else {
            (pb - pa) / length
        };
        // ChLinkTSDA reads the stored speeds, also those of a fixed or asleep body.
        let speed = |id: usize, arm: Vec3| {
            let body = if bodies[id].is_active() {
                &bodies[id]
            } else {
                &stored[id]
            };
            body.velocity + body.angular_velocity.cross(arm)
        };
        let velocity = if exact {
            axis.dot(
                (b.velocity + point_spin(b, self.geometry.local_b, true))
                    - (a.velocity + point_spin(a, self.geometry.local_a, true)),
            )
        } else {
            axis.dot(speed(self.geometry.b, rb) - speed(self.geometry.a, ra))
        };
        let force = match &self.law {
            Some(law) => law.force(length, velocity),
            None => {
                self.geometry.stiffness * (self.geometry.rest_length - length)
                    - self.geometry.damping * velocity
            }
        };
        (
            SpringState {
                length,
                velocity,
                force,
            },
            [pa, pb],
            axis,
        )
    }

    /// Put the force on the bodies. A link with an ODE returns itself as updated at `time`, None when it fails.
    fn apply(
        &self,
        bodies: &mut [Body],
        stored: &[Body],
        time: f64,
        held: Option<&[Body]>,
    ) -> Option<Option<LinkTsda>> {
        let at = held.unwrap_or(bodies);
        let stored = held.unwrap_or(stored);
        let rotations = [
            at[self.geometry.a].orientation,
            at[self.geometry.b].orientation,
        ];
        if self.ode.is_some() {
            return spring_ode::apply(self, bodies, stored, rotations, time, held).map(Some);
        }
        let (state, [pa, pb], axis) = self.evaluate(at, stored, rotations, time, false);
        if state.length == 0.0 {
            return Some(None);
        }
        let force = axis * state.force;
        for (id, point, f) in [(self.geometry.a, pa, -force), (self.geometry.b, pb, force)] {
            // ChLinkTSDA stores world forces and body-local moments in Qforce.
            // A later body edit must not change the arm of the stored force.
            let body = &mut bodies[id];
            if let Some(old) = held {
                let torque = (point - old[id].position).cross(f);
                let turn = body.orientation * old[id].orientation.conjugate();
                body.apply_force(f);
                body.apply_torque(turn.rotate(torque));
            } else {
                body.apply_force_at(f, point);
            }
        }
        Some(None)
    }
}

/// Non-smooth rigid contact parameters shared by all collision pairs.
///
/// [Nsc::default] holds the ChContactMaterialCompositeNSC of two default
/// ChContactMaterialNSC surfaces: friction `0.6f` and restitution `0.4f`
/// (ChContactMaterial.cpp:32) combined by the minimum of
/// ChContactMaterialCompositionStrategy. ChContactNSC reads the single
/// precision values, so the defaults are `f64::from(0.6f32)` and
/// `f64::from(0.4f32)`, not the decimal 0.6 and 0.4. The minimum bounce speed
/// defaults to 0.15 m/s, the value that ChSystemNSC::SetMinBounceSpeed
/// documents. C++ builds before #470 left it uninitialized. Penetration recovery
/// follows ChContactNSC::ContIntLoadConstraint_C (ChContactNSC.cpp:166-174):
/// the whole gap in one step (`recovery = 1.0`), clamped by the recovery speed
/// limit of 0.6 m/s that ChSystem::SetMaxPenetrationRecoverySpeed defaults to.
/// Set each field to replay a C++ scene.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nsc {
    /// Coulomb coefficient for both sticking and sliding.
    pub friction: f64,
    /// Fraction of incident normal speed restored on impact.
    pub restitution: f64,
    /// Minimum rebound speed (restitution times the incident speed) for a bounce, in metres per second
    /// (`min_rebounce_speed` of ChContactNSC).
    pub bounce_threshold: f64,
    /// Fraction of penetration corrected per step; Chrono corrects all of it (1.0).
    pub recovery: f64,
    /// Limit on the separation speed used for penetration correction.
    pub max_recovery_speed: f64,
}
impl Default for Nsc {
    fn default() -> Self {
        use contact_material::{CompositionStrategy, DefaultComposition, SurfaceFriction};
        let surface = SurfaceFriction::default();
        let (mu, e) = (surface.static_friction, surface.restitution);
        Self {
            friction: f64::from(DefaultComposition.combine_friction(mu, mu)),
            restitution: f64::from(DefaultComposition.combine_restitution(e, e)),
            bounce_threshold: 0.15,
            recovery: 1.,
            max_recovery_speed: 0.6,
        }
    }
}
#[cfg(test)]
mod default_material_tests {
    use super::contact_material::{CompositeNsc, ContactMaterialNsc, DefaultComposition};
    use super::Nsc;

    #[test]
    fn default_is_the_composite_of_two_default_chrono_surfaces() {
        // ChContactMaterial.cpp:32: 0.6f and 0.4f, min of two equal surfaces, widened by ChContactNSC::Reset.
        let surface = ContactMaterialNsc::default();
        let pair = CompositeNsc::new(&DefaultComposition, &surface, &surface).unwrap();
        let nsc = Nsc::default();
        assert_eq!(nsc.friction, f64::from(pair.static_friction));
        assert_eq!(nsc.restitution, f64::from(pair.restitution));
        assert_eq!(nsc.friction, 0.6000000238418579);
        assert_eq!(nsc.restitution, 0.4000000059604645);
    }
}
#[cfg(test)]
mod bounce_rule_tests {
    use super::Nsc;

    #[test]
    fn bounce_threshold_applies_to_the_rebound_speed() {
        // ChContactNSC.cpp:131-133: bounce when e·v < -min_rebounce_speed; a bounce replaces the settle term.
        let nsc = Nsc {
            restitution: 0.5,
            bounce_threshold: 0.15,
            recovery: 1.,
            ..Nsc::default()
        };
        // Approach 0.2 m/s: rebound 0.1 m/s is below the threshold, so the contact settles at the recovery speed.
        let settle = nsc.separation_speed(-0.2, 1e-4, 0.01).unwrap();
        assert_eq!(settle, 1e-4 * 0.01f64.recip());
        // Approach 0.4 m/s: rebound 0.2 m/s bounces, even where the recovery speed would be larger.
        assert_eq!(nsc.separation_speed(-0.4, 0.1, 0.01), Some(0.2));
    }
}

#[cfg(test)]
mod recovery_rule_tests {
    use super::Nsc;

    #[test]
    fn default_recovery_corrects_the_whole_gap_up_to_the_clamp() {
        // ChContactNSC.cpp:166-174: max(c * norm_dist, -recovery_clamp) with c = 1 / h, from the first
        // micrometre on: ChContactNSC leaves no resting overlap.
        let nsc = Nsc::default();
        let dt = 1. / 128.;
        let gap = 1. / 512.;
        assert_eq!(nsc.separation_speed(0., gap, dt), Some(0.25));
        assert_eq!(nsc.separation_speed(0., 1. / 64., dt), Some(0.6));
        assert_eq!(nsc.separation_speed(0., 0., dt), Some(0.));
        assert_eq!(
            nsc.separation_speed(0., 1e-6, 0.01),
            Some(1e-6 * 0.01f64.recip())
        );
        assert_eq!(
            nsc.separation_speed(0., 2f64.powi(-30), dt),
            Some(2f64.powi(-23))
        );
        // A fraction below one scales the gap before the clamp.
        let partial = Nsc {
            recovery: 0.5,
            ..nsc
        };
        assert_eq!(partial.separation_speed(0., gap, dt), Some(0.125));
        assert_eq!(nsc.separation_speed(0., 1e-3, 0.), None);
    }
}

impl Nsc {
    /// Target normal velocity for rigid and particle contacts of the disk
    /// solver: the rebound of a bounce, else the recovery of `penetration`
    /// (in metres) over one step, clamped by `max_recovery_speed`. As in
    /// ChContactNSC, the gap is multiplied by the reciprocal of the step.
    pub(crate) fn separation_speed(self, speed: f64, penetration: f64, dt: f64) -> Option<f64> {
        if !speed.is_finite() || !penetration.is_finite() || !dt.is_finite() || dt <= 0. {
            return None;
        }
        // ChContactNSC.cpp:131-137: a penetrating contact bounces when the rebound speed e·|v| exceeds the
        // threshold, and the bounce replaces the settle term.
        let rebound = -speed * self.restitution;
        let recovery =
            (penetration.max(0.) * self.recovery * dt.recip()).min(self.max_recovery_speed);
        let target = if rebound > self.bounce_threshold {
            rebound
        } else {
            recovery
        };
        target.is_finite().then_some(target)
    }

    pub fn valid(&self) -> bool {
        nonnegative(self.friction)
            && (0.0..=1.0).contains(&self.restitution)
            && nonnegative(self.bounce_threshold)
            && (0.0..=1.0).contains(&self.recovery)
            && nonnegative(self.max_recovery_speed)
    }
}

/// Iteration budget and history collection for coupled BB contacts.
/// Applies to every discrete solve, including loaded mesh substeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BbContactSettings {
    /// One to 4,096 sweeps. The default is 300.
    pub max_iterations: usize,
    /// Keep the residual and impulse change of each sweep of the last solve.
    pub record_violation: bool,
}

impl Default for BbContactSettings {
    fn default() -> Self {
        Self {
            max_iterations: 300,
            record_violation: false,
        }
    }
}

/// Diagnostics from the last coupled Barzilai–Borwein contact solve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSolveStats {
    pub iterations: usize,
    /// Best projected gradient norm relative to the initial gradient norm.
    pub relative_residual: f64,
    pub converged: bool,
}

/// Best projected gradient norm from the last sequential APGD solve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ApgdSolveStats {
    pub iterations: usize,
    pub residual: f64,
    pub converged: bool,
}

/// Final sweep diagnostics for sequential Chrono PSOR.
pub type ChronoPsorSolveStats = JacobiSolveStats;

/// Final sweep diagnostics for projected Jacobi and sequential Chrono PSOR.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JacobiSolveStats {
    pub iterations: usize,
    pub max_violation: f64,
    pub max_delta: f64,
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum SolveStats {
    Bb(ContactSolveStats),
    Jacobi(JacobiSolveStats),
    ChronoPsor(ChronoPsorSolveStats),
    Apgd(ApgdSolveStats),
}

/// Behaviour of the compiled ChSystem that the documentation does not describe. Every switch is off by default.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CompiledQuirks {
    /// Take the weight of each body from the last ChSystem::Update, as ChBody::UpdateForces caches it (ChBody.cpp:550)
    /// and ChBody::IntLoadResidual_F reads it (ChBody.cpp:188). The update runs at the end of each step, and at its
    /// start only when the system is out of date (ChSystem.cpp:1662, :1670): before the first step, after a body,
    /// link, load or other item was added, after [System::force_update], and in a step of an NSC system with contacts
    /// in this step or the last. Otherwise a change of gravity or of a mass acts one step late; the weight of the
    /// last update is divided by the new mass. SetGravitationalAcceleration (ChSystem.h:157) documents no delay, so
    /// the default applies the current gravity and mass in each step. Only the EULER_IMPLICIT_LINEARIZED step reads
    /// this switch. The sums of the ChForce of each body (ChBody::UpdateForces, ChBody.cpp:556) are cached the same
    /// way: a ChForce setter between two steps (SetForceMagnitude, SetDirAbs, SetAlignment and the others) reaches the
    /// body one step late. The forces are summed before the contacts of the step are known, so a step of an NSC
    /// system whose first contacts begin in it takes the cached sums.
    pub cached_weight: bool,
    /// Solve the corrections of an implicit type with the mass matrix `M` in place of `c_a M` when the solver is
    /// [crate::joints::Solver::ChronoPsor], as ChSolverPSOR did before #580: it inverts the masses of the variables and never
    /// reads the mass factor of ChSystemDescriptor::SetMassFactor (ChSystemDescriptor.h:117). Only HHT has a factor
    /// other than 1, `1 / (1 + alpha)`; there each Newton iteration removes `-alpha / (1 + alpha)` of the residual
    /// (a fourth for the default alpha -0.2) instead of all of it, and a step that needs more iterations than the
    /// limit halves its size down to the smallest step and fails.
    pub psor_mass_factor: bool,
    /// Give a collision or Eigen count of 0 or less in [System::set_num_threads] the Chrono count as passed, before
    /// it is clamped to 1, as ChSystem::SetNumThreads does (ChSystem.cpp:422-423); the unsigned getters
    /// (ChSystem.h:356-358) then return 0 for 0 and 4294967294 for -2. The header promises the Chrono count, so the
    /// default takes the clamped one.
    pub raw_thread_counts: bool,
    /// Count the sleeping bodies in [System::shaft_counts] as ChSystem::GetNumShaftsSleeping
    /// did before the correction in #469 (C++ at 47d2a9b0d1).
    pub shaft_sleep_counts_bodies: bool,
    /// Load the plane row of ChLinkRevoluteSpherical ([crate::joints::Joint::RevoluteSpherical]) with the rotation
    /// part of body A that ChLinkRevoluteSpherical::Update compiles (ChLinkRevoluteSpherical.cpp:225:
    /// `Vcross(m_dir1, m_pos1) - Vcross(u12_loc1, m_pos1)`). The constraint it documents (ChLinkRevoluteSpherical.cpp
    /// :222, `dot(dir1_abs, pos2_abs - pos1_abs) = 0`) has the derivative `Vcross(m_dir1, d12_loc1 + m_pos1)`, the
    /// default. The compiled row is not the derivative of that constraint, so it prescribes other velocities while
    /// body A turns, and the position term of the row pulls the drift back.
    pub revolute_spherical_jacobian: bool,
    /// Move the markers as the compiled ChMarker does. The default gives the documented frames. The switch
    /// - takes the acceleration of the body in [marker::Marker::abs_frame] from the step before: the update of an
    ///   EULER_IMPLICIT_LINEARIZED step runs before the new acceleration is stored (ChTimestepperImplicit.cpp:594-595);
    /// - turns the rest frame of `ImposeRelativeTransform` back on the wrong side (ChMarker.cpp:127), so the marker
    ///   leaves the imposed frame at the next update, and with an axis that has not the length 1 (ChMarker.cpp:126)
    ///   gives the rest rotation another length than 1, which the marker frame and its angular rates carry on;
    /// - keeps the part along the quaternion of the finite difference of `UpdatedExternalTime` (ChMarker.cpp:241),
    ///   which adds an angular acceleration while the body turns.
    ///
    /// Switch it on before the first step: only then is the acceleration of each step known to the next.
    pub marker_updates: bool,
    /// Move the reference frame of [System::reference_moving_frame] with the part of the quaternion derivative along
    /// the quaternion, as ChFrameMoving compiles it. ChFrameMoving.h documents `dot(q, q_dt) = 0`, but `SetRot` and
    /// `SetCoordsys` keep the derivative of the old rotation, so `s = dot(q, q_dt)` is not zero on a turning body, and
    /// PointSpeedLocalToParent (ChFrameMoving.h:330) adds `2 s R p` to the speed of the reference point `p`, until a
    /// step or a rate setter ends it. The default gives the speed of a rigid body.
    pub rotation_rate_along: bool,
    /// Use the last ChSystem::Update for the load container, translational and rotational springs,
    /// and explicit shaft springs. A body edit preserves spring output and the load for the next solve. The update runs as [Self::cached_weight] describes, except that a first contact of an NSC system
    /// does not renew the loads of its own step here. Otherwise a setter of a load (`SetForce`, `SetTorque`,
    /// `SetApplicationPoint`, `SetApplicationFrameA`, `SetStiffness`) acts one step late, and the
    /// inertial stiffness of ChLoadBodyInertia reads the accelerations of the step before, as
    /// ChTimestepperEulerImplicitLinearized updates the loads (ChTimestepperImplicit.cpp:593) before it scatters the
    /// accelerations (:594). No setter documents the delay, so the default evaluates every load at the state at the
    /// start of the step. Only the EULER_IMPLICIT_LINEARIZED step reads this switch.
    pub cached_loads: bool,
    /// Reproduce the C++ behavior before #479, when [System::set_contact_stiff] only stored the flag.
    /// The default includes the stiffness and damping Jacobians in the solve.
    pub inert_contact_stiffness: bool,
    /// Give the multipliers of [System::state_gather_reactions] as the historical links did: zero for the limits of a
    /// ChLinkLock (before #430), and those before [System::constraints_fetch_reactions] for the universal,
    /// revolute-spherical and revolute-translational links, whose ConstraintsFetch_react scales a local copy
    /// (ChLinkUniversal.cpp:375, ChLinkRevoluteSpherical.cpp:375, ChLinkRevoluteTranslational.cpp:489).
    /// ChPhysicsItem.h documents that the item gathers its reactions and fetches them from the constraints, so the
    /// default returns all of them. No step reads this switch.
    pub gathered_multipliers: bool,
    /// Replay the ChLinkLockGear phase correction before #780. It subtracted one turn only
    /// for errors above pi. The default takes the shortest correction for either sign.
    pub gear_phase: bool,
    /// Choose the rows of [System::remove_redundant_constraints] as compiled: the last QR pivots, as many as are at most
    /// as large as the tolerance (ChSystem.cpp:1525-1532). The factorization does not know that tolerance, so a small
    /// pivot before a large one removes an independent row and keeps the dependent one. With `remove_links` every link
    /// without rows leaves (ChSystem.cpp:1622-1630), and so do the springs of ChLinkTSDA and ChLinkRSDA, which never have
    /// one. ChSystem.h documents that redundant links get removed, so the default takes the dependent rows and the mates
    /// without a row.
    pub redundant_constraints: bool,
    /// Replay the APGD seed and retry rules of C++ revision 47d2a9b0d1.
    pub apgd_search: bool,
    /// Before #671, ChLinkMotionImposed reported the force moment about the original
    /// second marker instead of the moving frame M. Only affects system output.
    pub imposed_reaction_arm: bool,
}

/// Weights of the last update of a system with [CompiledQuirks::cached_weight].
#[derive(Clone, Debug, Default)]
struct WeightCache {
    weights: Vec<Vec3>,
    /// The ChForce sums of the last update as `(body, force in world axes, torque in body axes)`.
    forces: Vec<(usize, Vec3, Vec3)>,
    /// Item counts at the last update; None while the system is out of date.
    items: Option<[usize; 9]>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LinkKind {
    Spring,
    Torsion,
    Mesh,
}

// A spring, torsion or mesh link and the number of joints the system held when it was added.
#[derive(Clone, Copy, Debug)]
struct LinkMark {
    kind: LinkKind,
    joints: usize,
}

#[derive(Clone, Debug)]
pub struct System {
    // Only accepted steps advance Bullet's compound child allocation order.
    child_pairs: contact::ChildPairs,
    contact_stats: Option<SolveStats>,
    pub(crate) step_failure: Option<StepFailure>,
    bb_trace: Option<crate::solver::BbContactTrace>,
    pub gravity: Vec3,
    pub mesh_contact_mode: MeshContactMode,
    pub joint_solver: crate::joints::Solver,
    timestepper: crate::timestepper::Type,
    // The timestepper object of an implicit type, kept between steps as ChSystem keeps its timestepper.
    implicit: Option<ImplicitStepper>,
    implicit_log: String,
    // ChSystem::GetName and the counts of ChSystem::SetNumThreads (Chrono, collision, Eigen).
    name: String,
    threads: [u32; 3],
    compiled_quirks: CompiledQuirks,
    weight_cache: WeightCache,
    pub(crate) held_loads: Option<crate::loads::HeldLoads>,
    solver_settings: crate::joints::SolverSettings,
    pub joints: Vec<crate::joints::Joint>,
    reactions: Vec<f64>,
    /// The multipliers of the rows of each joint, except those of the distance joints.
    multipliers: Vec<crate::joints::RowMultipliers>,
    distance_reactions: Vec<(usize, crate::joints::DistanceSample)>,
    edited_distance_output: std::collections::BTreeMap<usize, distance::DistanceOutput>,
    hydraulic_reactions: Vec<(crate::joints::Joint, crate::joints::JointReaction)>,
    prismatic_reactions: Vec<(usize, [crate::joints::AnchorReaction; 2])>,
    universal_reactions: Vec<(usize, [crate::joints::UniversalReaction; 2])>,
    /// The loads of each [`crate::joints::LinkReaction`]; its multipliers are in `multipliers`.
    link_reactions: Vec<(usize, [crate::joints::AnchorReaction; 2])>,
    /// Normal Hooke penalty coefficients in N/m and N s/m. A new world uses
    /// 10,000 N/m and 10 N s/m. Neither value is a Chrono system default.
    pub contact_stiffness: f64,
    pub contact_damping: f64,
    friction: f64,
    slip_speed: f64,
    bodies: Bodies,
    springs: Vec<SpringLink>,
    sleeping: bool,
    pub(crate) torsion: Vec<crate::links::Link>,
    // The joint count when each spring and torsion link was added, in the order they were added, so that the sleeping
    // pass visits every link in the order of ChAssembly::linklist.
    link_order: Vec<LinkMark>,
    pub(crate) removed_links: remove::Links,
    pub(crate) loads: Vec<BodyLoad>,
    pub(crate) load_functions: crate::loads::LoadFunctions,
    pub(crate) link_loads: Vec<crate::loads::LinkLoad>,
    pub(crate) bushings: Vec<Bushing>,
    /// Custom loads of a ChLoadContainer (ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia) on body ids.
    pub(crate) custom_loads: Vec<crate::loads::SystemLoad>,
    /// ChFeeder items, which set the tangential speed of the NSC contacts of their bodies.
    pub(crate) feeders: Vec<Feeder>,
    // Plastic history is committed only after the constraint solve succeeds.
    trial_plastic: Vec<Vec3>,
    /// The springs with an ODE after the step, committed like the plastic history.
    trial_springs: Vec<(usize, LinkTsda)>,
    scm: Option<crate::scm::Grid>,
    pub(crate) wheels: Vec<crate::wheel::Wheel>,
    pub(crate) wheel_terrain: crate::terrain::Terrain,
    pub(crate) hydraulics: Vec<Mount>,
    trial_hydraulics: Vec<Mount>,
    // Previous incoming [stroke, speed, command] for each linearized circuit.
    hydraulic_samples: Vec<[f64; 3]>,
    // ChExternalDynamicsODE and ChExternalDynamicsDAE items, committed with the bodies.
    external: external_dynamics::Items,
    time: f64,
    // Reused so a failed step cannot consume loads or partially advance the system.
    next: Bodies,
    sweep: Sweep,
    proximity: proximity::Proximities,
    callbacks: callbacks::Callbacks,
    items: items::Registry,
    visualization: Option<VisualizationCallback>,
    hits: Vec<Hit>,
    // Contacts of a custom collision callback, added to the next accepted step only.
    custom_hits: Vec<Hit>,
    contact_loads: Vec<ContactLoad>,
    contact_moments: Vec<contact::Moments>,
    trial_contact_loads: Vec<ContactLoad>,
    trial_contact_reactions: Vec<ContactLoad>,
    contact_reports: Vec<ContactReport>,
    // Unlike the public reports, this bit can affect the next motor step
    // after a checkpoint restore. Queries never change it.
    previous_nsc_contact: bool,
    contact_meter: Option<contact_work::Meter>,
    applied: Option<applied::Applied>,
    pub(crate) nsc: Option<Nsc>,
    smc: Option<Smc>,
    smc_force: Option<PhysicalSmcLaw>,
    // ChAssembly::shaftlist with the shaft links and shaft-to-body constraints, stepped with the bodies.
    shafts: Option<Box<shafts::ShaftItems>>,
    // ChAssembly::meshlist with the links between mesh nodes and bodies, stepped with the bodies.
    meshes: Option<Box<fea_mesh::MeshItems>>,
    // `ChBody::GetMarkers` and `GetForces` of every body, by index in the system; removed ones stay reserved.
    markers: Vec<Option<marker::Marker>>,
    forces: Vec<Option<force::Force>>,
    // With CompiledQuirks::marker_updates, the q̈ of each body after the last step of the default timestepper
    // (ChBody::IntStateScatterAcceleration); empty otherwise.
    step_qddot: Vec<Option<Quat>>,
    // The callback, the materials and the stiffness of the contacts of the next steps.
    contact_hooks: contact_hooks::ContactHooks,
    collision_engine: collision_system::Engine,
    timing: step_timers::StepTiming,
    matrix_write: matrix_write::MatrixWrite,
}

impl Default for System {
    fn default() -> Self {
        Self::new(Vec3::ZERO)
    }
}

impl System {
    /// Create an empty world, a ChSystemNSC (ChSystemNSC.cpp:32-43). Gravity is in m/s² in world axes.
    ///
    /// A new world uses NSC contacts with [Nsc::default] and the joint and contact solver
    /// [crate::joints::Solver::ChronoPsor] (ChSolverPSOR with its defaults: 50 sweeps, tolerance 0), and its
    /// bodies take the suggested NSC envelope and margin. [Self::set_smc] makes it a ChSystemSMC (Hertz forces
    /// and the ChContactMaterialSMC coefficients), and [Self::set_spring_damper] selects the linear penalty law of
    /// [Self::contact_stiffness] (10,000 N/m) and [Self::contact_damping] (10 N s/m), which is neither. A model with
    /// closed-form expectations that needs a converged joint solve selects [crate::joints::Solver::Psor].
    pub fn new(gravity: Vec3) -> Self {
        Self {
            gravity,
            mesh_contact_mode: MeshContactMode::Scalar,
            joint_solver: crate::joints::Solver::ChronoPsor,
            timestepper: Default::default(),
            implicit: None,
            implicit_log: String::new(),
            name: String::new(),
            threads: [1; 3],
            compiled_quirks: Default::default(),
            weight_cache: Default::default(),
            held_loads: None,
            solver_settings: Default::default(),
            joints: Vec::new(),
            reactions: Vec::new(),
            multipliers: Vec::new(),
            distance_reactions: Vec::new(),
            edited_distance_output: Default::default(),
            hydraulic_reactions: Vec::new(),
            prismatic_reactions: Vec::new(),
            universal_reactions: Vec::new(),
            link_reactions: Vec::new(),
            child_pairs: contact::ChildPairs::new(),
            contact_stats: None,
            step_failure: None,
            bb_trace: None,
            contact_stiffness: 1e4,
            contact_damping: 10.0,
            friction: 0.0,
            slip_speed: 0.2,
            bodies: Bodies::default(),
            springs: Vec::new(),
            sleeping: false,
            torsion: Vec::new(),
            link_order: Vec::new(),
            removed_links: remove::Links::default(),
            loads: Vec::new(),
            load_functions: Default::default(),
            link_loads: Vec::new(),
            bushings: Vec::new(),
            custom_loads: Vec::new(),
            feeders: Vec::new(),
            trial_plastic: Vec::new(),
            trial_springs: Vec::new(),
            scm: None,
            wheels: Vec::new(),
            wheel_terrain: crate::terrain::Terrain::default(),
            hydraulics: Vec::new(),
            trial_hydraulics: Vec::new(),
            hydraulic_samples: Vec::new(),
            external: external_dynamics::Items::default(),
            time: 0.0,
            next: Bodies::default(),
            sweep: Sweep::default(),
            proximity: proximity::Proximities::default(),
            callbacks: callbacks::Callbacks::default(),
            items: Default::default(),
            visualization: None,
            hits: Vec::new(),
            custom_hits: Vec::new(),
            contact_loads: Vec::new(),
            contact_moments: Vec::new(),
            trial_contact_loads: Vec::new(),
            trial_contact_reactions: Vec::new(),
            contact_reports: Vec::new(),
            previous_nsc_contact: false,
            contact_meter: None,
            applied: None,
            nsc: Some(Nsc::default()),
            smc: None,
            smc_force: None,
            shafts: None,
            meshes: None,
            markers: Vec::new(),
            forces: Vec::new(),
            step_qddot: Vec::new(),
            contact_hooks: Default::default(),
            collision_engine: collision_system::Engine::default(),
            timing: Default::default(),
            matrix_write: Default::default(),
        }
    }

    /// Enable material-based Hertz forces with one-step tangential slip ([Self::set_smc] with the default
    /// settings), replacing NSC contacts. Disabling it leaves the linear penalty law of [Self::set_spring_damper].
    pub fn set_hertz(&mut self, enabled: bool) -> bool {
        self.set_smc(enabled.then(Smc::default))
    }

    /// Whether the active smooth contact law uses Hertz normal forces.
    pub fn hertz(&self) -> bool {
        self.smc.is_some_and(|s| s.model == SmcModel::Hertz)
    }

    /// Select a smooth contact law, which makes the system a ChSystemSMC: it replaces NSC contacts. Invalid settings
    /// leave the active law unchanged. Disabling SMC also removes the force law of [Self::set_smc_force_law].
    pub fn set_smc(&mut self, settings: Option<Smc>) -> bool {
        if settings.is_some_and(|s| !s.valid()) {
            return false;
        }
        if settings.is_some() {
            self.nsc = None;
            self.previous_nsc_contact = false;
        }
        self.smc = settings;
        if settings.is_none() {
            self.smc_force = None;
        }
        true
    }

    /// Select the linear penalty contact law of [Self::contact_stiffness] and [Self::contact_damping], with the
    /// friction of [Self::set_friction]: no NSC and no SMC contacts. This law is neither ChSystemNSC nor ChSystemSMC.
    pub fn set_spring_damper(&mut self) {
        self.nsc = None;
        self.previous_nsc_contact = false;
        self.smc = None;
        self.smc_force = None;
    }

    pub fn smc(&self) -> Option<Smc> {
        self.smc
    }

    /// ChSystem::SetSleepingAllowed: let slow bodies fall asleep and wake them
    /// through links and contacts (ChSystem::ManageSleepingBodies, before each step). Joints, springs and torsion
    /// links wake the bodies they join, also through a fixed body, as every ChLink requires waking; a contact with a
    /// fixed body does not.
    pub fn set_sleeping_allowed(&mut self, allowed: bool) {
        self.sleeping = allowed;
    }

    /// ChSystem::IsSleepingAllowed.
    pub fn sleeping_allowed(&self) -> bool {
        self.sleeping
    }

    // Sleeping allowed or a body asleep: the steppers without the
    // inactive-body handling of the implicit step reject the state.
    pub(crate) fn sleeping_in_use(&self) -> bool {
        self.sleeping || self.bodies.iter().any(|b| b.sleep.asleep)
    }

    /// `ChSystemSMC::SetContactForceTorqueAlgorithm` with a `ChContactForcePhysicalSMC` of the given law, or the
    /// default ChContactSMC force with `None`. The physical law uses the `kn`, `kt`, `gn` and `gt` of each body's
    /// [SmcMaterial] as given, without masses or effective radius, and the `one_step` and `slip_threshold` of the
    /// active [Smc] settings. Rejected, with the state unchanged, while SMC is disabled. A step whose composite
    /// has adhesion, a nonpositive `kn` or a negative coefficient fails with [Error::InvalidBody], where C++ throws.
    pub fn set_smc_force_law(&mut self, law: Option<PhysicalSmcLaw>) -> bool {
        if law.is_some() && self.smc.is_none() {
            return false;
        }
        self.smc_force = law;
        true
    }

    /// `ChAssembly::SearchBody`: the index of the first body with this name.
    pub fn search_body(&self, name: &str) -> Option<usize> {
        self.bodies
            .iter()
            .position(|b| !b.removed && b.name() == name)
    }

    /// `ChAssembly::SearchBodyID`: the index of the body with this identifier.
    pub fn search_body_id(&self, identifier: u32) -> Option<usize> {
        self.bodies
            .iter()
            .position(|b| !b.removed && b.identifier() == identifier)
    }

    /// The force law of [Self::set_smc_force_law].
    pub fn smc_force_law(&self) -> Option<PhysicalSmcLaw> {
        self.smc_force
    }

    /// Use hard contact impulses (a ChSystemNSC), replacing SMC contacts. Passing None disables NSC contacts: with
    /// SMC disabled too, the linear penalty law of [Self::set_spring_damper] applies. Invalid material values leave
    /// the current model unchanged.
    pub fn set_nsc(&mut self, material: Option<Nsc>) -> bool {
        if material.is_some_and(|m| !m.valid()) {
            return false;
        }
        if material.is_some() {
            self.smc = None;
            self.smc_force = None;
        }
        if material.is_none() {
            self.previous_nsc_contact = false;
        }
        self.nsc = material;
        true
    }

    pub fn nsc(&self) -> Option<Nsc> {
        self.nsc
    }

    /// `ChSystem::GetContactMethod`: NSC for a ChSystemNSC (the default), SMC after [Self::set_smc]. None for the
    /// linear penalty law of [Self::set_spring_damper], which is neither.
    pub fn contact_method(&self) -> Option<contact_material::ContactMethod> {
        if self.nsc.is_some() {
            Some(contact_material::ContactMethod::Nsc)
        } else if self.smc.is_some() {
            Some(contact_material::ContactMethod::Smc)
        } else {
            None
        }
    }

    /// `ChSystem::SetMaxPenetrationRecoverySpeed`, in m/s: the clamp of C/dt in the linearized Euler step for the
    /// joint rows, the tracked drives and the rigid NSC contacts. It leaves the prescribed velocity and restitution
    /// terms intact. Some(0.) disables correction. None keeps the C++ default of the joint rows, 0.6 m/s
    /// (ChSystem.cpp:75), the limits of the drives and [Nsc::max_recovery_speed] of the NSC material; it also keeps the
    /// world-frame rows of the plain prismatic joint, which a set value moves to marker coordinates for the per-row
    /// clamp, with local X as roll hint. A negative or non-finite speed is refused with the setting unchanged.
    pub fn set_max_penetration_recovery_speed(&mut self, speed: Option<f64>) -> bool {
        if speed.is_some_and(|s| !s.is_finite() || s < 0.) {
            return false;
        }
        self.solver_settings.recovery_speed = speed;
        true
    }

    /// The explicit system-wide recovery override, if any.
    pub fn max_penetration_recovery_speed(&self) -> Option<f64> {
        self.solver_settings.recovery_speed
    }

    /// Set the rigid APGD budget and strict projected gradient tolerance.
    /// Rigid steps start cold and accept 1 through 100,000 iterations.
    /// Invalid settings leave the world unchanged.
    pub fn set_apgd_settings(&mut self, settings: Apgd) -> bool {
        if !settings.valid() || settings.max_iterations > 100_000 || settings.warm_start {
            return false;
        }
        self.solver_settings.apgd = settings;
        true
    }

    pub fn apgd_settings(&self) -> Apgd {
        self.solver_settings.apgd
    }

    /// Configure sequential Chrono PSOR independently of solver selection.
    /// Rigid steps start cold and accept 1 through 100,000 sweeps.
    pub fn set_chrono_psor_settings(&mut self, settings: ChronoPsor) -> bool {
        if !settings.valid() || settings.max_iterations > 100_000 || settings.warm_start {
            return false;
        }
        self.solver_settings.chrono_psor = settings;
        true
    }

    pub fn chrono_psor_settings(&self) -> ChronoPsor {
        self.solver_settings.chrono_psor
    }

    /// Configure projected Jacobi independently of the selected joint solver.
    /// Rigid steps rebuild the constraint rows, so they always start cold.
    /// Accept up to 100,000 sweeps. Invalid settings leave the world unchanged.
    pub fn set_jacobi_settings(&mut self, settings: PJacobi) -> bool {
        if !settings.valid() || settings.max_iterations > 100_000 || settings.warm_start {
            return false;
        }
        self.solver_settings.jacobi = settings;
        true
    }

    pub fn jacobi_settings(&self) -> PJacobi {
        self.solver_settings.jacobi
    }

    /// Set global sliding friction for penalty contacts (disabled by default).
    /// Each witness applies a force opposing surface slip with magnitude
    /// `coefficient * normal_force * tanh(slip / slip_speed)`. The default
    /// scale of 0.2 m/s matches the ChContactSMC PlainCoulomb friction curve.
    /// There is no static friction history. Invalid values leave settings intact.
    pub fn set_friction(&mut self, coefficient: f64, slip_speed: f64) -> bool {
        if !nonnegative(coefficient) || !slip_speed.is_finite() || slip_speed <= 0.0 {
            return false;
        }
        self.friction = coefficient;
        self.slip_speed = slip_speed;
        true
    }

    /// Last successful step's world force and moment on the guide (body A),
    /// about its joint anchor at the updated pose. Joint IDs use insertion order.
    /// These diagnostics are unavailable before stepping or just after a restore.
    pub fn prismatic_reaction(&self, id: usize) -> Option<crate::joints::JointReaction> {
        let [a, _] = self.prismatic_reactions(id)?;
        Some(crate::joints::JointReaction {
            force: a.force,
            torque: a.torque,
        })
    }

    /// World loads on the guide (A) and slider (B), in that order. Each
    /// moment is reported about both the updated anchor and mass center.
    /// Available after a successful step, cleared on checkpoint restore.
    pub fn prismatic_reactions(&self, id: usize) -> Option<[crate::joints::AnchorReaction; 2]> {
        self.prismatic_limits(id)?;
        let slot = self
            .prismatic_reactions
            .binary_search_by_key(&id, |entry| entry.0)
            .ok()?;
        Some(self.prismatic_reactions[slot].1)
    }

    /// World force and couple on A about B's anchor (negative of Chrono's
    /// GetReaction2 in world axes). For the small moment shift caused by
    /// anchor separation use [Self::universal_reactions].
    pub fn universal_reaction(&self, id: usize) -> Option<crate::joints::JointReaction> {
        let [_, b] = self.universal_reactions(id)?;
        Some(crate::joints::JointReaction {
            force: -b.force,
            torque: -b.torque,
        })
    }

    /// Last successful step's loads on A and B, each about its own anchor
    /// and center of mass. Unavailable before stepping or after a restore.
    pub fn universal_reactions(&self, id: usize) -> Option<[crate::joints::UniversalReaction; 2]> {
        let crate::joints::Joint::Anchored {
            rotation:
                crate::joints::Rotation::Universal { .. }
                | crate::joints::Rotation::UniversalMarkers { .. },
            ..
        } = self.joints.get(id)?
        else {
            return None;
        };
        let slot = self
            .universal_reactions
            .binary_search_by_key(&id, |entry| entry.0)
            .ok()?;
        Some(self.universal_reactions[slot].1)
    }

    /// Row multipliers and body loads of a joint that appends its own
    /// rows (ChLinkRevoluteTranslational and the classes that follow it) or of a lock joint with markers
    /// (ChLinkLockLock, ChLinkLockSpherical, ChLinkLockRevolute, in the order of their constraints).
    /// Available after a successful step and, for the lock joints, after [Self::load_checkpoint]; cleared by a
    /// binary checkpoint.
    pub fn link_reaction(&self, id: usize) -> Option<crate::joints::LinkReaction> {
        let slot = self
            .link_reactions
            .binary_search_by_key(&id, |entry| entry.0)
            .ok()?;
        Some(crate::joints::LinkReaction {
            multipliers: self.multipliers.get(id)?.of_step()?.to_vec(),
            loads: self.link_reactions[slot].1,
        })
    }

    /// Signed force (N) in a distance constraint after stepping or scattering reactions.
    /// Tension is positive, compression negative and inactive limits give zero.
    /// Unavailable before stepping or immediately after a restore.
    pub fn distance_reaction(&self, id: usize) -> Option<f64> {
        Some(self.distance_sample(id)?.tension)
    }

    /// Reactions at the two rod or distance-limit endpoints in body order.
    /// As in ChLinkDistance, the signed tension uses the line of centers
    /// between the updated anchors. Torques about the anchors are zero.
    /// Slack limits give zero force even at coincident endpoints. Indices
    /// refer to the last accepted step. Read reactions before changing
    /// joint order. Unrepresentable loads return None.
    pub fn distance_reactions(&self, id: usize) -> Option<[crate::joints::AnchorReaction; 2]> {
        self.distance_sample(id)?.loads()
    }

    fn distance_sample(&self, id: usize) -> Option<&crate::joints::DistanceSample> {
        use crate::joints::Joint;
        if !matches!(
            self.joints.get(id)?,
            Joint::Distance { .. } | Joint::DistanceAt { .. }
        ) {
            return None;
        }
        let slot = self
            .distance_reactions
            .binary_search_by_key(&id, |entry| entry.0)
            .ok()?;
        Some(&self.distance_reactions[slot].1)
    }

    /// Motor effort, gear torque or rack force on body B at the last successful
    /// step, indexed by joint. Joint indices assume insertion order.
    pub fn drive_reaction(&self, id: usize) -> Option<f64> {
        let crate::joints::Joint::Drive(_) = self.joints.get(id)? else {
            return None;
        };
        self.reactions.get(id).copied()
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// Initialize an imported system's clock without advancing its bodies.
    pub(crate) fn initialize_time(&mut self, time: f64) -> Option<()> {
        if self.time != 0. || !nonnegative(time) {
            return None;
        }
        self.time = time;
        Some(())
    }

    pub fn add_body(&mut self, body: Body) -> usize {
        let id = self.bodies.len();
        self.bodies.push(body);
        id
    }

    /// Register a persistent force or torque evaluated at the start of each step.
    pub fn add_load(&mut self, load: BodyLoad) -> Option<usize> {
        if !load.valid(&self.bodies) {
            return None;
        }
        self.loads.push(load);
        Some(self.loads.len() - 1)
    }

    /// Register the force terms of a guide joint: a persistent spring, damper and
    /// actuator (ChLinkForce) plus a cushion (ChLinkLimit) on the travel of the
    /// prismatic joint `joint`, as `ChLinkLockPrismatic::ForceZ` and `LimitZ`.
    /// Returns the load index, or None for a joint that is not a prismatic guide.
    pub fn add_slide_load(
        &mut self,
        joint: usize,
        force: crate::links::LinkForce,
        limit: crate::links::LinkLimit,
    ) -> Option<usize> {
        self.add_link_load(crate::loads::LinkLoad::Slide {
            joint,
            force,
            limit,
        })
    }

    /// Register a ChLinkMotorLinearForce: `modulation(t)` newtons along the world
    /// axis of the guide body `guide`, acting on `slider` at `point` (m) and on the
    /// guide with the opposite sign. The axis follows the guide.
    pub fn add_linear_motor_force(
        &mut self,
        guide: usize,
        slider: usize,
        point: Vec3,
        axis: Vec3,
        modulation: crate::loads::Modulation,
    ) -> Option<usize> {
        if !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let (g, s) = (self.bodies.get(guide)?, self.bodies.get(slider)?);
        self.add_link_load(crate::loads::LinkLoad::MotorForce {
            guide,
            slider,
            axis: g.direction_to_local(axis.normalized()),
            point: s.point_to_local(point),
            modulation,
        })
    }

    pub(crate) fn add_link_load(&mut self, load: crate::loads::LinkLoad) -> Option<usize> {
        if !load.valid(&self.joints, &self.bodies) {
            return None;
        }
        self.link_loads.push(load);
        Some(self.link_loads.len() - 1)
    }

    /// Attach a triangle mesh to a body (ChLoadBodyMesh). Vertices are in the
    /// body frame in metres; triangle entries index the vertex list. No force acts
    /// until [System::set_mesh_forces] is called.
    pub fn add_body_mesh(
        &mut self,
        body: usize,
        vertices: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
    ) -> Option<usize> {
        self.add_link_load(crate::loads::LinkLoad::Mesh {
            body,
            vertices,
            triangles,
            forces: Vec::new(),
        })
    }

    /// Mesh vertices and their velocities in the world frame at the current state
    /// (ChLoadBodyMesh::OutputSimpleMesh). Triangles are in [System::link_loads].
    pub fn mesh_state(&self, id: usize) -> Option<(Vec<Vec3>, Vec<Vec3>)> {
        let crate::loads::LinkLoad::Mesh { body, vertices, .. } = self.link_loads.get(id)? else {
            return None;
        };
        let b = self.bodies.get(*body)?;
        let positions: Vec<Vec3> = vertices.iter().map(|&v| b.point_to_world(v)).collect();
        let velocities = positions
            .iter()
            .map(|&p| b.velocity + b.angular_velocity.cross(p - b.position))
            .collect();
        Some((positions, velocities))
    }

    /// Replace the vertex forces of a mesh load (ChLoadBodyMesh::InputSimpleForces).
    /// Each force is in newtons in world axes and acts at the vertex `indices[i]`.
    /// An empty list removes every force. A length mismatch, an index outside
    /// the mesh or a non-finite force is rejected and leaves the load unchanged.
    pub fn set_mesh_forces(&mut self, id: usize, forces: &[Vec3], indices: &[usize]) -> bool {
        let Some(crate::loads::LinkLoad::Mesh {
            vertices,
            forces: stored,
            ..
        }) = self.link_loads.get_mut(id)
        else {
            return false;
        };
        if forces.len() != indices.len()
            || indices.iter().any(|&i| i >= vertices.len())
            || forces.iter().any(|f| !f.is_finite())
        {
            return false;
        }
        *stored = indices
            .iter()
            .copied()
            .zip(forces.iter().copied())
            .collect();
        true
    }

    /// Link loads in registration order.
    pub fn link_loads(&self) -> &[crate::loads::LinkLoad] {
        &self.link_loads
    }

    /// Replace the force term of a slide load. The limit and joint stay.
    pub fn set_slide_load(
        &mut self,
        id: usize,
        force: crate::links::LinkForce,
        limit: crate::links::LinkLimit,
    ) -> bool {
        let Some(&crate::loads::LinkLoad::Slide { joint, .. }) = self.link_loads.get(id) else {
            return false;
        };
        self.link_loads[id] = crate::loads::LinkLoad::Slide {
            joint,
            force,
            limit,
        };
        true
    }

    /// Change the force law of a linear motor load; other loads are unchanged.
    pub fn set_linear_motor_force(&mut self, id: usize, law: crate::loads::Modulation) -> bool {
        if law.value(0.).is_none() {
            return false;
        }
        match self.link_loads.get_mut(id) {
            Some(crate::loads::LinkLoad::MotorForce { modulation, .. }) => {
                *modulation = law;
                true
            }
            _ => false,
        }
    }

    /// Connect two distinct bodies at local anchors (m). Their current distance
    /// defines zero stroke. The valve command starts at zero.
    pub fn add_hydraulic(
        &mut self,
        a: usize,
        b: usize,
        anchor_a: Vec3,
        anchor_b: Vec3,
        actuator: Actuator,
        state: State,
    ) -> Option<usize> {
        let mount = Mount::new(a, b, anchor_a, anchor_b, actuator, state, &self.bodies)?;
        self.hydraulic_samples.clear();
        self.hydraulics.push(mount);
        Some(self.hydraulics.len() - 1)
    }

    /// Hold a finite valve command until changed. The valve saturates at ±1.
    pub fn set_hydraulic_command(&mut self, id: usize, command: f64) -> bool {
        let Some(mount) = self.hydraulics.get_mut(id) else {
            return false;
        };
        if !command.is_finite() {
            return false;
        }
        mount.command = command;
        true
    }

    /// Scatter a mounted actuator's spool position and pressure states
    /// without advancing the clock, moving attachments or changing the
    /// held command. For an externally integrated circuit, set this before
    /// the first applied-load read after a step. Already cached reads are
    /// unchanged. A failed validation leaves the original state intact.
    pub fn set_hydraulic_state(&mut self, id: usize, state: State) -> bool {
        let Some(mount) = self.hydraulics.get_mut(id) else {
            return false;
        };
        let mut candidate = mount.clone();
        candidate.state = state;
        if candidate.sample(&self.bodies).is_none() {
            return false;
        }
        mount.state = state;
        self.hydraulic_samples.clear();
        true
    }

    /// Sample the current fluid state, stroke (m), extension speed (m/s) and response.
    pub fn hydraulic_state(&self, id: usize) -> Option<(State, f64, f64, Response)> {
        let mount = self.hydraulics.get(id)?;
        let (stroke, speed, response) = mount.sample(&self.bodies)?;
        Some((mount.state, stroke, speed, response))
    }

    /// Register a mount with its current plastic deformation.
    pub fn add_bushing(&mut self, mount: Bushing) -> Option<usize> {
        if !mount.valid(&self.bodies) {
            return None;
        }
        self.bushings.push(mount);
        Some(self.bushings.len() - 1)
    }

    /// Look up a mount to inspect its committed state or evaluate its response.
    pub fn bushing(&self, id: usize) -> Option<&Bushing> {
        self.bushings.get(id)
    }

    /// Consume the system and release its bodies in insertion order.
    pub fn into_bodies(self) -> Vec<Body> {
        self.bodies.0
    }

    /// Bodies in stable insertion order, indexed by body ID.
    /// The bodies by index. A body taken out by [Self::remove_body] leaves a placeholder ([Body::is_removed]).
    pub fn bodies(&self) -> &[Body] {
        &self.bodies
    }

    /// None for an unknown or removed body.
    pub fn body(&self, id: usize) -> Option<&Body> {
        self.bodies.get(id).filter(|b| !b.removed)
    }

    /// None for an unknown or removed body.
    pub fn body_mut(&mut self, id: usize) -> Option<&mut Body> {
        self.bodies.get_mut(id).filter(|b| !b.removed)
    }

    /// Add contacts to the next step, after its collision detection, as a callback that
    /// `ChSystem::RegisterCustomCollisionCallback` registers adds them to the contact
    /// container: the caller computes them from the state before the step. Each names two
    /// distinct bodies, with world witness points, a unit normal from A to B and a signed
    /// distance (negative for penetration). They take the materials of their bodies. As
    /// in Chrono, the broadphase and narrowphase callbacks and the filters of
    /// [Self::step_filtered] do not see them. An accepted step clears them; a failed
    /// step keeps them. The explicit, implicit and hydraulic steps solve no contacts and fail
    /// while some wait. A checkpoint does not store them. Returns false, with the
    /// pending list unchanged, for an invalid contact or more than 16,384 contacts (a
    /// step takes about 1.6 KiB per contact).
    pub fn set_custom_contacts(&mut self, hits: &[Hit]) -> bool {
        let valid = self.accepts_custom_contacts(hits);
        if valid {
            self.contact_hooks.materials.clear();
            self.custom_hits.clear();
            self.custom_hits.extend_from_slice(hits);
        }
        valid
    }

    /// Whether [Self::set_custom_contacts] takes `hits`.
    pub(crate) fn accepts_custom_contacts(&self, hits: &[Hit]) -> bool {
        const MAX: usize = contact_hooks::MAX_CUSTOM_CONTACTS;
        let n = self.bodies.len();
        hits.len() <= MAX
            && hits.iter().all(|h| {
                let c = &h.contact;
                h.a < n
                    && h.b < n
                    && h.a != h.b
                    && c.point_a.is_finite()
                    && c.point_b.is_finite()
                    && c.depth.is_finite()
                    && c.effective_radius.is_finite()
                    && c.normal.is_finite()
                    && (c.normal.norm() - 1.).abs() <= 1e-9
            })
    }

    /// Contacts that [Self::set_custom_contacts] added for the next step.
    pub fn custom_contacts(&self) -> &[Hit] {
        &self.custom_hits
    }

    /// Set the collision family and allowed family mask. Bound scalar mesh
    /// proxies are rebound in call order on the next collision pass, even
    /// for repeated values. Returns false without modifying the body for an
    /// invalid ID, family above 15 or more than 65,536 pending rebindings.
    pub fn set_collision_filter(&mut self, id: usize, family: u8, mask: u16) -> bool {
        let Some(body) = self.body(id) else {
            return false;
        };
        let partners = if body.collide { mask } else { 0 };
        if family >= 16 || !self.rebind(id, family, partners) {
            return false;
        }
        let body = &mut self.bodies[id];
        body.family = family;
        body.mask = mask;
        true
    }

    /// ChBody::EnableCollision. Disabling removes the body from collision detection and keeps its shape and filter;
    /// enabling adds it behind the other bodies, as ChCollisionSystemBullet::Add does. An unchanged state does
    /// nothing. Returns false without a change for an invalid ID or more than 65,536 pending rebindings.
    pub fn set_collision_enabled(&mut self, id: usize, enabled: bool) -> bool {
        let Some(body) = self.body(id) else {
            return false;
        };
        if body.collide == enabled {
            return true;
        }
        let (family, partners) = (body.family, if enabled { body.mask } else { 0 });
        if !self.rebind(id, family, partners) {
            return false;
        }
        self.bodies[id].collide = enabled;
        true
    }

    // Queue one filter for the bound proxies of a body in both trees, or change neither.
    fn rebind(&mut self, id: usize, family: u8, partners: u16) -> bool {
        let mut trees = [self.sweep.mesh_tree.as_mut(), self.proximity.tree.as_mut()];
        // Reserve both edits before changing either history.
        for tree in trees
            .iter_mut()
            .flatten()
            .filter(|tree| tree.leaf_index(id).is_some())
        {
            if tree.filter_edits.len() >= crate::broadphase::MeshTree::MAX_FILTER_EDITS
                || tree.filter_edits.try_reserve(1).is_err()
            {
                return false;
            }
        }
        for tree in trees
            .into_iter()
            .flatten()
            .filter(|tree| tree.leaf_index(id).is_some())
        {
            tree.filter_edits.push((id, family, partners));
        }
        true
    }

    /// Number of translational springs, including [Self::add_tsda] links.
    pub fn spring_count(&self) -> usize {
        self.springs.len()
    }

    /// Anchors, rest length and linear coefficients of a translational spring,
    /// by insertion order. A spring with a force law keeps the geometry here
    /// and the coefficients of its linear fallback.
    pub fn spring(&self, id: usize) -> Option<&Spring> {
        self.springs.get(id).map(|link| &link.geometry)
    }

    /// Validated TSDA law for a coupled solver that supplies its own endpoint kinematics.
    pub(crate) fn spring_force_law(&self, id: usize) -> Option<&ForceLaw> {
        let spring = self.springs.get(id)?;
        if spring.ode.is_some() {
            return None;
        }
        spring.law.as_ref()
    }

    /// Sample a translational spring by zero-based insertion order without applying loads.
    /// A fixed or asleep body moves at its stored velocities. Coincident anchors have no defined axis,
    /// so their speed and force are zero. Unknown IDs or invalid states return None.
    pub fn spring_state(&self, id: usize) -> Option<SpringState> {
        self.spring_state_at(id, &self.bodies)
    }

    fn spring_state_at(&self, id: usize, bodies: &[Body]) -> Option<SpringState> {
        let spring = self.springs.get(id)?;
        let a = &bodies[spring.geometry.a];
        let b = &bodies[spring.geometry.b];
        a.validate().ok()?;
        b.validate().ok()?;
        let rotations = [a.orientation.normalized(), b.orientation.normalized()];
        let (state, _, _) = spring.evaluate(bodies, bodies, rotations, self.time, false);
        (state.length.is_finite() && state.velocity.is_finite() && state.force.is_finite())
            .then_some(state)
    }

    /// Connect two centers of mass.
    pub fn add_spring(
        &mut self,
        a: usize,
        b: usize,
        rest_length: f64,
        stiffness: f64,
        damping: f64,
    ) -> Result<(), Error> {
        self.add_link(Spring {
            a,
            b,
            local_a: Vec3::ZERO,
            local_b: Vec3::ZERO,
            rest_length,
            stiffness,
            damping,
        })
    }

    /// Connect two local anchors with a linear spring and viscous damper.
    pub fn add_link(&mut self, link: Spring) -> Result<(), Error> {
        self.push_spring(link, None).map(|_| ())
    }

    /// Connect two body-local anchors with a translational spring-damper
    /// force law. The returned ID shares insertion order with linear springs
    /// and can be passed to [Self::spring_state].
    pub fn add_tsda(
        &mut self,
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        law: ForceLaw,
    ) -> Result<usize, Error> {
        if law.stops_overlap() {
            return Err(Error::InvalidSpring);
        }
        self.add_tsda_allowing_overlap(a, b, local_a, local_b, law)
    }

    // Some Chrono leaf springs engage both stops at the same time.
    pub(crate) fn add_tsda_allowing_overlap(
        &mut self,
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        law: ForceLaw,
    ) -> Result<usize, Error> {
        let geometry = Spring {
            a,
            b,
            local_a,
            local_b,
            rest_length: law.rest_length,
            stiffness: 0.,
            damping: 0.,
        };
        self.push_spring(geometry, Some(law))
    }

    fn push_spring(&mut self, link: Spring, law: Option<ForceLaw>) -> Result<usize, Error> {
        if link.a == link.b
            || self.body(link.a).is_none()
            || self.body(link.b).is_none()
            || !link.local_a.is_finite()
            || !link.local_b.is_finite()
            || !nonnegative(link.rest_length)
            || !nonnegative(link.stiffness)
            || !nonnegative(link.damping)
            || law.as_ref().is_some_and(|law| !law.valid_with_overlap())
        {
            return Err(Error::InvalidSpring);
        }
        let feda = law
            .as_ref()
            .is_some_and(|l| l.damper == crate::tsda::Response::FedaShock);
        let id = self.springs.len();
        self.springs.push(SpringLink {
            geometry: link,
            law,
            ode: None,
        });
        if feda {
            let installed = crate::vehicle_models::feda::shock_link()
                .and_then(|link| self.set_spring_ode(id, link).ok());
            if installed.is_none() {
                self.springs.pop();
                return Err(Error::InvalidSpring);
            }
        }
        self.mark_link(LinkKind::Spring);
        Ok(id)
    }

    fn mark_link(&mut self, kind: LinkKind) {
        let joints = self.joints.len();
        self.link_order.push(LinkMark { kind, joints });
    }

    /// The links of the sleeping pass, as (body, partner) with `None` for the world, in the order of [Self::links].
    fn sleeping_links(&self) -> Vec<(usize, Option<usize>)> {
        let joint = |joint: &crate::joints::Joint| match (joint, joint.bodies()) {
            (crate::joints::Joint::Guide { .. }, [body, _]) => (body, None),
            (_, [a, b]) => (a, Some(b)),
        };
        let spring = |s: &SpringLink| (s.geometry.a, Some(s.geometry.b));
        let torsion = |link: &crate::links::Link| {
            let [a, b] = link.bodies();
            (a, Some(b))
        };
        let bodies = |item| match item {
            Item::Joint(i) => Some(joint(&self.joints[i])),
            Item::Spring(i) => Some(spring(&self.springs[i])),
            Item::Torsion(i) => Some(torsion(&self.torsion[i])),
            _ => None,
        };
        self.links().into_iter().filter_map(bodies).collect()
    }

    /// Number of rotational springs installed in this system.
    pub fn torsion_count(&self) -> usize {
        self.torsion.len()
    }

    /// Look up a rotational spring by its insertion index.
    pub fn torsion(&self, id: usize) -> Option<&crate::links::Link> {
        self.torsion.get(id)
    }

    /// Advance the winding counters at the accepted pose. Trial poses
    /// must leave the last accepted angle and number of turns intact.
    pub(crate) fn track_torsion(&mut self) {
        for link in &mut self.torsion {
            link.track(&self.bodies);
        }
    }

    /// Add a rotational spring with its rest angle at the current pose.
    /// The axis is in world space. Positive preload acts on the second body.
    pub fn add_torsion(
        &mut self,
        a: usize,
        b: usize,
        axis: Vec3,
        stiffness: f64,
        damping: f64,
        preload: f64,
    ) -> Result<(), Error> {
        let link = crate::links::Link::torsion(a, b, axis, stiffness, damping, &self.bodies)
            .and_then(|l| l.with_preload(preload))
            .ok_or(Error::InvalidSpring)?;
        self.torsion.push(link);
        self.mark_link(LinkKind::Torsion);
        Ok(())
    }

    /// Change the law of a rotational spring and keep its rest angle and turns: zero coefficients give no torque, as
    /// `ChLinkBase::SetDisabled(true)`. False, with the system unchanged, for an unknown index or an invalid value.
    pub(crate) fn set_torsion_law(
        &mut self,
        id: usize,
        stiffness: f64,
        damping: f64,
        preload: f64,
    ) -> bool {
        self.torsion
            .get_mut(id)
            .is_some_and(|link| link.set_law(stiffness, damping, preload))
    }

    /// Generic suspension springs use the Chrono RSDA angle convention
    /// even if the joint permits the two spring frames to tilt.
    pub(crate) fn add_suspension_rsda(
        &mut self,
        a: usize,
        b: usize,
        axis: Vec3,
        stiffness: f64,
        damping: f64,
        preload: f64,
    ) -> Option<usize> {
        self.add_model_rsda(a, b, axis, Quat::IDENTITY, [stiffness, damping, preload])
    }

    /// The ChLinkRSDA reference frame follows a model-space axis.
    pub(crate) fn add_model_rsda(
        &mut self,
        a: usize,
        b: usize,
        axis: Vec3,
        rotation: Quat,
        [stiffness, damping, preload]: [f64; 3],
    ) -> Option<usize> {
        let mut link = crate::links::Link::with_convention(
            a,
            b,
            axis,
            stiffness,
            damping,
            &self.bodies,
            (crate::links::AngleConvention::Suspension, rotation),
        )?
        .with_preload(preload)?;
        if self.full_marker_rows() && axis == Vec3::Z {
            link.measured = Some([
                self.bodies[a].orientation.conjugate(),
                self.bodies[b].orientation.conjugate(),
            ]);
        }
        let id = self.torsion.len();
        self.torsion.push(link);
        self.mark_link(LinkKind::Torsion);
        Some(id)
    }

    /// Recompute contact geometry at the committed pose, including any
    /// edits to body shapes or filters. No forces are applied. The returned
    /// slice borrows the same scratch storage as the integrator.
    pub fn contacts(&mut self) -> Result<&[Hit], Error> {
        self.refresh_contacts(false)?;
        Ok(&self.hits)
    }

    /// Return current witnesses and their dispatcher slots without solving
    /// or invoking callbacks. Scalar coupled scenes include empty slots.
    pub fn contact_manifolds(&mut self) -> Result<(&[Hit], &[ContactManifold]), Error> {
        self.refresh_contacts(true)?;
        Ok((
            &self.hits,
            self.sweep.callbacks.as_deref().unwrap_or_default(),
        ))
    }

    /// As [Self::contacts], and keep the contact points and the broadphase for the next pass, as `ChSystem::ComputeCollisions` does.
    pub(crate) fn advance_contacts(&mut self) -> Result<&[Hit], Error> {
        self.child_pairs = self.refresh_contacts(false)?;
        self.sweep.commit_order();
        Ok(&self.hits)
    }

    fn refresh_contacts(&mut self, capture: bool) -> Result<contact::ChildPairs, Error> {
        self.sweep.callbacks = capture.then(Vec::new);
        for body in &self.bodies {
            body.validate()?;
        }
        let dispatch = self.dispatch();
        self.hits.clear();
        self.collision_engine
            .find_pairs(|| contact::find_pairs(&mut self.sweep, &self.bodies, dispatch))?;
        self.collision_engine.detect(|| {
            contact::detect(
                &mut self.sweep,
                &self.bodies,
                &mut self.hits,
                dispatch,
                &self.child_pairs,
            )
        })
    }

    /// Configure future coupled BB solves without changing the active solver.
    /// Retains the relative tolerance of 1e-11 and the cold start.
    pub fn set_bb_contact_settings(&mut self, settings: BbContactSettings) -> bool {
        if !(1..=4096).contains(&settings.max_iterations) {
            return false;
        }
        self.solver_settings.bb_contact = settings;
        true
    }

    pub fn bb_contact_settings(&self) -> BbContactSettings {
        self.solver_settings.bb_contact
    }

    pub(crate) fn full_marker_rows(&self) -> bool {
        self.solver_settings.full_marker_rows
    }

    pub(crate) fn use_full_marker_rows(&mut self) {
        self.solver_settings.full_marker_rows = true;
    }

    /// Last coupled BB solve, when recording was enabled for that step.
    /// Restoring a checkpoint clears this transient history.
    pub fn contact_solve_trace(&self) -> Option<&crate::solver::BbContactTrace> {
        self.bb_trace.as_ref()
    }

    /// Coupled BB diagnostics for the last successful step, and those of
    /// every [crate::joints::Solver::ChronoBb] step, with or without contacts;
    /// absent on other steps and after restoring a checkpoint.
    pub fn contact_solve_stats(&self) -> Option<ContactSolveStats> {
        match self.contact_stats {
            Some(SolveStats::Bb(stats)) => Some(stats),
            _ => None,
        }
    }

    /// APGD diagnostics for the last successful step. NSC free flight
    /// reports an empty solve. A restored checkpoint has no diagnostics.
    pub fn apgd_solve_stats(&self) -> Option<ApgdSolveStats> {
        match self.contact_stats {
            Some(SolveStats::Apgd(stats)) => Some(stats),
            _ => None,
        }
    }

    /// Sequential Chrono PSOR diagnostics for the last successful step.
    /// NSC free flight reports empty sweeps. Restoring clears diagnostics.
    pub fn chrono_psor_solve_stats(&self) -> Option<ChronoPsorSolveStats> {
        match self.contact_stats {
            Some(SolveStats::ChronoPsor(stats)) => Some(stats),
            _ => None,
        }
    }

    /// Jacobi diagnostics for the last successful constraint solve.
    /// NSC free flight reports empty sweeps. Restoring clears diagnostics.
    pub fn jacobi_solve_stats(&self) -> Option<JacobiSolveStats> {
        match self.contact_stats {
            Some(SolveStats::Jacobi(stats)) => Some(stats),
            _ => None,
        }
    }

    /// Individual witnesses and reactions in solver order, including unloaded
    /// contacts. NSC reports impulses divided by step duration. Unlike
    /// [Self::contacts], this returns the last successful step's snapshot.
    /// Empty before stepping, after restore or after a contact-free step.
    pub fn contact_reports(&self) -> &[ContactReport] {
        &self.contact_reports
    }

    /// Net rigid contact force and torque on a body, including fixed supports,
    /// during the last successful step. Torque is about the start-of-step
    /// center of mass in world axes. NSC impulses are divided by the step
    /// duration. Penalty contacts use the forces applied at the two witnesses.
    /// A newly added or restored body reports zero until it takes a step.
    /// Returns `None` for an unknown body. Calling [Self::contacts] has no effect.
    pub fn contact_load(&self, id: usize) -> Option<ContactLoad> {
        self.bodies.get(id)?;
        Some(self.contact_loads.get(id).copied().unwrap_or_default())
    }

    /// Express the last successful step's [contact load](Self::contact_load)
    /// about a fixed world point. Pass the updated center of mass for the
    /// post-step moment arm. This includes the direct rolling and spinning
    /// couples, which Chrono reports separately from the force moments
    /// returned by `GetContactTorque()`. Editing the body pose does not move
    /// the original contact witnesses. Unknown bodies, non-finite points and
    /// unrepresentable moments return `None`.
    pub fn contact_load_at(&self, id: usize, point: Vec3) -> Option<ContactLoad> {
        if !point.is_finite() {
            return None;
        }
        let mut load = self.contact_load(id)?;
        if load.force != Vec3::ZERO {
            load.torque += (self.contact_moments.get(id)?.start - point).cross(load.force);
        }
        load.torque.is_finite().then_some(load)
    }

    /// Install a deformable soil grid, or pass `None` to remove it. The grid
    /// must select at least one existing body with a primitive or SCM mesh.
    /// A rejected replacement leaves the current grid and history intact.
    pub fn set_scm(&mut self, grid: Option<crate::scm::Grid>) -> bool {
        if grid.as_ref().is_some_and(|g| !g.valid_for(&self.bodies)) {
            return false;
        }
        self.scm = grid;
        true
    }

    /// Terrain and node diagnostics, if a grid is installed.
    pub fn scm(&self) -> Option<&crate::scm::Grid> {
        self.scm.as_ref()
    }

    /// Replace the installed grid's soil parameters between steps while
    /// preserving deformation. Pass None to restore the original uniform soil.
    /// Returns false if there is no grid or the number of nodes differs.
    pub fn set_scm_soil_map(&mut self, map: Option<crate::scm::SoilMap>) -> bool {
        self.scm.as_mut().is_some_and(|grid| grid.set_soil_map(map))
    }

    /// Soil force and torque during the last accepted step, separate from
    /// [Self::contact_load]. Returns zero for bodies outside the grid or
    /// immediately after restore, and `None` for a missing grid or body.
    pub fn scm_load(&self, id: usize) -> Option<ContactLoad> {
        self.bodies.get(id)?;
        Some(self.scm()?.load(id))
    }

    fn apply_contacts(&mut self, dt: f64) -> Result<(), Error> {
        for (
            index,
            (
                &Hit {
                    a: i,
                    b: j,
                    contact: c,
                },
                reaction,
            ),
        ) in self
            .hits
            .iter()
            .zip(&mut self.trial_contact_reactions)
            .enumerate()
        {
            let [a, b] = self
                .next
                .get_disjoint_mut([i, j])
                .expect("sweep pairs refer to distinct bodies");
            let (friction, stiffness, damping) = a.material.penalty(
                b.material,
                self.friction,
                self.contact_stiffness,
                self.contact_damping,
            );
            // Only a COM-centered sphere can ignore spin for normal forces.
            // Use the full witness arms for sliding, including rolling spheres.
            let ra = if self.smc.is_some()
                || friction > 0.0
                || a.radius == 0.
                || a.reference_to_com.position != Vec3::ZERO
            {
                c.point_a - a.position
            } else {
                Vec3::ZERO
            };
            let rb = if self.smc.is_some()
                || friction > 0.0
                || b.radius == 0.
                || b.reference_to_com.position != Vec3::ZERO
            {
                c.point_b - b.position
            } else {
                Vec3::ZERO
            };
            // ChContactSMC reads the stored velocities of an inactive body (a conveyor).
            let stored = |body: &Body, id: usize| {
                if body.is_active() {
                    (body.velocity, body.angular_velocity)
                } else {
                    (self.bodies[id].velocity, self.bodies[id].angular_velocity)
                }
            };
            let ((va, wa), (vb, wb)) = (stored(a, i), stored(b, j));
            let va = va + wa.cross(ra);
            let vb = vb + wb.cross(rb);
            let relative = if self.solver_settings.full_marker_rows {
                let speed = |b: &Body, arm: Vec3| {
                    let q = b.orientation;
                    let loc = crate::mbd_matrix::Matrix(crate::rotation::raw_quat_matrix(q))
                        .transpose()
                        * arm;
                    b.velocity + point_spin(b, loc, false)
                };
                speed(&self.bodies[j], rb) - speed(&self.bodies[i], ra)
            } else {
                vb - va
            };
            let force = if let Some(settings) = self.smc {
                let composite = match self.contact_hooks.smc(index) {
                    Some(composite) => *composite,
                    None => smc::composite(
                        &contact_material::DefaultComposition,
                        &(&*a).into(),
                        &(&*b).into(),
                    ),
                };
                let masses = [a.mass(), b.mass()];
                smc::system_force(
                    self.solver_settings.full_marker_rows,
                    settings,
                    self.smc_force,
                    masses,
                    &composite,
                    c,
                    relative,
                    dt,
                )
                .ok_or(Error::InvalidBody)?
            } else {
                let speed = c.normal.dot(relative);
                let magnitude = -stiffness * c.depth - damping * speed;
                if magnitude <= 0. {
                    continue;
                }
                let mut force = c.normal * magnitude;
                if friction > 0.0 {
                    let tangent = relative - c.normal * speed;
                    let slip = tangent.norm();
                    if slip > 0.0 {
                        let scale = (slip / self.slip_speed).tanh();
                        force -= (tangent / slip) * (friction * scale * magnitude);
                    }
                }
                force
            };
            a.force -= force;
            a.torque -= ra.cross(force);
            b.force += force;
            b.torque += rb.cross(force);
            reaction.force = force;
            self.trial_contact_loads[i].add(-force, ra);
            self.trial_contact_loads[j].add(force, rb);
        }
        Ok(())
    }

    // dt R + dt² K of the bushings at the start of the step, on the bodies that made the forces of the bushings.
    fn implicit_stiffness(
        &self,
        bodies: &[Body],
        dt: f64,
    ) -> Result<Option<crate::joints::implicit::Stiffness>, Error> {
        let mut stiffness = crate::joints::implicit::Stiffness::default();
        let held = self.current_held_loads();
        let at = held.map_or(bodies, |h| h.bodies());
        for mount in held.map_or(&self.bushings[..], |h| h.bushings()) {
            let terms = mount.implicit_terms(at, dt).ok_or(Error::InvalidBody)?;
            let fixed = [bodies[mount.a].fixed, bodies[mount.b].fixed];
            stiffness.add([mount.a, mount.b], fixed, &terms);
        }
        crate::loads::add_custom_load_terms(&self.custom_loads, at, bodies, dt, &mut stiffness)
            .ok_or(Error::InvalidBody)?;
        self.add_stiff_contacts(bodies, dt, &mut stiffness)
            .ok_or(Error::InvalidBody)?;
        Ok((!stiffness.is_empty()).then_some(stiffness))
    }

    /// Cause of the last step if it returned [Error::ConstraintFailure], for the step functions of joints, contacts, shaft
    /// couplings and mesh groups. None after a step that succeeded, after an error of another kind, and after the explicit,
    /// implicit and linearized hydraulic steps, which have no named cause. Checkpoints do not hold this value.
    pub fn step_failure(&self) -> Option<StepFailure> {
        self.step_failure
    }

    /// Step a copy of this system. The cause of a failure stays here when the caller drops the copy.
    fn step_copy(&mut self, copy: &mut Self, dt: f64) -> Result<(), Error> {
        let result = copy.step_without_end(dt);
        self.step_failure = copy.step_failure;
        result
    }

    /// `ChSystem::SetTimestepperType`, with the switch of ChSystem.cpp:474-524: [Type::Custom] changes nothing, and
    /// [Type::EulerExplicitI] and [Type::EulerSemiImplicit], which C++ refuses with an exception, are refused here
    /// with [Error::InvalidStep] and the state unchanged. The iteration limits that the switch sets (4 for
    /// EULER_IMPLICIT, TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED and HHT) belong to the type.
    ///
    /// [Type]: crate::timestepper::Type
    /// [Type::Custom]: crate::timestepper::Type::Custom
    /// [Type::EulerExplicitI]: crate::timestepper::Type::EulerExplicitI
    /// [Type::EulerSemiImplicit]: crate::timestepper::Type::EulerSemiImplicit
    pub fn set_timestepper_type(&mut self, kind: crate::timestepper::Type) -> Result<(), Error> {
        use crate::timestepper::Type;
        match kind {
            Type::Custom => {}
            Type::EulerExplicitI | Type::EulerSemiImplicit => return Err(Error::InvalidStep),
            // The same type keeps its stepper and settings (ChSystem.cpp:480-482).
            _ if kind == self.timestepper => {}
            _ => {
                self.timestepper = kind;
                self.held_loads = None;
                self.implicit = ImplicitStepper::for_type(kind);
            }
        }
        Ok(())
    }

    /// Select behaviour of the compiled ChSystem (see [CompiledQuirks]). A change marks the system out of date.
    pub fn set_compiled_quirks(&mut self, quirks: CompiledQuirks) {
        self.compiled_quirks = quirks;
        self.solver_settings.compiled_revolute_spherical = quirks.revolute_spherical_jacobian;
        self.weight_cache = WeightCache::default();
        if !quirks.marker_updates {
            self.step_qddot = Vec::new();
            for marker in self.markers.iter_mut().flatten() {
                marker.clear_along();
            }
        }
        self.held_loads = None;
        // Gears that cannot be placed fail the next step.
        let _ = self.place_gears();
    }

    /// Give the lock gears the phase correction of [CompiledQuirks::gear_phase]. Returns the joints that changed, as they
    /// were; fails with nothing changed.
    fn place_gears(&mut self) -> Result<Vec<(usize, crate::joints::Joint)>, Error> {
        let mut placed = Vec::new();
        for (index, joint) in self.joints.iter().enumerate() {
            if let crate::joints::Joint::Marker(_) = joint {
                let mut next = *joint;
                next.place_gear(&self.bodies, self.compiled_quirks.gear_phase)
                    .ok_or(Error::InvalidBody)?;
                if next != *joint {
                    placed.push((index, next));
                }
            }
        }
        for (index, joint) in &mut placed {
            std::mem::swap(&mut self.joints[*index], joint);
        }
        Ok(placed)
    }

    fn restore_joints(&mut self, joints: Vec<(usize, crate::joints::Joint)>) {
        for (index, joint) in joints {
            self.joints[index] = joint;
        }
    }

    pub fn compiled_quirks(&self) -> CompiledQuirks {
        self.compiled_quirks
    }

    /// `ChSystem::ForceUpdate`: the next step updates the system at its start. [Self::is_updated],
    /// [CompiledQuirks::cached_weight] and [CompiledQuirks::cached_loads] read it.
    pub fn force_update(&mut self) {
        self.mark_outdated();
        self.weight_cache.items = None;
        if let Some(held) = &mut self.held_loads {
            held.items = None;
        }
    }

    // The item counts that mark a system out of date when an item is added or removed (ChAssembly.cpp:138-230).
    fn item_counts(&self) -> [usize; 9] {
        [
            self.bodies.len(),
            self.joints.len(),
            self.springs.len(),
            self.torsion.len(),
            self.loads.len() + self.custom_loads.len() + self.feeders.len(),
            self.link_loads.len(),
            self.bushings.len(),
            self.hydraulics.len(),
            self.wheels.len(),
        ]
    }

    // ChSystem::AdvanceDynamics invalidates an NSC system for either contact
    // count. The previous flag changes only on commit. A failed
    // trial or an intervening collision query cannot replace the old count.
    pub(crate) fn refresh_for_nsc(&self, current_contacts: bool) -> bool {
        self.nsc.is_some() && (current_contacts || self.previous_nsc_contact)
    }

    // Gravity of each body for the step: the current one, or with cached weights the weight of the last update over
    // the current mass.
    fn step_gravity(&self, contacts: bool) -> Option<Vec<Vec3>> {
        if !self.compiled_quirks.cached_weight {
            return None;
        }
        let cache = &self.weight_cache;
        let stale = cache.items != Some(self.item_counts()) || self.refresh_for_nsc(contacts);
        Some(
            self.next
                .iter()
                .enumerate()
                .map(|(id, body)| match cache.weights.get(id) {
                    Some(&weight) if !stale => weight / body.mass,
                    _ => self.gravity,
                })
                .collect(),
        )
    }

    // The ChForce sums of the last update when [CompiledQuirks::cached_weight] holds and the system is up to date.
    fn cached_force_sums(&self) -> Option<Vec<(usize, Vec3, Vec3)>> {
        let cache = &self.weight_cache;
        let current = self.compiled_quirks.cached_weight
            && cache.items == Some(self.item_counts())
            && !self.refresh_for_nsc(false);
        current.then(|| cache.forces.clone())
    }

    // The loads of the last update, when the step reads them (CompiledQuirks::cached_loads).
    fn current_held_loads(&self) -> Option<&crate::loads::HeldLoads> {
        let fresh = self.refresh_for_nsc(false);
        self.held_loads
            .as_ref()
            .filter(|h| !fresh && h.current(self.time, self.item_counts()))
    }

    /// `ChSystem::GetTimestepperType`. A new system uses EULER_IMPLICIT_LINEARIZED, as a ChSystem does.
    pub fn timestepper_type(&self) -> crate::timestepper::Type {
        self.timestepper
    }

    /// `ChSystem::DoStepDynamics` with the timestepper of [Self::set_timestepper_type]. Errors leave the state
    /// unchanged; [Self::step_failure] names the cause of a constraint failure.
    ///
    /// - EULER_IMPLICIT_LINEARIZED (the default) solves one linear system for the velocities at the end of the
    ///   step and moves the positions with them. Bushings enter its matrix as linearised implicit terms (see
    ///   `joints::implicit`), with joints, shafts and contacts alike. Choose a step small enough to resolve the
    ///   fastest spring or contact oscillation.
    /// - EULER_EXPLICIT_II, RUNGE_KUTTA, HEUN and LEAPFROG take the stages of [Self::step_explicit] and serve the
    ///   same systems: free bodies, rods and springs, without contacts. Any other content fails with
    ///   [Error::ConstraintFailure].
    /// - EULER_IMPLICIT, EULER_IMPLICIT_PROJECTED, TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED, NEWMARK and HHT run the
    ///   Newton iterations of [crate::timestepper::Timestepper] on the same content, with the settings of
    ///   [Self::implicit_stepper]: the correction matrix `[c_a M, Cqᵀ; Cq, 0]` is solved directly, as a ChSystem
    ///   with ChSolverSparseLU does. [Self::step_filtered] and the coupled steps of other modules refuse any type
    ///   but the default with [Error::InvalidEnvironment].
    ///
    /// Every step of the default type, also [Self::step_filtered] and the coupled steps of other modules, applies the
    /// [Force] items and updates the markers and the forces to the new state, as `ChBody::Update` does; a law that is
    /// not finite at the end of the step fails it with [Error::InvalidBody]. The other types refuse a system with
    /// forces or shafts with [Error::InvalidEnvironment].
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        self.step_now(dt)
    }

    fn step_updated(&mut self, dt: f64) -> Result<(), Error> {
        if self.timestepper == crate::timestepper::Type::EulerImplicitLinearized {
            // step_selected applies the forces and updates the markers.
            return self.step_items(dt);
        }
        if matches!(self.joint_solver, crate::joints::Solver::Krylov(_)) {
            self.step_failure = Some(StepFailure::UnsupportedKrylov);
            return Err(Error::ConstraintFailure);
        }
        if self.forces.iter().any(Option::is_some) {
            self.step_failure = None;
            return Err(Error::InvalidEnvironment);
        }
        if !self.marker_laws_hold(self.time + dt) {
            self.step_failure = None;
            return Err(Error::InvalidBody);
        }
        self.step_items(dt)?;
        if self.markers.iter().any(Option::is_some) {
            self.update_markers(self.time);
        }
        Ok(())
    }

    fn step_items(&mut self, dt: f64) -> Result<(), Error> {
        use crate::timestepper::Type;
        if self.mesh_count() != 0 && self.timestepper != Type::EulerImplicitLinearized {
            self.step_failure = None;
            return Err(Error::InvalidEnvironment);
        }
        if self.shafts.is_some() {
            return self.step_with_shafts(dt);
        }
        match self.timestepper {
            Type::EulerImplicitLinearized => self.step_with_loads(dt, |_| {}),
            _ if self.implicit.is_some() => {
                self.step_failure = None;
                self.advance_implicit(dt)
            }
            kind => match kind.explicit() {
                Some(method) => {
                    self.step_failure = None;
                    let stepper = crate::timestepper::ExplicitStepper {
                        method,
                        ..Default::default()
                    };
                    self.advance_explicit(dt, stepper, None).map(|_| ())
                }
                None => {
                    self.step_failure = None;
                    Err(Error::InvalidEnvironment)
                }
            },
        }
    }

    /// Apply the solver file's preconditioner and warm start for one YAML step only.
    pub(crate) fn step_yaml(
        &mut self,
        dt: f64,
        scaled: bool,
        warm_start: bool,
    ) -> Result<(), Error> {
        let saved = self.solver_settings;
        self.solver_settings.bb_unscaled = !scaled;
        self.solver_settings.warm_start_joints = warm_start
            && matches!(
                self.joint_solver,
                crate::joints::Solver::ChronoPsor
                    | crate::joints::Solver::Apgd
                    | crate::joints::Solver::ChronoBb
            );
        let result = self.step(dt);
        self.solver_settings = saved;
        result
    }

    // Apply transient coupling loads to the trial buffer only.
    pub(crate) fn step_with_loads(
        &mut self,
        dt: f64,
        apply: impl FnOnce(&mut [Body]),
    ) -> Result<(), Error> {
        self.step_inner(dt, apply, None)
    }
    pub(crate) fn step_inner(
        &mut self,
        dt: f64,
        apply: impl FnOnce(&mut [Body]),
        shafts: Option<&mut crate::coupled::ShaftRows<'_>>,
    ) -> Result<(), Error> {
        let callbacks = self.callbacks.clone();
        self.step_selected(dt, apply, shafts, |hits, slots, children| {
            callbacks.apply(hits, slots, children)
        })
    }

    /// Advance using per-step vetoes for rigid contacts. Call `pair` on
    /// the first witness of each body pair in detection order, then
    /// `point` on each witness of accepted pairs. Returning false excludes
    /// the corresponding reactions, without dropping manifold history.
    /// Pairs with no geometric witness do not invoke either callback.
    /// These per-step filters replace registered callbacks for this step.
    pub fn step_filtered(
        &mut self,
        dt: f64,
        mut pair: impl FnMut(usize, usize) -> bool,
        mut point: impl FnMut(&Hit) -> bool,
    ) -> Result<(), Error> {
        let mut decisions = std::collections::BTreeMap::new();
        self.with_step_hooks(|system| {
            system.step_selected(
                dt,
                |_| {},
                None,
                |hits, _, children| {
                    retain_hits(hits, children, |hit| {
                        let (a, b) = (hit.a, hit.b);
                        let key = (a.min(b), a.max(b));
                        *decisions.entry(key).or_insert_with(|| pair(a, b)) && point(hit)
                    });
                    Ok(())
                },
            )
        })
    }

    pub(crate) fn step_selected(
        &mut self,
        dt: f64,
        apply: impl FnOnce(&mut [Body]),
        shafts: Option<&mut crate::coupled::ShaftRows<'_>>,
        select: impl FnOnce(&mut Vec<Hit>, &[ContactManifold], &mut Vec<u64>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let mut laps = self.native_laps();
        crate::timer::run_now(async {
            Some(self.step_phases(dt, apply, shafts, select, &mut laps).await)
        })
        // A native clock is always ready.
        .unwrap_or(Err(Error::InvalidStep))
    }

    async fn step_phases(
        &mut self,
        dt: f64,
        apply: impl FnOnce(&mut [Body]),
        shafts: Option<&mut crate::coupled::ShaftRows<'_>>,
        select: impl FnOnce(&mut Vec<Hit>, &[ContactManifold], &mut Vec<u64>) -> Result<(), Error>,
        laps: &mut Laps,
    ) -> Result<(), Error> {
        self.step_failure = None;
        // The filtered, coupled and loaded steps are EULER_IMPLICIT_LINEARIZED steps: refuse them for another type.
        if self.timestepper != crate::timestepper::Type::EulerImplicitLinearized {
            return Err(Error::InvalidEnvironment);
        }
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::InvalidStep);
        }
        if !self.gravity.is_finite()
            || !nonnegative(self.contact_stiffness)
            || !nonnegative(self.contact_damping)
        {
            return Err(Error::InvalidEnvironment);
        }
        // A train of the system steps only through System::step, which takes it out before the coupled solve.
        if self.shafts.is_some() {
            return Err(Error::InvalidEnvironment);
        }
        let forces = self.start_forces().ok_or(Error::InvalidBody)?;
        let external = self.external_trial(dt, external_dynamics::StepMethod::Linearized)?;
        self.next.clone_from(&self.bodies);
        // ChSystem collides at the quaternions as ChBody stores them, without
        // a normalization; the dynamics below use the normalized ones.
        let set_orientations: Vec<Quat> =
            self.bodies.iter().map(Body::collision_rotation).collect();
        for body in &mut self.next {
            body.validate()?;
            body.rotation_state = None;
            body.scatter_qddot = None;
            body.orientation = body.orientation.normalized();
            // An inactive body keeps its stored velocities up to the solve: springs, loads, bushings and SMC
            // contacts read them (ChLoadable::LoadableGetStateBlockVelLevel), the solver does not.
            if body.is_active() && body.limit_speed {
                body.limit_velocities();
            }
        }
        laps.lap(Phase::Setup).await?;
        apply(&mut self.next);
        force::apply_sums(&mut self.next, forces);
        let mut applied = applied::Applied::start(&self.next, self.gravity, self.nsc.is_none());
        let cached = self.current_held_loads().is_some();
        if !cached {
            crate::loads::apply_body_loads(
                &self.loads,
                &self.load_functions,
                &mut self.next,
                self.time,
            )
            .ok_or(Error::InvalidBody)?;
        }
        for load in &self.link_loads {
            load.apply(&self.joints, &mut self.next, self.time)
                .ok_or(Error::InvalidBody)?;
        }
        let uncoupled = (!self.wheels.is_empty())
            .then(|| self.next.iter().map(|b| (b.force, b.torque)).collect());
        let mut bristles = Vec::new();
        for (id, wheel) in self.wheels.iter().enumerate() {
            if let Some(next) = wheel
                .apply(&mut self.next, &self.wheel_terrain, dt)
                .ok_or(Error::InvalidBody)?
            {
                bristles.push((id, next));
            }
        }
        if let Some(before) = uncoupled {
            applied.capture_coupling(&self.next, before);
        }
        self.trial_hydraulics.clone_from(&self.hydraulics);
        for mount in &mut self.trial_hydraulics {
            mount.state = mount
                .apply(&mut self.next, dt)
                .ok_or(Error::InvalidHydraulic)?;
        }
        self.trial_plastic.clear();
        let held = self.held_loads.as_ref().filter(|_| cached);
        if let Some(held) = held {
            held.apply(&self.custom_loads, &mut self.next, &mut self.trial_plastic)
                .ok_or(Error::InvalidBody)?;
        } else {
            for mount in &self.bushings {
                let plastic = mount.apply(&mut self.next).ok_or(Error::InvalidBody)?;
                self.trial_plastic.push(plastic);
            }
            crate::loads::apply_custom_loads(&self.custom_loads, &mut self.next)
                .ok_or(Error::InvalidBody)?;
        }
        self.trial_springs.clear();
        for (id, spring) in self.springs.iter().enumerate() {
            let link = spring.apply(
                &mut self.next,
                &self.bodies,
                self.time,
                held.map(|h| h.bodies()),
            );
            if let Some(link) = link.ok_or(Error::InvalidSpring)? {
                let link = spring_ode::advanced(link, dt).ok_or(Error::InvalidSpring)?;
                self.trial_springs.push((id, link));
            }
        }
        // ChLinkRSDA retains torque and axis in world coordinates.
        for link in held.map_or(&self.torsion, |h| &h.torsion) {
            let loads = link
                .loads(held.map_or(self.next.as_slice(), |h| h.bodies()))
                .ok_or(Error::InvalidSpring)?;
            for (id, force, torque) in loads {
                self.next[id].apply_force(force);
                self.next[id].apply_torque(torque);
            }
        }
        let soil = self
            .scm
            .as_ref()
            .map(|grid| grid.trial(&mut self.next, dt).ok_or(Error::InvalidBody))
            .transpose()?;
        laps.lap(Phase::Loads).await?;
        self.sweep.callbacks = self.callbacks.active().then(Vec::new);
        let normalized: Vec<Quat> = self.next.iter().map(|b| b.orientation).collect();
        for (body, &q) in self.next.iter_mut().zip(&set_orientations) {
            body.orientation = q;
        }
        let dispatch = self.dispatch();
        self.hits.clear();
        // ChSystem::ResetTimers at the start of a step.
        self.collision_engine.reset_timers();
        let engine = &mut self.collision_engine;
        let child_pairs = engine
            .find_pairs(|| contact::find_pairs(&mut self.sweep, &self.next, dispatch))
            .and_then(|()| {
                engine.detect(|| {
                    contact::detect(
                        &mut self.sweep,
                        &self.next,
                        &mut self.hits,
                        dispatch,
                        &self.child_pairs,
                    )
                })
            });
        for (body, q) in self.next.iter_mut().zip(normalized) {
            body.orientation = q;
        }
        let child_pairs = child_pairs?;
        // As in ReportContacts, filter solver input after generating the
        // persistent geometry and before allocating per-contact reactions.
        select(
            &mut self.hits,
            self.sweep.callbacks.as_deref().unwrap_or_default(),
            &mut self.sweep.material_children,
        )?;
        // ChSystem::ComputeCollisions runs the custom collision callbacks after the
        // collision system has reported its contacts: the broadphase and narrowphase
        // callbacks of the collision system do not see them.
        self.hits.extend_from_slice(&self.custom_hits);
        if self.next.iter().any(|b| b.sleep.asleep) {
            // ChContactContainer::AddContact drops a pair whose bodies are both inactive.
            let bodies = &self.next;
            retain_hits(&mut self.hits, &mut self.sweep.material_children, |h| {
                bodies[h.a].is_active() || bodies[h.b].is_active()
            });
        }
        if self.sleeping {
            // Every ChLink requires waking, in the order the links were added.
            let links = self.sleeping_links();
            sleep::manage(
                &mut self.next,
                self.time,
                links,
                self.hits.iter().map(|h| [h.a, h.b]),
            );
            // A body put to sleep by this pass keeps no contact row: the solver
            // cannot load a row between two inactive bodies.
            let bodies = &self.next;
            retain_hits(&mut self.hits, &mut self.sweep.material_children, |h| {
                bodies[h.a].is_active() || bodies[h.b].is_active()
            });
            // A woken body enters the dynamics with its stored velocities.
            for (body, old) in self.next.iter_mut().zip(&self.bodies) {
                if body.is_active() && !old.is_active() {
                    body.velocity = old.velocity;
                    body.angular_velocity = old.angular_velocity;
                    if body.limit_speed {
                        body.limit_velocities();
                    }
                }
            }
        }
        self.compose_contacts()?;
        // Most mechanisms have no collision geometry. Use an empty load
        // buffer in contact-free steps, including the first after separation.
        self.trial_contact_loads.clear();
        self.trial_contact_reactions.clear();
        let count = self.hits.len();
        self.trial_contact_reactions
            .try_reserve(count)
            .map_err(|_| Error::InvalidBody)?;
        self.contact_reports
            .try_reserve(count.saturating_sub(self.contact_reports.len()))
            .map_err(|_| Error::InvalidBody)?;
        self.trial_contact_reactions
            .resize(count, ContactLoad::default());
        if !self.hits.is_empty() {
            self.contact_moments
                .try_reserve(self.bodies.len().saturating_sub(self.contact_moments.len()))
                .map_err(|_| Error::InvalidBody)?;
            self.trial_contact_loads
                .resize(self.bodies.len(), ContactLoad::default());
        }
        if self.nsc.is_none() {
            self.apply_contacts(dt)?;
        }
        let scaled = if self.full_marker_rows() {
            Some(self.tracked_momentum(dt).ok_or(Error::InvalidBody)?)
        } else {
            None
        };
        laps.lap(Phase::Collision).await?;
        // ChAssembly leaves inactive bodies out of the state: the solver sees
        // them at rest, and they keep their stored velocities after the step.
        let mut inactive = Vec::new();
        for (id, body) in self.next.iter_mut().enumerate() {
            if !body.is_active() {
                inactive.push((id, body.fixed));
                body.fixed = true;
            }
        }
        // The bushings evaluate their force at the stored velocities of inactive bodies; their matrix blocks keep
        // the active bodies only.
        let mut stiffness = self.implicit_stiffness(&self.next, dt)?;
        let mut mesh_step = self.begin_mesh_step(dt)?;
        if let Some(step) = &mut mesh_step {
            stiffness.get_or_insert_with(Default::default).block = Some(step.take_block());
        }
        for &(id, _) in &inactive {
            self.next[id].velocity = Vec3::ZERO;
            self.next[id].angular_velocity = Vec3::ZERO;
        }
        let mut material = self.nsc.filter(|_| !self.hits.is_empty());
        if let (Some(nsc), Some(limit)) = (&mut material, self.solver_settings.recovery_speed) {
            nsc.max_recovery_speed = limit;
        }
        let mut local_spins = Vec::new();
        if material.is_some()
            && self.mesh_contact_mode == MeshContactMode::Scalar
            && self.joint_solver.coupled_contacts()
        {
            if self.joint_solver == crate::joints::Solver::Apgd {
                contact::orient_apgd_mesh_hits(&self.sweep, &self.next, &mut self.hits);
            }
            local_spins.resize(self.bodies.len(), Vec3::ZERO);
        }
        let step_gravity = self.step_gravity(!self.hits.is_empty());
        for (id, body) in self.next.iter_mut().enumerate() {
            let spin = local_spins.get_mut(id).map(|out| (&self.bodies[id], out));
            let gravity = step_gravity.as_ref().map_or(self.gravity, |g| g[id]);
            body.advance(gravity, dt, spin)?;
        }
        let feeder_swaps = self.feeder_swaps();
        let refresh_drives = self.refresh_for_nsc(!self.hits.is_empty());
        let contacts = material.map(|material| crate::joints::ContactStep {
            material,
            hits: &self.hits,
            loads: &mut self.trial_contact_loads,
            reactions: &mut self.trial_contact_reactions,
            local_spins: &local_spins,
            feeders: &self.feeders,
            feeder_swaps: &feeder_swaps,
            composites: self.contact_hooks.composites(),
        });
        let projection = if !self.joints.is_empty()
            || contacts.is_some()
            || shafts.is_some()
            || stiffness.is_some()
        {
            // A ChLink between inactive bodies has no active constraint: an asleep body joined to asleep or fixed
            // ones leaves the solve. `kept` maps the indices of the solve to those of the joint list.
            let next = &self.next;
            let kept: Vec<usize> = (0..self.joints.len())
                .filter(|&index| {
                    let ids = self.joints[index].bodies();
                    !(ids.iter().all(|&i| next.get(i).is_some_and(|b| b.fixed))
                        && ids
                            .iter()
                            .any(|&i| next.get(i).is_some_and(|b| b.sleep.asleep)))
                })
                .collect();
            let all = kept.len() == self.joints.len();
            let (joints, previous): (Vec<_>, Vec<_>) = if all {
                (Vec::new(), Vec::new())
            } else {
                kept.iter()
                    .map(|&i| (self.joints[i], self.reactions.get(i).copied().unwrap_or(0.)))
                    .unzip()
            };
            let (joints, previous) = if all {
                (&self.joints[..], &self.reactions[..])
            } else {
                (&joints[..], &previous[..])
            };
            let mut reactions = crate::joints::project_phases(
                (
                    self.joint_solver,
                    crate::joints::SolverSettings {
                        time: self.time,
                        archived_apgd: self.compiled_quirks.apgd_search,
                        ..self.solver_settings
                    },
                ),
                (joints, previous, stiffness.as_ref()),
                self.solver_settings
                    .warm_start_joints
                    .then_some((&self.multipliers, &kept)),
                shafts,
                contacts,
                refresh_drives,
                &self.bodies,
                &mut self.next,
                dt,
                laps,
                scaled.as_deref(),
            )
            .await
            .map_err(|cause| {
                self.step_failure = Some(match cause {
                    StepFailure::Joint(i) if !all => {
                        StepFailure::Joint(kept.get(i).copied().unwrap_or(i))
                    }
                    cause => cause,
                });
                Error::ConstraintFailure
            })?;
            if !all {
                // A left-out joint keeps the reaction it had.
                let mut drives = self.reactions.clone();
                drives.resize(self.joints.len(), 0.);
                for (&i, &r) in kept.iter().zip(&reactions.drives) {
                    drives[i] = r;
                }
                reactions.drives = drives;
                let mut multipliers = self.multipliers.clone();
                multipliers.resize(self.joints.len(), Default::default());
                for (&i, l) in kept.iter().zip(std::mem::take(&mut reactions.multipliers)) {
                    multipliers[i] = l;
                }
                reactions.multipliers = multipliers;
                let full = |i: &mut usize| *i = kept[*i];
                reactions.sliders.iter_mut().for_each(|(i, _)| full(i));
                reactions.universals.iter_mut().for_each(|(i, _)| full(i));
                reactions.distances.iter_mut().for_each(|(i, _)| full(i));
                reactions.links.iter_mut().for_each(|(i, _)| full(i));
            }
            for body in &self.next {
                body.validate()?;
            }
            reactions
        } else {
            laps.lap(Phase::Jacobian).await?;
            // A separating body can spend many unconstrained steps in
            // flight before the next impact. Preserve qdot on that path.
            let coupled = self.joint_solver.coupled_contacts() && self.nsc.is_some();
            if coupled {
                for (body, old) in self.next.iter_mut().zip(&self.bodies) {
                    if !old.fixed
                        && (old.rotation_state.is_some() || old.mesh.is_some())
                        && body.angular_velocity == old.angular_velocity
                    {
                        old.continue_rotation(body, dt);
                        body.validate()?;
                    }
                }
            }
            // Reproduce the empty solve without round-tripping velocities.
            // Jacobi and Chrono PSOR stop on strict violation < tolerance, so a zero
            // violation still exhausts the budget at zero tolerance.
            let stats = match self.joint_solver {
                crate::joints::Solver::BarzilaiBorweinContact if coupled => {
                    Some(SolveStats::Bb(ContactSolveStats {
                        iterations: 1,
                        relative_residual: 0.,
                        converged: true,
                    }))
                }
                crate::joints::Solver::Apgd if coupled => Some(SolveStats::Apgd(ApgdSolveStats {
                    iterations: 0,
                    residual: 0.,
                    converged: true,
                })),
                crate::joints::Solver::ChronoPsor if coupled => {
                    Some(SolveStats::ChronoPsor(ChronoPsorSolveStats {
                        iterations: self.solver_settings.chrono_psor.empty_iterations(),
                        max_violation: 0.,
                        max_delta: 0.,
                    }))
                }
                crate::joints::Solver::PJacobi if coupled => {
                    Some(SolveStats::Jacobi(JacobiSolveStats {
                        iterations: self.solver_settings.jacobi.empty_iterations(),
                        max_violation: 0.,
                        max_delta: 0.,
                    }))
                }
                _ => None,
            };
            let bb_trace = (matches!(stats, Some(SolveStats::Bb(_)))
                && self.solver_settings.bb_contact.record_violation)
                .then(|| crate::solver::BbContactTrace {
                    best_iteration: 1,
                    relative_residuals: vec![0.],
                    delta_lambda: vec![0.],
                });
            // The empty solve has these parts too.
            laps.lap(Phase::LsSetup).await?;
            laps.lap(Phase::LsSolve).await?;
            crate::joints::Projection {
                stats,
                bb_trace,
                ..Default::default()
            }
        };
        // ChBody::IntStateScatter updates the pose before ClampSpeed.
        // Keep solved displacements and impulses, then cap the stored rates.
        for (body, old) in self.next.iter_mut().zip(&self.bodies) {
            if body.fixed {
                // ChAssembly::IntStateScatterAcceleration skips inactive bodies (ChAssembly.cpp:946-948):
                // a fixed or asleep body keeps the acceleration it stores.
                continue;
            }
            // Chrono differences generalized speeds before the outgoing cap.
            // The rotational increment is expressed in the original principal
            // axes, then scattered as local acceleration at the updated pose.
            let (v, w) = old.limited_velocities();
            body.acceleration = (body.velocity - v) / dt;
            let alpha = (body.angular_velocity - w) / dt;
            body.angular_acceleration = if alpha == Vec3::ZERO {
                Vec3::ZERO
            } else {
                body.direction_to_world(old.direction_to_local(alpha))
            };
            if !body.acceleration.is_finite() || !body.angular_acceleration.is_finite() {
                return Err(Error::InvalidBody);
            }
            if body.limit_speed {
                body.limit_velocities();
            }
        }
        // Constraints or a large acceleration can push a cylinder beyond its
        // valid chamber lengths even if the prescribed-speed RK4 stages passed.
        for mount in &self.trial_hydraulics {
            mount.sample(&self.next).ok_or(Error::InvalidHydraulic)?;
        }
        if self
            .trial_contact_loads
            .iter()
            .chain(&self.trial_contact_reactions)
            .any(|load| !load.force.is_finite() || !load.torque.is_finite())
        {
            return Err(Error::InvalidBody);
        }
        let contact_meter = self.trial_contact_work(dt)?;
        // ChLinkLockGear re-places its markers at the end of the step, with the multiplier of its X row. Computed before
        // any commit, so that a failed update leaves the system as it was.
        let mut gears = Vec::new();
        for (index, joint) in self.joints.iter().enumerate() {
            if let crate::joints::Joint::Marker(_) = joint {
                let multiplier = projection
                    .multipliers
                    .get(index)
                    .and_then(|l| l.of_step()?.first().copied());
                let mut updated = *joint;
                updated
                    .advance_gear(&self.next, multiplier, self.compiled_quirks.gear_phase)
                    .ok_or(Error::InvalidBody)?;
                if updated != *joint {
                    gears.push((index, updated));
                }
            }
        }
        let items = self.next_items(time, &inactive).ok_or(Error::InvalidBody)?;
        let meshes = match mesh_step {
            Some(step) => Some(self.finish_mesh_step(step, projection.block.as_ref(), dt)?),
            None => None,
        };
        // The last reading comes before the first change, so that a cancelled step leaves the system as it was.
        laps.lap(Phase::Scatter).await?;
        crate::drive::work::commit_motor_work(&mut self.joints, &self.next, &projection.drives, dt)
            .inspect_err(|_| self.step_failure = Some(StepFailure::NotFinite))?;
        if meshes.is_some() {
            self.meshes = meshes;
        }
        self.applied = Some(applied);
        self.contact_meter = contact_meter;
        for (id, next) in bristles {
            self.wheels[id].commit_bristles(next);
        }
        if let (Some(grid), Some(trial)) = (&mut self.scm, soil) {
            grid.commit(trial);
        }
        self.previous_nsc_contact = self.nsc.is_some() && !self.hits.is_empty();
        self.contact_reports.clear();
        self.contact_reports
            .extend(
                self.hits
                    .iter()
                    .zip(&self.trial_contact_reactions)
                    .map(|(&hit, r)| ContactReport {
                        hit,
                        force: r.force,
                        torque: r.torque,
                    }),
            );
        self.store_contact_moments();
        self.commit_contact_hooks();
        std::mem::swap(&mut self.contact_loads, &mut self.trial_contact_loads);
        for (index, joint) in self.joints.iter_mut().enumerate() {
            match joint {
                crate::joints::Joint::Drive(drive) => {
                    drive.record_rotation(&self.bodies, &self.next, refresh_drives);
                    drive.advance_target(dt);
                }
                crate::joints::Joint::RotationSpeed(_) => {
                    joint.advance_rotation_speed(dt, &self.next)
                }
                crate::joints::Joint::Marker(_) => {
                    if let Some(&(_, updated)) = gears.iter().find(|(i, _)| *i == index) {
                        *joint = updated;
                    }
                }
                _ => {}
            }
        }
        crate::loads::link::follow_laws(&self.link_loads, &mut self.joints, time);
        self.reactions = projection.drives;
        self.multipliers = projection.multipliers;
        self.hydraulic_samples.clear();
        self.hydraulic_reactions.clear();
        self.prismatic_reactions = projection.sliders;
        self.edited_distance_output.clear();
        self.distance_reactions = projection.distances;
        self.universal_reactions = projection.universals;
        self.link_reactions = projection.links;
        self.child_pairs = child_pairs;
        self.sweep.commit_order();
        self.contact_stats = projection.stats;
        self.bb_trace = projection.bb_trace;
        std::mem::swap(&mut self.hydraulics, &mut self.trial_hydraulics);
        self.external_commit(external);
        for (mount, &plastic) in self.bushings.iter_mut().zip(&self.trial_plastic) {
            mount.plastic = plastic;
        }
        for (id, link) in self.trial_springs.drain(..) {
            self.springs[id].ode = Some(link);
        }
        std::mem::swap(&mut self.bodies, &mut self.next);
        self.track_torsion();
        for (id, fixed) in inactive {
            let (old, body) = (&self.next[id], &mut self.bodies[id]);
            body.fixed = fixed;
            body.velocity = old.velocity;
            body.angular_velocity = old.angular_velocity;
        }
        self.time = time;
        self.commit_items(items);
        self.custom_hits.clear();
        if self.compiled_quirks.cached_weight {
            // ChSystem::Update at the end of the step caches each weight with the gravity and mass of that time.
            let gravity = self.gravity;
            self.weight_cache.weights = self.bodies.iter().map(|b| gravity * b.mass).collect();
            self.weight_cache.forces = self.force_sums();
            self.weight_cache.items = Some(self.item_counts());
        }
        if self.compiled_quirks.cached_loads {
            self.held_loads = self.hold_loads(&self.next, self.item_counts());
        }
        self.store_laps(laps, dt);
        Ok(())
    }
}

mod body_frame;
mod checkpoint;
mod shafts;
mod system_checkpoint;
pub use shafts::{ShaftItems, MAX_SHAFT_ITEMS};
mod fea_mesh;
pub use fea_mesh::{MAX_MESHES, MAX_MESH_LINKS};
mod force;
pub use force::{
    AlignmentFrame, Force, ForceSetup, ForceState, ForceType, ReferenceFrame, MAX_FORCES,
};
mod body_easy;
mod body_shapes;
mod spring_ode;
pub use body_easy::{ClusterOfSpheres, MAX_CLUSTER_SPHERES};
mod marker;
pub(crate) use marker::{initial_acceleration, stale_acceleration, stale_world};
pub use marker::{Marker, MarkerMotion, MotionType, MAX_LONG_NAME_BYTES, MAX_MARKERS, SHORT_NAME};
mod rows;
pub use rows::ConstraintRow;
mod items;
mod output;
pub use items::{
    CustomCollisionCallback, EndOfStepCallback, Item, NewItem, MAX_BATCH, MAX_COLLISION_CALLBACKS,
};
mod distance;
pub use distance::DistanceLink;
mod explicit;
mod failure;
mod implicit;
pub use failure::StepFailure;
#[cfg(target_arch = "wasm32")]
pub(crate) use implicit::JACOBIAN_UPDATES;
pub use implicit::{ImplicitStepper, MAX_STEP_SOLVES};
mod matrices;
pub use matrices::{MatrixKind, SystemMatrix};
mod residuals;
pub(crate) mod settings;
mod update_flags;
pub use update_flags::UpdateFlags;
mod solve;
mod state;
pub use state::RigidState;
mod contactable;
pub use contactable::{BodyContactable, UserData};
mod contact_container;
mod contact_hooks;
mod contact_nsc;
mod contact_smc;
pub mod item_archive;
pub use contact_container::{ContactContainer, ReportedContact, MAX_CONTAINER_CONTACTS};
pub use contact_hooks::Composite;
pub use contact_nsc::NscContact;
pub use contact_smc::{SmcContact, SmcJacobian};
mod collision_system;
mod matrix_write;
mod redundant;
pub use matrix_write::MatrixFiles;
pub use redundant::{RedundantConstraints, RedundantRow};
mod step_timers;
pub use step_timers::StepTimers;
pub(crate) use step_timers::{Laps, Phase};

#[cfg(test)]
mod tests {
    use super::*;

    const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);
    const Y: Vec3 = Vec3::new(0.0, 1.0, 0.0);
    const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    // ChSystemNSC::SetMinBounceSpeed documents 0.15 m/s. Restitution
    // applies only when the rebound speed e·|v| is above it.
    #[test]
    fn nsc_default_bounce_speed_is_the_documented_value() {
        let nsc = Nsc {
            restitution: 0.5,
            recovery: 0.,
            ..Nsc::default()
        };
        assert_eq!(nsc.bounce_threshold, 0.15);
        assert_eq!(nsc.separation_speed(-0.15, 0., 0.01), Some(0.));
        assert_eq!(nsc.separation_speed(-0.25, 0., 0.01), Some(0.));
        assert_eq!(nsc.separation_speed(-0.4, 0., 0.01), Some(0.2));
    }

    fn close(actual: Vec3, expected: Vec3) {
        assert!(
            (actual - expected).norm() < 1e-12,
            "{actual:?} vs {expected:?}"
        );
    }

    #[test]
    fn gravity_and_off_center_force() {
        let mut system = System::new(Y * -10.0);
        system.set_spring_damper();
        system.joint_solver = crate::joints::Solver::Psor;
        let mut body = Body::new(2.0, X).unwrap();
        body.inertia = Vec3::new(1.0, 1.0, 2.0);
        body.apply_force_at(Y * 4.0, X * 2.0);
        let id = system.add_body(body);
        system.step(0.5).unwrap();
        let body = system.body(id).unwrap();
        close(body.velocity, Y * -4.0);
        close(body.position, X - Y * 2.0);
        close(body.angular_velocity, Z);
        close(
            body.orientation.rotate(X),
            X * 0.5_f64.cos() + Y * 0.5_f64.sin(),
        );
        system.step(0.5).unwrap();
        let body = system.body(id).unwrap();
        close(body.velocity, Y * -9.0);
        close(body.angular_velocity, Z);
    }

    #[test]
    fn gyroscopic_acceleration_in_rotated_principal_axes() {
        let mut system = System::default();
        system.set_spring_damper();
        system.joint_solver = crate::joints::Solver::Psor;
        let mut body = Body::new(1.0, Vec3::ZERO).unwrap();
        body.inertia = Vec3::new(2.0, 3.0, 4.0);
        let q = Quat::from_axis_angle(X, std::f64::consts::FRAC_PI_2);
        body.orientation = q;
        body.angular_velocity = q.rotate(X + Y);
        let id = system.add_body(body);
        system.step(0.1).unwrap();
        close(
            system.body(id).unwrap().angular_velocity,
            q.rotate(X + Y - Z * 0.025),
        );
    }

    #[test]
    fn damped_link_between_fixed_and_moving_anchors() {
        let mut system = System::default();
        system.set_spring_damper();
        system.joint_solver = crate::joints::Solver::Psor;
        let mut base = Body::new(1.0, Vec3::ZERO).unwrap();
        base.fixed = true;
        let a = system.add_body(base);
        let mut moving = Body::new(2.0, X * 2.0).unwrap();
        moving.velocity = X;
        let b = system.add_body(moving);
        system
            .add_link(Spring {
                a,
                b,
                local_a: Y,
                local_b: Y,
                rest_length: 1.0,
                stiffness: 10.0,
                damping: 2.0,
            })
            .unwrap();
        system.step(0.1).unwrap();
        close(system.body(a).unwrap().position, Vec3::ZERO);
        close(system.body(b).unwrap().velocity, X * 0.4);
        close(system.body(b).unwrap().angular_velocity, Z * 1.2);
    }

    #[test]
    fn sphere_contact_conserves_momentum_and_cannot_pull() {
        let mut system = System::default();
        system.set_spring_damper();
        system.joint_solver = crate::joints::Solver::Psor;
        let mut left = Body::new(1.0, Vec3::ZERO).unwrap();
        left.radius = 1.0;
        let mut right = Body::new(2.0, X * 1.9).unwrap();
        right.radius = 1.0;
        let a = system.add_body(left);
        let b = system.add_body(right);
        system.step(0.001).unwrap();
        close(system.body(a).unwrap().velocity, X * -1.0);
        close(system.body(b).unwrap().velocity, X * 0.5);
        system.contact_damping = 1e4;
        system.step(0.001).unwrap();
        close(system.body(a).unwrap().velocity, X * -1.0);
        close(system.body(b).unwrap().velocity, X * 0.5);
    }

    #[test]
    fn failed_step_preserves_time_state_and_loads() {
        assert!(Body::new(0.0, Vec3::ZERO).is_err());
        let mut system = System::default();
        system.set_spring_damper();
        system.joint_solver = crate::joints::Solver::Psor;
        let a = system.add_body(Body::new(1.0, Vec3::ZERO).unwrap());
        let b = system.add_body(Body::new(1.0, Y).unwrap());
        assert_eq!(
            system.add_spring(a, b + 1, 1.0, 1.0, 0.0),
            Err(Error::InvalidSpring)
        );
        assert_eq!(system.step(f64::NAN), Err(Error::InvalidStep));
        system.body_mut(a).unwrap().apply_force(X);
        system.body_mut(b).unwrap().apply_force(Y * f64::MAX);
        assert_eq!(system.step(2.0), Err(Error::InvalidBody));
        assert_eq!(system.time(), 0.0);
        close(system.body(a).unwrap().position, Vec3::ZERO);
        system.body_mut(b).unwrap().clear_loads();
        system.step(1.0).unwrap();
        close(system.body(a).unwrap().velocity, X);
    }

    #[test]
    fn spinning_cuboid_contact_uses_witness_velocity_and_moment_arm() {
        for box_first in [true, false] {
            let mut system = System {
                contact_stiffness: 100.,
                contact_damping: 5.,
                nsc: None,
                joint_solver: crate::joints::Solver::Psor,
                ..System::default()
            };
            let mut block = Body::cuboid(3., Vec3::ZERO, Vec3::new(4., 2., 2.)).unwrap();
            close(block.inertia, Vec3::new(2., 5., 5.));
            block.angular_velocity = Z * 2.;
            let mut ball = Body::new(2., Vec3::new(1., 1.4, 0.)).unwrap();
            ball.radius = 0.5;
            ball.angular_velocity = X * 4.;
            let (a, b) = if box_first {
                (system.add_body(block), system.add_body(ball))
            } else {
                let b = system.add_body(ball);
                (system.add_body(block), b)
            };
            system.step(0.01).unwrap();
            let block = system.body(a).unwrap();
            let ball = system.body(b).unwrap();
            // 0.1 m compression + 2 m/s closing speed gives 20 N.
            close(ball.velocity, Y * 0.1);
            close(block.velocity, -Y * (0.2 / 3.));
            close(ball.angular_velocity, X * 4.);
            close(block.angular_velocity, Z * 1.96);
        }
    }

    #[test]
    fn rotated_fixed_ramp_deflects_ball_along_its_normal() {
        let mut system = System::default();
        system.set_spring_damper();
        system.joint_solver = crate::joints::Solver::Psor;
        let mut ramp = Body::cuboid(1., X, Vec3::new(8., 0.2, 1.)).unwrap();
        ramp.fixed = true;
        ramp.orientation = Quat::from_axis_angle(Z, std::f64::consts::FRAC_PI_4);
        let normal = ramp.orientation.rotate(Y);
        let center = ramp.frame().transform_point(Vec3::new(3., 0.5, 0.));
        let mut ball = Body::new(1., center).unwrap();
        ball.radius = 0.5;
        system.add_body(ramp);
        system.add_body(ball);
        system.step(0.001).unwrap();
        close(system.body(1).unwrap().velocity, normal);
        close(system.body(0).unwrap().position, X);
    }

    #[test]
    fn rejects_invalid_dimensions_and_ambiguous_collision_shape() {
        assert!(Body::cuboid(1., Vec3::ZERO, X).is_err());
        let mut block = Body::cuboid(1., Vec3::ZERO, X + Y + Z).unwrap();
        block.radius = 0.5;
        let mut system = System::default();
        system.set_spring_damper();
        system.joint_solver = crate::joints::Solver::Psor;
        system.add_body(block);
        assert_eq!(system.step(0.01), Err(Error::InvalidBody));
        assert_eq!(system.time(), 0.);
    }

    #[test]
    fn box_face_manifold_conserves_momentum_and_spins_both_bodies() {
        let mut system = System {
            contact_stiffness: 100.0,
            contact_damping: 0.0,
            nsc: None,
            joint_solver: crate::joints::Solver::Psor,
            ..System::default()
        };
        let lengths = Vec3::new(2.0, 2.0, 2.0);
        let i = system.add_body(Body::cuboid(1.0, Vec3::ZERO, lengths).unwrap());
        let j = system.add_body(Body::cuboid(1.0, Vec3::new(1.9, 1.0, 0.0), lengths).unwrap());
        system.step(0.01).unwrap();
        let a = system.body(i).unwrap();
        let b = system.body(j).unwrap();
        // Four 10-N witnesses at mean lever arm 0.5 m.
        close(a.velocity, -X * 0.4);
        close(b.velocity, X * 0.4);
        close(a.angular_velocity, Z * 0.3);
        close(b.angular_velocity, Z * 0.3);
    }

    #[test]
    fn box_contact_damping_resists_spin_on_fixed_floor() {
        let mut system = System {
            contact_stiffness: 0.0,
            contact_damping: 2.0,
            nsc: None,
            joint_solver: crate::joints::Solver::Psor,
            ..System::default()
        };
        let mut floor = Body::cuboid(1.0, Vec3::ZERO, Vec3::new(6., 6., 2.)).unwrap();
        floor.fixed = true;
        let mut moving = Body::cuboid(1.0, Z * 1.9, Vec3::new(2., 2., 2.)).unwrap();
        moving.angular_velocity = X;
        let id = system.add_body(moving);
        system.add_body(floor);
        system.step(0.01).unwrap();
        let body = system.body(id).unwrap();
        close(body.velocity, Z * 0.04);
        close(body.angular_velocity, X * 0.94);
    }

    #[test]
    fn sliding_ball_spins_up_and_rolling_ball_has_no_slip() {
        let mut system = System {
            contact_stiffness: 100.0,
            nsc: None,
            joint_solver: crate::joints::Solver::Psor,
            ..System::default()
        };
        let mut floor = Body::cuboid(1.0, Vec3::ZERO, Vec3::new(4.0, 4.0, 1.0)).unwrap();
        floor.fixed = true;
        system.add_body(floor);
        let mut ball = Body::new(1.0, Z * 0.9).unwrap();
        ball.radius = 0.5;
        ball.velocity = X * 0.2;
        let id = system.add_body(ball);

        let mut free = system.clone();
        free.step(0.01).unwrap();
        close(free.body(id).unwrap().velocity, X * 0.2 + Z * 0.1);
        close(free.body(id).unwrap().angular_velocity, Vec3::ZERO);

        assert!(system.set_friction(0.5, 0.2));
        for (mu, speed) in [
            (-1.0, 0.2),
            (0.4, 0.0),
            (f64::NAN, 1.0),
            (1.0, f64::INFINITY),
        ] {
            assert!(!system.set_friction(mu, speed));
        }
        let mut rolling = system.clone();
        rolling.body_mut(id).unwrap().angular_velocity = Y * 0.4;
        rolling.step(0.01).unwrap();
        close(rolling.body(id).unwrap().velocity, X * 0.2 + Z * 0.1);
        close(rolling.body(id).unwrap().angular_velocity, Y * 0.4);

        system.step(0.01).unwrap();
        // 10 N normal load and slip equal to the regularization speed.
        let impulse = 0.05 * 1.0_f64.tanh();
        close(
            system.body(id).unwrap().velocity,
            X * (0.2 - impulse) + Z * 0.1,
        );
        close(
            system.body(id).unwrap().angular_velocity,
            Y * (impulse * 0.5),
        );
    }

    #[test]
    fn spinning_sphere_transfers_tangential_momentum() {
        let mut system = System {
            contact_stiffness: 100.0,
            nsc: None,
            joint_solver: crate::joints::Solver::Psor,
            ..System::default()
        };
        assert!(system.set_friction(0.3, 0.01));
        let mut a = Body::new(1.0, Vec3::ZERO).unwrap();
        a.radius = 1.0;
        a.angular_velocity = Z;
        let mut b = Body::new(1.0, X * 1.9).unwrap();
        b.radius = 1.0;
        system.add_body(a);
        system.add_body(b);
        system.step(0.01).unwrap();
        let a = system.body(0).unwrap();
        let b = system.body(1).unwrap();
        close(a.velocity + b.velocity, Vec3::ZERO);
        close(b.velocity, X * 0.1 + Y * 0.03);
        close(a.angular_velocity, Z * 0.97);
        close(b.angular_velocity, -Z * 0.03);
    }

    #[test]
    fn sliding_friction_opposes_box_twist_at_each_witness() {
        let mut system = System {
            contact_stiffness: 100.0,
            nsc: None,
            joint_solver: crate::joints::Solver::Psor,
            ..System::default()
        };
        assert!(system.set_friction(0.5, 0.01));
        let mut floor = Body::cuboid(1.0, Vec3::ZERO, Vec3::new(6., 6., 2.)).unwrap();
        floor.fixed = true;
        let mut moving = Body::cuboid(1.0, Z * 1.9, Vec3::new(2., 2., 2.)).unwrap();
        moving.angular_velocity = Z;
        let id = system.add_body(moving);
        system.add_body(floor);
        system.step(0.01).unwrap();
        let body = system.body(id).unwrap();
        close(body.velocity, Z * 0.4);
        // Four 5 N forces at radius sqrt(2), with Izz = 2/3.
        close(body.angular_velocity, Z * (1.0 - 0.3 * 2.0_f64.sqrt()));
    }
}

// ChFrameMoving::PointSpeedLocalToParent multiplies by the stored
// quaternion derivative at contact. TSDA recomputes it from gathered spin.
fn point_spin(b: &Body, loc: Vec3, gather: bool) -> Vec3 {
    let q = b.orientation;
    let w = crate::joints::contact::local_spin(b, b.angular_velocity);
    let pure = |v: Vec3| Quat::new(0., v.x, v.y, v.z);
    let raw = crate::joints::lock::cross_q(q, pure(w));
    let deriv = if gather {
        raw
    } else {
        b.rotation_state().map_or(raw, |(_, d)| {
            Quat::new(d.w * 2., d.x * 2., d.y * 2., d.z * 2.)
        })
    };
    crate::joints::lock::cross_q(
        crate::joints::lock::cross_q(deriv, pure(loc)),
        q.conjugate(),
    )
    .vector()
}
