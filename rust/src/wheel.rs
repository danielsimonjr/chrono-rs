//! Wheels mounted on rigid spindle bodies, following ChWheel and ChForceElementTire.
//! The spindle owns all mass and rotational inertia. A fitted Fiala or TMeasy tire samples
//! rigid terrain and contributes a force and moment before each step.

use crate::{
    geometry::CollisionMesh,
    math::{Quat, Vec3},
    physics::{Body, System},
    terrain::{DiscContact, DiscMethod, Terrain},
};

mod checkpoint;
mod fiala;
mod handling;
mod json;
mod pac02;
mod pac89;
mod plots;
mod queries;
mod rig;
mod rigid;
mod tmeasy;
mod tmsimple;
mod visual;
pub use fiala::FialaTire;
pub use handling::{HandlingKinematics, HandlingModel};
pub use pac02::{Pac02Coefficients, Pac02Tire, Side};
pub use pac89::Pac89Tire;
pub use queries::TireReport;
pub use rig::{
    delayed, hub_yaw, loaded_travel, steering_map, terrain_force_about, test_rig_ramp,
    test_rig_rot_speed, HubState, LoadedTravel, RigEvents, RigFunction, RigMechanism, RigOutputs,
    RigVisual, RigVisualization, SteeringActuator, SteeringMap, TerrainParamsGranular,
    TerrainParamsRigid, TerrainParamsScm, TerrainPatchSize, WheelAssembly, WheelRigLayout,
    WheelRigMode, WheelRigModel, WheelRigSoil, WheelRigTerrain, WheelRigTire, WheelTestRig,
};
pub use rig::{
    CarrierRig, CarrierState, RigExchange, RigParticipant, RigState, SlipActuation, SlipRig,
};
pub use rigid::RigidTire;
pub use tmeasy::{TMeasyKinematics, TMeasyModel, TMeasyTire, TMeasyVertical};
pub use tmsimple::{TMsimpleAxis, TMsimpleTire};
pub(crate) use visual::segment_cylinder;
pub use visual::{
    SpindlePart, SpindleShape, SpindleVisual, TireVisual, WheelVisual, MAX_MESH_NAME,
};

/// Tire history, only committed after the complete mechanical step succeeds.
/// The pressure ratio `dpi` is the lagged state of a compiled ChPac02Tire and
/// is zero for every other tire.
#[derive(Clone, Copy, Debug)]
pub(crate) struct TMeasyState {
    bristles: [f64; 2],
    radius: f64,
    forward: Vec3,
    dpi: f64,
    /// With the one-step force lag of ChWheel::Synchronize, the force and
    /// the moment about the contact point that this step computed, in
    /// contact axes, for the next step. None applies the force of the step.
    lagged: Option<[Vec3; 2]>,
}

impl TMeasyState {
    fn unloaded(tire: &TMeasyTire) -> Self {
        Self::fresh(tire.radius)
    }

    /// The history of a new tire of this unloaded radius. A Fiala tire uses only the lagged loads.
    fn fresh(radius: f64) -> Self {
        Self {
            bristles: [0.; 2],
            radius,
            forward: Vec3::X,
            dpi: 0.,
            lagged: None,
        }
    }
}

/// Rim properties from a Chrono Wheel file. The dimensions are for display
/// only and are both zero when the file omits visualization.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelSpec {
    pub mass: f64,
    pub inertia: Vec3,
    pub radius: f64,
    pub width: f64,
}

impl WheelSpec {
    pub fn valid(&self) -> bool {
        self.mass.is_finite()
            && self.mass > 0.
            && self.inertia.is_finite()
            && self.inertia.x > 0.
            && self.inertia.y > 0.
            && self.inertia.z > 0.
            && self.radius.is_finite()
            && self.width.is_finite()
            && ((self.radius == 0. && self.width == 0.) || (self.radius > 0. && self.width > 0.))
    }
}

/// Wheel-center kinematics and instantaneous terrain load in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelState {
    pub position: Vec3,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    /// Spin in rad/s about the spindle's local Y axis.
    pub omega: f64,
    /// Tire penetration in metres, zero when clear of the road.
    pub depth: f64,
    pub force: Vec3,
    /// Tire moment about the wheel center, including the contact lever arm.
    pub moment: Vec3,
}

/// Instantaneous mounted Fiala tire kinematics in the tire contact frame.
/// Angles are in radians. When the tire is clear of the terrain, all values
/// are zero and `in_contact` is false. Contact denotes geometric overlap.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FialaKinematics {
    pub in_contact: bool,
    /// ChTire longitudinal slip, based on the unloaded radius.
    pub longitudinal_slip: f64,
    /// ChTire slip angle, positive for a left turn.
    pub slip_angle: f64,
    /// Positive when the top of the wheel tips left relative to the road.
    pub camber: f64,
    /// Slip used by the force law, based on the compressed radius.
    pub internal_slip: f64,
    /// Fiala slip angle, including speeds below ChTire's reporting threshold.
    pub internal_angle: f64,
}

/// Wheel center motion relative to a mount, with ChWheelTestRig angle conventions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelAlignment {
    /// Wheel center in the mount's reference frame, in metres.
    pub position: Vec3,
    /// Rate of change of this position in the rotating mount, in m/s.
    pub velocity: Vec3,
    /// Hub yaw about the mount's reference Z axis, in radians, including static toe.
    pub yaw: f64,
    /// World camber in radians, atan(-axle.z) as in ChWheelTestRig::GetCamberAngle.
    pub camber: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct Wheel {
    spindle: usize,
    offset: f64,
    road: Option<Terrain>,
    method: DiscMethod,
    tire: Option<Tire>,
    /// Integration interval of the bristle states, or None for the step of
    /// the system.
    step: Option<f64>,
}

#[derive(Clone, Debug)]
enum Tire {
    Fiala(FialaTire, TMeasyState),
    TMeasy(TMeasyModel, TMeasyState),
    Handling(HandlingModel, TMeasyState),
    Rigid(RigidTire),
}

impl Tire {
    fn fiala(tire: FialaTire) -> Self {
        let state = TMeasyState::fresh(tire.radius);
        Self::Fiala(tire, state)
    }

    // Mass in kg and principal moments in kg.m2 that the tire adds to its spindle.
    fn mass_properties(&self) -> (f64, Vec3) {
        match self {
            Self::Fiala(t, _) => (t.mass, t.inertia),
            Self::TMeasy(t, _) => (t.design.mass, t.design.inertia),
            Self::Handling(t, _) => t.mass_properties(),
            Self::Rigid(t) => (t.mass, t.inertia),
        }
    }
}

impl Wheel {
    /// Index of the body that carries the wheel.
    pub(crate) fn spindle(&self) -> usize {
        self.spindle
    }

    fn probe(
        &self,
        bodies: &[Body],
        terrain: &Terrain,
    ) -> Option<(WheelState, Option<DiscContact>)> {
        let body = bodies.get(self.spindle)?;
        body.validate().ok()?;
        let local = self.offset * Vec3::Y;
        let orientation = body.frame().rotation;
        let axle = orientation.rotate(Vec3::Y);
        let mut state = WheelState {
            position: body.point_to_world(local),
            orientation,
            velocity: if body.fixed {
                Vec3::ZERO
            } else {
                body.point_velocity(local)
            },
            angular_velocity: if body.fixed {
                Vec3::ZERO
            } else {
                body.angular_velocity
            },
            omega: 0.,
            depth: 0.,
            force: Vec3::ZERO,
            moment: Vec3::ZERO,
        };
        state.omega = state.angular_velocity.dot(axle);
        if !state.position.is_finite() || !state.velocity.is_finite() || !state.omega.is_finite() {
            return None;
        }
        let Some(tire) = &self.tire else {
            return Some((state, None));
        };
        let (radius, width) = match tire {
            Tire::Fiala(t, _) => (t.radius, t.patch.width),
            Tire::TMeasy(t, _) => (t.design.radius, t.design.width),
            Tire::Handling(t, _) => (t.radius(), t.width()),
            // The contact solver produces the load. No disc is sampled.
            Tire::Rigid(_) => return Some((state, None)),
        };
        let patch = self
            .road
            .as_ref()
            .unwrap_or(terrain)
            .disc_contact(state.position, axle, radius, width, self.method)
            .ok()?;
        Some((state, patch))
    }

    fn sample(
        &self,
        bodies: &[Body],
        terrain: &Terrain,
        dt: f64,
    ) -> Option<(WheelState, Option<TMeasyState>)> {
        let (mut state, patch) = self.probe(bodies, terrain)?;
        let Some(tire) = &self.tire else {
            return Some((state, None));
        };
        let axle = state.orientation.rotate(Vec3::Y);
        // A query has a zero step and keeps the bristles.
        let dt = if dt > 0. { self.step.unwrap_or(dt) } else { dt };
        let next = match (tire, patch) {
            (Tire::Fiala(tire, old), Some(patch)) => {
                let (force, moment) = tire.patch_wrench(
                    patch,
                    contact_axes(axle, patch, self.method),
                    state.velocity,
                    state.omega,
                )?;
                state.depth = patch.depth;
                state.force = force;
                state.moment = moment + (patch.point - state.position).cross(force);
                state.moment.is_finite().then_some(())?;
                old.lagged.map(|_| *old)
            }
            (Tire::Fiala(_, old), None) => old.lagged.map(|_| *old),
            (Tire::TMeasy(tire, old), Some(patch)) => Some(tire.contact(
                &mut state,
                patch,
                contact_axes(axle, patch, self.method),
                old.bristles,
                dt,
            )?),
            (Tire::TMeasy(tire, old), None) => Some(TMeasyState {
                forward: old.forward,
                ..TMeasyState::unloaded(&tire.design)
            }),
            (Tire::Handling(tire, old), Some(patch)) => Some(tire.apply(
                &mut state,
                patch,
                contact_axes(axle, patch, self.method),
                old,
                dt,
            )?),
            (Tire::Handling(tire, old), None) => Some(tire.separated_state(old)),
            (Tire::Rigid(_), _) => None,
        };
        let lag = match tire {
            Tire::Fiala(_, old) | Tire::TMeasy(_, old) | Tire::Handling(_, old) => old.lagged,
            Tire::Rigid(_) => None,
        };
        let mut next = next;
        if let (Some(previous), Some(n)) = (lag, next.as_mut()) {
            // A disc that leaves the terrain so fast that the damping turns the normal force negative has no contact:
            // the compiled Synchronize clears `in_contact` (ChTMeasyTire.cpp:144, ChPac02Tire.cpp:1788,
            // ChPac89Tire.cpp:94, ChTMsimpleTire.cpp:126), and GetTireForce then returns zero in place of the force of
            // the last Advance (ChForceElementTire.cpp:51). ChFialaTire::Synchronize keeps `in_contact` with a normal
            // force of zero, so that a Fiala tire still applies the force of the last Advance.
            let touches = matches!(tire, Tire::Fiala(..)) || state.force != Vec3::ZERO;
            let (now, applied) = match patch.filter(|_| touches) {
                Some(patch) => lag_loads(
                    contact_axes(axle, patch, self.method),
                    patch.point - state.position,
                    (state.force, state.moment),
                    previous,
                )?,
                None => ([Vec3::ZERO; 2], (Vec3::ZERO, Vec3::ZERO)),
            };
            n.lagged = Some(now);
            (state.force, state.moment) = applied;
        }
        Some((state, next))
    }

    pub(crate) fn apply(
        &self,
        bodies: &mut [Body],
        terrain: &Terrain,
        dt: f64,
    ) -> Option<Option<TMeasyState>> {
        if self.tire.is_none() {
            return Some(None);
        }
        let (state, next) = self.sample(bodies, terrain, dt)?;
        let spindle = &mut bodies[self.spindle];
        spindle.apply_force_at(state.force, state.position);
        spindle.apply_torque(state.moment);
        spindle.validate().ok()?;
        Some(next)
    }

    pub(crate) fn commit_bristles(&mut self, next: TMeasyState) {
        if let Some(Tire::Fiala(_, old) | Tire::TMeasy(_, old) | Tire::Handling(_, old)) =
            &mut self.tire
        {
            *old = next
        }
    }
}

/// The loads of ChForceElementTire::GetTireForce with the force of the last
/// Advance: express this step's force and its moment about the contact point
/// in the contact `axes` (which need not be orthonormal), and return them
/// with the previous step's loads in world axes, the moment moved to the
/// wheel center by `arm` (contact point minus wheel center).
fn lag_loads(
    axes: [Vec3; 3],
    arm: Vec3,
    (force, moment): (Vec3, Vec3),
    [last_force, last_moment]: [Vec3; 2],
) -> Option<([Vec3; 2], (Vec3, Vec3))> {
    let [a, b, c] = axes;
    let det = a.dot(b.cross(c));
    let local = |v: Vec3| {
        Vec3::new(
            v.dot(b.cross(c)) / det,
            a.dot(v.cross(c)) / det,
            a.dot(b.cross(v)) / det,
        )
    };
    let world = |v: Vec3| a * v.x + b * v.y + c * v.z;
    let now = [local(force), local(moment - arm.cross(force))];
    let applied = world(last_force);
    let turn = world(last_moment) + arm.cross(applied);
    (now.iter().all(|v| v.is_finite()) && applied.is_finite() && turn.is_finite())
        .then_some((now, (applied, turn)))
}

// ChTire::DiscTerrainCollision1pt builds a matrix with unnormalized
// tangents, then ChMatrix33::GetQuaternion and ChQuaternion::Rotate
// transform patch quantities. With camber the quaternion is non-unit.
// Keep this convention local to the load calculation.
fn contact_axes(axle: Vec3, patch: DiscContact, method: DiscMethod) -> [Vec3; 3] {
    let m = crate::rotation::raw_quat_matrix(contact_rotation(axle, patch, method));
    [0, 1, 2].map(|c| Vec3::new(m[0][c], m[1][c], m[2][c]))
}

/// The quaternion of the contact frame in that convention.
fn contact_rotation(axle: Vec3, patch: DiscContact, method: DiscMethod) -> Quat {
    let z = patch.normal;
    let x = match method {
        DiscMethod::Single => axle.cross(z),
        DiscMethod::FourPoints | DiscMethod::Envelope => patch.forward,
    };
    let y = z.cross(x);
    let trace = x.x + y.y + z.z;
    if trace >= 0. {
        let s = (trace + 1.).sqrt();
        Quat::new(
            0.5 * s,
            (y.z - z.y) * (0.5 / s),
            (z.x - x.z) * (0.5 / s),
            (x.y - y.x) * (0.5 / s),
        )
    } else if x.x >= y.y && x.x >= z.z {
        let s = (x.x - y.y - z.z + 1.).sqrt();
        Quat::new(
            (y.z - z.y) * (0.5 / s),
            0.5 * s,
            (x.y + y.x) * (0.5 / s),
            (x.z + z.x) * (0.5 / s),
        )
    } else if y.y >= z.z {
        let s = (y.y - z.z - x.x + 1.).sqrt();
        Quat::new(
            (z.x - x.z) * (0.5 / s),
            (x.y + y.x) * (0.5 / s),
            0.5 * s,
            (y.z + z.y) * (0.5 / s),
        )
    } else {
        let s = (z.z - x.x - y.y + 1.).sqrt();
        Quat::new(
            (x.y - y.x) * (0.5 / s),
            (x.z + z.x) * (0.5 / s),
            (y.z + z.y) * (0.5 / s),
            0.5 * s,
        )
    }
}

/// `ChTire::CalculateKinematics` with the unloaded radius: longitudinal slip,
/// slip angle and camber angle, and the wheel center velocity along and
/// across the tire heading. Slips are zero at or below 0.1 mm/s.
fn reported_slip(
    s: &WheelState,
    hit: DiscContact,
    method: DiscMethod,
    radius: f64,
) -> ([f64; 3], [f64; 2]) {
    let axle = s.orientation.rotate(Vec3::Y);
    let [x, y, z] = contact_axes(axle, hit, method);
    let (vx, vy) = (s.velocity.dot(x), s.velocity.dot(y));
    let speed = vx.abs();
    let (slip, angle) = if speed > 1e-4 {
        ((s.omega * radius - vx) / speed, (vy / speed).atan())
    } else {
        (0., 0.)
    };
    let camber = axle.dot(z).atan2(axle.dot(y));
    ([slip, angle, camber], [vx, vy])
}

impl FialaTire {
    // Force and couple at the patch in world axes, before transport to the spindle.
    fn patch_wrench(
        &self,
        patch: DiscContact,
        axes: [Vec3; 3],
        v: Vec3,
        omega: f64,
    ) -> Option<(Vec3, Vec3)> {
        let depth = patch.depth;
        let [forward, lateral, normal] = axes;
        let mut velocity = Vec3::new(v.dot(forward), v.dot(lateral), v.dot(normal));
        // A stationary pivot can retain a tiny residual speed. Dividing by
        // it would turn solver noise into saturated longitudinal and lateral
        // slip. Use the stationary Fiala branch within the joint tolerance.
        if velocity.x.abs() <= crate::joints::VELOCITY_TOLERANCE {
            velocity.x = 0.;
        }
        // ChFialaTire::Synchronize applies these limits in single precision.
        let friction = patch.friction.clamp(f64::from(0.1_f32), 1.);
        let [fx, fy, fz, my, mz] = self.contact_validated(depth, velocity, omega, friction)?;
        let force = forward * fx + lateral * fy + normal * fz;
        let moment = lateral * my + normal * mz;
        (force.is_finite() && moment.is_finite()).then_some((force, moment))
    }
}

impl System {
    /// Mount a wheel at a signed offset along spindle-local Y. Multiple
    /// wheels may share a spindle. Following ChWheel, add each component's
    /// diagonal inertia directly, without shifting the spindle center of mass.
    /// A fitted tire samples the shared terrain unless given a road override.
    pub fn add_wheel(
        &mut self,
        spindle: usize,
        spec: WheelSpec,
        offset: f64,
        tire: Option<FialaTire>,
    ) -> Option<usize> {
        if !spec.valid() || !offset.is_finite() || tire.as_ref().is_some_and(|t| !t.valid()) {
            return None;
        }
        self.mount(spindle, spec, offset, tire.map(Tire::fiala), None)
    }

    /// Mount an estimated or fully parameterized TMeasy tire with initially unstressed tread.
    /// The bristle integration interval equals the accepted system step.
    pub fn add_tmeasy_wheel(
        &mut self,
        spindle: usize,
        spec: WheelSpec,
        offset: f64,
        tire: impl Into<TMeasyModel>,
    ) -> Option<usize> {
        let tire = tire.into();
        if !spec.valid() || !offset.is_finite() || !tire.valid() {
            return None;
        }
        let state = TMeasyState::unloaded(&tire.design);
        self.mount(spindle, spec, offset, Some(Tire::TMeasy(tire, state)), None)
    }

    /// Fit a bare rim, e.g. on a vehicle assembled from a manifest.
    /// Adding tire inertia to an already fitted wheel is rejected.
    pub fn fit_tmeasy(&mut self, id: usize, tire: impl Into<TMeasyModel>) -> Option<()> {
        let tire = tire.into();
        if !tire.valid() {
            return None;
        }
        let state = TMeasyState::unloaded(&tire.design);
        self.fit(id, Tire::TMeasy(tire, state), None)
    }

    /// Fit a bare rim, e.g. on a vehicle assembled from a manifest, with a Fiala tire. Adding tire inertia to an
    /// already fitted wheel is rejected.
    pub fn fit_fiala(&mut self, id: usize, tire: FialaTire) -> Option<()> {
        if !tire.valid() {
            return None;
        }
        self.fit(id, Tire::fiala(tire), None)
    }

    /// Fit a bare rim with a rigid tire, which gives the spindle its contact shape as [Self::add_rigid_wheel] does.
    pub fn fit_rigid(
        &mut self,
        id: usize,
        tire: RigidTire,
        mesh: Option<CollisionMesh>,
    ) -> Option<()> {
        if !tire.valid() {
            return None;
        }
        self.fit(id, Tire::Rigid(tire), mesh)
    }

    // Put a valid tire on the bare rim `id`; every failure leaves the system unchanged.
    fn fit(&mut self, id: usize, tire: Tire, mesh: Option<CollisionMesh>) -> Option<()> {
        let mut wheel = self.wheels.get(id)?.clone();
        if wheel.tire.is_some() {
            return None;
        }
        let (mass, inertia) = tire.mass_properties();
        let mut body = self.bodies().get(wheel.spindle)?.clone();
        body.add_mass_properties(mass, inertia)?;
        if let Tire::Rigid(t) = &tire {
            t.install(&mut body, mesh, wheel.offset)?;
        }
        wheel.tire = Some(tire);
        wheel.sample(self.bodies(), &self.wheel_terrain, 0.)?;
        *self.body_mut(wheel.spindle)? = body;
        self.wheels[id] = wheel;
        Some(())
    }

    /// Apply the tire loads one step late, as ChWheel::Synchronize applies
    /// the force of the previous ChForceElementTire::Advance, expressed in
    /// the present contact frame (`lag` true); or apply the loads of the step
    /// itself (false, the default). Switching on starts with zero loads.
    /// False for a bare rim and a rigid tire, whose contact force the solver finds.
    pub fn set_tire_force_lag(&mut self, id: usize, lag: bool) -> bool {
        let Some(Tire::Fiala(_, state) | Tire::TMeasy(_, state) | Tire::Handling(_, state)) =
            self.wheels.get_mut(id).and_then(|w| w.tire.as_mut())
        else {
            return false;
        };
        if lag != state.lagged.is_some() {
            state.lagged = lag.then_some([Vec3::ZERO; 2]);
        }
        true
    }

    /// Whether the wheel applies its tire loads one step late.
    pub fn tire_force_lag(&self, id: usize) -> Option<bool> {
        match self.wheels.get(id)?.tire.as_ref()? {
            Tire::Fiala(_, state) | Tire::TMeasy(_, state) | Tire::Handling(_, state) => {
                Some(state.lagged.is_some())
            }
            Tire::Rigid(_) => None,
        }
    }

    /// Tire parameters for a mounted TMeasy tire, independent of its rolling state.
    pub fn tmeasy_model(&self, id: usize) -> Option<&TMeasyModel> {
        match self.wheels.get(id)?.tire.as_ref()? {
            Tire::TMeasy(tire, _) => Some(tire),
            Tire::Fiala(..) | Tire::Handling(..) | Tire::Rigid(_) => None,
        }
    }

    /// Committed longitudinal and lateral tread deflections, in metres.
    pub fn tmeasy_bristles(&self, id: usize) -> Option<[f64; 2]> {
        match &self.wheels.get(id)?.tire {
            Some(Tire::TMeasy(_, old)) => Some(old.bristles),
            _ => None,
        }
    }

    /// The force and the moment about the contact point that the last step computed for the next one, in contact axes
    /// (`m_tireforce` of ChForceElementTire after Advance: N and N·m), for a wheel with the force lag of
    /// [Self::set_tire_force_lag]; None for another wheel.
    pub fn tmeasy_lagged_loads(&self, id: usize) -> Option<[Vec3; 2]> {
        self.tmeasy_model(id)?;
        self.tire_lagged_loads(id)
    }

    /// [Self::tmeasy_lagged_loads] of a Fiala, a TMeasy or a handling tire.
    pub fn tire_lagged_loads(&self, id: usize) -> Option<[Vec3; 2]> {
        match self.wheels.get(id)?.tire.as_ref()? {
            Tire::Fiala(_, old) | Tire::TMeasy(_, old) | Tire::Handling(_, old) => old.lagged,
            Tire::Rigid(_) => None,
        }
    }

    /// Replace the history of a TMeasy or a Fiala tire, as a restart from a recorded state needs: the Dahl tread deflections
    /// `bristles` (`brx`, `bry` of ChTMeasyTire::SetInternalStates, m) and, for a wheel with the force lag of
    /// [Self::set_tire_force_lag], the `lagged` force and moment of the last Advance in contact axes (N, N·m), which
    /// must be None without the lag. A Fiala tire has no bristles: both must be 0 (ChForceElementTire::GetInternalStates).
    /// Returns false, with the system unchanged, for a wheel with another tire or none, a
    /// value that is not finite or a `lagged` that does not match the lag switch.
    pub fn set_tmeasy_history(
        &mut self,
        id: usize,
        bristles: [f64; 2],
        lagged: Option<[Vec3; 2]>,
    ) -> bool {
        let state = match self.wheels.get_mut(id).and_then(|w| w.tire.as_mut()) {
            Some(Tire::TMeasy(_, state)) => state,
            Some(Tire::Fiala(_, state)) if bristles == [0.; 2] => state,
            _ => return false,
        };
        if !bristles.iter().all(|b| b.is_finite())
            || lagged.is_some() != state.lagged.is_some()
            || lagged.is_some_and(|l| !l.iter().all(|v| v.is_finite()))
        {
            return false;
        }
        state.bristles = bristles;
        state.lagged = lagged;
        true
    }

    /// Mount a RigidTire on the spindle: its mass and inertia are added, and
    /// its cylinder, or the contact `mesh` when given, becomes the collision
    /// shape of the spindle with the tire material. The rigid solvers then
    /// produce the wheel load, so [System::wheel_state] reports zero force. The
    /// spindle must have no other collision shape. An invalid tire, mesh or
    /// offset leaves the system unchanged.
    pub fn add_rigid_wheel(
        &mut self,
        spindle: usize,
        spec: WheelSpec,
        offset: f64,
        tire: RigidTire,
        mesh: Option<CollisionMesh>,
    ) -> Option<usize> {
        if !spec.valid() || !offset.is_finite() || !tire.valid() {
            return None;
        }
        self.mount(spindle, spec, offset, Some(Tire::Rigid(tire)), mesh)
    }

    /// The RigidTire of a mounted wheel.
    pub fn rigid_tire(&self, id: usize) -> Option<&RigidTire> {
        match self.wheels.get(id)?.tire.as_ref()? {
            Tire::Rigid(t) => Some(t),
            _ => None,
        }
    }

    // A Pac02 tire records the side of its wheel and the gravity of the system.
    fn mounted_handling(&self, tire: impl Into<HandlingModel>, side: Side) -> Option<Tire> {
        let model = match tire.into() {
            HandlingModel::Pac02(t) => HandlingModel::from(t.mounted(side, self.gravity.norm())),
            other => other,
        };
        if !model.valid() {
            return None;
        }
        let state = model.unloaded_state();
        Some(Tire::Handling(model, state))
    }

    /// Mount a Pac89, Pac02 or TMsimple force element tire with unstressed
    /// tread. `side` is the vehicle side of the wheel, which selects the
    /// mirroring of an asymmetric Pac02 tire. The bristle integration interval
    /// equals the accepted system step.
    pub fn add_handling_wheel(
        &mut self,
        spindle: usize,
        spec: WheelSpec,
        offset: f64,
        tire: impl Into<HandlingModel>,
        side: Side,
    ) -> Option<usize> {
        if !spec.valid() || !offset.is_finite() {
            return None;
        }
        let tire = self.mounted_handling(tire, side)?;
        self.mount(spindle, spec, offset, Some(tire), None)
    }

    /// Fit a bare rim, e.g. on a vehicle assembled from a manifest, with a
    /// handling tire. Adding tire inertia to an already fitted wheel is rejected.
    pub fn fit_handling(
        &mut self,
        id: usize,
        tire: impl Into<HandlingModel>,
        side: Side,
    ) -> Option<()> {
        let tire = self.mounted_handling(tire, side)?;
        self.fit(id, tire, None)
    }

    /// Parameters of a mounted handling tire, after the side mirroring.
    pub fn handling_model(&self, id: usize) -> Option<&HandlingModel> {
        match self.wheels.get(id)?.tire.as_ref()? {
            Tire::Handling(model, _) => Some(model),
            _ => None,
        }
    }

    /// Committed longitudinal and lateral bristle deflections, in metres.
    pub fn handling_bristles(&self, id: usize) -> Option<[f64; 2]> {
        match &self.wheels.get(id)?.tire {
            Some(Tire::Handling(_, old)) => Some(old.bristles),
            _ => None,
        }
    }

    /// Current slip, radius and camber of a mounted handling tire before its
    /// next force update. Nothing advances. In flight all entries are zero
    /// except the unloaded effective radius.
    pub fn handling_kinematics(&self, id: usize) -> Option<HandlingKinematics> {
        let wheel = self.wheels.get(id)?;
        let Tire::Handling(model, old) = wheel.tire.as_ref()? else {
            return None;
        };
        let (state, patch) = wheel.probe(self.bodies(), &self.wheel_terrain)?;
        let Some(hit) = patch else {
            return Some(HandlingKinematics {
                effective_radius: model.radius(),
                ..Default::default()
            });
        };
        let axes = contact_axes(state.orientation.rotate(Vec3::Y), hit, wheel.method);
        model.kinematics(&state, hit, axes, old)
    }

    fn mount(
        &mut self,
        spindle: usize,
        spec: WheelSpec,
        offset: f64,
        tire: Option<Tire>,
        mesh: Option<CollisionMesh>,
    ) -> Option<usize> {
        let wheel = Wheel {
            spindle,
            offset,
            tire,
            road: None,
            method: DiscMethod::Single,
            step: None,
        };
        wheel.sample(self.bodies(), &self.wheel_terrain, 0.)?;
        let (mass, inertia) = match &wheel.tire {
            Some(tire) => {
                let (mass, inertia) = tire.mass_properties();
                (spec.mass + mass, spec.inertia + inertia)
            }
            None => (spec.mass, spec.inertia),
        };
        let mut body = self.bodies().get(spindle)?.clone();
        body.add_mass_properties(mass, inertia)?;
        if let Some(Tire::Rigid(t)) = &wheel.tire {
            t.install(&mut body, mesh, offset)?;
        }
        *self.body_mut(spindle)? = body;
        let id = self.wheels.len();
        self.wheels.push(wheel);
        Some(id)
    }

    /// Select single-point (the default), four-point, or envelope sampling
    /// for a mounted tire. This changes geometry only, preserving tread state.
    pub fn set_wheel_disc_method(&mut self, id: usize, method: DiscMethod) -> bool {
        let Some(wheel) = self.wheels.get_mut(id) else {
            return false;
        };
        if wheel.tire.is_none() {
            return false;
        }
        wheel.method = method;
        true
    }

    /// The current sampling method, or None for bare rims and invalid handles.
    pub fn wheel_disc_method(&self, id: usize) -> Option<DiscMethod> {
        let wheel = self.wheels.get(id)?;
        wheel.tire.as_ref().map(|_| wheel.method)
    }

    /// Shared rigid terrain. The default is Z=0 with friction coefficient 0.8.
    pub fn wheel_terrain(&self) -> &Terrain {
        &self.wheel_terrain
    }

    /// Add patches or replace the shared terrain between steps.
    pub fn wheel_terrain_mut(&mut self) -> &mut Terrain {
        &mut self.wheel_terrain
    }

    /// Override the terrain with a stationary plane for one tire.
    pub fn set_wheel_road(&mut self, id: usize, point: Vec3, normal: Vec3, friction: f64) -> bool {
        let Some(wheel) = self.wheels.get_mut(id) else {
            return false;
        };
        let mut road = Terrain::default();
        if wheel.tire.is_none() || road.add_plane(point, normal, friction).is_none() {
            return false;
        }
        wheel.road = Some(road);
        true
    }

    /// Give one tire a terrain of its own in place of the shared one, until
    /// [Self::use_wheel_terrain]. False, unchanged, without a tire.
    pub fn set_wheel_terrain(&mut self, id: usize, terrain: Terrain) -> bool {
        let Some(wheel) = self.wheels.get_mut(id) else {
            return false;
        };
        let fitted = wheel.tire.is_some();
        if fitted {
            wheel.road = Some(terrain);
        }
        fitted
    }

    /// Clear the road override for a fitted tire.
    pub fn use_wheel_terrain(&mut self, id: usize) -> bool {
        let Some(wheel) = self.wheels.get_mut(id) else {
            return false;
        };
        if wheel.tire.is_none() {
            return false;
        }
        wheel.road = None;
        true
    }

    /// Measure the wheel center and heading against the reference frame of a
    /// chassis or other mounting body, independently of wheel spin or tire forces.
    /// An axle parallel to the reference Z axis has no defined heading.
    pub fn wheel_alignment(&self, id: usize, mount: usize) -> Option<WheelAlignment> {
        let wheel = self.wheels.get(id)?;
        let spindle = self.body(wheel.spindle)?;
        let base = self.body(mount)?;
        spindle.validate().ok()?;
        base.validate().ok()?;
        let frame = base.collision_frame();
        let local = frame.rotation.conjugate();
        let center = spindle.point_to_world(Vec3::Y * wheel.offset);
        let speed = |body: &Body| {
            if body.fixed {
                Vec3::ZERO
            } else {
                body.velocity_at(center)
            }
        };
        let position = frame.inverse_transform_point(center);
        let velocity = local.rotate(speed(spindle) - speed(base));
        let axle = spindle.frame().rotation.rotate(Vec3::Y);
        let dir = local.rotate(axle);
        if !position.is_finite()
            || !velocity.is_finite()
            || !dir.is_finite()
            || crate::math::hypot(dir.x, dir.y) <= 1e-14
        {
            return None;
        }
        Some(WheelAlignment {
            position,
            velocity,
            yaw: (-dir.x).atan2(dir.y),
            camber: (-axle.z).atan(),
        })
    }

    /// Sample current TMeasy slip without advancing radius or bristle history.
    /// Returns None for an invalid handle, bare wheel or different tire model.
    pub fn tmeasy_kinematics(&self, id: usize) -> Option<TMeasyKinematics> {
        let wheel = self.wheels.get(id)?;
        let Tire::TMeasy(tire, old) = wheel.tire.as_ref()? else {
            return None;
        };
        let (state, patch) = wheel.probe(self.bodies(), &self.wheel_terrain)?;
        let Some(hit) = patch else {
            return Some(TMeasyKinematics {
                effective_radius: tire.design.radius,
                ..Default::default()
            });
        };
        let axes = contact_axes(state.orientation.rotate(Vec3::Y), hit, wheel.method);
        tire.design.kinematics(&state, hit, axes, old.radius)
    }

    /// Reproduce ChTire's longitudinal slip readout even in flight.
    /// When there is no contact the direction comes from the last accepted
    /// step with geometric contact (world +X before the first contact).
    /// The previous rolling radius is used on the first airborne step.
    /// This diagnostic leaves the force model and the zero-on-separation
    /// convention of [Self::tmeasy_kinematics] unchanged.
    pub fn tmeasy_reported_slip(&self, id: usize) -> Option<f64> {
        let wheel = self.wheels.get(id)?;
        let Tire::TMeasy(_, old) = wheel.tire.as_ref()? else {
            return None;
        };
        let (state, patch) = wheel.probe(self.bodies(), &self.wheel_terrain)?;
        let forward = patch.map_or(old.forward, |hit| {
            contact_axes(state.orientation.rotate(Vec3::Y), hit, wheel.method)[0]
        });
        tmeasy::reported_slip(state.velocity.dot(forward), state.omega, old.radius)
    }

    /// Compare ChTire::CalculateKinematics with the mounted Fiala force law.
    /// The former suppresses slip at or below 0.1 mm/s. The latter uses the same
    /// near-stationary tolerance as the spindle solver. Neither query advances
    /// the system. Invalid handles, bare rims and other tire models return None.
    pub fn fiala_kinematics(&self, id: usize) -> Option<FialaKinematics> {
        let wheel = self.wheels.get(id)?;
        let Tire::Fiala(tire, _) = wheel.tire.as_ref()? else {
            return None;
        };
        let (s, patch) = wheel.probe(self.bodies(), &self.wheel_terrain)?;
        let Some(hit) = patch else {
            return Some(FialaKinematics::default());
        };
        let (reported, [vx, vy]) = reported_slip(&s, hit, wheel.method, tire.radius);
        let [longitudinal_slip, slip_angle, camber] = reported;
        let speed = vx.abs();
        let (internal_slip, internal_angle) = if speed > crate::joints::VELOCITY_TOLERANCE {
            (
                (s.omega * (tire.radius - hit.depth) - vx) / speed,
                vy.atan2(speed),
            )
        } else {
            (0., 0.)
        };
        [
            vx,
            vy,
            longitudinal_slip,
            slip_angle,
            camber,
            internal_slip,
            internal_angle,
        ]
        .into_iter()
        .all(f64::is_finite)
        .then_some(FialaKinematics {
            in_contact: true,
            longitudinal_slip,
            slip_angle,
            camber,
            internal_slip,
            internal_angle,
        })
    }

    /// Evaluate the current state without accumulating loads or advancing time.
    pub fn wheel_state(&self, id: usize) -> Option<WheelState> {
        Some(
            self.wheels
                .get(id)?
                .sample(self.bodies(), &self.wheel_terrain, 0.)?
                .0,
        )
    }
}
