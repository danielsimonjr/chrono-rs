//! In-process wheel rig following ChVehicleCosimDBPRigImposedSlip and the
//! Synchronize/Advance cycle of demo_VEH_Cosim_WheelRig.cpp. Both prescribed-height
//! and vertically free rigs run in-process without an MPI transport.
//! [WheelTestRig] follows `ChWheelTestRig` (`src/chrono_vehicle/wheeled_vehicle/test_rig`).
use super::FialaTire;
use crate::{
    functions::ScalarFunction,
    math::{Quat, Vec3},
    mbs_yaml::{utils::VisualizationType, vehicle::SteeringInput},
    terrain::{DiscContact, DiscMethod, Terrain},
    vehicle_cosim::{imposed_speeds, rig_slip, ImposedSlipActuation, RampToConstant},
};
use std::rc::Rc;

/// Base speed at the end of the ramp.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SlipActuation {
    /// Forward speed in m/s. The wheel-rig demo limits imposed slip to 0.95.
    Linear(f64),
    /// Angular speed about the spindle's +Y axis, in rad/s.
    Angular(f64),
}

/// Prescribed left-endpoint spindle state and accumulated work in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigState {
    pub time: f64,
    pub center: Vec3,
    /// Unwrapped spin angle about +Y, in radians.
    pub angle: f64,
    /// Integrated work done on the spindle by the contact, in joules.
    pub work: f64,
}

/// One synchronized exchange. Wrenches are in world coordinates. The force
/// and moment on the spindle are reduced to its center, whereas the opposite
/// load on the terrain is reported at the contact point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigExchange {
    pub state: RigState,
    pub speed: f64,
    pub omega: f64,
    /// Nominal DBP rig slip, based on unloaded radius and target speeds.
    /// The Fiala tire internally uses instantaneous speed and loaded radius.
    pub slip: f64,
    pub contact: Option<DiscContact>,
    pub force: Vec3,
    pub moment: Vec3,
    pub terrain_force: Vec3,
    pub terrain_moment: Vec3,
    /// Contact power on the spindle in watts.
    pub power: f64,
    /// Same power evaluated at the moving tire patch. This is not work
    /// done on the stationary ground.
    pub patch_power: f64,
}

/// A prescribed spindle, a Fiala tire and a sampled road. Synchronize once
/// before each advance. A rejected operation leaves the pending load intact.
#[derive(Clone, Debug)]
pub struct SlipRig {
    tire: FialaTire,
    speed: f64,
    omega: f64,
    delay: f64,
    ramp: f64,
    state: RigState,
    pending: Option<RigExchange>,
}

impl SlipRig {
    /// Supply the initial wheel center, command, nominal slip and nonnegative
    /// delay and ramp durations in seconds. Speeds are zero through the delay.
    pub fn new(
        tire: FialaTire,
        center: Vec3,
        actuation: SlipActuation,
        slip: f64,
        delay: f64,
        ramp: f64,
    ) -> Option<Self> {
        if !tire.valid()
            || !center.is_finite()
            || !slip.is_finite()
            || delay < 0.
            || ramp < 0.
            || !(delay + ramp).is_finite()
        {
            return None;
        }
        let (speed, omega) = match actuation {
            SlipActuation::Linear(v) if slip <= 0.95 => {
                imposed_speeds(ImposedSlipActuation::SetLinVel, v, slip, tire.radius)
            }
            SlipActuation::Linear(_) => return None,
            SlipActuation::Angular(w) => {
                imposed_speeds(ImposedSlipActuation::SetAngVel, w, slip, tire.radius)
            }
        };
        if !speed.is_finite() || !omega.is_finite() || !(omega * tire.radius).is_finite() {
            return None;
        }
        Some(Self {
            tire,
            speed,
            omega,
            delay,
            ramp,
            state: RigState {
                time: 0.,
                center,
                angle: 0.,
                work: 0.,
            },
            pending: None,
        })
    }

    pub fn state(&self) -> RigState {
        self.state
    }

    /// Sample the spindle commands and terrain, then exchange equal and
    /// opposite tire loads. Later terrain changes affect only the next sample.
    pub fn synchronize(&mut self, terrain: &Terrain) -> Option<RigExchange> {
        if self.pending.is_some() {
            return None;
        }
        let (speed, omega) = self.commands(self.state.time);
        let sample = self.sample(terrain, self.state, speed, omega, 0.)?;
        self.pending = Some(sample);
        Some(sample)
    }

    // The motor functions of ChVehicleCosimDBPRigImposedSlip.
    fn commands(&self, time: f64) -> (f64, f64) {
        let command = |target| RampToConstant::new(target, self.delay, self.ramp).value(time);
        (command(self.speed), command(self.omega))
    }

    fn sample(
        &self,
        terrain: &Terrain,
        state: RigState,
        speed: f64,
        omega: f64,
        heave: f64,
    ) -> Option<RigExchange> {
        let slip = rig_slip(self.speed, self.omega, self.tire.radius);
        let velocity = Vec3::new(speed, 0., heave);
        let spin = Vec3::Y * omega;
        let contact = terrain
            .disc_contact(
                state.center,
                Vec3::Y,
                self.tire.radius,
                self.tire.patch.width,
                DiscMethod::Single,
            )
            .ok()?;
        let (arm, force, couple) = if let Some(hit) = contact {
            let (force, couple) = self.tire.patch_wrench(
                hit,
                super::contact_axes(Vec3::Y, hit, DiscMethod::Single),
                velocity,
                omega,
            )?;
            (hit.point - state.center, force, couple)
        } else {
            (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO)
        };
        let moment = couple + arm.cross(force);
        let power = force.dot(velocity) + moment.dot(spin);
        let patch_power = force.dot(velocity + spin.cross(arm)) + couple.dot(spin);
        if !moment.is_finite() || ![slip, power, patch_power].into_iter().all(f64::is_finite) {
            return None;
        }
        let exchange = RigExchange {
            state,
            speed,
            omega,
            slip,
            contact,
            force,
            moment,
            terrain_force: -force,
            terrain_moment: -couple,
            power,
            patch_power,
        };
        Some(exchange)
    }

    /// Integrate the sampled velocity and power over a positive communication
    /// interval with a zero-order hold.
    pub fn advance(&mut self, dt: f64) -> Option<RigState> {
        let sample = self.pending?;
        let old = self.state;
        let state = RigState {
            time: old.time + dt,
            center: old.center + Vec3::X * (sample.speed * dt),
            angle: old.angle + sample.omega * dt,
            work: old.work + sample.power * dt,
        };
        if state.time <= old.time
            || !state.center.is_finite()
            || ![state.time, state.angle, state.work]
                .into_iter()
                .all(f64::is_finite)
        {
            return None;
        }
        self.state = state;
        self.pending = None;
        Some(state)
    }
}

/// Independently subcycled nodes of an in-process imposed-slip rig.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigParticipant {
    Chassis,
    Tire,
    Terrain,
}

/// SI quantities. The chassis clock is `spindle.time`. The sampled tire work
/// and terrain impulse follow their own clocks. Applied work (`spindle.work`)
/// uses actual end-of-substep velocities and the applied generalized loads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarrierState {
    pub spindle: RigState,
    pub speed: f64,
    pub vertical_speed: f64,
    pub omega: f64,
    /// ChVehicleCosimDBPRigImposedSlip::GetDBP, positive in traction.
    pub drawbar_pull: f64,
    /// Drive torque about world +Y.
    pub motor_torque: f64,
    pub tire_time: f64,
    pub terrain_time: f64,
    pub tire_work: f64,
    pub terrain_impulse: Vec3,
    /// None when all three participants are ready to exchange again.
    pub deadline: Option<f64>,
}

/// Planar ChVehicleCosimRigNode with a freely sliding vertical carriage,
/// imposed +X translation and +Y spin. The horizontal slider adds 10 kg
/// to the drive inertia only. Bearings constrain all other coordinates.
#[derive(Clone, Debug)]
pub struct CarrierRig {
    command: SlipRig,
    mass: f64,
    inertia: f64,
    gravity: f64,
    state: CarrierState,
    sample: Option<RigExchange>,
    cached: Option<RigExchange>,
}

impl CarrierRig {
    /// Start from an unused command profile. Supply the supported mass
    /// (including wheel and tire), spindle inertia about +Y and signed gravity Z.
    pub fn new(command: SlipRig, mass: f64, inertia: f64, gravity: f64) -> Option<Self> {
        if command.pending.is_some()
            || command.state.time != 0.
            || mass <= 0.
            || inertia <= 0.
            || ![mass, inertia, gravity].into_iter().all(f64::is_finite)
        {
            return None;
        }
        let state = CarrierState {
            spindle: command.state,
            speed: 0.,
            vertical_speed: 0.,
            omega: 0.,
            drawbar_pull: 0.,
            motor_torque: 0.,
            tire_time: 0.,
            terrain_time: 0.,
            tire_work: 0.,
            terrain_impulse: Vec3::ZERO,
            deadline: None,
        };
        Some(Self {
            command,
            mass,
            inertia,
            gravity,
            state,
            sample: None,
            cached: None,
        })
    }

    pub fn state(&self) -> CarrierState {
        self.state
    }

    /// Exchange once at a common time. Changes to the road take effect only
    /// at the next exchange. The Fiala and rigid-road laws are memoryless.
    pub fn synchronize(&mut self, terrain: &Terrain, interval: f64) -> Option<RigExchange> {
        let s = self.state;
        let end = s.spindle.time + interval;
        if s.deadline.is_some() || !end.is_finite() || end <= s.spindle.time {
            return None;
        }
        let sample = self
            .command
            .sample(terrain, s.spindle, s.speed, s.omega, s.vertical_speed)?;
        self.sample = Some(sample);
        self.state.deadline = Some(end);
        Some(sample)
    }

    /// Each participant must reach the end of the exchange before another
    /// begins. Reject oversteps, stalled clocks and invalid updates atomically.
    pub fn advance(&mut self, participant: RigParticipant, dt: f64) -> Option<CarrierState> {
        let sample = self.sample?;
        let mut s = self.state;
        let end = s.deadline?;
        let time = match participant {
            RigParticipant::Chassis => s.spindle.time,
            RigParticipant::Tire => s.tire_time,
            RigParticipant::Terrain => s.terrain_time,
        };
        let mut next = time + dt;
        if time >= end || !next.is_finite() || next <= time {
            return None;
        }
        // Snap a final substep within rounding error of the communication boundary.
        if (next - end).abs() <= 4. * f64::EPSILON * end {
            next = end;
        }
        if next > end {
            return None;
        }
        let h = next - time;
        match participant {
            RigParticipant::Tire => {
                s.tire_work += h * sample.patch_power;
                if !s.tire_work.is_finite() {
                    return None;
                }
                s.tire_time = next;
            }
            RigParticipant::Terrain => {
                s.terrain_impulse += sample.terrain_force * h;
                if !s.terrain_impulse.is_finite() {
                    return None;
                }
                s.terrain_time = next;
            }
            RigParticipant::Chassis => {
                // Chrono's ChLoadContainer updates after the solve. At a new
                // exchange the first substep sees the previous force, still
                // applied at its original world-space point.
                let applied = self.cached.unwrap_or(sample);
                let old = s.spindle;
                let arm = applied.state.center - old.center;
                let torque = applied.moment.y + arm.cross(applied.force).y;
                let (speed, omega) = self.command.commands(time);
                // Only the horizontal carrier starts with the target speed.
                let startup = if time == 0. {
                    10. * self.command.speed
                } else {
                    0.
                };
                s.drawbar_pull =
                    applied.force.x + ((self.mass + 10.) * (s.speed - speed) + startup) / h;
                s.motor_torque = self.inertia * (omega - s.omega) / h - torque;
                s.speed = speed;
                s.omega = omega;
                s.vertical_speed += h * (applied.force.z / self.mass + self.gravity);
                let v = Vec3::new(speed, 0., s.vertical_speed);
                s.spindle = RigState {
                    time: next,
                    center: old.center + v * h,
                    angle: old.angle + h * omega,
                    work: old.work + h * (v.dot(applied.force) + torque * omega),
                };
                if !s.spindle.center.is_finite()
                    || ![
                        s.spindle.angle,
                        s.spindle.work,
                        s.drawbar_pull,
                        s.motor_torque,
                        s.vertical_speed,
                    ]
                    .into_iter()
                    .all(f64::is_finite)
                {
                    return None;
                }
                self.cached = Some(sample);
            }
        }
        if s.spindle.time == end && s.tire_time == end && s.terrain_time == end {
            s.deadline = None;
            self.sample = None;
        }
        self.state = s;
        Some(s)
    }
}

// ---------------------------------------------------------------------------
// ChWheelTestRig

mod model;
mod search;
pub use model::{SteeringActuator, WheelAssembly, WheelRigModel, WheelRigSoil, WheelRigTire};
pub use search::{loaded_travel, steering_map, LoadedTravel, SteeringMap};

/// `ChWheelTestRig::Mode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelRigMode {
    /// Suspended wheel with a locked spindle (`SUSPEND`).
    Suspend,
    /// Wheel drop test (`DROP`).
    Drop,
    /// Normal wheel test (`TEST`).
    Test,
}

/// `ChWheelTestRig::TerrainType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelRigTerrain {
    Scm,
    Rigid,
    Crg,
    Granular,
    Crm,
    None,
}

/// `ChWheelTestRig::TerrainPatchSize`, in m.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TerrainPatchSize {
    pub length: f64,
    pub width: f64,
    pub depth: f64,
}

/// `ChWheelTestRig::TerrainParamsRigid`, single precision as in the C++.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainParamsRigid {
    pub mu: f32,
    pub cr: f32,
    /// Young modulus, in Pa.
    pub young: f32,
}

impl Default for TerrainParamsRigid {
    fn default() -> Self {
        Self {
            mu: 0.8,
            cr: 0.,
            young: 2e7,
        }
    }
}

/// `ChWheelTestRig::TerrainParamsSCM`, the `SCMTerrain` soil defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainParamsScm {
    /// Bekker Kphi (Pa/m^n) and Kc (Pa/m^(n-1)).
    pub k_phi: f64,
    pub k_c: f64,
    pub n: f64,
    /// Mohr cohesion in Pa and friction angle in degrees.
    pub cohesion: f64,
    pub friction_deg: f64,
    /// Janosi shear parameter, in m.
    pub janosi: f64,
    /// Grid spacing, in m.
    pub grid_spacing: f64,
    pub vis_mesh: bool,
}

impl Default for TerrainParamsScm {
    fn default() -> Self {
        Self {
            k_phi: 2e6,
            k_c: 0.,
            n: 1.1,
            cohesion: 50.,
            friction_deg: 20.,
            janosi: 0.01,
            grid_spacing: 0.125,
            vis_mesh: true,
        }
    }
}

/// `ChWheelTestRig::TerrainParamsGranular`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainParamsGranular {
    /// Particle radius in m and density in kg/m^3.
    pub radius: f64,
    pub density: f64,
    pub friction: f64,
    /// Cohesion pressure and Young modulus, in Pa.
    pub cohesion: f64,
    pub young: f64,
}

impl Default for TerrainParamsGranular {
    fn default() -> Self {
        Self {
            radius: 0.02,
            density: 2000.,
            friction: 0.9,
            cohesion: 0.,
            young: 1e7,
        }
    }
}

/// The carrier speed ramp of the constant-slip functions of ChWheelTestRig
/// (`BaseFunction::calc`): zero up to 0.25 s, then linear to `speed` over
/// 0.5 s. Speed in m/s, time in s. This is [RampToConstant]: at the end of
/// the ramp it gives `speed * 0.5 / 0.5`, which equals `speed` exactly.
pub fn test_rig_ramp(speed: f64, t: f64) -> f64 {
    RampToConstant::new(speed, 0.25, 0.5).value(t)
}

/// `RotSpeedFunction`: wheel angular speed (rad/s) that keeps the
/// longitudinal slip `slip` at the carrier speed of [test_rig_ramp].
pub fn test_rig_rot_speed(slip: f64, speed: f64, radius: f64, t: f64) -> f64 {
    (1. + slip) * test_rig_ramp(speed, t) / radius
}

/// `DelayedFun`: zero before `delay`, then the value at `x - delay`.
pub fn delayed(f: &dyn ScalarFunction, delay: f64, x: f64) -> f64 {
    if x < delay {
        0.
    } else {
        f.value(x - delay)
    }
}

/// A function of ChWheelTestRig shared between the rig and its motors.
pub type RigFunction = Rc<dyn ScalarFunction>;

/// Hub state that the rig measures: position (m), orientation, velocity
/// (m/s) and angular velocity in the hub frame (rad/s), absolute frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HubState {
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel_local: Vec3,
}

/// Rigid bodies of the mechanism, as `CreateMechanism` sizes them for a wheel
/// without a suspension: masses in kg, inertia diagonal in kg m^2, and the
/// initial positions in m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigMechanism {
    /// Carrier and slip body mass: the wheel mass.
    pub carrier_mass: f64,
    /// Chassis mass: the normal load over gravity less the wheel assembly and
    /// slip body, or the wheel mass when that is not larger than the wheel
    /// mass (the C++ then warns that the load is discarded).
    pub chassis_mass: f64,
    /// `0.25 m ChSphere::CalcGyration(radius)`: 0.1 m r^2 on each axis.
    pub inertia: f64,
    /// `m_total_mass`: normal load over gravity, zero without gravity.
    pub total_mass: f64,
    /// False when the normal load was discarded.
    pub load_applied: bool,
    /// Slip body position and the wheel frame of the assembly.
    pub slip_pos: Vec3,
    pub wheel_pos: Vec3,
    /// Wheel frame rotation: camber about -X.
    pub wheel_rot: Quat,
}

/// What one [WheelTestRig::advance] changed, at its start time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigEvents {
    /// The drop phase ended: the drop motor is disabled and the motion
    /// functions start after [WheelTestRig::time_delay].
    pub drop_done: bool,
    /// Measurements were enabled.
    pub output_enabled: bool,
}

/// Physical quantities from the multibody model that
/// [WheelTestRig::output_channels] reports while measurements are enabled.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RigOutputs {
    /// `ReportForces`: force (N) and moment (N m) on the wheel, absolute frame.
    pub wheel_force: Vec3,
    pub wheel_moment: Vec3,
    /// Force of the carrier speed motor, in N (`GetMotorForce`).
    pub lin_motor_force: Option<f64>,
    /// Load of the wheel speed motor, in N m (`GetMotorLoad`).
    pub rot_motor_load: Option<f64>,
    /// Carrier position and speed along X, in m and m/s.
    pub carrier_x: f64,
    pub carrier_speed: f64,
    /// Steering actuator coordinate, when the assembly has one.
    pub steering_actuator: Option<f64>,
    /// Hub yaw in rad on the body that carries the wheel ([hub_yaw]), None for zero steering angle.
    pub hub_yaw: Option<f64>,
    /// Hub height over the chassis less the one of the design configuration, in m, with a suspension.
    pub suspension_travel: Option<f64>,
}

/// `ChWheelTestRig` without its multibody model, which is [WheelRigModel]:
/// the settings, the motion functions of the carrier, wheel spin,
/// slip angle and drop motors, the drop and measurement phases of
/// `Advance`, and the measured quantities. The multibody model (carrier,
/// chassis, slip body, wheel and tire on the terrain) supplies the hub state
/// and the forces. Units are SI.
///
/// The C++ documents a default gravity of 9.81 m/s^2 and constructs the rig
/// with 9.8 (ChWheelTestRig.h:254, ChWheelTestRig.cpp:319); the documented
/// value is the default here and `compiled_quirks` gives the compiled one.
#[derive(Clone)]
pub struct WheelTestRig {
    visualization: VisualizationType,
    installed_visualization: Option<VisualizationType>,
    compiled_quirks: bool,
    /// Gravitational acceleration magnitude, in m/s^2.
    pub gravity: f64,
    /// Normal load, in N.
    pub normal_load: f64,
    /// Camber angle, in rad.
    pub camber: f64,
    /// Multibody step size, in s.
    pub step_size: f64,
    settling: f64,
    time_delay: f64,
    mode: WheelRigMode,
    terrain: WheelRigTerrain,
    size: TerrainPatchSize,
    lin: Option<RigFunction>,
    rot: Option<RigFunction>,
    slip_angle: RigFunction,
    constant_slip: Option<(f64, f64)>,
    radius: f64,
    terrain_height: f64,
    terrain_offset: f64,
    drop_speed: f64,
    drop_disabled: bool,
    // The motors of `CreateMechanism`: carrier and wheel speed motors exist
    // in TEST mode when their function was set before `Initialize`.
    lin_motor: bool,
    rot_motor: bool,
    // The motion functions and delay that the motors hold from the end of the
    // drop (the C++ `DelayedFun` copies).
    released: Option<Released>,
    output: bool,
    initialized: bool,
    steer: Option<(SteeringInput, RigFunction)>,
    // `m_steer_tau` while the feedback is on.
    feedback: Option<f64>,
    steer_map: Option<SteeringMap>,
    steer_offset: f64,
    steer_yaw0: f64,
    force_reported: bool,
}

#[derive(Clone)]
struct Released {
    lin: Option<RigFunction>,
    rot: Option<RigFunction>,
    slip_angle: RigFunction,
    steer: Option<(SteeringInput, RigFunction)>,
    delay: f64,
}

impl std::fmt::Debug for WheelTestRig {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("WheelTestRig")
            .field("mode", &self.mode)
            .field("terrain", &self.terrain)
            .field("time_delay", &self.time_delay)
            .field("output", &self.output)
            .finish_non_exhaustive()
    }
}

/// The assembly variants of ChWheelTestRig::CreateMechanism.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelRigLayout {
    Wheel,
    Suspension,
    Steerable,
}

/// A mechanism shape in the named body's local coordinates. The default material
/// subset holds the diffuse color and opacity. Roughness is also retained here.
#[derive(Clone, Debug)]
pub struct RigVisual {
    pub body: &'static str,
    pub shape: crate::utils::VisualShape,
    pub roughness: f32,
}

/// The types passed to the wheel assembly and the rig's own always-present shapes.
#[derive(Clone, Debug)]
pub struct RigVisualization {
    pub chassis: Option<VisualizationType>,
    pub suspension: Option<VisualizationType>,
    pub wheel: VisualizationType,
    pub tire: VisualizationType,
    pub shapes: Vec<RigVisual>,
}

impl WheelTestRig {
    /// ChWheelTestRig::SetVisualizationType. Initialize forwards the chosen
    /// type once. A subsequent call does not rebuild the installed assets.
    pub fn set_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization = vis;
    }

    /// Preview or inspect the mechanism in body axes. The separate tire,
    /// suspension and chassis models receive the type, the wheel receives NONE.
    pub fn visualization(&self, layout: WheelRigLayout) -> Option<RigVisualization> {
        use crate::{
            assets::Material,
            color::Color,
            math::Frame,
            render::model::Shape,
            utils::{BodyShapes, VisualGeometry, VisualShape},
        };
        let vis = self.installed_visualization.unwrap_or(self.visualization);
        let suspended = (layout != WheelRigLayout::Wheel).then_some(vis);
        let mut shapes = Vec::with_capacity(6);
        let ground = (Color::new(0.42, 0.40, 0.37), 0.55);
        let carrier = (Color::new(0.56, 0.45, 0.35), 0.45);
        let chassis = (Color::new(0.63, 0.53, 0.43), 0.45);
        let slip = (Color::new(0.35, 0.32, 0.29), 0.6);
        let material = |diffuse| {
            Some(Material {
                diffuse,
                opacity: 1.,
            })
        };
        let cuboid = |body, position, dims, (color, roughness)| RigVisual {
            body,
            roughness,
            shape: VisualShape {
                geometry: VisualGeometry::Primitive(Shape::Box(dims)),
                material: material(color),
                frame: Frame::new(position, Quat::IDENTITY),
                wireframe: false,
            },
        };
        let cylinder = |body, a, b, r, (color, roughness)| {
            let mut parts = BodyShapes::default();
            parts.add_visualization_cylinder(a, b, r, material(color))?;
            Some(RigVisual {
                body,
                shape: parts.visuals.pop()?,
                roughness,
            })
        };
        let d = 0.1;
        let thin = d * (1. / 3.);
        let mount = Vec3::Z * (-4. * d);
        let block = Vec3::new(4. * d, d, 4. * d);
        shapes.push(cuboid(
            "rig_ground",
            Vec3::ZERO,
            Vec3::new(100., thin, thin),
            ground,
        ));
        shapes.push(cylinder(
            "rig_carrier",
            Vec3::X * (2. * d),
            Vec3::X * (-2. * d),
            d / 2.,
            carrier,
        )?);
        shapes.push(cuboid(
            "rig_carrier",
            Vec3::Z * (-10. * d),
            Vec3::new(thin, thin, 20. * d),
            carrier,
        ));
        shapes.push(cylinder(
            "rig_chassis",
            Vec3::Z * (-d),
            Vec3::Z * (-7. * d),
            d / 2.,
            chassis,
        )?);
        shapes.push(if layout == WheelRigLayout::Wheel {
            cuboid("rig_slip", Vec3::ZERO, block, slip)
        } else {
            cuboid("rig_chassis", mount, block, chassis)
        });
        if layout == WheelRigLayout::Steerable {
            // Older C++ builds applied the mount translation twice, once to the body and once to this shape.
            let center = if self.compiled_quirks {
                mount
            } else {
                Vec3::ZERO
            };
            shapes.push(cylinder(
                "rig_rack",
                center - Vec3::Y * 0.2,
                center + Vec3::Y * 0.2,
                0.025,
                slip,
            )?);
        }
        Some(RigVisualization {
            chassis: suspended,
            suspension: suspended,
            wheel: VisualizationType::None,
            tire: vis,
            shapes,
        })
    }
}

impl WheelTestRig {
    /// A rig with the C++ defaults: normal load 1000 N, no camber, step 1 ms,
    /// no time delay, default settling time, no terrain, no actuation and a
    /// zero slip angle. Gravity is 9.81 m/s^2, or 9.8 with `compiled_quirks`.
    pub fn new(compiled_quirks: bool) -> Self {
        Self {
            visualization: VisualizationType::Primitives,
            installed_visualization: None,
            compiled_quirks,
            gravity: if compiled_quirks { 9.8 } else { 9.81 },
            normal_load: 1000.,
            camber: 0.,
            step_size: 1e-3,
            settling: -1.,
            time_delay: 0.,
            mode: WheelRigMode::Suspend,
            terrain: WheelRigTerrain::None,
            size: TerrainPatchSize::default(),
            lin: None,
            rot: None,
            slip_angle: Rc::new(|_: f64| 0.),
            constant_slip: None,
            radius: 0.,
            terrain_height: 0.,
            terrain_offset: 0.,
            drop_speed: 0.,
            drop_disabled: false,
            lin_motor: false,
            rot_motor: false,
            released: None,
            output: false,
            initialized: false,
            steer: None,
            feedback: None,
            steer_map: None,
            steer_offset: 0.,
            steer_yaw0: 0.,
            force_reported: false,
        }
    }

    /// `SetLongSpeedFunction`: carrier speed (m/s) over time.
    pub fn set_long_speed_function(&mut self, f: RigFunction) {
        self.lin = Some(f);
    }

    /// `SetAngSpeedFunction`: wheel angular speed (rad/s) over time.
    pub fn set_ang_speed_function(&mut self, f: RigFunction) {
        self.rot = Some(f);
    }

    /// `SetSlipAngleFunction`: slip angle (rad) over time.
    pub fn set_slip_angle_function(&mut self, f: RigFunction) {
        self.slip_angle = f;
    }

    /// `SetSteeringAngleFunction`: steering angle (rad, positive to the left) over time, for a steerable suspension.
    /// The [SteeringMap] of the mechanism converts it to the coordinate of the steering actuator.
    pub fn set_steering_angle_function(&mut self, f: RigFunction) {
        self.steer = Some((SteeringInput::Angle, f));
    }

    /// `SetSteeringActuatorFunction`: coordinate of the steering actuator over time (m for a rack).
    pub fn set_steering_actuator_function(&mut self, f: RigFunction) {
        self.steer = Some((SteeringInput::Actuator, f));
    }

    /// The steering input, None as set or when the assembly cannot be steered.
    pub fn steering_input(&self) -> Option<SteeringInput> {
        self.steer.as_ref().map(|s| s.0)
    }

    /// `EnableSteeringFeedback`: correct the actuator coordinate by the integral of the steering angle error over
    /// `time_constant` seconds (0.05 by default in the C++). Only for a steering angle input. Returns false,
    /// unchanged, for a time that is not finite and positive.
    pub fn enable_steering_feedback(&mut self, enable: bool, time_constant: f64) -> bool {
        let valid = time_constant.is_finite() && time_constant > 0.;
        if valid {
            self.feedback = enable.then_some(time_constant);
        }
        valid
    }

    /// `GetSteeringMap`, None until [WheelRigModel::new] computed it for a steering angle input.
    pub fn steering_map(&self) -> Option<&SteeringMap> {
        self.steer_map.as_ref()
    }

    /// Finite settings that a mechanism can take: a positive gravity and step size, a camber below a right angle.
    fn valid_settings(&self) -> bool {
        !self.initialized
            && self.gravity.is_finite()
            && self.gravity > 0.
            && self.normal_load.is_finite()
            && self.camber.is_finite()
            && self.camber.abs() < std::f64::consts::FRAC_PI_2
            && self.step_size.is_finite()
            && self.step_size > 0.
    }

    // Whether TEST mode drives the carrier and the wheel (`m_ls_actuated`, `m_rs_actuated`).
    fn drives_carrier(&self) -> bool {
        self.lin.is_some() || self.constant_slip.is_some()
    }

    fn drives_wheel(&self) -> bool {
        self.rot.is_some() || self.constant_slip.is_some()
    }

    /// Sum of the corrections of the steering feedback, in units of the actuator coordinate.
    pub fn steering_correction(&self) -> f64 {
        self.steer_offset
    }

    /// `GetNormalLoad`, in N.
    pub fn normal_load(&self) -> f64 {
        self.normal_load
    }

    /// Coordinate of the steering actuator at `time`: zero before the delay after the drop.
    pub fn steering_motion(&self, time: f64) -> f64 {
        let Some(r) = &self.released else { return 0. };
        match (&r.steer, &self.steer_map) {
            (Some(_), _) if time < r.delay => 0.,
            (Some((SteeringInput::Actuator, f)), _) => f.value(time - r.delay),
            (Some((SteeringInput::Angle, f)), Some(map)) => {
                map.command(f.value(time - r.delay), self.steer_offset)
            }
            _ => 0.,
        }
    }

    /// The steering feedback of `Advance` over `step` seconds from `time`, for the hub yaw in rad and the actuator
    /// coordinate of the state at `time`.
    fn correct_steering(&mut self, time: f64, step: f64, yaw: f64, coordinate: f64) {
        let (Some(tau), Some((SteeringInput::Angle, f)), Some(map)) =
            (self.feedback, &self.steer, &self.steer_map)
        else {
            return;
        };
        if !self.drop_disabled || time <= self.time_delay {
            return;
        }
        let error = f.value(time - self.time_delay) - (yaw - self.steer_yaw0);
        let slope = map.angle.sample(coordinate)[1];
        if slope.abs() > 1e-6 {
            self.steer_offset += step * error / (tau * slope);
        }
    }

    /// `SetConstantLongitudinalSlip`: at initialization the carrier and wheel
    /// speed functions become the ramps of [test_rig_ramp] and
    /// [test_rig_rot_speed]. Returns false, unchanged, for a nonfinite value.
    pub fn set_constant_longitudinal_slip(&mut self, slip: f64, base_speed: f64) -> bool {
        if !slip.is_finite() || !base_speed.is_finite() {
            return false;
        }
        self.constant_slip = Some((slip, base_speed));
        true
    }

    /// `SetTimeDelay`, in s. Returns false, unchanged, for a nonfinite value.
    pub fn set_time_delay(&mut self, delay: f64) -> bool {
        delay.is_finite() && {
            self.time_delay = delay;
            true
        }
    }

    /// `SetSettlingTime`, in s; a negative value selects the default.
    pub fn set_settling_time(&mut self, time: f64) -> bool {
        time.is_finite() && {
            self.settling = time;
            true
        }
    }

    /// `SetTerrainRigid`, `SetTerrainSCM`, `SetTerrainGranular` or
    /// `SetTerrainCRM`: the terrain type and the patch size. Returns false,
    /// unchanged, for a nonfinite size.
    pub fn set_terrain(&mut self, terrain: WheelRigTerrain, size: TerrainPatchSize) -> bool {
        if ![size.length, size.width, size.depth]
            .iter()
            .all(|v| v.is_finite())
        {
            return false;
        }
        self.terrain = terrain;
        self.size = size;
        true
    }

    /// `GetSettlingTime`: the value set, or 0.5 s for CRM and granular
    /// terrain and 0 for the others.
    pub fn settling_time(&self) -> f64 {
        if self.settling >= 0. {
            return self.settling;
        }
        match self.terrain {
            WheelRigTerrain::Crm | WheelRigTerrain::Granular => 0.5,
            _ => 0.,
        }
    }

    /// `GetTimeDelay`: the input delay, increased by the drop time once the
    /// drop phase ends.
    pub fn time_delay(&self) -> f64 {
        self.time_delay
    }

    /// `OutputEnabled`.
    pub fn output_enabled(&self) -> bool {
        self.output
    }

    /// `GetMass`: normal load over gravity once initialized, else zero.
    pub fn mass(&self) -> f64 {
        if self.initialized && self.gravity > 0. {
            self.normal_load / self.gravity
        } else {
            0.
        }
    }

    /// Terrain height and lateral offset (m) of `SetTerrainLocation`.
    pub fn terrain_location(&self) -> (f64, f64) {
        (self.terrain_height, self.terrain_offset)
    }

    /// `GetSuggestedCollisionSettings`: envelope (m) and broad-phase bins.
    pub fn suggested_collision_settings(
        &self,
        granular: &TerrainParamsGranular,
    ) -> (f64, [i32; 3]) {
        if self.terrain != WheelRigTerrain::Granular {
            return (0.01, [1, 1, 1]);
        }
        let factor = 2;
        let bins = |d: f64| (0.5 * d / granular.radius).ceil() as i32 / factor;
        (
            0.05 * granular.radius,
            [bins(self.size.length), bins(self.size.width), 1],
        )
    }

    /// Patch center along X: fixed patches extend from two wheel radii
    /// behind the initial wheel location.
    pub fn patch_center_x(&self) -> f64 {
        self.size.length / 2. - 2. * self.radius
    }

    /// `PatchEndReached` for the hub position `wheel_x` (m): rigid, SCM and
    /// CRM patches end within one wheel radius of their boundary.
    pub fn patch_end_reached(&self, wheel_x: f64) -> bool {
        if !matches!(
            self.terrain,
            WheelRigTerrain::Rigid | WheelRigTerrain::Scm | WheelRigTerrain::Crm
        ) {
            return false;
        }
        let x = wheel_x - self.patch_center_x();
        x.abs() + self.radius >= self.size.length / 2.
    }

    /// `CreateMechanism` and `CreateWheelMechanism` for a wheel of mass
    /// `wheel_mass` and radius `radius` (kg, m) in an assembly of
    /// `assembly_mass` kg.
    pub fn mechanism(&self, wheel_mass: f64, assembly_mass: f64, radius: f64) -> RigMechanism {
        let inertia = 0.25 * wheel_mass * (2. / 5. * radius * radius);
        let mut m = RigMechanism {
            carrier_mass: wheel_mass,
            chassis_mass: wheel_mass,
            inertia,
            total_mass: 0.,
            load_applied: false,
            slip_pos: Vec3::new(0., 0., -0.4),
            wheel_pos: Vec3::new(0., 0.3, -0.4),
            wheel_rot: Quat::from_axis_angle(Vec3::X, -self.camber),
        };
        if self.gravity > 0. {
            m.total_mass = self.normal_load / self.gravity;
            let chassis = m.total_mass - (assembly_mass + wheel_mass);
            if chassis > wheel_mass {
                m.chassis_mass = chassis;
                m.load_applied = true;
            }
        }
        m
    }

    /// `Initialize(mode, drop_speed)` once the mechanism holds the hub at
    /// `hub_pos` (m): place the terrain 1 cm below the wheel, and in TEST
    /// mode set the drop speed (m/s, after the settling time) and the
    /// constant-slip functions. Returns false, unchanged, for a nonfinite
    /// input, a radius that is not positive or a second call.
    pub fn initialize(
        &mut self,
        mode: WheelRigMode,
        drop_speed: f64,
        hub_pos: Vec3,
        radius: f64,
    ) -> bool {
        if self.initialized
            || !drop_speed.is_finite()
            || !hub_pos.is_finite()
            || !(radius.is_finite() && radius > 0.)
        {
            return false;
        }
        self.installed_visualization = Some(self.visualization);
        self.initialized = true;
        self.mode = mode;
        self.radius = radius;
        self.drop_speed = drop_speed;
        self.terrain_offset = hub_pos.y;
        self.terrain_height = hub_pos.z - radius - 0.01;
        if mode == WheelRigMode::Test {
            if let Some((slip, base)) = self.constant_slip {
                self.lin = Some(Rc::new(move |t: f64| test_rig_ramp(base, t)));
                self.rot = Some(Rc::new(move |t: f64| {
                    test_rig_rot_speed(slip, base, radius, t)
                }));
            }
        }
        self.lin_motor = mode == WheelRigMode::Test && self.lin.is_some();
        self.rot_motor = mode == WheelRigMode::Test && self.rot.is_some();
        true
    }

    /// Whether the carrier has a speed motor (TEST mode with a carrier speed
    /// function set before [Self::initialize]), else a prismatic joint.
    pub fn carrier_actuated(&self) -> bool {
        self.lin_motor
    }

    /// Speed function (m/s) of the drop motor at `time`: the drop speed,
    /// after the settling time when there is one. `None` outside TEST mode,
    /// which has no drop motor. The function stays once the drop ends; the
    /// motor is then disabled ([Self::drop_active]).
    pub fn drop_motor_speed(&self, time: f64) -> Option<f64> {
        if self.mode != WheelRigMode::Test {
            return None;
        }
        let settling = self.settling_time();
        Some(if settling > 0. && time < settling {
            0.
        } else {
            self.drop_speed
        })
    }

    /// Whether the drop motor still holds the chassis (TEST mode before the
    /// wheel reaches the terrain).
    pub fn drop_active(&self) -> bool {
        self.mode == WheelRigMode::Test && !self.drop_disabled
    }

    // Motion functions start after the delay once the drop ends, with the
    // function and the delay of that time; before, the motors keep their
    // default zero function.
    fn released(&self, f: Option<&RigFunction>, delay: f64, time: f64) -> f64 {
        f.map_or(0., |f| delayed(f.as_ref(), delay, time))
    }

    /// Carrier motor speed (m/s) at `time`, `None` without a carrier motor.
    pub fn carrier_speed(&self, time: f64) -> Option<f64> {
        self.lin_motor.then(|| {
            self.released
                .as_ref()
                .map_or(0., |r| self.released(r.lin.as_ref(), r.delay, time))
        })
    }

    /// Wheel motor speed (rad/s) at `time`, `None` without a wheel motor.
    pub fn wheel_speed(&self, time: f64) -> Option<f64> {
        self.rot_motor.then(|| {
            self.released
                .as_ref()
                .map_or(0., |r| self.released(r.rot.as_ref(), r.delay, time))
        })
    }

    /// Slip angle (rad) imposed by the slip lock at `time`.
    pub fn slip_angle_motion(&self, time: f64) -> f64 {
        self.released
            .as_ref()
            .map_or(0., |r| self.released(Some(&r.slip_angle), r.delay, time))
    }

    /// The phase logic at the start of `Advance` at `time` (s), with the hub
    /// height `hub_z` (m) before the step. In TEST mode the drop ends once the
    /// wheel bottom reaches the terrain: the motion functions then start
    /// after the time delay counted from now, and measurements start once
    /// that time is passed. Returns `None`, unchanged, before
    /// [Self::initialize] or for a nonfinite input.
    pub fn advance(&mut self, time: f64, hub_z: f64) -> Option<RigEvents> {
        self.advance_loaded(time, hub_z, None)
    }

    /// [Self::advance] for a wheel on a suspension, whose tire reports the vertical force `load` in N: the drop goes
    /// on until the tire carries the normal load, or, while it never reported a force, to a tenth of the radius below
    /// the terrain. None for `load` selects the rule of a wheel without a suspension.
    pub fn advance_loaded(
        &mut self,
        time: f64,
        hub_z: f64,
        load: Option<f64>,
    ) -> Option<RigEvents> {
        if load.is_some_and(|f| !f.is_finite())
            || !self.initialized
            || !time.is_finite()
            || !hub_z.is_finite()
        {
            return None;
        }
        let test = self.mode == WheelRigMode::Test;
        let mut events = RigEvents {
            drop_done: false,
            output_enabled: false,
        };
        if test && !self.drop_disabled {
            let depth = self.terrain_height + self.radius - hub_z;
            let done = match load {
                None => depth > 0.,
                Some(load) => {
                    self.force_reported |= load > 0.;
                    load >= self.normal_load || !self.force_reported && depth > 0.1 * self.radius
                }
            };
            if done {
                events.drop_done = true;
                self.drop_disabled = true;
                self.time_delay += time;
                self.released = Some(Released {
                    lin: self.lin.clone().filter(|_| self.lin_motor),
                    rot: self.rot.clone().filter(|_| self.rot_motor),
                    slip_angle: self.slip_angle.clone(),
                    steer: self.steer.clone(),
                    delay: self.time_delay,
                });
            }
        }
        if test && !self.output && self.drop_disabled && time > self.time_delay {
            self.output = true;
            events.output_enabled = true;
        }
        Some(events)
    }

    /// `GetLongitudinalSlip`: (r w - v) / |v| with the horizontal hub speed
    /// v, zero below 1e-4 m/s or while measurements are off.
    pub fn longitudinal_slip(&self, hub: &HubState) -> f64 {
        if !self.output {
            return 0.;
        }
        let v = hub.lin_vel;
        let vx = (v.x * v.x + v.y * v.y).sqrt();
        if vx > 1e-4 {
            (self.radius * hub.ang_vel_local.y - vx) / vx
        } else {
            0.
        }
    }

    /// `GetSlipAngle`: atan(y.x / y.y) of the hub Y axis, zero while
    /// measurements are off.
    pub fn slip_angle(&self, hub: &HubState) -> f64 {
        if !self.output {
            return 0.;
        }
        let dir = hub.rot.rotate(Vec3::Y);
        (dir.x / dir.y).atan()
    }

    /// `GetCamberAngle`: atan(-y.z) of the hub Y axis, zero while
    /// measurements are off.
    pub fn camber_angle(&self, hub: &HubState) -> f64 {
        if !self.output {
            return 0.;
        }
        (-hub.rot.rotate(Vec3::Y).z).atan()
    }

    /// Sinkage (m): terrain height less the wheel bottom.
    pub fn sinkage(&self, hub: &HubState) -> f64 {
        self.terrain_height - (hub.pos.z - self.radius)
    }

    /// `GetDBP`: minus the carrier motor force, zero while measurements are
    /// off or without a carrier motor.
    pub fn drawbar_pull(&self, lin_motor_force: Option<f64>) -> f64 {
        match lin_motor_force {
            Some(f) if self.output => -f,
            _ => 0.,
        }
    }

    /// `GetSteeringAngle` in rad for the hub yaw of [hub_yaw], positive to the left: zero while measurements are off.
    pub fn steering_angle(&self, yaw: f64) -> f64 {
        if self.output {
            yaw - self.steer_yaw0
        } else {
            0.
        }
    }

    /// `GetOutputChannels`: name, unit and value of the 21 channels, and of a 22nd, the suspension travel, for a
    /// wheel on a suspension.
    pub fn output_channels(
        &self,
        hub: &HubState,
        out: &RigOutputs,
    ) -> Vec<(&'static str, &'static str, f64)> {
        let on = |v: f64| if self.output { v } else { 0. };
        let (f, m) = (out.wheel_force, out.wheel_moment);
        let mut channels = vec![
            ("measuring", "-", if self.output { 1. } else { 0. }),
            ("long_slip", "-", self.longitudinal_slip(hub)),
            ("slip_angle", "rad", self.slip_angle(hub)),
            ("camber_angle", "rad", self.camber_angle(hub)),
            (
                "steering_angle",
                "rad",
                out.hub_yaw.map_or(0., |yaw| self.steering_angle(yaw)),
            ),
            (
                "steering_actuator",
                "actuator",
                out.steering_actuator.unwrap_or(0.),
            ),
            ("wheel_force_x", "N", on(f.x)),
            ("wheel_force_y", "N", on(f.y)),
            ("wheel_force_z", "N", on(f.z)),
            ("wheel_moment_x", "N.m", on(m.x)),
            ("wheel_moment_y", "N.m", on(m.y)),
            ("wheel_moment_z", "N.m", on(m.z)),
            ("drawbar_pull", "N", self.drawbar_pull(out.lin_motor_force)),
            ("drive_torque", "N.m", on(out.rot_motor_load.unwrap_or(0.))),
            ("wheel_angular_speed", "rad/s", hub.ang_vel_local.y),
            ("carrier_speed", "m/s", out.carrier_speed),
            ("carrier_position", "m", out.carrier_x),
            ("hub_position_x", "m", hub.pos.x),
            ("hub_position_y", "m", hub.pos.y),
            ("hub_position_z", "m", hub.pos.z),
            ("sinkage", "m", self.sinkage(hub)),
        ];
        channels.extend(out.suspension_travel.map(|v| ("suspension_travel", "m", v)));
        channels
    }
}

/// `ChWheelTestRig::CalcHubYaw` in rad: the angle of the hub Y axis about the vertical axis of the body that carries
/// the wheel (the slip body, or the chassis with a suspension), positive to the left.
pub fn hub_yaw(mount: Quat, hub: Quat) -> f64 {
    let dir = mount.conjugate().rotate(hub.rotate(Vec3::Y));
    (-dir.x).atan2(dir.y)
}

/// `ChWheelTestRig::CalculateTerrainForce` for contact forces: the sum of
/// the force (N) and torque (N m, about the body center) on each body at
/// position `pos` (m), shifted to `point`. Absolute frame.
pub fn terrain_force_about(bodies: &[(Vec3, Vec3, Vec3)], point: Vec3) -> (Vec3, Vec3) {
    bodies
        .iter()
        .fold((Vec3::ZERO, Vec3::ZERO), |(f, m), &(pos, force, torque)| {
            (f + force, m + torque + (pos - point).cross(force))
        })
}
