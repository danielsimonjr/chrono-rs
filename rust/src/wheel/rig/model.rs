//! The multibody model of `ChWheelTestRig`: `CreateMechanism`, `CreateTerrain`, `Initialize` and `Advance` for the
//! wheel assemblies of its class VehicleWheelAssembly, on rigid, SCM, granular and CRM terrain.
use super::{
    hub_yaw, loaded_travel, steering_map, HubState, LoadedTravel, RigEvents, RigOutputs,
    TerrainParamsGranular, TerrainParamsRigid, TerrainParamsScm, WheelRigMode, WheelRigTerrain,
    WheelTestRig,
};
use crate::{
    coupled::{Coupling, Couplings},
    drive::Drive,
    fsi::FsiSystem,
    functions::forward_derivative,
    geometry::{Aabb, CollisionMesh},
    joints::Joint,
    math::{Frame, Quat, Vec3},
    mbs_yaml::vehicle::{CrmPatch, SteeringInput},
    physics::{Body, HertzMaterial, SmcMaterial, System},
    rotation::AngleSequence,
    scm::{ActiveDomain, Grid},
    shaft::{checkpoint::Train, MotorFunction, MotorMode, SetpointState, Shaft},
    soil::Soil,
    terrain::{DiscMethod, GranularMaterial, GranularTerrain, Terrain, MAX_GRANULAR_PARTICLES},
    vehicle_cosim::TerrainForce,
    vehicle_models::wrapper::{VehiclePart, VehicleShapes},
    wheel::TireVisual,
    wheel::{HandlingModel, RigidTire, Side, TMeasyModel, WheelSpec},
    wheeled::SuspensionSpec,
};

/// Wheel centre without a suspension and mounting point of a suspension on the chassis, in m.
// Match CreateMechanism's 3 * dim. Rounding the offset to 0.3 moves
// the whole CRM grid by one ulp before several hundred SPH substeps.
pub(super) const WHEEL_AT: Vec3 = Vec3::new(0., 3. * 0.1, -4. * 0.1);
const MOUNT_AT: Vec3 = Vec3::new(0., 0., -0.4);
/// Largest speed in m/s at which a motor corrects its position, the default of a ChSystem.
const RECOVERY_SPEED: f64 = 0.6;
/// Newton iterations and update norm of `DoAssembly(POSITION)`.
const ASSEMBLY_ITERATIONS: usize = 6;
const ASSEMBLY_TOLERANCE: f64 = 1e-6;
/// Most multibody substeps of one [WheelRigModel::advance].
const MAX_SUBSTEPS: u32 = 4096;
/// Height in m of the road under the tire while there is no terrain.
const NO_ROAD: f64 = -1e6;
/// Inertia of the two shafts of the wheel motor, in kg m^2.
const SHAFT_INERTIA: f64 = 0.1;
/// Elastic stiffness in Pa/m and damping in Pa s/m of the SCM soil.
const SCM_ELASTIC: f64 = 2e8;
const SCM_DAMPING: f64 = 3e4;

/// The tire of a [WheelAssembly]. A force element tire rolls on rigid terrain only.
#[derive(Clone, Debug)]
pub enum WheelRigTire {
    TMeasy(TMeasyModel),
    Handling(HandlingModel),
    Rigid(RigidTire, Option<CollisionMesh>),
}

/// `ChWheelTestRig::WheelAssembly` as the constructors of `ChWheelTestRig` fill it (VehicleWheelAssembly): a wheel with
/// its tire, alone or on the left spindle of a suspension.
#[derive(Clone, Debug)]
pub struct WheelAssembly {
    pub wheel: WheelSpec,
    pub tire: WheelRigTire,
    /// JSON visualization width, side mesh names and rigid contact mesh.
    /// For a manually constructed tire, None uses its physical dimensions.
    pub tire_visual: Option<TireVisual>,
    pub suspension: Option<SuspensionSpec>,
    /// Take `ChSuspension::GetMass` as compiled (`Axle::compiled_mass`).
    pub compiled_quirks: bool,
}

impl WheelAssembly {
    /// `ReadWheelJSON`, `ReadTireJSON` and `ReadSuspensionJSON` of the texts of the vehicle files. `mesh` gives the text
    /// of the OBJ file that a rigid tire names, relative to the vehicle data folder. None for a file that is not valid or not
    /// of a supported type.
    pub fn from_json(
        wheel: &str,
        tire: &str,
        suspension: Option<&str>,
        mesh: impl FnOnce(&str) -> Option<String>,
        compiled_quirks: bool,
    ) -> Option<Self> {
        let tire_visual = TireVisual::from_json(tire);
        let tire = if let Some(model) = TMeasyModel::from_json(tire) {
            WheelRigTire::TMeasy(model)
        } else if let Some(model) = HandlingModel::from_json(tire) {
            WheelRigTire::Handling(model)
        } else {
            let (mut tire, mesh) = RigidTire::from_json(tire, mesh)?;
            tire.compiled_quirks = compiled_quirks;
            WheelRigTire::Rigid(tire, mesh)
        };
        let suspension = match suspension {
            None => None,
            Some(text) => {
                let spec = SuspensionSpec::from_json(text)?;
                Some(if compiled_quirks {
                    spec.with_compiled_quirks()
                } else {
                    spec
                })
            }
        };
        Some(Self {
            wheel: WheelSpec::from_json(wheel)?,
            tire,
            tire_visual,
            suspension,
            compiled_quirks,
        })
    }

    fn visual_tire(&self) -> TireVisual {
        self.tire_visual.clone().unwrap_or_else(|| {
            let (radius, width) = match &self.tire {
                WheelRigTire::TMeasy(t) => (t.design.radius, t.design.width),
                WheelRigTire::Handling(t) => (t.radius(), t.width()),
                WheelRigTire::Rigid(t, _) => (t.radius, t.width),
            };
            TireVisual {
                radius,
                width,
                meshes: None,
                contact_mesh: None,
            }
        })
    }

    /// `HasSuspension`.
    pub fn has_suspension(&self) -> bool {
        self.suspension.is_some()
    }

    /// Whether the assembly has a steering actuator: a suspension that takes tie rods.
    pub fn is_steerable(&self) -> bool {
        self.suspension
            .as_ref()
            .is_some_and(SuspensionSpec::steerable)
    }

    fn mount(&self, world: &mut System, spindle: usize) -> Option<usize> {
        let id = world.add_wheel(spindle, self.wheel, 0., None)?;
        match self.tire.clone() {
            WheelRigTire::TMeasy(t) => world.fit_tmeasy(id, t)?,
            WheelRigTire::Handling(t) => world.fit_handling(id, t, Side::Left)?,
            WheelRigTire::Rigid(t, mesh) => return world.fit_rigid(id, t, mesh).map(|()| id),
        }
        world.set_tire_force_lag(id, true).then_some(id)
    }
}

/// The parameters of the terrain types that [WheelRigModel::new] builds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WheelRigSoil {
    /// `SetTerrainRigid`.
    Rigid(TerrainParamsRigid),
    /// `SetTerrainSCM`, for a rigid tire.
    Scm(TerrainParamsScm),
    /// `SetTerrainGranular`, for a rigid tire and at most [MAX_GRANULAR_PARTICLES] spheres.
    Granular(TerrainParamsGranular),
}

/// `ChWheelTestRig::SteeringActuator`: the motor that steers the wheel. Its coordinate is zero as installed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SteeringActuator {
    /// `SteeringActuatorLinear` (ChLinkMotorLinearPosition): `body` slides along `axis` of `base`, in m.
    Linear {
        joint: usize,
        base: usize,
        body: usize,
        axis: Vec3,
        rest: f64,
    },
    /// `SteeringActuatorRotational` (ChLinkMotorRotationAngle): a [Drive::angular_steering], in rad.
    Rotational { joint: usize },
}

fn along(world: &System, [base, body]: [usize; 2], axis: Vec3) -> Option<f64> {
    let (base, body) = (world.body(base)?, world.body(body)?);
    Some(base.point_to_local(body.position).dot(axis))
}

impl SteeringActuator {
    /// Slide `body` along the world `axis` of `base` with a prismatic guide, as the steering rack of the rig. None,
    /// with the system unchanged, for bodies or an axis that cannot be joined.
    pub fn linear(world: &mut System, base: usize, body: usize, axis: Vec3) -> Option<Self> {
        let at = world.body(body)?.position;
        let guide = Joint::prismatic(base, body, at, axis, world.bodies())?;
        let law = MotorFunction::Setpoint(SetpointState {
            clock: world.time(),
            ..SetpointState::default()
        });
        let bodies = world.bodies();
        let motor = Drive::linear_position(base, body, at, axis, law, RECOVERY_SPEED, bodies)?;
        let axis = world.body(base)?.direction_to_local(axis.normalized());
        let rest = along(world, [base, body], axis)?;
        world.joints.extend([guide, Joint::Drive(motor)]);
        Some(Self::Linear {
            joint: world.joints.len() - 1,
            base,
            body,
            axis,
            rest,
        })
    }

    /// Turn `body` about the world `axis` of `base` with a revolute joint at `at`, by at most `range` rad.
    /// None, with the system unchanged, for bodies, an axis or a range that [Drive::angular_steering] refuses.
    pub fn rotational(
        world: &mut System,
        base: usize,
        body: usize,
        at: Vec3,
        axis: Vec3,
        range: f64,
    ) -> Option<Self> {
        let hinge = Joint::revolute(base, body, at, axis, world.bodies())?;
        let motor = Drive::angular_steering(base, body, axis, range, world.bodies())?;
        world.joints.extend([hinge, Joint::Drive(motor)]);
        Some(Self::Rotational {
            joint: world.joints.len() - 1,
        })
    }

    /// `GetCoordinate`, in m or rad.
    pub fn coordinate(&self, world: &System) -> Option<f64> {
        match *self {
            Self::Linear {
                base,
                body,
                axis,
                rest,
                ..
            } => Some(along(world, [base, body], axis)? - rest),
            Self::Rotational { joint } => match world.joints.get(joint)? {
                Joint::Drive(d) => Some(d.steering_state(world.bodies())?.displacement),
                _ => None,
            },
        }
    }

    /// `SetFunction` for the next step, which starts at the time of the system: the `value` and the `rate` of the
    /// function at that time. The step corrects toward `held`, the value of the last update of the motor. False, with
    /// the system unchanged, for a value that is not finite or a system without the motor.
    pub fn command(&self, world: &mut System, value: f64, rate: f64, held: f64) -> bool {
        let (Self::Linear { joint, .. } | Self::Rotational { joint }) = *self;
        let clock = world.time();
        let Some(Joint::Drive(drive)) = world.joints.get_mut(joint) else {
            return false;
        };
        let state = SetpointState {
            value,
            rate,
            clock,
            last_x: clock,
            updated: Some(held),
        };
        drive.set_setpoint(state)
    }
}

/// Bodies, joints and motors of [WheelRigModel], as indices into its system and its shafts.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Parts {
    ground: usize,
    carrier: usize,
    chassis: usize,
    slip: Option<usize>,
    hub: usize,
    wheel: usize,
    lin_motor: Option<usize>,
    drop_motor: Option<usize>,
    travel_motor: Option<usize>,
    slip_lock: Option<usize>,
    rot_motor: Option<usize>,
    actuator: Option<SteeringActuator>,
}

/// `ChWheelTestRig`: a wheel or a wheel on a suspension, held by a carrier that moves along +X over a terrain patch.
///
/// The ground is body 0 of the rig, the carrier slides on it along X and the chassis on the carrier along Z. The
/// chassis holds the wheel through the slip body, or the suspension. Each substep has the order of the C++: the tire
/// loads of the substep before act on the hub, the speed motors follow their functions at the start of the substep and
/// the position motors correct toward the function at the last update. Use [Self::new_crm] for CRM. Terrain type
/// NONE, which `Advance` dereferences as a null pointer, is refused.
#[derive(Clone, Debug)]
pub struct WheelRigModel {
    rig: WheelTestRig,
    world: System,
    train: Train,
    couplings: Couplings,
    parts: Parts,
    assembly_visuals: Option<VehicleShapes>,
    hub_offset: f64,
    loaded: Option<LoadedTravel>,
    // Slip angle and actuator function at the last update of the links.
    slip_held: [f64; 2],
    steer_held: f64,
    force: TerrainForce,
    granular: Option<GranularTerrain>,
    crm: Option<Box<Crm>>,
}

#[derive(Clone, Debug)]
struct Crm {
    fsi: FsiSystem,
    bounds: Aabb,
}

fn position(world: &System, id: usize) -> Option<Vec3> {
    Some(world.body(id)?.position)
}

/// `ChSystem::DoAssembly(POSITION)`: move the bodies, weighted by their masses, until every joint and motor holds.
/// Returns whether an update fell below [ASSEMBLY_TOLERANCE] within [ASSEMBLY_ITERATIONS]; if not, the system holds the
/// result of the last iteration (`NOT_CONVERGED`). None, with the system unchanged, when an iteration fails.
fn assemble_positions(world: &mut System) -> Option<bool> {
    let mut bodies = world.bodies().to_vec();
    let velocities: Vec<_> = bodies
        .iter()
        .map(|b| (b.velocity, b.angular_velocity))
        .collect();
    let mut converged = false;
    for _ in 0..ASSEMBLY_ITERATIONS {
        for b in &mut bodies {
            (b.velocity, b.angular_velocity) = (Vec3::ZERO, Vec3::ZERO);
        }
        let previous = bodies.clone();
        // Over one second the velocities are the displacements.
        crate::joints::project_positions(&world.joints, &previous, &mut bodies).ok()?;
        let largest = bodies
            .iter()
            .filter(|b| !b.fixed)
            .map(|b| b.velocity.norm().max(b.angular_velocity.norm()))
            .fold(0., f64::max);
        if !largest.is_finite() {
            return None;
        }
        converged = largest < ASSEMBLY_TOLERANCE;
        if converged {
            break;
        }
    }
    for (id, (mut body, (v, w))) in bodies.into_iter().zip(velocities).enumerate() {
        (body.velocity, body.angular_velocity) = (v, w);
        body.validate().ok()?;
        *world.body_mut(id)? = body;
    }
    Some(converged)
}

impl WheelRigModel {
    /// The constructor and `Initialize(mode, drop_speed)`: build the mechanism and the terrain patch in `world`, which
    /// gives the contact method and the solver and must hold no body. The settings, functions and the terrain size are
    /// those of `rig`, whose terrain type must be the one of `soil`; the rig must not be initialized. The drop speed is
    /// in m/s. A wheel on a suspension goes to the travel at which the suspension carries the normal load
    /// ([loaded_travel]); a steering angle input computes the [super::SteeringMap]. A steering input without a steerable
    /// suspension or outside TEST mode is dropped, as in the C++. None for invalid input, an assembly that fails, a
    /// tire that the terrain does not take and a terrain that cannot be built.
    pub fn new(
        world: System,
        rig: WheelTestRig,
        assembly: &WheelAssembly,
        soil: WheelRigSoil,
        mode: WheelRigMode,
        drop_speed: f64,
    ) -> Option<Self> {
        let kind = match soil {
            WheelRigSoil::Rigid(_) => WheelRigTerrain::Rigid,
            WheelRigSoil::Scm(_) => WheelRigTerrain::Scm,
            WheelRigSoil::Granular(_) => WheelRigTerrain::Granular,
        };
        let mut model = Self::assemble(world, rig, assembly, kind, mode, drop_speed)?;
        model.lay_terrain(soil)?;
        Some(model)
    }

    fn assemble(
        mut world: System,
        mut rig: WheelTestRig,
        assembly: &WheelAssembly,
        kind: WheelRigTerrain,
        mode: WheelRigMode,
        drop_speed: f64,
    ) -> Option<Self> {
        let rigid = matches!(assembly.tire, WheelRigTire::Rigid(..));
        if !world.bodies().is_empty() || rig.terrain != kind || !rig.valid_settings() {
            return None;
        }
        if kind != WheelRigTerrain::Rigid && !rigid {
            return None;
        }
        world.gravity = Vec3::new(0., 0., -rig.gravity);
        *world.wheel_terrain_mut() = Terrain::flat(NO_ROAD, 0.8)?;
        let (mut train, mut couplings) = (Train::default(), Couplings::default());
        let test = mode == WheelRigMode::Test;

        let mut ground = Body::new(1., Vec3::ZERO).ok()?;
        ground.fixed = true;
        let ground = world.add_body(ground);
        let carrier = world.add_body(Body::new(1., Vec3::ZERO).ok()?);
        let chassis = world.add_body(Body::new(1., Vec3::ZERO).ok()?);
        let guide = Joint::prismatic(ground, carrier, Vec3::ZERO, Vec3::X, world.bodies())?;
        world.joints.push(guide);
        let speed_motor = |world: &mut System, a, b, axis| {
            let drive =
                Drive::linear_tracked(a, b, Vec3::ZERO, axis, 0., RECOVERY_SPEED, world.bodies())?;
            world.joints.push(Joint::Drive(drive));
            Some(world.joints.len() - 1)
        };
        let lin_motor = match test && rig.drives_carrier() {
            true => Some(speed_motor(&mut world, ground, carrier, Vec3::X)?),
            false => None,
        };
        let slide = Joint::prismatic(chassis, carrier, Vec3::ZERO, Vec3::Z, world.bodies())?;
        world.joints.push(slide);
        let drop_motor = match test {
            true => Some(speed_motor(&mut world, chassis, carrier, Vec3::Z)?),
            false => None,
        };
        let mut parts = Parts {
            ground,
            carrier,
            chassis,
            slip: None,
            hub: 0,
            wheel: 0,
            lin_motor,
            drop_motor,
            travel_motor: None,
            slip_lock: None,
            rot_motor: None,
            actuator: None,
        };
        // As in VehicleWheelAssembly::Initialize, bind suspension shapes at
        // installation, before the rig settles or samples the steering map.
        let vis = rig.visualization;
        let mut visuals = Some(VehicleShapes::default());
        let wheel_mass = assembly.wheel.mass;
        let mut assembly_mass = 0.;
        let frame = Frame::new(WHEEL_AT, Quat::from_axis_angle(Vec3::X, -rig.camber));
        if let Some(suspension) = &assembly.suspension {
            let rack = match assembly.is_steerable() {
                true => {
                    let rack = world.add_body(Body::new(1., MOUNT_AT).ok()?);
                    let actuator = SteeringActuator::linear(&mut world, chassis, rack, Vec3::Y)?;
                    parts.actuator = Some(actuator);
                    Some(rack)
                }
                false => None,
            };
            let axle = suspension.install(
                &mut world,
                &mut train,
                &mut couplings,
                chassis,
                MOUNT_AT,
                [0.; 2],
                rack,
            )?;
            assembly_mass += match assembly.compiled_quirks {
                true => axle.compiled_mass(&world)?,
                false => axle.mass(&world)?,
            };
            visuals = visuals.and_then(|mut out| {
                let frame = Frame::new(MOUNT_AT, Quat::IDENTITY);
                let shapes = suspension.visual_shapes(
                    &world,
                    &axle,
                    frame,
                    vis != super::VisualizationType::None,
                    assembly.compiled_quirks,
                )?;
                out.add_suspension(VehiclePart::Suspension, shapes)?;
                Some(out)
            });
            let [left, right] = axle.spindles();
            if axle.is_independent() {
                let at = Frame::new(position(&world, right)?, Quat::IDENTITY);
                let vertical = [false, false, true, false, false, false];
                let lock = Joint::mate(right, chassis, at, at, vertical, world.bodies())?;
                world.joints.push(lock);
            }
            parts.hub = left;
        } else {
            let mut hub = Body::new(1., WHEEL_AT).ok()?;
            hub.orientation = frame.rotation;
            hub.fixed = mode == WheelRigMode::Suspend;
            parts.hub = world.add_body(hub);
            parts.slip = Some(world.add_body(Body::new(1., MOUNT_AT).ok()?));
        }
        let hub_mass = world.body(parts.hub)?.mass();
        parts.wheel = assembly.mount(&mut world, parts.hub)?;
        // The rim receives NONE even when the tire or suspension is visible.
        if vis != super::VisualizationType::None {
            visuals = visuals.and_then(|mut out| {
                out.add_tire(parts.hub, &assembly.visual_tire(), vis)?;
                Some(out)
            });
        }
        // The wheel and the tire. The spindle of a wheel without a suspension has no mass of its own.
        let mounted = world.body(parts.hub)?.mass() - hub_mass;
        assembly_mass += mounted;
        if parts.slip.is_some() {
            let hub = world.body_mut(parts.hub)?;
            hub.set_mass(mounted).then_some(())?;
            hub.inertia = hub.inertia - Vec3::new(1., 1., 1.) + Vec3::new(0.01, 0.02, 0.01);
        }
        let radius = world.tire_radius(parts.wheel)?;
        let mut plan = rig.mechanism(wheel_mass, assembly_mass, radius);
        if parts.slip.is_none() {
            // A suspension takes the place of the slip body in the total mass.
            if let Some(SteeringActuator::Linear { body, .. }) = parts.actuator {
                assembly_mass += wheel_mass;
                weigh(&mut world, body, wheel_mass, plan.inertia)?;
            }
            plan = rig.mechanism(wheel_mass, assembly_mass - wheel_mass, radius);
        }
        weigh(&mut world, carrier, plan.carrier_mass, plan.inertia)?;
        weigh(&mut world, chassis, plan.chassis_mass, plan.inertia)?;

        if let Some(slip) = parts.slip {
            weigh(&mut world, slip, wheel_mass, plan.inertia)?;
            let at = Frame::new(WHEEL_AT, Quat::IDENTITY);
            let rest = [MotorFunction::Constant(0.); 3];
            let lock = Joint::motion_imposed(
                chassis,
                slip,
                at,
                at,
                rest,
                rest,
                AngleSequence::CardanXyz,
                world.bodies(),
            )?;
            world.joints.push(lock);
            parts.slip_lock = Some(world.joints.len() - 1);
            let turn = -std::f64::consts::FRAC_PI_2 - rig.camber;
            let at = Frame::new(WHEEL_AT, Quat::from_axis_angle(Vec3::X, turn));
            let axle = Joint::lock_revolute(parts.hub, slip, at, world.bodies())?;
            world.joints.push(axle);
        } else if test {
            let at = position(&world, parts.hub)?;
            let hold = MotorFunction::Setpoint(SetpointState::default());
            let bodies = world.bodies();
            let drive = Drive::linear_position(
                chassis,
                parts.hub,
                at,
                Vec3::Z,
                hold,
                RECOVERY_SPEED,
                bodies,
            )?;
            world.joints.push(Joint::Drive(drive));
            parts.travel_motor = Some(world.joints.len() - 1);
        }
        let height = |w: &System| Some(position(w, parts.hub)?.z - position(w, chassis)?.z);
        let hub_offset = height(&world)?;
        if test && rig.drives_wheel() {
            let shaft = Shaft {
                inertia: SHAFT_INERTIA,
                angle: 0.,
                speed: 0.,
                torque: 0.,
                fixed: false,
            };
            let first = train.shafts.len();
            train.shafts.extend([shaft, shaft]);
            let axis = Vec3::new(0., -1., 0.);
            for (i, body) in [chassis, parts.hub].into_iter().enumerate() {
                let shaft = first + i;
                couplings.add(Coupling::Rotation { shaft, body, axis }, &world, &train)?;
            }
            let zero = MotorFunction::Constant(0.);
            parts.rot_motor =
                Some(train.add_driven_motor(first, first + 1, MotorMode::Speed, zero)?);
        }
        if !test || parts.actuator.is_none() {
            rig.steer = None;
        }

        let mut model = Self {
            rig,
            world,
            train,
            couplings,
            parts,
            assembly_visuals: visuals,
            hub_offset,
            loaded: None,
            slip_held: [0.; 2],
            steer_held: 0.,
            force: TerrainForce::default(),
            granular: None,
            crm: None,
        };
        model.settle()?;
        let hub = position(&model.world, parts.hub)?;
        model
            .rig
            .initialize(mode, drop_speed, hub, radius)
            .then_some(())?;
        Some(model)
    }

    /// `ComputeLoadedTravel` and `ComputeSteeringMap`.
    fn settle(&mut self) -> Option<()> {
        if let Some(motor) = self.parts.travel_motor {
            let mut world = self.world.clone();
            let found = loaded_travel(self.rig.normal_load, |travel| {
                let mut trial = world.clone();
                self.hold_travel(&mut trial, travel)?;
                assemble_positions(&mut trial).filter(|&converged| converged)?;
                let force = self.static_reaction(&trial, motor)?;
                world = trial;
                Some(force)
            });
            // The rig keeps the design configuration when that one fails.
            if let Some(found) = found {
                self.world = world;
                self.loaded = Some(found);
            }
        }
        let yaw = self.yaw()?;
        self.rig.steer_yaw0 = yaw;
        if let (Some(actuator), Some(SteeringInput::Angle)) =
            (self.parts.actuator, self.rig.steering_input())
        {
            let start = &mut self.world;
            assemble_positions(start)?;
            let start = self.world.clone();
            let mut world = start.clone();
            // The first call is at the design configuration, the second one probes the ratio of the steering: only the
            // sweep after them ends where the assembly does not converge.
            let mut calls = 0;
            let map = steering_map(|coordinate, restart| {
                let mut trial = if restart {
                    start.clone()
                } else {
                    world.clone()
                };
                let mut moved = actuator.command(&mut trial, coordinate, 0., coordinate);
                if calls > 0 && moved {
                    let converged = assemble_positions(&mut trial);
                    moved = converged.is_some_and(|c| c || calls == 1);
                }
                calls += 1;
                world = trial;
                moved.then(|| self.yaw_of(&world)).flatten()
            });
            self.rig.steer_yaw0 = self.yaw()?;
            if map.is_none() {
                // The actuator does not steer the wheel.
                self.rig.steer = None;
            }
            self.rig.steer_map = map;
        }
        Some(())
    }

    fn hold_travel(&self, world: &mut System, travel: f64) -> Option<()> {
        let joint = world.joints.get_mut(self.parts.travel_motor?)?;
        let Joint::Drive(drive) = joint else {
            return None;
        };
        let state = SetpointState {
            value: travel,
            updated: Some(travel),
            ..SetpointState::default()
        };
        drive.set_setpoint(state).then_some(())
    }

    /// Force in N of a motor in the static configuration of `world`: the multiplier of a step from rest, whose
    /// equations at the start of the step are those of `DoAssembly(ACCELERATION)`.
    fn static_reaction(&self, world: &System, motor: usize) -> Option<f64> {
        let (mut trial, mut train, mut couplings) =
            (world.clone(), self.train.clone(), self.couplings.clone());
        trial
            .set_max_penetration_recovery_speed(Some(0.))
            .then_some(())?;
        couplings
            .step(&mut trial, &mut train, self.rig.step_size)
            .ok()?;
        trial.drive_reaction(motor)
    }

    fn lay_terrain(&mut self, soil: WheelRigSoil) -> Option<()> {
        let (height, offset) = self.rig.terrain_location();
        let at = Vec3::new(self.rig.patch_center_x(), offset, height);
        let frame = Frame::new(at, Quat::IDENTITY);
        let size = self.rig.size;
        match soil {
            WheelRigSoil::Rigid(p) => {
                let mut terrain = Terrain::default();
                let mu = f64::from(p.mu);
                terrain.add_box_patch(frame, size.length, size.width, 0.1, None, mu)?;
                terrain.initialize(&mut self.world).then_some(())?;
                let patch = self.world.bodies().len() - 1;
                let body = self.world.body_mut(patch)?;
                body.material.friction = Some(mu);
                body.material.restitution = Some(f64::from(p.cr));
                body.hertz_material.young = f64::from(p.young);
                body.validate().ok()?;
                *self.world.wheel_terrain_mut() = terrain;
            }
            WheelRigSoil::Granular(p) => self.lay_granular(p)?,
            WheelRigSoil::Scm(p) => {
                let soil = Soil {
                    k_phi: p.k_phi,
                    k_c: p.k_c,
                    n: p.n,
                    cohesion: p.cohesion,
                    friction_deg: p.friction_deg,
                    janosi: p.janosi,
                    elastic: SCM_ELASTIC,
                    damping: SCM_DAMPING,
                };
                let mut grid = Grid::centered(size.length, size.width, p.grid_spacing, soil)?
                    .with_reference_frame(frame)?;
                grid.add_body(self.parts.hub, self.soil_mesh()?, None)?;
                let hub = position(&self.world, self.parts.hub)?;
                let side = 2. * self.rig.radius;
                let domain = ActiveDomain {
                    body: self.parts.chassis,
                    center: self.world.body(self.parts.chassis)?.point_to_local(hub),
                    dimensions: Vec3::new(side, 1., side),
                };
                grid.add_active_domain(domain).then_some(())?;
                self.world.set_scm(Some(grid)).then_some(())?;
            }
        }
        Some(())
    }

    /// SetTerrainCRM and Initialize with a rigid mesh tire on a Cartesian
    /// continuum patch. The rig supplies the patch size and location. The
    /// SPH and multibody solvers retain their own substep sizes.
    pub fn new_crm(
        world: System,
        rig: WheelTestRig,
        assembly: &WheelAssembly,
        patch: &CrmPatch,
        mode: WheelRigMode,
        drop_speed: f64,
    ) -> Option<Self> {
        use crate::mbs_yaml::sph::{BoxDomain, Domain, Problem as Physics, SphDescription};
        use crate::sph::{
            problem::{BodyMesh, Problem, RigidBody},
            run::Config,
        };
        let WheelRigTire::Rigid(_, Some(mesh)) = &assembly.tire else {
            return None;
        };
        let mut model =
            Self::assemble(world, rig, assembly, WheelRigTerrain::Crm, mode, drop_speed)?;
        let rig = &mut model.rig;
        let size = rig.size;
        if ![size.length, size.width, size.depth]
            .iter()
            .all(|x| *x > 0.)
            || !patch.step.is_finite()
        {
            return None;
        }
        // Keep the lowest tire surface out of the kernel during settling.
        let gap = (2. * patch.sph.d0_multiplier * patch.sph.initial_spacing).max(0.01);
        let hub = model.parts.hub;
        rig.terrain_height = position(&model.world, hub)?.z - rig.radius - gap;
        let (height, offset) = rig.terrain_location();
        let domain = BoxDomain {
            dimensions: Vec3::new(size.length, size.width, size.depth),
            origin: Vec3::new(rig.patch_center_x(), offset, height - size.depth),
            wall_code: patch.sides,
        };
        let step = if patch.step > 0. {
            patch.step
        } else {
            rig.step_size
        };
        let d = SphDescription {
            physics_problem: Physics::Crm,
            gravity: model.world.gravity,
            time_step: step,
            sph: patch.sph,
            soil_props: patch.soil,
            fluid_domain: Some(Domain::Box(domain)),
            depth_based_pressure: patch.depth_based_pressure,
            zero_height: Some(height),
            ..Default::default()
        };
        let (mut problem, props) = Problem::from_coupled_description(&d).ok()?;
        problem.set_compiled_quirks(rig.compiled_quirks);
        let config = Config::from_description(&d, &props).ok()?;
        // VehicleWheelAssembly::AddFSIBodies uses the tire contact mesh
        // at identity on the spindle and disables embedded particle removal.
        problem.add_body_mesh(
            0,
            BodyMesh::new(
                mesh.vertices(),
                mesh.faces(),
                Vec3::ZERO,
                1.,
                Frame::IDENTITY,
            )?,
        );
        let bodies = [RigidBody {
            id: hub,
            shapes: Vec::new(),
            check_embedded: false,
        }];
        let mut fsi = problem
            .build_fsi(&mut model.world, &bodies, &props, config, step)
            .ok()?
            .fsi;
        fsi.set_step_size_mbd(rig.step_size).then_some(())?;
        fsi.set_compiled_quirks(rig.compiled_quirks);
        fsi.fluid_mut().set_compiled_quirks(rig.compiled_quirks);
        if mode == WheelRigMode::Test && rig.settling_time() > 0. {
            fsi.fluid_mut()
                .set_free_flow_duration(rig.settling_time())
                .then_some(())?;
        }
        // ChFsiProblemSPH keeps the box of the initial SPH particles,
        // excluding container and spindle markers.
        let fluid = fsi.fluid();
        let mut bounds = Aabb::default();
        for &point in &fluid.state().position[..fluid.num_fluid()] {
            bounds.include(point);
        }
        model.crm = Some(Box::new(Crm { fsi, bounds }));
        Some(model)
    }

    /// The coupled CRM patch, including the single FSI spindle at index zero.
    pub fn crm_patch(&self) -> Option<&FsiSystem> {
        Some(&self.crm.as_ref()?.fsi)
    }

    /// SetWheelActiveDomain in spindle coordinates (m). The entire patch
    /// remains active during the rig's initial free-flow interval.
    pub fn set_wheel_active_domain(&mut self, bounds: Aabb) -> bool {
        self.crm.as_mut().is_some_and(|patch| {
            patch
                .fsi
                .fluid_mut()
                .set_active_domain_body(0, bounds.min, bounds.max)
        })
    }

    /// GetTerrainSPHBoundingBox in world axes (m), before settling.
    pub fn terrain_sph_bounds(&self) -> Option<Aabb> {
        Some(self.crm.as_ref()?.bounds)
    }

    /// `CreateTerrainGranular` centers the container on X=0, unlike a rigid patch.
    fn lay_granular(&mut self, p: TerrainParamsGranular) -> Option<()> {
        let size = self.rig.size;
        let (height, offset) = self.rig.terrain_location();
        let diameter = 2. * p.radius;
        let layers = (size.depth / diameter).floor() + 1.;
        if !(1.0..=MAX_GRANULAR_PARTICLES as f64).contains(&layers)
            || p.friction < 0.
            || p.cohesion < 0.
            || !p.young.is_finite()
            || p.young <= 0.
        {
            return None;
        }
        let center = Vec3::new(0., offset, height - layers * diameter);
        let cohesion = std::f64::consts::PI * p.radius * p.radius * p.cohesion;
        let mut terrain = GranularTerrain::new(&mut self.world);
        terrain.set_compiled_quirks(self.rig.compiled_quirks);
        let mut material = GranularMaterial {
            friction: p.friction as f32,
            restitution: 0.,
            ..GranularMaterial::default()
        };
        if self.world.smc().is_some() {
            material.hertz = HertzMaterial {
                young: f64::from(p.young as f32),
                poisson: f64::from(0.3f32),
            };
            material.smc = SmcMaterial {
                kn: 1e6,
                gn: 60.,
                kt: 4e5,
                gt: 40.,
                adhesion: f64::from(cohesion as f32),
                ..SmcMaterial::default()
            };
        } else {
            // ChWheelTestRig uses a fixed 1 ms estimate for the NSC impulse.
            material.cohesion_impulse = f64::from((cohesion * 1e-3) as f32);
            terrain
                .set_collision_envelope(0.05 * p.radius)
                .then_some(())?;
        }
        terrain
            .set_contact_material(&mut self.world, material)
            .then_some(())?;
        terrain
            .initialize(
                &mut self.world,
                center,
                size.length,
                size.width,
                layers as u32,
                p.radius,
                p.density,
                Vec3::ZERO,
            )
            .then_some(())?;
        terrain
            .set_moving_patch(
                &self.world,
                self.parts.hub,
                2. * self.rig.radius,
                0.5 * self.rig.radius,
                Vec3::new(0., 0., -2.),
            )
            .then_some(())?;
        self.granular = Some(terrain);
        Some(())
    }

    /// Moving granular patch, with particle indices in [Self::system].
    pub fn granular_patch(&self) -> Option<&GranularTerrain> {
        self.granular.as_ref()
    }

    /// The contact mesh of a rigid tire as the soil rays of Bullet meet it. None for a cylinder, which the grid takes
    /// from the body.
    fn soil_mesh(&self) -> Option<Option<crate::scm::Mesh>> {
        let hub = self.world.body(self.parts.hub)?;
        let Some(mesh) = &hub.mesh else {
            return Some(None);
        };
        let place = hub.frame().inverse() * hub.collision_frame();
        let corners = mesh.vertices().iter().map(|&v| place.transform_point(v));
        // An SMC system gives its collision models no envelope.
        let envelope = match self.world.nsc() {
            Some(_) => hub.collision_envelope,
            None => 0.,
        };
        let faces = mesh.faces().to_vec();
        let mesh =
            crate::scm::Mesh::rounded(corners.collect(), faces, hub.mesh_sweep_radius, envelope)?;
        Some(Some(mesh))
    }

    /// `Advance(step)`: the phase logic and the steering feedback at the present time, then substeps of at most the
    /// multibody step size over `step` seconds. None, with the model unchanged, for a step that is not positive and
    /// finite or takes more than 4096 substeps, and when a substep fails.
    pub fn advance(&mut self, step: f64) -> Option<RigEvents> {
        let size = self.rig.step_size;
        if !(step.is_finite() && step > 0. && step / size <= f64::from(MAX_SUBSTEPS)) {
            return None;
        }
        let mut next = self.clone();
        let time = next.world.time();
        let hub = position(&next.world, next.parts.hub)?;
        let load = next.parts.travel_motor.map(|_| next.force.force.z);
        let events = next.rig.advance_loaded(time, hub.z, load)?;
        if events.drop_done {
            let motors = [next.parts.drop_motor, next.parts.travel_motor];
            for motor in motors.into_iter().flatten() {
                next.world.remove_joint(motor).then_some(())?;
            }
        }
        if let Some(coordinate) = next.steering_coordinate() {
            let yaw = next.yaw()?;
            next.rig.correct_steering(time, step, yaw, coordinate);
        }
        if let Some(mut crm) = next.crm.take() {
            let mut staged = crm.fsi.begin_step(&next.world, step).ok()?;
            // The staged world holds the FSI forces. Keep the train and motor
            // histories on the same trial rig until both phases succeed.
            let mut solve = |world: &mut System, h| {
                std::mem::swap(&mut next.world, world);
                let result = next.substep(h);
                std::mem::swap(&mut next.world, world);
                result.ok_or(crate::fsi::Error::InvalidInput)
            };
            while staged.advance_with(&mut solve).ok()? {}
            staged.finish(&mut crm.fsi, &mut next.world).then_some(())?;
            let (force, moment) = crm.fsi.body_load(0)?;
            let point = position(&next.world, next.parts.hub)?;
            next.force = TerrainForce {
                point,
                force,
                moment,
            };
            next.crm = Some(crm);
        } else {
            let mut t = 0.;
            while t < step {
                let h = size.min(step - t);
                if h <= 1e-6 * size {
                    break;
                }
                next.substep(h)?;
                t += h;
            }
        }
        *self = next;
        Some(events)
    }

    fn substep(&mut self, h: f64) -> Option<()> {
        let time = self.world.time();
        let drop = self
            .rig
            .drop_motor_speed(time)
            .filter(|_| self.rig.drop_active());
        let speeds = [
            (self.parts.lin_motor, self.rig.carrier_speed(time)),
            (self.parts.drop_motor, drop),
        ];
        for (motor, speed) in speeds {
            if let (Some(motor), Some(speed)) = (motor, speed) {
                let Joint::Drive(drive) = self.world.joints.get_mut(motor)? else {
                    return None;
                };
                drive.set_speed(speed).then_some(())?;
            }
        }
        if let (Some(motor), Some(speed)) = (self.parts.rot_motor, self.rig.wheel_speed(time)) {
            let law = MotorFunction::Constant(speed);
            self.train.set_motor_function(motor, law).then_some(())?;
        }
        if let Some(lock) = self.parts.slip_lock {
            let [value, rate] = self.slip_held;
            let law = MotorFunction::Setpoint(SetpointState {
                value: -value,
                rate: -rate,
                clock: time,
                last_x: time,
                updated: Some(-value),
            });
            let zero = MotorFunction::Constant(0.);
            self.world
                .joints
                .get_mut(lock)?
                .set_imposed_angles([zero, zero, law])
                .then_some(())?;
        }
        if let Some(actuator) = self.parts.actuator {
            let law = |t: f64| self.rig.steering_motion(t);
            let (value, rate) = (law(time), forward_derivative(law, time));
            actuator
                .command(&mut self.world, value, rate, self.steer_held)
                .then_some(())?;
        }
        if let Some(terrain) = &mut self.granular {
            terrain.synchronize(&mut self.world, time)?;
            // Couplings advances the same system, including particle and tire
            // contacts. Supply the custom wall contacts for that single step.
            let hits = terrain.boundary_contacts(&self.world);
            self.world.set_custom_contacts(&hits).then_some(())?;
        }
        let contact = self.world.tire_report(self.parts.wheel).map(|r| r.frame);
        self.couplings
            .step(&mut self.world, &mut self.train, h)
            .ok()?;
        let time = self.world.time();
        let slip = |t: f64| self.rig.slip_angle_motion(t);
        self.slip_held = [slip(time), forward_derivative(slip, time)];
        self.steer_held = self.rig.steering_motion(time);
        self.force = self.terrain_load(contact)?;
        // The force element tires roll on the radius of the last step.
        self.rig.radius = self.world.tire_radius(self.parts.wheel)?;
        Some(())
    }

    /// `ChTire::ReportTireForce` after a substep: the contact or soil load on the hub of a rigid tire, and for a force
    /// element tire the load that the substep computed in the contact frame of its start.
    fn terrain_load(&self, contact: Option<Option<Frame>>) -> Option<TerrainForce> {
        let point = position(&self.world, self.parts.hub)?;
        let Some(frame) = contact else {
            let hub = self.parts.hub;
            let load = match self.world.scm() {
                Some(_) => self.world.scm_load(hub)?,
                None => self.world.contact_load(hub)?,
            };
            return Some(TerrainForce {
                point,
                force: load.force,
                moment: load.torque,
            });
        };
        let Some(frame) = frame else {
            return Some(TerrainForce {
                point,
                ..TerrainForce::default()
            });
        };
        let [force, moment] = self.world.tire_lagged_loads(self.parts.wheel)?;
        let axes = crate::rotation::raw_quat_matrix(frame.rotation);
        let world = |v: Vec3| {
            let row = |i: usize| axes[i][0] * v.x + axes[i][1] * v.y + axes[i][2] * v.z;
            Vec3::new(row(0), row(1), row(2))
        };
        let force = world(force);
        Some(TerrainForce {
            point,
            force,
            moment: world(moment) + (frame.position - point).cross(force),
        })
    }

    fn yaw(&self) -> Option<f64> {
        self.yaw_of(&self.world)
    }

    fn yaw_of(&self, world: &System) -> Option<f64> {
        let mount = world.body(self.parts.slip.unwrap_or(self.parts.chassis))?;
        let hub = world.body(self.parts.hub)?;
        Some(hub_yaw(mount.orientation, hub.orientation))
    }

    /// `ChTire::SetCollisionType` of a force element tire: how the tire samples the road from the next substep on. False,
    /// with the model unchanged, for a rigid tire, which has collision geometry of its own.
    pub fn set_tire_collision_type(&mut self, collision: DiscMethod) -> bool {
        self.world
            .set_wheel_disc_method(self.parts.wheel, collision)
    }

    /// Body-local tire and suspension shapes, and springs and segments on
    /// the installed links. None if a visual shape could not be constructed.
    /// Invalid visual geometry does not disable the mechanical simulation.
    pub fn assembly_visuals(&self) -> Option<&VehicleShapes> {
        self.assembly_visuals.as_ref()
    }

    /// Mechanism shapes and the visualization types forwarded to the assembly.
    pub fn visualization(&self) -> Option<super::RigVisualization> {
        use super::WheelRigLayout;
        let layout = if self.parts.slip.is_some() {
            WheelRigLayout::Wheel
        } else if self.parts.actuator.is_some() {
            WheelRigLayout::Steerable
        } else {
            WheelRigLayout::Suspension
        };
        self.rig.visualization(layout)
    }

    /// The settings, phases and measured quantities of the rig.
    pub fn rig(&self) -> &WheelTestRig {
        &self.rig
    }

    pub fn system(&self) -> &System {
        &self.world
    }

    /// What `ComputeLoadedTravel` found, None for a wheel without a suspension and outside TEST mode.
    pub fn loaded_travel(&self) -> Option<LoadedTravel> {
        self.loaded
    }

    /// `GetPos`: the position of the carrier, in m.
    pub fn pos(&self) -> Option<Vec3> {
        position(&self.world, self.parts.carrier)
    }

    /// `GetWheelPos`: the position of the wheel centre, in m.
    pub fn wheel_pos(&self) -> Option<Vec3> {
        position(&self.world, self.parts.hub)
    }

    /// Position of the rig chassis, in m.
    pub fn chassis_pos(&self) -> Option<Vec3> {
        position(&self.world, self.parts.chassis)
    }

    /// Pose and velocities of the hub.
    pub fn hub(&self) -> Option<HubState> {
        let b = self.world.body(self.parts.hub)?;
        Some(HubState {
            pos: b.position,
            rot: b.orientation,
            lin_vel: b.velocity,
            ang_vel_local: b.orientation.conjugate().rotate(b.angular_velocity),
        })
    }

    /// `ReportForces` of the wheel assembly: the terrain force in N and moment in N m on the wheel, at the wheel centre.
    pub fn tire_force(&self) -> TerrainForce {
        self.force
    }

    /// `ReportWheelForce`: [Self::tire_force], or zero while
    /// measurements are off ([WheelTestRig::output_enabled]).
    pub fn report_wheel_force(&self) -> TerrainForce {
        if self.rig.output {
            self.force
        } else {
            TerrainForce::default()
        }
    }

    /// The steering actuator of the wheel assembly.
    pub fn steering_actuator(&self) -> Option<SteeringActuator> {
        self.parts.actuator
    }

    fn steering_coordinate(&self) -> Option<f64> {
        self.parts.actuator?.coordinate(&self.world)
    }

    /// The state that [WheelTestRig::output_channels] and the measuring functions of the rig take.
    pub fn outputs(&self) -> Option<RigOutputs> {
        let carrier = self.world.body(self.parts.carrier)?;
        let p = &self.parts;
        let height = position(&self.world, p.hub)?.z - position(&self.world, p.chassis)?.z;
        Some(RigOutputs {
            wheel_force: self.force.force,
            wheel_moment: self.force.moment,
            lin_motor_force: p
                .lin_motor
                .map(|m| self.world.drive_reaction(m).unwrap_or(0.)),
            rot_motor_load: p
                .rot_motor
                .map(|m| self.train.reactions.get(m).copied().unwrap_or(0.)),
            carrier_x: carrier.position.x,
            carrier_speed: carrier.velocity.x,
            steering_actuator: self.steering_coordinate(),
            hub_yaw: self.yaw(),
            suspension_travel: p.slip.is_none().then_some(height - self.hub_offset),
        })
    }
}

fn weigh(world: &mut System, id: usize, mass: f64, inertia: f64) -> Option<()> {
    let body = world.body_mut(id)?;
    body.set_mass(mass).then_some(())?;
    body.inertia = Vec3::new(inertia, inertia, inertia);
    body.validate().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bar pinned at both ends to fixed bodies, one of them moved by `gap` m along the bar.
    fn bar(gap: f64) -> System {
        let mut world = System::new(Vec3::ZERO);
        let mut body = |x: f64, fixed| {
            let mut b = Body::new(1., Vec3::new(x, 0., 0.)).unwrap();
            b.fixed = fixed;
            world.add_body(b)
        };
        let (left, right, bar) = (body(0., true), body(2., true), body(1., false));
        for (end, x) in [(left, 0.), (right, 2.)] {
            let at = Vec3::new(x, 0., 0.);
            let pin = Joint::spherical(end, bar, at, world.bodies()).unwrap();
            world.joints.push(pin);
        }
        world.body_mut(right).unwrap().position.x += gap;
        world
    }

    #[test]
    fn an_assembly_reports_whether_it_converged() {
        assert_eq!(assemble_positions(&mut bar(0.)), Some(true));
        // No position of the bar holds both pins.
        assert_ne!(assemble_positions(&mut bar(0.1)), Some(true));
    }
}
