//! ChWheeledVehicle::Synchronize and Advance for a vehicle of two to four
//! axles that [VehicleSpec::install] or its kin built, with an optional ChPowertrainAssembly: of
//! shaft engine and transmission files ([ShaftPowertrainAssembly]), or of
//! ChEngineSimple or ChEngineSimpleMap with ChAutomaticTransmissionSimpleMap
//! or ChAutomaticTransmissionSimpleCVT ([ConfiguredPowertrain],
//! [WheeledVehicle::initialize_simple_powertrain]), or mixed components installed by
//! [crate::vehicle_models::cars::CarSpec::install_powered].
//!
//! Synchronize follows the C++ order: it reads the powertrain output torque
//! and the driveline speed of the last step, passes the speed to the
//! powertrain, the torque to the driveline input shaft, the steering input to
//! every steering actuator and the braking input to every brake. The
//! tires of the [System] evaluate their forces on the spindles inside the
//! step. Advance takes one coupled step of the bodies and the shafts.
use super::{
    axles::Further,
    parts::{Fitted, FittedBrake},
    Axle, ManifestFiles, ModelVehicleSpec, Steering, Vehicle, VehicleSpec,
};
use crate::{
    archive::{Reader, Writer},
    brake::{brake_state, set_brake_lag, set_brake_locking_with, set_braking},
    coupled::Couplings,
    joints::{Joint, Rotation},
    kinematics::MovingFrame,
    loads::{BodyLoad, Modulation},
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    physics::{contact_material::ContactMethod, Body, System},
    powertrain::{
        ConfiguredPowertrain, DriveMode, PowertrainQueries, ShaftPowertrainAssembly,
        ShaftPowertrainSpec, ShaftTorques,
    },
    shaft::{checkpoint::Train, Error},
    steering::set_steering,
    vehicle_core::collision_family,
    vehicle_core::{DriverCommands, InertiaSum, PartInertia},
    wheel::{Side, TMeasyTire},
};
use std::{collections::BTreeMap, ops::Range};

/// Most chassis loads of one vehicle: [WheeledVehicle::set_aerodynamic_drag]
/// and [WheeledVehicle::add_external_load] refuse a further one, so that
/// repeated calls stay bounded. ChChassis has no limit.
pub const MAX_CHASSIS_LOADS: usize = 256;

/// Largest change in m of the position of a body in the reference frame that
/// [WheeledVehicle::relocate] accepts from rounding at the new place.
pub const RELOCATION_SPACING: f64 = 1e-6;

/// Tag of [WheeledVehicle::save_state].
const STATE_TAG: [u8; 4] = *b"WVST";

/// The values that `ChChassis::ExternalForceTorque::Update` returns, in the
/// chassis COM frame: a force in N at a point in m and a torque in N·m.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ChassisLoad {
    pub force: Vec3,
    pub point: Vec3,
    pub torque: Vec3,
}

impl ChassisLoad {
    fn valid(&self) -> bool {
        self.force.is_finite() && self.point.is_finite() && self.torque.is_finite()
    }
}

/// An external load of the chassis and the force and torque loads of the
/// system that carry it, as `AddExternalForceTorque` adds a ChLoadBodyForce
/// and a ChLoadBodyTorque.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ExternalLoad {
    /// User-supplied ExternalForceTorque::m_name. Drag has a fixed name.
    name: String,
    /// `ChassisDragForce` with the drag coefficient, the area in m² and the
    /// air density in kg/m³, or values that the caller updates.
    kind: Result<[f64; 3], ChassisLoad>,
    pub(crate) ids: [usize; 2],
}

/// An installed wheeled vehicle stepped as ChWheeledVehicle does. Lengths
/// are in m, speeds in m/s, angular speeds in rad/s and torques in N·m.
#[derive(Clone, Debug, PartialEq)]
pub struct WheeledVehicle {
    /// Component IDs of the installed assembly.
    pub car: Vehicle,
    /// The kind of each brake and the analytical driveline, if one takes the place of the shafts.
    pub(super) fitted: Fitted,
    /// The steering mechanisms after the first and the axles after the second.
    pub(super) further: Further,
    /// The shaft powertrain, if one was installed.
    pub power: Option<ShaftPowertrainAssembly>,
    /// The powertrain of the simple engine and transmission classes, if one
    /// was installed in place of a shaft powertrain.
    simple: Option<ConfiguredPowertrain>,
    pub(crate) mixed: Option<crate::powertrain::Mixed>,
    /// Bodies that the vehicle added to the system.
    bodies: Range<usize>,
    /// `DisconnectDriveline` was called.
    disconnected: bool,
    /// `GetMinTurningRadius` in metres.
    turning_radius: f64,
    /// `GetMaxSteeringAngle` in radians; None when the default estimate has
    /// no real value.
    steering_angle: Option<f64>,
    /// `m_drive_mode` of the automatic transmission, forward at installation.
    drive_mode: DriveMode,
    /// Hub joints of the axles whose suspension is not steerable, with the
    /// free rotation each takes when the parking brake is released.
    parking: Vec<(usize, Rotation)>,
    /// `m_parking_on`.
    parked: bool,
    /// `m_external_loads` of the chassis, in the order they were added.
    loads: Vec<ExternalLoad>,
    /// [Self::set_load_lag]: a step applies the external loads of the synchronization before.
    load_lag: bool,
    /// The values of the external loads at the last synchronization.
    commanded: Vec<ChassisLoad>,
    /// The values at the last synchronization before the last step, which the next step applies with the lag. A load
    /// that is not in the list was added after it and acts as zero. None before the first step.
    held: Option<Vec<ChassisLoad>>,
    /// `EnableCollision` of the chassis bodies.
    chassis_collide: bool,
    /// The chassis can touch the wheels and tires.
    vehicle_collide: bool,
    /// [Self::set_powertrain_lag]: the shaft engine and torque converter apply the torques of the last update.
    powertrain_lag: bool,
    /// The engine and converter torques at the state after the last [Self::advance] or [Self::restart_from], as
    /// `ChSystem::Update` leaves them at the end of a step; None before the first step and without a shaft
    /// powertrain.
    pub(super) last_update: Option<ShaftTorques>,
}

/// What the vehicle file declares apart from its parts: the turning radius (m), the steering angle (rad) if it has
/// one, and whether the suspension of each axle is steerable.
type Declared<'a> = (f64, Option<f64>, &'a [bool]);

/// Set the collision mask of bodies that keep their family. None, with the
/// world unchanged, when a body does not exist or its contact tree is full.
fn set_masks(world: &mut System, bodies: impl IntoIterator<Item = usize>, mask: u16) -> Option<()> {
    let mut scene = world.clone();
    for id in bodies {
        let family = scene.body(id)?.family;
        scene.set_collision_filter(id, family, mask).then_some(())?;
    }
    *world = scene;
    Some(())
}

/// `ChChassis::AddExternalForceTorque`: add the load `kind` (a drag with its coefficient, area in m² and air
/// density in kg/m³, or given values) of `chassis` to `loads` and its force and torque loads to `world`. Returns the
/// index in `loads`, or None, with everything unchanged, with [MAX_CHASSIS_LOADS] loads or without the body.
pub(crate) fn add_chassis_load(
    loads: &mut Vec<ExternalLoad>,
    chassis: &crate::chassis::Chassis,
    world: &mut System,
    kind: Result<[f64; 3], ChassisLoad>,
) -> Option<usize> {
    if loads.len() >= MAX_CHASSIS_LOADS {
        return None;
    }
    let body = chassis.body;
    let position = world.bodies().get(body)?.position;
    let mut trial = world.clone();
    let ids = [
        trial.add_load(world_load(body, Some(position)))?,
        trial.add_load(world_load(body, None))?,
    ];
    *world = trial;
    loads.push(ExternalLoad {
        kind,
        ids,
        name: String::new(),
    });
    Some(loads.len() - 1)
}

/// A zero force on `body` at the world point `point`, or a zero torque without a point, in world axes.
pub(crate) fn world_load(body: usize, point: Option<Vec3>) -> BodyLoad {
    BodyLoad {
        body,
        vector: Vec3::ZERO,
        local: false,
        point,
        point_local: false,
        reaction: None,
        modulation: Modulation::Constant(1.),
        compiled_frame: None,
    }
}

/// `ChChassis::Synchronize`: evaluate each external load with the present motion of the chassis and set the force
/// and torque loads that carry it, in the axes of the chassis body: a load that a later step keeps turns with it. The
/// values are in the axes of the COM frame, those of the reference frame ([crate::chassis::Chassis::kinematics]); the
/// loads of the system are in the principal axes of the body.
/// Returns the values of the loads. With `held` the loads of the system carry those values instead, zero for a load
/// beyond the end of the list.
pub(crate) fn update_chassis_loads(
    loads: &[ExternalLoad],
    chassis: &crate::chassis::Chassis,
    world: &mut System,
    held: Option<&[ChassisLoad]>,
) -> Option<Vec<ChassisLoad>> {
    if loads.is_empty() {
        return Some(Vec::new());
    }
    let kinematics = chassis.kinematics(world)?;
    let principal = chassis.reference.rotation;
    let mut commanded = Vec::with_capacity(loads.len());
    for (index, entry) in loads.iter().enumerate() {
        let load = match entry.kind {
            Ok([cd, area, density]) => ChassisLoad {
                force: kinematics.drag_force(cd, area, density)?,
                ..ChassisLoad::default()
            },
            Err(load) => load,
        };
        commanded.push(load);
        let load = held.map_or(load, |h| h.get(index).copied().unwrap_or_default());
        let [force, torque] = entry.ids;
        let (f, t) = (world.loads.get(force)?, world.loads.get(torque)?);
        if f.body != chassis.body || t.body != f.body || f.point.is_none() || t.point.is_some() {
            return None;
        }
        let f = &mut world.loads[force];
        (f.vector, f.local) = (principal.rotate(load.force), true);
        (f.point, f.point_local) = (Some(principal.rotate(load.point)), true);
        let t = &mut world.loads[torque];
        (t.vector, t.local) = (principal.rotate(load.torque), true);
    }
    Some(commanded)
}

impl WheeledVehicle {
    /// `WheeledVehicle::Initialize` then `InitializePowertrain`: install
    /// `spec` with its reference frame at `frame` and forward speed `speed`
    /// (m/s), the spindles at rest, then the powertrain on the driveline. The
    /// tires are those of `spec` ([VehicleSpec::tire]); fit others on the
    /// bare rims with [System::fit_tmeasy] before the first step. Invalid
    /// input leaves the three systems unchanged.
    pub fn install(
        spec: &VehicleSpec,
        power: Option<&ShaftPowertrainSpec>,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
    ) -> Option<Self> {
        Self::install_assembly(spec, power, systems, frame, speed, [0.; 4])
    }

    /// `WheeledVehicle(filename, contact_method, create_powertrain,
    /// create_tires)` then `Initialize`: the vehicle of a WheeledVehicle
    /// manifest with the parts in `parts` (file name to text), placed as
    /// [Self::install] places it. With `create_powertrain` the engine and
    /// transmission files of the `Powertrain` object, looked up in `parts`,
    /// become the powertrain: shaft files as in [Self::install], the simple
    /// classes as in [Self::initialize_simple_powertrain]. With
    /// `create_tires` the `Tire Input File` of each axle, also looked up in
    /// `parts`, is fitted on the wheels of that axle with the one-step force
    /// lag of ChWheel::Synchronize ([System::fit_tmeasy],
    /// [System::set_tire_force_lag]); TMeasy is the tire template read here.
    /// With a flag false its keys are ignored, as in C++. None, with the
    /// three systems unchanged, for a manifest or part that does not parse,
    /// a file that `parts` lacks, an engine and transmission that make no
    /// powertrain, another tire template, or invalid placement.
    pub fn from_manifest(
        manifest: &str,
        parts: &BTreeMap<&str, &str>,
        create_powertrain: bool,
        create_tires: bool,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
    ) -> Option<Self> {
        let create = (create_powertrain, create_tires);
        Self::from_manifest_spinning(
            manifest, parts, create, systems, frame, speed, [0.; 4], false,
        )
    }

    /// [Self::from_manifest] with the initial wheel angular velocities and
    /// the `compiled_quirks` of [Self::install_spinning]; `create` holds
    /// create_powertrain and create_tires.
    #[allow(clippy::too_many_arguments)]
    pub fn from_manifest_spinning(
        manifest: &str,
        parts: &BTreeMap<&str, &str>,
        (create_powertrain, create_tires): (bool, bool),
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: [f64; 4],
        compiled_quirks: bool,
    ) -> Option<Self> {
        let spec = VehicleSpec::from_json(manifest, parts)?;
        let files = ManifestFiles::from_json(manifest)?;
        let (mut shafts, mut simple) = (None, None);
        if let (true, Some([engine, transmission])) = (create_powertrain, &files.powertrain) {
            let (e, t) = (
                parts.get(engine.as_str())?,
                parts.get(transmission.as_str())?,
            );
            match ShaftPowertrainSpec::from_json(e, t) {
                Some(p) => shafts = Some(p),
                None => simple = Some(ConfiguredPowertrain::from_json(e, t)?),
            }
        }
        let mut tires = Vec::new();
        if create_tires {
            for (axle, file) in files.tires.iter().enumerate() {
                if let Some(file) = file {
                    tires.push((axle, TMeasyTire::from_json(parts.get(file.as_str())?)?));
                }
            }
        }
        let (mut w, mut t, mut c) = (world.clone(), train.clone(), couplings.clone());
        let systems = (&mut w, &mut t, &mut c);
        let mut car = Self::install_spinning(
            &spec,
            shafts.as_ref(),
            systems,
            frame,
            speed,
            omega,
            compiled_quirks,
        )?;
        if let Some(p) = simple {
            car.initialize_simple_powertrain(p)?;
        }
        for (axle, tire) in tires {
            let inner = car.car.wheels.get(2 * axle..2 * axle + 2)?;
            let outer: &[usize] = match car.car.outer_wheels.get(axle)? {
                Some(pair) => pair,
                None => &[],
            };
            for &wheel in inner.iter().chain(outer) {
                w.fit_tmeasy(wheel, tire)?;
                if !w.set_tire_force_lag(wheel, true) {
                    return None;
                }
            }
        }
        (*world, *train, *couplings) = (w, t, c);
        Some(car)
    }

    /// [Self::install] with initial wheel angular velocities in rad/s, front
    /// left, front right, rear left, rear right: `SetInitWheelAngVel` of the
    /// model vehicle classes before `Initialize`. Each suspension gives its
    /// spindle the angular velocity `omega` about the spindle Y axis relative
    /// to the chassis (ChDoubleWishbone::InitializeSide
    /// `SetAngVelLocal(0, omega, 0)`) and its axle shaft the speed `-omega`.
    /// Positive values roll the vehicle forward.
    ///
    /// With `compiled_quirks` false the vehicle starts consistent with its
    /// joints, as documented for a vehicle that starts in motion: every body
    /// takes the chassis motion at its center and the driveline shafts take
    /// the speeds that the axle shafts impose. With `true` it starts in the
    /// state of the C++ Initialize: only the chassis moves at `speed`, the
    /// other bodies start at rest apart from the spindle spin, and the
    /// driveline shafts start at the speeds of [crate::driveline::ShaftDriveline::compiled_quirks]:
    /// those of two or more driven axles follow the axle shafts, those of one
    /// driven axle start at rest, so that the first step takes up the axle
    /// speeds in the driveline (a rear wheel set to 8 rad/s on the Sedan at
    /// rest turns at 1.1 rad/s after it). The powertrain and brake shafts
    /// start at rest in both cases.
    /// Invalid input, such as a value that is not finite, leaves the three
    /// systems unchanged.
    pub fn install_spinning(
        spec: &VehicleSpec,
        power: Option<&ShaftPowertrainSpec>,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: [f64; 4],
        compiled_quirks: bool,
    ) -> Option<Self> {
        let first = (world.bodies().len(), train.shafts.len());
        let car =
            Self::install_assembly(spec, power, (world, train, couplings), frame, speed, omega)?;
        if compiled_quirks {
            car.start_as_compiled((world, train, couplings), first)?;
        }
        Some(car)
    }

    /// [Self::install_spinning] for a vehicle of [ModelVehicleSpec]: shaft brakes, axles without brakes and an
    /// analytical driveline are driven by [Self::synchronize] as well.
    pub fn install_model(
        spec: &ModelVehicleSpec,
        power: Option<&ShaftPowertrainSpec>,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: [f64; 4],
        compiled_quirks: bool,
    ) -> Option<Self> {
        let first = (world.bodies().len(), train.shafts.len());
        let steerable = [0, 1].map(|i| spec.axles[i].suspension.steerable());
        let declared = (spec.turning_radius, spec.steering_angle, &steerable[..]);
        let car = spec.install_with(
            (world, train, couplings),
            frame,
            speed,
            omega,
            |(car, fitted), world, train, links| {
                let parts = (car, fitted, Further::default());
                Self::assembled(parts, declared, power, first.0, (world, train, links))
            },
        )?;
        if compiled_quirks {
            car.start_as_compiled((world, train, couplings), first)?;
        }
        Some(car)
    }

    /// The state of the C++ Initialize described in [Self::install_spinning], for a vehicle whose bodies and shafts
    /// start at the IDs `first`.
    pub(super) fn start_as_compiled(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &Couplings),
        first: (usize, usize),
    ) -> Option<()> {
        // ChChassisRear::Initialize (ChChassis.cpp) gives the rear chassis no velocity.
        let chassis = self.car.chassis.body;
        for id in (first.0..world.bodies().len()).filter(|id| *id != chassis) {
            world.body_mut(id)?.velocity = Vec3::ZERO;
        }
        let mut spinning: Vec<usize> = self.axles().flat_map(Axle::shafts).collect();
        if self.fitted.line.is_none() {
            let line = &self.car.line;
            line.compiled_quirks(train, couplings)?;
            spinning.push(line.drive);
            for shafts in [&line.branches, &line.carriers, &line.groups] {
                spinning.extend(shafts);
            }
        }
        for id in (first.1..train.shafts.len()).filter(|id| !spinning.contains(id)) {
            train.shafts[id].speed = 0.;
        }
        Some(())
    }

    fn install_assembly(
        spec: &VehicleSpec,
        power: Option<&ShaftPowertrainSpec>,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: [f64; 4],
    ) -> Option<Self> {
        let first = world.bodies().len();
        let steerable = [0, 1].map(|i| spec.axles[i].suspension.steerable());
        let declared = (spec.turning_radius, spec.steering_angle, &steerable[..]);
        spec.install_with(
            (world, train, couplings),
            frame,
            speed,
            omega,
            |car, world, train, links| {
                let parts = (car, Fitted::HUBS, Further::default());
                Self::assembled(parts, declared, power, first, (world, train, links))
            },
        )
    }

    /// The vehicle of an installed assembly whose bodies start at the ID `first`, with its shaft powertrain.
    pub(super) fn assembled(
        (car, fitted, further): (Vehicle, Fitted, Further),
        (turning_radius, steering_angle, steerable): Declared,
        power: Option<&ShaftPowertrainSpec>,
        first: usize,
        (world, train, links): (&System, &mut Train, &mut Couplings),
    ) -> Option<Self> {
        let steering_angle = match steering_angle {
            Some(angle) => Some(angle),
            None => super::estimate_steering_angle(
                world,
                &car.chassis,
                car.front.spindles(),
                car.wheelbase,
                turning_radius,
            )?,
        };
        let power = match power {
            Some(p) => Some(
                p.clone()
                    .in_chassis_frame(car.chassis.reference.rotation)
                    .install_assembly(world, train, links, car.chassis.body)?,
            ),
            None => None,
        };
        let mut vehicle = Self {
            car,
            fitted,
            further,
            power,
            simple: None,
            mixed: None,
            bodies: first..world.bodies().len(),
            disconnected: false,
            turning_radius,
            steering_angle,
            drive_mode: DriveMode::Forward,
            parking: Vec::new(),
            parked: false,
            loads: Vec::new(),
            load_lag: false,
            commanded: Vec::new(),
            held: None,
            chassis_collide: true,
            vehicle_collide: true,
            powertrain_lag: false,
            last_update: None,
        };
        let mut parking = Vec::new();
        for (axle, steerable) in vehicle.axles().zip(steerable) {
            if !steerable {
                for id in axle.hubs() {
                    let Joint::Anchored { rotation, .. } = world.joints.get(id)? else {
                        return None;
                    };
                    parking.push((id, *rotation));
                }
            }
        }
        vehicle.parking = parking;
        Some(vehicle)
    }

    /// `ChWheeledVehicle::Synchronize(time, driver_inputs)` with the clamped
    /// inputs of a [DriverCommands]. The automatic shaft transmission shifts
    /// in [Self::advance], at the start of the step, with the clock of the
    /// gearbox; the simple transmissions shift here, on the motorshaft speed
    /// of the update before, as ChAutomaticTransmissionSimpleMap does. The
    /// driveline receives the output torque of the update before
    /// (`GetOutputTorque` read before the powertrain synchronizes). Returns
    /// None and leaves the systems and the vehicle unchanged when an ID does
    /// not match the system.
    pub fn synchronize(
        &mut self,
        world: &mut System,
        train: &mut Train,
        driver: &DriverCommands,
    ) -> Option<()> {
        let inputs = driver.inputs();
        let speed = self.driveshaft_speed(train)?;
        let torque = self.powertrain_output_torque(train)?;
        let mut shafts = train.clone();
        if let Some(p) = &self.power {
            p.synchronize(&mut shafts, inputs.throttle, inputs.clutch, None, speed)?;
        }
        let mut mixed = self.mixed.clone();
        if let Some(p) = &mut mixed {
            p.synchronize(
                &mut shafts,
                inputs.throttle,
                inputs.clutch,
                speed,
                self.drive_mode,
            )?;
        }
        let mut simple = self.simple.clone();
        if let Some(p) = &mut simple {
            p.synchronize(speed, inputs.throttle, self.drive_mode)?;
        }
        let mut line = self.fitted.line.clone();
        match &mut line {
            Some(line) => line.synchronize(&mut shafts, torque)?,
            None => shafts.shafts.get_mut(self.car.line.drive)?.torque = torque,
        }
        let mut scene = world.clone();
        self.steerings()
            .all(|s| match s {
                Steering::Column(column) => column.set_steering(&mut shafts, inputs.steering),
                _ => set_steering(&mut scene, s.actuator(), inputs.steering),
            })
            .then_some(())?;
        self.command_brakes(
            &mut scene,
            &mut shafts,
            &vec![inputs.brake; 2 * self.axle_count()],
        )?;
        // A hub that locks or releases marks the system out of date (ChLinkLock::RebuildLink, ChLinkLock.cpp:1935), so
        // that the next step starts with an Update (ChSystem.cpp:1670): nothing acts one step late in it.
        let locked = |w: &System, id| brake_state(w, id).map(|b| b.locked);
        let afresh = self
            .hub_brake_ids()
            .flatten()
            .any(|id| locked(world, id) != locked(&scene, id));
        if afresh {
            let brakes = self.hub_brake_ids().flatten();
            for id in brakes.chain(self.steerings().map(|s| s.actuator())) {
                if let Some(Joint::Drive(drive)) = scene.joints.get_mut(id) {
                    drive.forget_last_input();
                }
            }
        }
        let commanded = self.update_loads(&mut scene, afresh)?;
        *world = scene;
        *train = shafts;
        self.simple = simple;
        self.mixed = mixed;
        self.fitted.line = line;
        self.commanded = commanded;
        if afresh {
            self.last_update = None;
        }
        Some(())
    }

    /// Set the braking input of each brake (`ChBrake::Synchronize`), one value per wheel of [Self::wheels]; a wheel
    /// without a brake takes none.
    pub(super) fn command_brakes(
        &self,
        world: &mut System,
        train: &mut Train,
        commands: &[f64],
    ) -> Option<()> {
        for ((id, kind), &command) in self.brakes().zip(commands) {
            let set = match kind {
                FittedBrake::Hub => set_braking(world, id, command),
                FittedBrake::Shaft(brake) => brake.set(train, command),
                FittedBrake::Absent => true,
            };
            set.then_some(())?;
        }
        Some(())
    }

    /// `GetBrakeTorque` of the brakes, left then right of every axle from the front, in N·m: the largest torque at the
    /// last braking input, or None for a wheel without a brake. None for IDs that do not match the systems.
    pub fn brake_torques(&self, world: &System, train: &Train) -> Option<Vec<Option<f64>>> {
        self.brakes()
            .map(|(id, kind)| {
                Some(match kind {
                    FittedBrake::Hub => Some(brake_state(world, id)?.capacity),
                    FittedBrake::Shaft(brake) => Some(brake.limit(train)?),
                    FittedBrake::Absent => None,
                })
            })
            .collect()
    }

    /// `ChDriveline::GetOutputDriveshaftSpeed` in rad/s: the speed of the input shaft of the driveline, or for an
    /// analytical driveline the speed that its last synchronization computed. None for IDs that do not match the
    /// train.
    pub fn driveshaft_speed(&self, train: &Train) -> Option<f64> {
        match &self.fitted.line {
            Some(line) => Some(line.output_driveshaft_speed()),
            None => Some(train.shafts.get(self.car.line.drive)?.speed),
        }
    }

    /// Set the driveshaft speed (rad/s) that an analytical driveline holds between two synchronizations, as a
    /// restart from a recorded state needs. None, with the vehicle unchanged, for a value that is not finite or a
    /// vehicle with a shaft driveline, whose state the train holds.
    pub fn set_driveshaft_speed(&mut self, speed: f64) -> Option<()> {
        let connected = !self.disconnected;
        self.fitted.line.as_mut()?.resume(speed, connected)
    }

    /// `ChVehicle::InitializePowertrain` with a ChPowertrainAssembly of a
    /// ChEngineSimple or ChEngineSimpleMap and a
    /// ChAutomaticTransmissionSimpleMap or ChAutomaticTransmissionSimpleCVT
    /// ([ConfiguredPowertrain::from_json]). These classes add no shaft: the
    /// next [Self::synchronize] reads the driveshaft speed and applies the
    /// driveshaft torque of the update before to the driveline. The
    /// powertrain starts as given, normally in first gear with zero outputs;
    /// the drive mode of the vehicle applies at once. None, with the vehicle
    /// unchanged, when a powertrain is installed already.
    pub fn initialize_simple_powertrain(&mut self, mut power: ConfiguredPowertrain) -> Option<()> {
        if self.power.is_some() || self.simple.is_some() || self.mixed.is_some() {
            return None;
        }
        power.set_drive_mode(self.drive_mode);
        self.simple = Some(power);
        Some(())
    }

    pub(crate) fn initialize_mixed(
        &mut self,
        engine: &str,
        transmission: &str,
        train: &mut Train,
        links: &mut Couplings,
    ) -> Option<()> {
        let body = &self.car.chassis;
        self.mixed = Some(crate::powertrain::Mixed::install(
            engine,
            transmission,
            train,
            links,
            body.body,
            body.reference.rotation.rotate(Vec3::X),
        )?);
        Some(())
    }

    /// The simple powertrain of [Self::initialize_simple_powertrain]: its
    /// queries are `GetMotorSpeed`, `GetOutputMotorshaftTorque`,
    /// `GetOutputDriveshaftTorque`, `GetOutputMotorshaftSpeed` and
    /// `GetCurrentGear` after the last synchronization.
    pub fn simple_powertrain(&self) -> Option<&ConfiguredPowertrain> {
        self.simple.as_ref()
    }

    /// Set the state of the simple powertrain as a checkpoint restores it
    /// ([ConfiguredPowertrain::resume] in the drive mode of the vehicle):
    /// the gear and the queries of an update. The next [Self::synchronize]
    /// continues from it. None, with the vehicle unchanged, without a simple
    /// powertrain or for a state that [ConfiguredPowertrain::resume] refuses.
    pub fn set_simple_powertrain_state(
        &mut self,
        gear: i32,
        last: PowertrainQueries,
    ) -> Option<()> {
        let mut p = self.simple.clone()?;
        p.resume(self.drive_mode, gear, last)?;
        self.simple = Some(p);
        Some(())
    }

    /// `ChPowertrainAssembly::GetOutputTorque`: the driveshaft torque in N·m
    /// that the next [Self::synchronize] applies to the driveline. Zero
    /// without a powertrain; None for IDs that do not match the train.
    pub fn powertrain_output_torque(&self, train: &Train) -> Option<f64> {
        match (&self.power, &self.simple) {
            (Some(p), _) => p.output_torque(train),
            (None, Some(p)) => Some(p.queries().driveshaft_torque),
            (None, None) => self.mixed.as_ref().map_or(Some(0.), |m| m.output(train)),
        }
    }

    /// `GetChassis()->SetAerodynamicDrag(cd, area, air_density)`: add a drag
    /// load of `½ cd area air_density Vx²` N against the COM velocity along
    /// the COM X axis, applied at the COM. Each call adds another load, as in
    /// C++. Returns the load index, or None, with the world and the vehicle
    /// unchanged, for a value or a coefficient `½ cd area air_density` that
    /// is not finite (it would give a NaN force at rest), a chassis that no longer
    /// matches the world or a vehicle with [MAX_CHASSIS_LOADS] loads.
    pub fn set_aerodynamic_drag(
        &mut self,
        world: &mut System,
        cd: f64,
        area: f64,
        air_density: f64,
    ) -> Option<usize> {
        if !(0.5 * cd * area * air_density).is_finite() {
            return None;
        }
        self.add_load(world, Ok([cd, area, air_density]))
    }

    /// `GetChassis()->AddExternalForceTorque(load)`: add a load whose values,
    /// in the chassis COM frame, [Self::set_external_load] replaces; the
    /// values of `Update` at each synchronization are the ones set before it.
    /// Returns the load index, or None, with the world and the vehicle
    /// unchanged, for a value that is not finite, a chassis that no longer
    /// matches the world or a vehicle with [MAX_CHASSIS_LOADS] loads.
    pub fn add_external_load(&mut self, world: &mut System, load: ChassisLoad) -> Option<usize> {
        self.add_named_external_load(world, "", load)
    }

    /// [Self::add_external_load] with an `ExternalForceTorque` name, up to
    /// [crate::physics::object::MAX_NAME] UTF-8 bytes. Updating the load's
    /// force and torque leaves its name intact.
    pub fn add_named_external_load(
        &mut self,
        world: &mut System,
        name: &str,
        load: ChassisLoad,
    ) -> Option<usize> {
        if !load.valid() || name.len() > crate::physics::object::MAX_NAME {
            return None;
        }
        let index = self.add_load(world, Err(load))?;
        self.loads[index].name = name.to_owned();
        Some(index)
    }

    /// `ExternalForceTorque::m_name`, including the name of `ChassisDragForce`.
    pub fn external_load_name(&self, index: usize) -> Option<&str> {
        let entry = self.loads.get(index)?;
        Some(if entry.kind.is_ok() {
            "Chassis_drag"
        } else {
            &entry.name
        })
    }

    /// Replace the values of the external load `index`, which the next
    /// [Self::synchronize] applies. None, with the vehicle unchanged, for a
    /// drag load, an unknown index or a value that is not finite.
    pub fn set_external_load(&mut self, index: usize, load: ChassisLoad) -> Option<()> {
        let entry = self.loads.get_mut(index)?;
        if entry.kind.is_ok() || !load.valid() {
            return None;
        }
        entry.kind = Err(load);
        Some(())
    }

    fn add_load(
        &mut self,
        world: &mut System,
        kind: Result<[f64; 3], ChassisLoad>,
    ) -> Option<usize> {
        add_chassis_load(&mut self.loads, &self.car.chassis, world, kind)
    }

    /// `ChChassis::Synchronize` ([update_chassis_loads]). Returns the values of the loads; with [Self::set_load_lag]
    /// the loads of the system carry those of the last step, unless `afresh`.
    fn update_loads(&self, world: &mut System, afresh: bool) -> Option<Vec<ChassisLoad>> {
        // ChSystem updates at the start of a step of an NSC system with contacts (ChSystem.cpp:1661-1672).
        let fresh = afresh
            || world.contact_method() == Some(ContactMethod::Nsc)
                && !world.contact_reports().is_empty();
        let held = self.held.as_deref().filter(|_| self.load_lag && !fresh);
        update_chassis_loads(&self.loads, &self.car.chassis, world, held)
    }

    /// The external loads of the chassis ([Self::set_aerodynamic_drag], [Self::add_external_load]) act one step late,
    /// as compiled in a system without contacts: `ChChassis::Synchronize` (ChChassis.cpp:274-288) sets the force of a
    /// ChLoadBodyForce in chassis axes, `ChLoadBase::Update` (ChLoad.cpp:35-53) evaluates it, and ChSystem updates at
    /// the start of a step only if an NSC system has contacts (ChSystem.cpp:1661-1672), otherwise at its end. So each
    /// step applies the values of the synchronization before, turned with the present chassis, and a load that was added
    /// after the first step acts from the second step on. The first step after installation, [Self::restart_from] or
    /// this switch takes the present values, or those of [Self::set_held_load], and a step in which a hub locks or
    /// releases the present ones. Off by default: `SetAerodynamicDrag` documents no delay.
    pub fn set_load_lag(&mut self, lag: bool) {
        if self.load_lag != lag {
            self.load_lag = lag;
            self.held = None;
        }
    }

    /// The values that the external load `index` had at the synchronization before the present state, which the next
    /// step applies with [Self::set_load_lag]: [Self::restart_from] forgets them. The loads that are not set act as
    /// zero in that step. None, with the vehicle unchanged, without the lag, for an unknown index or a value that is not
    /// finite.
    pub fn set_held_load(&mut self, index: usize, load: ChassisLoad) -> Option<()> {
        if !self.load_lag || index >= self.loads.len() || !load.valid() {
            return None;
        }
        let held = self.held.get_or_insert_default();
        if held.len() <= index {
            held.resize(index + 1, ChassisLoad::default());
        }
        held[index] = load;
        Some(())
    }

    /// The next step takes the present values of the loads, as the first one does.
    pub(super) fn forget_loads(&mut self) {
        self.held = None;
    }

    /// The switch of [Self::set_load_lag].
    pub fn load_lag(&self) -> bool {
        self.load_lag
    }

    /// The racks and the articulated connector of the vehicle move to the steering input of the synchronization before,
    /// as compiled in a system without contacts: `ChRackPinion::Synchronize` and `ChChassisConnectorArticulated::Synchronize`
    /// set a ChFunctionConst that ChLinkLockLinActuator and ChLinkMotorRotationAngle read in their next Update, at the end
    /// of the step ([crate::drive::Drive::set_stale_residual]). A step with NSC contacts takes the
    /// present input. Off by default, as ChSteering documents no delay. The Pitman and rotary arms have a
    /// ChFunctionSetpoint, whose compiled residual the port always uses; the switch does not change them. None, with the
    /// world unchanged, when an actuator no longer matches the world.
    pub fn set_steering_lag(&self, world: &mut System, lag: bool) -> Option<()> {
        let racks = || {
            let constant =
                |s: &&Steering| matches!(s, Steering::Rack(_) | Steering::Articulated { .. });
            let racks = self.steerings().filter(constant);
            racks.map(|s| s.actuator())
        };
        let is_drive = |id| matches!(world.joints.get(id), Some(Joint::Drive(d)) if d.steering_state(world.bodies()).is_some());
        if !racks().all(is_drive) {
            return None;
        }
        for id in racks() {
            if let Some(Joint::Drive(drive)) = world.joints.get_mut(id) {
                drive.set_stale_residual(lag);
            }
        }
        Some(())
    }

    /// `ChVehicle::Relocate(xy, yaw)`: move the reference frame to the world
    /// point `xy` (m) at its present height and turn it about the vertical to
    /// the yaw angle `yaw` (rad, the Z angle of the ZYX Cardan angles). Every
    /// vehicle body keeps its pose in the reference frame, and its linear and
    /// angular velocities turn with the frame. The world must have Z up, as
    /// the ISO frame of the compiled class. Nothing checks the terrain at the
    /// new place. None, with the world unchanged, for a value that is not
    /// finite, a place so far away that a body would move by more than
    /// [RELOCATION_SPACING] in the reference frame through rounding (at
    /// 1e308 m every body lands on the same point), or bodies that no longer
    /// match the world.
    pub fn relocate(&self, world: &mut System, xy: [f64; 2], yaw: f64) -> Option<()> {
        if !xy.iter().chain([&yaw]).all(|x| x.is_finite()) || self.bodies.end > world.bodies().len()
        {
            return None;
        }
        let old = self.ref_frame(world)?.frame;
        let rotation = old.rotation.normalized();
        let delta = Quat::from_axis_angle(Vec3::Z, yaw - rotation.cardan_zyx()?.z);
        let new = Frame::new(Vec3::new(xy[0], xy[1], old.position.z), delta * rotation);
        let mut bodies: Vec<Body> = world.bodies()[self.bodies.clone()].to_vec();
        for body in &mut bodies {
            let local = old.inverse() * Frame::new(body.position, body.orientation);
            let moved = new * local;
            // Far from the origin the sum drops the spacing of the bodies.
            let back = new.inverse() * moved;
            let drift = (back.position - local.position).norm();
            if drift.is_nan() || drift > RELOCATION_SPACING {
                return None;
            }
            body.position = moved.position;
            body.orientation = moved.rotation.normalized();
            body.velocity = delta.rotate(body.velocity);
            body.angular_velocity = delta.rotate(body.angular_velocity);
            body.rotation_state = None;
        }
        if !bodies
            .iter()
            .all(|b| b.position.is_finite() && b.orientation.is_finite())
        {
            return None;
        }
        for (id, body) in self.bodies.clone().zip(bodies) {
            let target = world.body_mut(id)?;
            target.position = body.position;
            target.orientation = body.orientation;
            target.velocity = body.velocity;
            target.angular_velocity = body.angular_velocity;
            target.rotation_state = None;
        }
        Some(())
    }

    /// `ChWheeledVehicle::Advance`: one coupled step of `step` seconds. With [Self::set_powertrain_lag] and a step
    /// before, the shaft engine and the torque converter apply the torques of the state after that step
    /// ([ShaftPowertrainAssembly::advance]); otherwise they act at the speeds and throttle after
    /// [Self::synchronize]. Failure leaves the systems and the vehicle unchanged.
    pub fn advance(
        &mut self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        step: f64,
    ) -> Result<(), Error> {
        match (
            &self.power,
            &self.mixed,
            self.last_update.filter(|_| self.powertrain_lag),
        ) {
            (Some(p), _, Some(torques)) => p.advance(world, train, couplings, step, torques)?,
            (_, Some(p), Some(torques)) => p.advance(world, train, couplings, step, torques)?,
            _ => couplings.step(world, train, step)?,
        }
        self.last_update = if let Some(mixed) = &mut self.mixed {
            mixed.after_step(train)
        } else {
            self.power.as_ref().and_then(|p| p.element_torques(train))
        };
        if self.load_lag {
            self.held = Some(self.commanded.clone());
        }
        Ok(())
    }

    /// The shaft engine (ChShaftsThermalEngine of the torque and the losses map) and the torque converter apply in
    /// each step the torques of the state at the end of the step before, as `ChSystem::Update` leaves them: the
    /// engine speed before [Self::synchronize] sets it to the transmission motorshaft speed, and the throttle of
    /// the synchronization before. A compiled step updates afresh for NSC contacts or after a forced system
    /// update (ChSystem.cpp:1661-1671). When replaying a compiled relocation, disable this lag for the first
    /// step after the move (ChVehicle.cpp:214). For ordinary steps without contacts this setting mirrors
    /// [Self::set_brake_lag] for the brakes. The setting is off by default. The engine then uses the speed and
    /// throttle of the present synchronization. The first step after installation takes the present torques either way, as
    /// the compiled first step updates before it starts.
    pub fn set_powertrain_lag(&mut self, lag: bool) {
        self.powertrain_lag = lag;
    }

    /// The switch of [Self::set_powertrain_lag].
    pub fn powertrain_lag(&self) -> bool {
        self.powertrain_lag
    }

    /// The engine and converter torques that the next [Self::advance] applies with [Self::set_powertrain_lag]:
    /// those of the state after the last step or restart. None before the first step and without a shaft
    /// powertrain.
    pub fn last_update_torques(&self) -> Option<ShaftTorques> {
        self.last_update
    }

    /// `DisconnectDriveline`: disable the axle differentials and their
    /// locking clutches (`SetDisabled`, which keeps the modulation), as
    /// ChShaftsDriveline2WD/4WD/6WD/8WD::Disconnect do.
    /// The wheels then turn free of the driveline. Repeated calls change
    /// nothing. Returns None, with the train unchanged, for IDs that do not
    /// match it.
    pub fn disconnect_driveline(&mut self, train: &mut Train) -> Option<()> {
        if self.disconnected {
            return Some(());
        }
        match &mut self.fitted.line {
            Some(line) => line.disconnect(train, false)?,
            None => {
                self.car.line.disconnect(train)?;
            }
        }
        self.disconnected = true;
        Some(())
    }

    /// `LockAxleDifferential(axle, lock)`: engage (modulation 1) or release
    /// (0) the locking clutch of the differential of axle `axle` (from 0, the
    /// front), or of every driven axle for None (`axle = -1`). Each clutch
    /// transmits at most the locking torque of the driveline file. A single
    /// driven axle has one differential, which any index addresses, as
    /// ChShaftsDriveline2WD ignores the argument. With two driven axles, an
    /// axle that is not driven is refused, where ChShaftsDriveline4WD prints a
    /// warning and changes nothing. After [Self::disconnect_driveline] the
    /// axle clutches are disabled: the modulation is stored but transmits
    /// nothing, as in C++. None, with the train
    /// unchanged, for such an axle, an analytical driveline, for which
    /// ChDrivelineWV prints a warning and changes nothing, or IDs that do not match the train.
    pub fn lock_axle_differential(
        &self,
        train: &mut Train,
        axle: Option<usize>,
        lock: bool,
    ) -> Option<()> {
        if self.fitted.line.is_some() {
            return None;
        }
        // ChShaftsDriveline*WD compares the vehicle axle with m_driven_axles; the
        // driveline takes the index among the driven axles. 2WD ignores it.
        let axle = match axle {
            Some(a) if self.car.line.num_driven_axles() > 1 => {
                Some(self.car.driven.iter().position(|&d| d == a)?)
            }
            other => other,
        };
        self.car.line.lock_axle_differential(train, axle, lock)
    }

    /// `LockCentralDifferential(which, lock)`: engage or release a locking
    /// clutch between the axles, every one for None (`which = -1`); see
    /// [crate::driveline::ShaftDriveline::lock_central_differential] for the
    /// numbers. [Self::disconnect_driveline] leaves these clutches enabled, as
    /// the compiled ChShaftsDriveline4WD::Disconnect does. None, with the
    /// train unchanged, for a driveline without a central differential
    /// (ChShaftsDriveline2WD prints a warning), an unknown `which` or IDs that
    /// do not match the train.
    pub fn lock_central_differential(
        &self,
        train: &mut Train,
        which: Option<usize>,
        lock: bool,
    ) -> Option<()> {
        self.car.line.lock_central_differential(train, which, lock)
    }

    /// True after [Self::disconnect_driveline].
    pub fn is_driveline_disconnected(&self) -> bool {
        self.disconnected
    }

    /// IDs of the bodies that the installation added to the system.
    pub fn body_range(&self) -> Range<usize> {
        self.bodies.clone()
    }

    /// Count the bodies `first..end`, which the vehicle class adds right behind those of its subsystems, among the
    /// bodies of the vehicle. None, unchanged, for a range that does not follow.
    pub(crate) fn take_bodies(&mut self, first: usize, end: usize) -> Option<()> {
        (first == self.bodies.end && end >= first).then(|| self.bodies.end = end)
    }

    /// `GetMinTurningRadius`: the declared minimum turning radius in metres,
    /// or 20 when the vehicle file has none.
    pub fn min_turning_radius(&self) -> f64 {
        self.turning_radius
    }

    /// `GetMaxSteeringAngle` in radians: the declared angle, or else
    /// `asin(wheelbase / (radius - track / 2))` with the track of the front
    /// axle, which `WheeledVehicle::Create` evaluates. None when that ratio
    /// lies outside [-1, 1], where the compiled class returns NaN.
    pub fn max_steering_angle(&self) -> Option<f64> {
        self.steering_angle
    }

    /// `GetRefFrame`: the chassis reference frame with its velocity and
    /// acceleration in world axes.
    pub fn ref_frame(&self, world: &System) -> Option<MovingFrame> {
        self.car.chassis.reference_moving_frame(world)
    }

    /// `GetSpeed`: forward speed of the chassis reference frame in m/s.
    pub fn speed(&self, world: &System) -> Option<f64> {
        Some(self.car.chassis.kinematics(world)?.speed())
    }

    /// `GetMass`: the sum of the masses of the vehicle bodies in kg,
    /// tires included, as `ChWheeledVehicle::InitializeInertiaProperties`
    /// adds the subsystems.
    pub fn mass(&self, world: &System) -> Option<f64> {
        Some(self.inertia(world)?.mass)
    }

    /// The sums of `UpdateInertiaProperties` over the vehicle bodies: mass
    /// in kg, mass-weighted center of mass in kg·m and inertia in kg·m²
    /// about the world origin in world axes. Each body enters with its
    /// principal frame. The trailer of [Self::attach_trailer] is not part of
    /// the vehicle.
    pub fn inertia(&self, world: &System) -> Option<InertiaSum> {
        let mut sum = InertiaSum::default();
        let end = self.trailer().map_or(self.bodies.end, |t| t.first_body);
        for id in self.bodies.start..end {
            let body = world.body(id)?;
            sum.add(&PartInertia {
                mass: body.mass(),
                com: body.frame(),
                inertia: Matrix33::diagonal(body.inertia),
                transform: Frame::IDENTITY,
            })?;
        }
        Some(sum)
    }

    /// `GetSpindleOmega` of the inside wheels of the first two axles, front
    /// left, front right, rear left, rear right: the speed of each suspension
    /// axle shaft in rad/s, negative when the vehicle rolls forward.
    /// [Self::wheel_omegas] gives every axle.
    pub fn spindle_omegas(&self, train: &Train) -> Option<[f64; 4]> {
        let [fl, fr] = self.car.front.shafts();
        let [rl, rr] = self.car.rear.shafts();
        let mut omegas = [0.; 4];
        for (omega, id) in omegas.iter_mut().zip([fl, fr, rl, rr]) {
            *omega = train.shafts.get(id)?.speed;
        }
        Some(omegas)
    }

    /// `GetTransmission()->asAutomatic()->SetDriveMode(mode)`: forward
    /// (first gear), neutral or reverse, kept by the following
    /// [Self::synchronize] calls. The present mode changes nothing, even after
    /// another gear was selected directly. The simple transmissions are
    /// automatic. None, with the vehicle and the train unchanged, without a
    /// powertrain, for a manual shaft transmission or for IDs that do not
    /// match.
    pub fn set_drive_mode(&mut self, train: &mut Train, mode: DriveMode) -> Option<()> {
        if let Some(simple) = &mut self.simple {
            simple.set_drive_mode(mode);
            self.drive_mode = mode;
            return Some(());
        }
        if let Some(mixed) = &mut self.mixed {
            mixed.select(train, mode)?;
            self.drive_mode = mode;
            return Some(());
        }
        let power = self.power.as_ref()?;
        power.converter?;
        if self.drive_mode != mode {
            power.select_drive_mode(train, mode)?;
            self.drive_mode = mode;
        }
        Some(())
    }

    /// `ChAutomaticTransmission::GetDriveMode`.
    pub fn drive_mode(&self) -> DriveMode {
        self.drive_mode
    }

    /// `ChWheeledVehicle::ApplyParkingBrake(lock)`: lock or free the spindle
    /// revolutes of the axles whose suspension is not steerable
    /// ([SuspensionSpec::steerable](super::SuspensionSpec::steerable)), as
    /// `ChLinkLockRevolute::Lock` does. A locked spindle keeps its present
    /// orientation relative to its carrier, which is what the compiled lock
    /// holds; the release restores the hinge. The present state changes
    /// nothing. A vehicle whose suspensions are all steerable locks no joint
    /// but still reports the brake, as `ParkingBrake` does. None, with the
    /// world and the vehicle unchanged, when a hub joint no longer matches
    /// the world.
    pub fn apply_parking_brake(&mut self, world: &mut System, lock: bool) -> Option<()> {
        if self.parked == lock {
            return Some(());
        }
        let mut joints = Vec::with_capacity(self.parking.len());
        for &(id, free) in &self.parking {
            let Some(&Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation,
            }) = world.joints.get(id)
            else {
                return None;
            };
            let expected = if lock {
                matches!(
                    rotation,
                    Rotation::Hinge { .. } | Rotation::LockRevolute { .. }
                ) && rotation == free
            } else {
                matches!(rotation, Rotation::LockFixed { .. })
            };
            if !expected {
                return None;
            }
            let rotation = if lock {
                let (first, second) = (world.bodies().get(a)?, world.bodies().get(b)?);
                Rotation::LockFixed {
                    marker_a: first.frame().rotation.normalized().conjugate(),
                    marker_b: second.frame().rotation.normalized().conjugate(),
                }
            } else {
                free
            };
            joints.push((
                id,
                Joint::Anchored {
                    a,
                    b,
                    local_a,
                    local_b,
                    rotation,
                },
            ));
        }
        for (id, joint) in joints {
            world.joints[id] = joint;
        }
        self.parked = lock;
        Some(())
    }

    /// `ChWheeledVehicle::ParkingBrake`.
    pub fn parking_brake(&self) -> bool {
        self.parked
    }

    /// `ChWheeledVehicle::EnableBrakeLocking`: with `lock`, a braking input
    /// above 0.99 locks the hub of every wheel and one of at most 0.99
    /// releases it. A brake that is locked when locking is disabled releases
    /// its hub at once. The shaft brakes do not lock, as ChBrakeShafts
    /// ignores the switch. None, with the world unchanged, when a brake no
    /// longer matches the world.
    pub fn enable_brake_locking(&self, world: &mut System, lock: bool) -> Option<()> {
        self.enable_brake_locking_with(world, lock, false)
    }

    /// [Self::enable_brake_locking] with `compiled_quirks`: a brake that is
    /// locked when locking is disabled keeps its hub locked whatever the
    /// braking input, until locking is enabled again and an input of at most
    /// 0.99 releases it, as ChBrakeSimple does ([set_brake_locking_with]).
    pub fn enable_brake_locking_with(
        &self,
        world: &mut System,
        lock: bool,
        compiled_quirks: bool,
    ) -> Option<()> {
        let mut scene = world.clone();
        self.hub_brake_ids()
            .flatten()
            .all(|id| set_brake_locking_with(&mut scene, id, lock, compiled_quirks))
            .then(|| *world = scene)
    }

    /// The hub brakes apply the command of the previous step, as the compiled brakes do in a system without
    /// contacts ([crate::brake::set_brake_lag]); off by default. None, with the world unchanged, when a brake no
    /// longer matches the world.
    pub fn set_brake_lag(&self, world: &mut System, lag: bool) -> Option<()> {
        let mut scene = world.clone();
        self.hub_brake_ids()
            .flatten()
            .all(|id| set_brake_lag(&mut scene, id, lag))
            .then(|| *world = scene)
    }

    /// `ChVehicle::SetChassisCollide`: contact of the chassis and the rear
    /// chassis with every other shape. None when a body does not exist.
    pub fn set_chassis_collide(&mut self, world: &mut System, state: bool) -> Option<()> {
        self.filter_chassis(world, state, self.vehicle_collide)
    }

    /// `ChWheeledVehicle::SetChassisVehicleCollide`: contact of the chassis
    /// and the rear chassis with the families of the
    /// wheels and tires.
    pub fn set_chassis_vehicle_collide(&mut self, world: &mut System, state: bool) -> Option<()> {
        self.filter_chassis(world, self.chassis_collide, state)
    }

    fn filter_chassis(&mut self, world: &mut System, own: bool, vehicle: bool) -> Option<()> {
        let mask = match (own, vehicle) {
            (false, _) => 0,
            (true, true) => u16::MAX,
            (true, false) => !(1 << collision_family::TIRE | 1 << collision_family::WHEEL),
        };
        let bodies = std::iter::once(&self.car.chassis).chain(&self.car.rear_chassis);
        set_masks(world, bodies.map(|c| c.body), mask)?;
        self.chassis_collide = own;
        self.vehicle_collide = vehicle;
        Some(())
    }

    /// `ChWheeledVehicle::SetWheelCollide` (`ChWheel::EnableCollision`):
    /// contact of the shapes on the spindles, the rigid tires, with every
    /// other shape. None when a body does not exist.
    pub fn set_wheel_collide(&self, world: &mut System, state: bool) -> Option<()> {
        let spindles = self.axles().flat_map(Axle::spindles);
        set_masks(world, spindles, if state { u16::MAX } else { 0 })
    }

    /// `GetNumberAxles`, with the axles of a trailer of [Self::attach_trailer].
    pub fn axle_count(&self) -> usize {
        self.axles().count()
    }

    /// `GetWheelbase` in m.
    pub fn wheelbase(&self) -> f64 {
        self.car.wheelbase
    }

    /// `GetSpindlePos`, `GetSpindleRot`, `GetSpindleLinVel` and
    /// `GetSpindleAngVel`: the state of a spindle body in world axes, for
    /// an axle from 0 (front). None for another axle or a missing body.
    pub fn spindle(&self, world: &System, axle: usize, side: Side) -> Option<MovingFrame> {
        let axle = self.axles().nth(axle)?;
        let id = axle.spindles()[usize::from(side == Side::Right)];
        Some(world.body(id)?.moving_frame())
    }

    /// `GetSteeringAngle` in rad, positive to the left: the heading of the
    /// spindle axis in the chassis frame, on its XY plane. None for an axle
    /// that does not exist or a missing body.
    pub fn steering_angle(&self, world: &System, axle: usize, side: Side) -> Option<f64> {
        let spindle = self.spindle(world, axle, side)?.frame.rotation;
        let chassis = self.ref_frame(world)?.frame.rotation;
        let y = chassis.conjugate().rotate(spindle.rotate(Vec3::Y));
        Some(-y.x.atan2(y.y))
    }

    /// The vehicle-level state that the world, the shaft train and their
    /// couplings do not hold: the drive mode, the parking flag, the
    /// disconnect flag, the chassis loads with the IDs of the system loads
    /// that carry them, the state of a simple powertrain, the switch of [Self::set_powertrain_lag] and the torques
    /// of the last update. A checkpoint of the coupled scene together with these
    /// bytes restores a vehicle that continues bit for bit
    /// ([Self::restore_state]). The C++ vehicle checkpoint
    /// (`ChVehicle::WriteCheckpoint`) holds component states only. Mixed powertrains
    /// return None because their exchange state is outside the checkpoint format.
    pub fn save_state(&self) -> Option<Vec<u8>> {
        // The existing checkpoint schema has no mixed-component exchange state.
        if self.mixed.is_some() {
            return None;
        }

        let mut w = Writer::new(STATE_TAG);
        w.u8(match self.drive_mode {
            DriveMode::Forward => 0,
            DriveMode::Neutral => 1,
            DriveMode::Reverse => 2,
        })?;
        w.bool(self.parked)?;
        w.bool(self.disconnected)?;
        w.bool(self.chassis_collide)?;
        w.bool(self.vehicle_collide)?;
        w.usize(self.loads.len())?;
        for entry in &self.loads {
            match entry.kind {
                Ok(values) => {
                    w.u8(0)?;
                    values.into_iter().try_for_each(|v| w.f64(v))?;
                }
                Err(load) => {
                    // Preserve the original wire format for unnamed loads.
                    if entry.name.is_empty() {
                        w.u8(1)?;
                    } else {
                        w.u8(2)?;
                        w.bytes(entry.name.as_bytes())?;
                    }
                    [load.force, load.point, load.torque]
                        .into_iter()
                        .try_for_each(|v| w.vec3(v))?;
                }
            }
            entry.ids.into_iter().try_for_each(|id| w.usize(id))?;
        }
        // The simple powertrain: its gear and the queries of the last update,
        // which hold the motorshaft speed and torque that the next one reads.
        if let Some(p) = &self.simple {
            let q = p.queries();
            w.i64(i64::from(p.gear()))?;
            [
                q.motor_speed,
                q.motorshaft_torque,
                q.driveshaft_torque,
                q.motorshaft_speed,
                q.gear_ratio,
            ]
            .into_iter()
            .try_for_each(|v| w.f64(v))?;
        }
        // The driveshaft speed that an analytical driveline passes to the powertrain at the next synchronization.
        if let Some(line) = &self.fitted.line {
            w.f64(line.output_driveshaft_speed())?;
        }
        // The powertrain lag and the torques of the last update that the next step applies with it.
        w.bool(self.powertrain_lag)?;
        w.bool(self.last_update.is_some())?;
        if let Some(t) = self.last_update {
            [t.engine, t.converter[0], t.converter[1], t.converter[2]]
                .into_iter()
                .try_for_each(|v| w.f64(v))?;
        }
        // The load lag and the values that the next steps apply with it.
        w.bool(self.load_lag)?;
        w.bool(self.held.is_some())?;
        for values in std::iter::once(&self.commanded).chain(&self.held) {
            w.usize(values.len())?;
            for load in values {
                [load.force, load.point, load.torque]
                    .into_iter()
                    .try_for_each(|v| w.vec3(v))?;
            }
        }
        Some(w.finish())
    }

    /// Take the state of [Self::save_state] back after `world` and `train`
    /// were restored from the checkpoint taken with it. None, with the
    /// vehicle unchanged, for bytes that do not decode or a state that does
    /// not match the world and the train: a drive mode other than forward
    /// without a powertrain, a simple powertrain whose gear and queries do
    /// not fit its gear box, hub joints that are not locked as the parking
    /// flag says, axle clutches
    /// that are not disabled as the disconnect flag says, or loads that are
    /// not the force and torque loads of the chassis.
    pub fn restore_state(&mut self, bytes: &[u8], world: &System, train: &Train) -> Option<()> {
        // The existing checkpoint schema has no mixed-component exchange state.
        if self.mixed.is_some() {
            return None;
        }

        let mut r = Reader::new(bytes, STATE_TAG)?;
        let drive_mode = match r.u8()? {
            0 => DriveMode::Forward,
            1 => DriveMode::Neutral,
            2 => DriveMode::Reverse,
            _ => return None,
        };
        let (parked, disconnected) = (r.bool()?, r.bool()?);
        let (chassis_collide, vehicle_collide) = (r.bool()?, r.bool()?);
        let count = r.count(1 + 3 * 8 + 2 * 4)?;
        if count > MAX_CHASSIS_LOADS {
            return None;
        }
        let mut loads = Vec::with_capacity(count);
        for _ in 0..count {
            let tag = r.u8()?;
            let name = if tag == 2 {
                let bytes = r.bytes()?;
                if bytes.len() > crate::physics::object::MAX_NAME {
                    return None;
                }
                std::str::from_utf8(bytes).ok()?.to_owned()
            } else {
                String::new()
            };
            let kind = match tag {
                0 => Ok([r.f64()?, r.f64()?, r.f64()?]),
                1 | 2 => Err(ChassisLoad {
                    force: r.vec3()?,
                    point: r.vec3()?,
                    torque: r.vec3()?,
                }),
                _ => return None,
            };
            loads.push(ExternalLoad {
                name,
                kind,
                ids: [r.usize()?, r.usize()?],
            });
        }
        let simple = match &self.simple {
            Some(p) => {
                let gear = i32::try_from(r.i64()?).ok()?;
                let mut values = [0.; 5];
                for v in &mut values {
                    *v = r.f64()?;
                }
                let [motor_speed, motorshaft_torque, driveshaft_torque, motorshaft_speed, gear_ratio] =
                    values;
                let mut p = p.clone();
                let last = PowertrainQueries {
                    motor_speed,
                    motorshaft_torque,
                    driveshaft_torque,
                    motorshaft_speed,
                    gear,
                    gear_ratio,
                    ..PowertrainQueries::default()
                };
                p.resume(drive_mode, gear, last)?;
                Some(p)
            }
            None => None,
        };
        let mut line = self.fitted.line.clone();
        if let Some(line) = &mut line {
            line.resume(r.f64()?, !disconnected)?;
        }
        let powertrain_lag = r.bool()?;
        let last_update = if r.bool()? {
            let t = ShaftTorques {
                engine: r.f64()?,
                converter: [r.f64()?, r.f64()?, r.f64()?],
            };
            // Torques exist only for a shaft powertrain, and only finite ones.
            if self.power.is_none()
                || !t.engine.is_finite()
                || !t.converter.iter().all(|v| v.is_finite())
            {
                return None;
            }
            Some(t)
        } else {
            None
        };
        let (load_lag, has_held) = (r.bool()?, r.bool()?);
        let mut values = || {
            let count = r.count(3 * 3 * 8)?;
            (count <= loads.len()).then_some(())?;
            let mut list = Vec::with_capacity(count);
            for _ in 0..count {
                let load = ChassisLoad {
                    force: r.vec3()?,
                    point: r.vec3()?,
                    torque: r.vec3()?,
                };
                load.valid().then_some(())?;
                list.push(load);
            }
            Some(list)
        };
        let commanded = values()?;
        let held = if has_held { Some(values()?) } else { None };
        if !r.done() || (has_held && !load_lag) {
            return None;
        }
        // No gear check: a gear selected on the train directly leaves the
        // mode as it was, as ChTransmission::SetGear does.
        if self.power.is_none() && self.simple.is_none() && drive_mode != DriveMode::Forward {
            return None;
        }
        let hubs_match = self.parking.iter().all(|&(id, free)| {
            matches!(world.joints.get(id), Some(Joint::Anchored { rotation, .. })
                if if parked { matches!(rotation, Rotation::LockFixed { .. }) } else { *rotation == free })
        });
        let shafts = &self.car.line;
        let first = shafts
            .differentials
            .len()
            .checked_sub(shafts.carriers.len())?;
        let clutches_match = shafts.locks.get(first..)?.iter().all(|&id| {
            train
                .clutch_state(id)
                .is_some_and(|c| c.disabled == disconnected)
        });
        let body = self.car.chassis.body;
        let loads_match = loads.iter().all(|entry| {
            let [force, torque] = entry.ids;
            force != torque
                && matches!((world.loads.get(force), world.loads.get(torque)),
                    (Some(f), Some(t)) if f.body == body && t.body == body
                        && f.point.is_some() && t.point.is_none())
        });
        if !(hubs_match && clutches_match && loads_match) {
            return None;
        }
        self.drive_mode = drive_mode;
        self.simple = simple;
        self.fitted.line = line;
        self.parked = parked;
        self.disconnected = disconnected;
        self.chassis_collide = chassis_collide;
        self.vehicle_collide = vehicle_collide;
        self.loads = loads;
        self.powertrain_lag = powertrain_lag;
        self.last_update = last_update;
        self.load_lag = load_lag;
        self.commanded = commanded;
        self.held = held;
        Some(())
    }

    /// Current gear of the powertrain: −1, 0 or a forward gear.
    pub fn gear(&self, train: &Train) -> Option<i32> {
        match (&self.power, &self.simple) {
            (Some(p), _) => p.gear(train),
            (None, Some(p)) => Some(p.gear()),
            (None, None) => self.mixed.as_ref()?.gear(train),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        coupled::Coupling,
        vehicle_models::wrapper::{
            BrakeType, EngineKind, TireKind, TransmissionKind, VehicleModel,
        },
    };

    /// The loads act in the axes of the COM frame, which has the orientation of the reference frame, for a chassis with
    /// products of inertia too: ARTcar_Chassis (ARTcar_Chassis.cpp:41) turns the principal axes of its body. The replay of
    /// tests/models_fleet_wrappers.rs compares the motion of that vehicle under drag with the compiled one.
    #[test]
    fn loads_act_in_the_axes_of_the_reference_frame() {
        let mut model = VehicleModel::new("ARTcar").unwrap();
        model.set_tire_type(TireKind::TMeasy);
        let turned = Quat::from_axis_angle(Vec3::Z, 0.3);
        assert!(model.set_init_position(Frame::new(Vec3::Z, turned)));
        assert!(model.set_init_fwd_vel(4.));
        assert!(model.set_aerodynamic_drag(0.5, 50., 1.2));
        let mut m = model.initialize().unwrap();
        let load = ChassisLoad {
            force: Vec3::new(3., -4., 5.),
            point: Vec3::new(0.1, 0.02, -0.03),
            torque: Vec3::new(0.4, -0.5, 0.6),
        };
        m.vehicle.add_external_load(&mut m.world, load).unwrap();
        m.synchronize(&DriverCommands::default()).unwrap();
        let body = &m.world.bodies()[m.chassis_body()];
        let axes = m.ref_frame().unwrap().frame.rotation;
        let principal = axes.conjugate() * body.orientation;
        assert!(principal.x.hypot(principal.y).hypot(principal.z) > 1e-3);
        let drag = Vec3::new(-0.5 * 0.5 * 50. * 1.2 * 16., 0., 0.);
        let expected = [
            (drag, Some(Vec3::ZERO)),
            (Vec3::ZERO, None),
            (load.force, Some(load.point)),
            (load.torque, None),
        ];
        assert_eq!(m.world.loads.len(), expected.len());
        for (l, (vector, point)) in m.world.loads.iter().zip(expected) {
            assert!(l.local && l.point.is_some() == point.is_some());
            let near = |local: Vec3, com: Vec3| {
                let error = (body.orientation.rotate(local) - axes.rotate(com)).norm();
                assert!(error <= 1e-13 * com.norm().max(1.), "{local:?} for {com:?}");
            };
            near(l.vector, vector);
            if let Some(p) = point {
                near(l.point.unwrap(), p);
            }
        }
    }

    /// The engine and transmission blocks of a chassis with products of inertia (Ixz = -402.7 kg·m² of
    /// FMTV_ChassisFront.cpp:34) turn about the X axis of the reference frame, as in ChEngineShafts::Initialize, and
    /// not about the first principal axis, 16 degrees off.
    #[test]
    fn the_powertrain_turns_about_the_axis_of_the_reference_frame() {
        let model = VehicleModel::new("LMTV").unwrap();
        let built = model.initialize().unwrap();
        let chassis = &built.vehicle.car.chassis;
        assert_ne!(chassis.reference.rotation, Quat::IDENTITY);
        let forward = chassis.reference_frame(&built.world).unwrap().rotation;
        let body = built.world.body(chassis.body).unwrap();
        for id in built.vehicle.power.unwrap().couplings {
            let Coupling::Rotation { axis, .. } = built.links.links[id] else {
                panic!("not a block");
            };
            let error = body.orientation.rotate(axis) - forward.rotate(Vec3::X);
            assert!(error.norm() < 1e-14, "{error:?}");
        }
    }

    /// A step in which a hub locks or releases applies no input of the step before, although the lags of the compiled
    /// vehicle are on: `ChLinkLock::RebuildLink` marks the system out of date (ChLinkLock.cpp:1935). Every other step
    /// of the compiled vehicle has the lags.
    #[test]
    fn a_hub_that_locks_or_releases_ends_every_lag_of_the_step() {
        let mut model = VehicleModel::new("mrole_Reduced").unwrap();
        model.set_brake_type(BrakeType::Simple);
        model.set_engine_type(EngineKind::Shafts);
        model.set_transmission_type(TransmissionKind::AutomaticShafts);
        model.enable_brake_locking(true);
        model.set_compiled_quirks(true);
        assert!(model.set_init_fwd_vel(20.));
        assert!(model.set_aerodynamic_drag(0.5, 50., 1.2));
        let mut m = model.initialize().unwrap();
        let commands = |steering, throttle, braking| {
            let mut d = DriverCommands::default();
            assert!(d.set_steering(steering) && d.set_throttle(throttle) && d.set_braking(braking));
            d
        };
        // The steering changes slowly, so that the recovery speed limit does not cut the correction of the rack. The
        // brakes of a locked hub have no torque that could be late.
        let steps = [
            (commands(0.001, 0.2, 0.), None),
            (commands(0.002, 0.6, 0.5), Some(false)),
            (commands(0.001, 1., 1.), Some(true)),
            (commands(0.003, 0.4, 0.995), Some(false)),
            (commands(0.002, 0.9, 0.5), Some(true)),
            (commands(0.001, 0.1, 0.4), Some(false)),
        ];
        for (i, (driver, afresh)) in steps.into_iter().enumerate() {
            let mut late = [false; 4].map(|_| m.clone());
            let [steering, power, brake, load] = &mut late;
            steering
                .vehicle
                .set_steering_lag(&mut steering.world, false)
                .unwrap();
            power.vehicle.set_powertrain_lag(false);
            brake
                .vehicle
                .set_brake_lag(&mut brake.world, false)
                .unwrap();
            load.vehicle.set_load_lag(false);
            let step = |m: &mut crate::vehicle_models::wrapper::ModelVehicle| {
                m.synchronize(&driver).unwrap();
                m.advance(1e-3).unwrap();
                let bodies = m.world.bodies().iter();
                let mut state: Vec<f64> = bodies
                    .flat_map(|b| {
                        let (v, w) = (b.velocity, b.angular_velocity);
                        [v.x, v.y, v.z, w.x, w.y, w.z]
                    })
                    .collect();
                state.extend(m.train.shafts.iter().map(|s| s.speed));
                state
            };
            let state = step(&mut m);
            for (name, late) in ["steering", "powertrain", "brake", "load"]
                .into_iter()
                .zip(&mut late)
            {
                if let Some(afresh) = afresh.filter(|_| i != 3 || name != "brake") {
                    assert_eq!(step(late) == state, afresh, "step {i}: {name}");
                }
            }
        }
    }
}
