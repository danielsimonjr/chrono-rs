//! ChWheeledVehicle::Synchronize and Advance for a vehicle that
//! [VehicleSpec::install] built, with an optional ChPowertrainAssembly of
//! shaft engine and transmission files ([ShaftPowertrainAssembly]) or of a
//! simple engine and transmission without shafts ([MapPowertrain]).
//!
//! Synchronize follows the C++ order: it reads the powertrain output torque
//! and the driveline speed of the last step, passes the speed to the
//! powertrain, the torque to the driveline input shaft, the steering input to
//! the steering actuator and the braking input to the four hub brakes. The
//! tires of the [System] evaluate their forces on the spindles inside the
//! step. Advance takes one coupled step of the bodies and the shafts.
use super::{Vehicle, VehicleSpec};
use crate::{
    archive::{Reader, Writer},
    brake::set_braking,
    coupled::Couplings,
    joints::{Joint, Rotation},
    kinematics::MovingFrame,
    loads::{BodyLoad, Modulation},
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    physics::{Body, System},
    powertrain::{
        ConfiguredPowertrain, DriveMode, DriveOutput, ShaftPowertrainAssembly, ShaftPowertrainSpec,
    },
    shaft::{checkpoint::Train, Error, Link},
    steering::set_steering,
    vehicle_core::{DriverCommands, InertiaSum, PartInertia},
};
use std::ops::Range;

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
#[derive(Clone, Copy, Debug, PartialEq)]
struct ExternalLoad {
    /// `ChassisDragForce` with the drag coefficient, the area in m² and the
    /// air density in kg/m³, or values that the caller updates.
    kind: Result<[f64; 3], ChassisLoad>,
    ids: [usize; 2],
}

/// A ChPowertrainAssembly of an engine and an automatic transmission without
/// shafts (`ChEngineSimpleMap` or `ChEngineSimple` with
/// `ChAutomaticTransmissionSimpleMap` or `ChAutomaticTransmissionSimpleCVT`):
/// the [ConfiguredPowertrain] and the outputs of its last Synchronize.
#[derive(Clone, Debug, PartialEq)]
pub struct MapPowertrain {
    /// The engine and the transmission with their gear state.
    pub power: ConfiguredPowertrain,
    /// The outputs of the last Synchronize; None before the first.
    pub last: Option<DriveOutput>,
    /// `ChEngine::GetMotorSpeed` in rad/s: the motorshaft speed that the
    /// engine read in the last Synchronize (the transmission output of the
    /// one before), 0 before the second.
    pub engine_speed: f64,
}

impl MapPowertrain {
    /// The engine and transmission at rest, in first gear.
    pub fn new(power: ConfiguredPowertrain) -> Self {
        Self {
            power,
            last: None,
            engine_speed: 0.,
        }
    }

    /// `ChPowertrainAssembly::GetOutputTorque` in N·m: the driveshaft torque
    /// of the last Synchronize, 0 before the first.
    pub fn output_torque(&self) -> f64 {
        self.last.map_or(0., |o| o.shaft_torque)
    }
}

/// An installed wheeled vehicle stepped as ChWheeledVehicle does. Lengths
/// are in m, speeds in m/s, angular speeds in rad/s and torques in N·m.
#[derive(Clone, Debug, PartialEq)]
pub struct WheeledVehicle {
    /// Component IDs of the installed assembly.
    pub car: Vehicle,
    /// The powertrain, if one was installed.
    pub power: Option<ShaftPowertrainAssembly>,
    /// The simple-map powertrain, if one was installed with
    /// [Self::install_map]; then [Self::synchronize_powered] steps it.
    pub map: Option<MapPowertrain>,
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
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
    ) -> Option<Self> {
        let first = world.bodies().len();
        spec.install_with(
            (world, train, couplings),
            frame,
            speed,
            [0.; 4],
            |car, world, train, links| {
                let steering_angle = match spec.steering_angle {
                    Some(angle) => Some(angle),
                    None => super::estimate_steering_angle(
                        world,
                        &car.chassis,
                        car.front.spindles(),
                        car.wheelbase,
                        spec.turning_radius,
                    )?,
                };
                let mut parking = Vec::new();
                for (axle, part) in [&car.front, &car.rear].into_iter().zip(&spec.axles) {
                    if !part.suspension.steerable() {
                        for id in axle.hubs() {
                            let Joint::Anchored { rotation, .. } = world.joints.get(id)? else {
                                return None;
                            };
                            parking.push((id, *rotation));
                        }
                    }
                }
                let power = match power {
                    Some(p) => Some(p.install_assembly(world, train, links, car.chassis.body)?),
                    None => None,
                };
                Some(Self {
                    car,
                    power,
                    map: None,
                    bodies: first..world.bodies().len(),
                    disconnected: false,
                    turning_radius: spec.turning_radius,
                    steering_angle,
                    drive_mode: DriveMode::Forward,
                    parking,
                    parked: false,
                    loads: Vec::new(),
                })
            },
        )
    }

    /// [Self::install] with the simple-map powertrain `power` in place of a
    /// shaft powertrain: `InitializePowertrain` of an engine and an automatic
    /// transmission that add no shafts. Step the vehicle with
    /// [Self::synchronize_powered]. Invalid input leaves the three systems
    /// unchanged.
    pub fn install_map(
        spec: &VehicleSpec,
        power: ConfiguredPowertrain,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
    ) -> Option<Self> {
        let mut car = Self::install(spec, None, systems, frame, speed)?;
        car.map = Some(MapPowertrain::new(power));
        Some(car)
    }

    /// `ChWheeledVehicle::Synchronize(time, driver_inputs)` with the clamped
    /// inputs of a [DriverCommands]. The automatic transmission shifts in
    /// [Self::advance], at the start of the step, with the clock of the
    /// gearbox. Returns None and leaves both systems unchanged when an ID
    /// does not match the system, and for a vehicle with a simple-map
    /// powertrain, whose state only [Self::synchronize_powered] advances.
    pub fn synchronize(
        &self,
        world: &mut System,
        train: &mut Train,
        driver: &DriverCommands,
    ) -> Option<()> {
        if self.map.is_some() {
            return None;
        }
        self.synchronize_with(world, train, driver, None)
    }

    /// `ChWheeledVehicle::Synchronize(time, driver_inputs)` of a vehicle with
    /// any powertrain or none. A simple-map powertrain applies the driveshaft
    /// torque of its last Synchronize to the driveline, then synchronizes with
    /// the driveshaft speed of the last step, as ChPowertrainAssembly does:
    /// the engine with the motorshaft speed of the transmission, the
    /// transmission with the engine torque of the last Synchronize and the
    /// drive mode of [Self::set_drive_mode]. Returns None and leaves the
    /// vehicle and both systems unchanged when an ID does not match or the
    /// powertrain refuses the speed.
    pub fn synchronize_powered(
        &mut self,
        world: &mut System,
        train: &mut Train,
        driver: &DriverCommands,
    ) -> Option<()> {
        let Some(map) = &self.map else {
            return self.synchronize_with(world, train, driver, None);
        };
        let speed = train.shafts.get(self.car.line.drive)?.speed;
        let mut next = map.clone();
        let throttle = driver.inputs().throttle;
        let out = next.power.synchronize(speed, throttle, self.drive_mode)?;
        next.engine_speed = map.last.map_or(0., |o| o.motor_speed);
        next.last = Some(out);
        self.synchronize_with(world, train, driver, Some(map.output_torque()))?;
        self.map = Some(next);
        Some(())
    }

    /// The common part of [Self::synchronize] and [Self::synchronize_powered]:
    /// `torque` is the output torque of a simple-map powertrain, None for the
    /// shaft powertrain or none.
    fn synchronize_with(
        &self,
        world: &mut System,
        train: &mut Train,
        driver: &DriverCommands,
        torque: Option<f64>,
    ) -> Option<()> {
        let inputs = driver.inputs();
        let drive = self.car.line.drive;
        let speed = train.shafts.get(drive)?.speed;
        let torque = match (&self.power, torque) {
            (_, Some(t)) => t,
            (Some(p), None) => p.output_torque(train)?,
            (None, None) => 0.,
        };
        let mut shafts = train.clone();
        if let Some(p) = &self.power {
            p.synchronize(&mut shafts, inputs.throttle, inputs.clutch, None, speed)?;
        }
        shafts.shafts[drive].torque = torque;
        let mut scene = world.clone();
        self.update_loads(&mut scene)?;
        if !set_steering(&mut scene, self.car.steering.actuator(), inputs.steering)
            || !self
                .car
                .brakes
                .iter()
                .all(|&id| set_braking(&mut scene, id, inputs.brake))
        {
            return None;
        }
        *world = scene;
        *train = shafts;
        Some(())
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
        load.valid().then_some(())?;
        self.add_load(world, Err(load))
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
        if self.loads.len() >= MAX_CHASSIS_LOADS {
            return None;
        }
        let body = self.car.chassis.body;
        let position = world.bodies().get(body)?.position;
        let load = |point| BodyLoad {
            body,
            vector: Vec3::ZERO,
            local: false,
            point,
            point_local: false,
            reaction: None,
            modulation: Modulation::Constant(1.),
            compiled_frame: None,
        };
        let mut trial = world.clone();
        let ids = [
            trial.add_load(load(Some(position)))?,
            trial.add_load(load(None))?,
        ];
        *world = trial;
        self.loads.push(ExternalLoad { kind, ids });
        Some(self.loads.len() - 1)
    }

    /// `ChChassis::Synchronize`: evaluate each external load with the present
    /// motion of the chassis and set the force and torque loads that carry
    /// it, in world axes.
    fn update_loads(&self, world: &mut System) -> Option<()> {
        if self.loads.is_empty() {
            return Some(());
        }
        let kinematics = self.car.chassis.kinematics(world)?;
        let com = kinematics.com.frame;
        for entry in &self.loads {
            let load = match entry.kind {
                Ok([cd, area, density]) => ChassisLoad {
                    force: kinematics.drag_force(cd, area, density)?,
                    ..ChassisLoad::default()
                },
                Err(load) => load,
            };
            let [force, torque] = entry.ids;
            let (f, t) = (world.loads.get(force)?, world.loads.get(torque)?);
            if f.body != self.car.chassis.body
                || t.body != f.body
                || f.point.is_none()
                || t.point.is_some()
            {
                return None;
            }
            world.loads[force].vector = com.rotation.rotate(load.force);
            world.loads[force].point = Some(com.position + com.rotation.rotate(load.point));
            world.loads[torque].vector = com.rotation.rotate(load.torque);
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

    /// `ChWheeledVehicle::Advance`: one coupled step of `step` seconds.
    pub fn advance(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        step: f64,
    ) -> Result<(), Error> {
        couplings.step(world, train, step)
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
        let line = &self.car.line;
        let axles = line.carriers.len();
        let first = line.differentials.len().checked_sub(axles)?;
        let mut trial = train.clone();
        for (&planetary, &clutch) in line.differentials[first..].iter().zip(&line.locks[first..]) {
            let Some(&Link::Planetary { a, b, c, ratios }) = trial.links.get(planetary) else {
                return None;
            };
            let id = trial.add_phased_planetary([a, b, c], ratios)?;
            if !trial.set_planetary_disabled(id, true) {
                return None;
            }
            let disabled = trial.links.pop()?;
            trial.links[planetary] = disabled;
            if !trial.set_clutch_disabled(clutch, true) {
                return None;
            }
        }
        *train = trial;
        self.disconnected = true;
        Some(())
    }

    /// `LockAxleDifferential(axle, lock)`: engage (modulation 1) or release
    /// (0) the locking clutch of the differential of axle `axle` (0 front, 1
    /// rear), or of every driven axle for None (`axle = -1`). Each clutch
    /// transmits at most the locking torque of the driveline file. A single
    /// driven axle has one differential, which any index addresses, as
    /// ChShaftsDriveline2WD ignores the argument. With two driven axles, an
    /// axle that is not driven is refused, where ChShaftsDriveline4WD prints a
    /// warning and changes nothing. After [Self::disconnect_driveline] the
    /// axle clutches are disabled: the modulation is stored but transmits
    /// nothing, as in C++. None, with the train
    /// unchanged, for such an axle or IDs that do not match the train.
    pub fn lock_axle_differential(
        &self,
        train: &mut Train,
        axle: Option<usize>,
        lock: bool,
    ) -> Option<()> {
        let line = &self.car.line;
        let first = line.differentials.len().checked_sub(line.carriers.len())?;
        let clutches = line.locks.get(first..)?;
        let chosen: Vec<usize> = match (clutches, axle) {
            ([one], _) => vec![*one],
            (all, None) => all.to_vec(),
            (all, Some(axle)) => {
                let k = self.car.driven.iter().position(|&a| a == axle)?;
                vec![*all.get(k)?]
            }
        };
        Self::set_clutches(train, &chosen, if lock { 1. } else { 0. })
    }

    /// `LockCentralDifferential(0, lock)`: engage or release the locking
    /// clutch of the central differential of a two-axle driveline, which
    /// [Self::disconnect_driveline] leaves enabled, as the compiled
    /// ChShaftsDriveline4WD::Disconnect does. None, with the train unchanged,
    /// for a driveline without a central differential (ChShaftsDriveline2WD
    /// prints a warning) or IDs that do not match the train.
    pub fn lock_central_differential(&self, train: &mut Train, lock: bool) -> Option<()> {
        let line = &self.car.line;
        if line.carriers.len() != 2 || line.differentials.len() != 3 || !line.groups.is_empty() {
            return None;
        }
        Self::set_clutches(train, &line.locks[..1], if lock { 1. } else { 0. })
    }

    /// `ChShaftsClutch::SetModulation` on each clutch, all or none.
    fn set_clutches(train: &mut Train, clutches: &[usize], value: f64) -> Option<()> {
        let mut trial = train.clone();
        for &id in clutches {
            trial.set_clutch_modulation(id, value).then_some(())?;
        }
        *train = trial;
        Some(())
    }

    /// True after [Self::disconnect_driveline].
    pub fn is_driveline_disconnected(&self) -> bool {
        self.disconnected
    }

    /// IDs of the bodies that the installation added to the system.
    pub fn body_range(&self) -> Range<usize> {
        self.bodies.clone()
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
    /// principal frame.
    pub fn inertia(&self, world: &System) -> Option<InertiaSum> {
        let mut sum = InertiaSum::default();
        for id in self.bodies.clone() {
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

    /// `GetSpindleOmega` of the four inside wheels, front left, front
    /// right, rear left, rear right: the speed of each suspension axle shaft
    /// in rad/s, negative when the vehicle rolls forward.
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
    /// another gear was selected directly. A simple-map transmission takes the
    /// mode in the next [Self::synchronize_powered]. None, with the vehicle and
    /// the train unchanged, without a powertrain, for a manual transmission or
    /// for IDs that do not match.
    pub fn set_drive_mode(&mut self, train: &mut Train, mode: DriveMode) -> Option<()> {
        if self.map.is_some() {
            // The gear box of the simple-map transmission takes the mode in
            // its next Synchronize.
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

    /// The vehicle-level state that the world, the shaft train and their
    /// couplings do not hold: the drive mode, the parking flag, the
    /// disconnect flag and the chassis loads with the IDs of the system loads
    /// that carry them. A checkpoint of the coupled scene together with these
    /// bytes restores a vehicle that continues bit for bit
    /// ([Self::restore_state]). The C++ vehicle checkpoint
    /// (`ChVehicle::WriteCheckpoint`) holds component states only. None for a
    /// vehicle with a simple-map powertrain, whose state is not in the bytes.
    pub fn save_state(&self) -> Option<Vec<u8>> {
        // The state of a simple-map powertrain is not in these bytes.
        if self.map.is_some() {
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
        w.usize(self.loads.len())?;
        for entry in &self.loads {
            match entry.kind {
                Ok(values) => {
                    w.u8(0)?;
                    values.into_iter().try_for_each(|v| w.f64(v))?;
                }
                Err(load) => {
                    w.u8(1)?;
                    [load.force, load.point, load.torque]
                        .into_iter()
                        .try_for_each(|v| w.vec3(v))?;
                }
            }
            entry.ids.into_iter().try_for_each(|id| w.usize(id))?;
        }
        Some(w.finish())
    }

    /// Take the state of [Self::save_state] back after `world` and `train`
    /// were restored from the checkpoint taken with it. None, with the
    /// vehicle unchanged, for bytes that do not decode or a state that does
    /// not match the world and the train: a vehicle with a simple-map
    /// powertrain, a drive mode other than forward
    /// without a powertrain, hub joints that are not locked as the parking
    /// flag says, axle clutches
    /// that are not disabled as the disconnect flag says, or loads that are
    /// not the force and torque loads of the chassis.
    pub fn restore_state(&mut self, bytes: &[u8], world: &System, train: &Train) -> Option<()> {
        let mut r = Reader::new(bytes, STATE_TAG)?;
        let drive_mode = match r.u8()? {
            0 => DriveMode::Forward,
            1 => DriveMode::Neutral,
            2 => DriveMode::Reverse,
            _ => return None,
        };
        let (parked, disconnected) = (r.bool()?, r.bool()?);
        let count = r.count(1 + 3 * 8 + 2 * 4)?;
        if count > MAX_CHASSIS_LOADS {
            return None;
        }
        let mut loads = Vec::with_capacity(count);
        for _ in 0..count {
            let kind = match r.u8()? {
                0 => Ok([r.f64()?, r.f64()?, r.f64()?]),
                1 => Err(ChassisLoad {
                    force: r.vec3()?,
                    point: r.vec3()?,
                    torque: r.vec3()?,
                }),
                _ => return None,
            };
            loads.push(ExternalLoad {
                kind,
                ids: [r.usize()?, r.usize()?],
            });
        }
        if !r.done() {
            return None;
        }
        // No gear check: a gear selected on the train directly leaves the
        // mode as it was, as ChTransmission::SetGear does.
        if self.map.is_some() || (self.power.is_none() && drive_mode != DriveMode::Forward) {
            return None;
        }
        let hubs_match = self.parking.iter().all(|&(id, free)| {
            matches!(world.joints.get(id), Some(Joint::Anchored { rotation, .. })
                if if parked { matches!(rotation, Rotation::LockFixed { .. }) } else { *rotation == free })
        });
        let line = &self.car.line;
        let first = line.differentials.len().checked_sub(line.carriers.len())?;
        let clutches_match = line.locks.get(first..)?.iter().all(|&id| {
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
        self.parked = parked;
        self.disconnected = disconnected;
        self.loads = loads;
        Some(())
    }

    /// Current gear of the powertrain: −1, 0 or a forward gear.
    pub fn gear(&self, train: &Train) -> Option<i32> {
        if let Some(map) = &self.map {
            return Some(map.power.gear());
        }
        self.power.as_ref()?.gear(train)
    }
}
