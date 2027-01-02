//! `ChTrackedVehicle::Synchronize` and `Advance` of a tracked wrapper
//! ([TrackedModel]): [TrackedDrive] adds the brakes, the driveline, the
//! powertrain, the chassis drag and the track shoe forces to the vehicle that
//! [TrackedModel::initialize_in] installs, and steps it.
//!
//! Synchronize follows the C++ order: the driveline combines steering and
//! braking into the two brake inputs, the brakes take them, the powertrain
//! reads the driveshaft speed and the driveline takes the output torque of the
//! powertrain of the last step. Advance takes one coupled step of the bodies
//! and the shafts.
//!
//! The contacts of the shoes with the wheels, the sprockets and the ground are
//! those that the caller gives to [System::set_custom_contacts] for each step:
//! the bodies of [TrackAssembly] carry
//! no collision shapes. Units are SI.
use super::tracked_model::{
    InstalledTracked, TrackedModel, TrackedModelError, TrackedParts, TrackedPlacement,
};
use crate::{
    brake::{
        brake_speed, brake_state, set_brake_lag, set_brake_lagged_command, set_brake_tie,
        set_braking, ShaftBrake, SimpleBrakeSpec,
    },
    coupled::Couplings,
    driveline::{
        track::{
            brake_inputs, simple_split, sprocket_torques, unit_directions, PartInertia,
            SuspensionForce, TrackAssembly, TrackBrake, TrackDriveline, TrackShoe,
            TrackedVehicleParts,
        },
        ShaftDriveline,
    },
    joints::{Joint, Solver},
    math::{Frame, Vec3},
    physics::System,
    powertrain::{
        ConfiguredPowertrain, ConverterQueries, DriveMode, Mixed, PowertrainQueries,
        ShaftPowertrainAssembly, ShaftPowertrainSpec, ShaftTorques,
    },
    shaft::{checkpoint::Train, Error},
    vehicle_core::DriverCommands,
    vehicle_cosim::TerrainForce,
    wheeled::{add_chassis_load, update_chassis_loads, world_load, ExternalLoad},
};

/// The brake of one track in the system.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InstalledTrackBrake {
    /// `ChTrackBrakeSimple`: the joint index of its `ChLinkLockBrake` and the
    /// largest input that it takes: 1, or 2 with `compiled_quirks` on a BDS
    /// driveline, whose steering adds to the braking input.
    Simple { joint: usize, range: f64 },
    /// `ChTrackBrakeShafts`.
    Shafts(ShaftBrake),
}

/// The driveline of a tracked vehicle in the system.
#[derive(Clone, Debug, PartialEq)]
pub enum InstalledTrackLine {
    /// `ChSimpleTrackDriveline`: the differential bias, the mean axle speed of
    /// the last synchronization in rad/s and the sprocket torques that it
    /// applied in N·m.
    Simple {
        bias: f64,
        speed: f64,
        torques: [f64; 2],
    },
    /// `ChTrackDrivelineBDS`.
    Bds(ShaftDriveline),
}

/// The powertrain of a tracked vehicle in the system.
#[derive(Clone, Debug, PartialEq)]
pub enum TrackedPowertrain {
    /// `ChEngineShafts` with `ChAutomaticTransmissionShafts`.
    Shafts(ShaftPowertrainAssembly),
    /// `ChEngineSimple` or `ChEngineSimpleMap` with
    /// `ChAutomaticTransmissionSimpleMap`.
    Simple(ConfiguredPowertrain),
    /// One shaft component and one simple component, with an automatic transmission.
    Mixed(Box<MixedTrackedPowertrain>),
}

/// The shaft component reacts against the chassis via exactly one rotation coupling.
/// The other component exchanges speed and torque at synchronization.
#[derive(Clone, Debug, PartialEq)]
pub struct MixedTrackedPowertrain {
    assembly: Mixed,
    coupling: usize,
}

impl MixedTrackedPowertrain {
    fn install(
        engine: &str,
        transmission: &str,
        train: &mut Train,
        links: &mut Couplings,
        chassis: usize,
    ) -> Option<Self> {
        let coupling = links.links.len();
        let assembly = Mixed::install(engine, transmission, train, links, chassis, Vec3::X)?;
        // ChTrackedVehicle uses automatic transmissions. Manual clutches
        // require a different synchronization and shift protocol.
        if matches!(
            assembly,
            Mixed::ShaftTransmission {
                converter: None,
                ..
            }
        ) {
            return None;
        }
        Some(Self { assembly, coupling })
    }

    pub(crate) fn accepts(engine: &str, transmission: &str) -> bool {
        Self::install(
            engine,
            transmission,
            &mut Train::default(),
            &mut Couplings::default(),
            0,
        )
        .is_some()
    }

    fn queries(&self, train: &Train, links: &Couplings) -> Option<PowertrainQueries> {
        links.links.get(self.coupling)?;
        let reaction = links
            .reactions
            .get(self.coupling)
            .copied()
            .unwrap_or_default();
        let (motor_speed, motorshaft_speed) = self.assembly.speeds(train)?;
        let gear = self.assembly.gear(train)?;
        let driveshaft_torque = self.assembly.output(train)?;
        match &self.assembly {
            Mixed::ShaftEngine { engine, gears, .. } => Some(PowertrainQueries {
                motor_speed,
                motorshaft_torque: train.engines.get(*engine)?.evaluate(&train.shafts)?.torque,
                engine_reaction_torque: reaction,
                converter: ConverterQueries::default(),
                driveshaft_torque,
                motorshaft_speed,
                transmission_reaction_torque: 0.,
                gear,
                gear_ratio: gears.ratio(),
            }),
            Mixed::ShaftTransmission {
                transmission,
                converter,
                torque,
                ..
            } => {
                let gearbox = train.transmissions.get(*transmission)?;
                let state = train
                    .converters
                    .get((*converter)?)?
                    .evaluate(&train.shafts)?;
                Some(PowertrainQueries {
                    motor_speed,
                    motorshaft_torque: *torque,
                    engine_reaction_torque: 0.,
                    converter: ConverterQueries {
                        slippage: state.slippage(),
                        input_torque: -state.torques[0],
                        output_torque: state.torques[1],
                        output_speed: train.shafts.get(gearbox.shafts[0])?.speed,
                    },
                    driveshaft_torque,
                    motorshaft_speed,
                    transmission_reaction_torque: reaction,
                    gear,
                    gear_ratio: if gear == 0 {
                        crate::vehicle_core::NEUTRAL_GEAR_RATIO
                    } else {
                        gearbox.ratio(gear)?
                    },
                })
            }
        }
    }
}

/// A tracked vehicle that steps (`ChTrackedVehicle` with its driveline, brakes
/// and powertrain). It holds IDs in the systems that it was installed in, which
/// every call takes.
#[derive(Clone, Debug)]
pub struct TrackedDrive {
    /// The chassis and the track assemblies.
    pub installed: InstalledTracked,
    /// The left and right brakes.
    pub brakes: [InstalledTrackBrake; 2],
    /// `GetDriveline`.
    pub line: InstalledTrackLine,
    /// `GetPowertrainAssembly`; None where the model provides no powertrain.
    pub power: Option<TrackedPowertrain>,
    /// The left and right axle shafts of the sprockets.
    pub axles: [usize; 2],
    disconnected: bool,
    /// The sprocket torques that a disconnected BDS driveline reports:
    /// zero, or with `compiled_quirks` those of the step before.
    residue: [f64; 2],
    drive_mode: DriveMode,
    /// The force and torque loads of each shoe, left and right.
    shoe_loads: [Vec<[usize; 2]>; 2],
    loads: Vec<ExternalLoad>,
    lag: bool,
    compiled_quirks: bool,
    /// A step was taken.
    stepped: bool,
    // The state after the last step: the element torques of the shaft
    // powertrain, and with the lag the loads that the next step still applies.
    last_update: Option<ShaftTorques>,
    // The drive and loss impulses of a lagged engine must be scaled
    // separately, even when their sum is also needed by the transmission.
    last_pair: Option<[f64; 2]>,
    held: Vec<(usize, Vec3, Option<Vec3>)>,
}

impl TrackedDrive {
    /// `Initialize` of the wrapper `model` in the given systems, with its
    /// driveline, brakes, powertrain and drag ([Self::install_along] with a
    /// longitudinal engine).
    pub fn install(
        model: &TrackedModel,
        world: &mut System,
        train: &mut Train,
        links: &mut Couplings,
    ) -> Result<Self, TrackedModelError> {
        Self::install_along(model, world, train, links, [Vec3::X, Vec3::Y])
    }

    /// [Self::install] with the directions of `ChTrackDrivelineBDS`
    /// (`SetMotorBlockDirection` and `SetAxleDirection`,
    /// [TrackSpec::install_along](crate::driveline::track::TrackSpec::install_along)),
    /// which a simple driveline does not use. An error, with the systems
    /// unchanged, for what [TrackedModel::initialize_in] refuses, an engine and
    /// transmission of different kinds (one of shafts, one simple) or a
    /// direction that is not a unit vector.
    ///
    /// With [TrackedModel::set_compiled_quirks] the connectors of double-pin
    /// shoes take the inertia of the compiled class
    /// ([connector_body](crate::driveline::track::DoublePinShoeSpec::connector_body)),
    /// a simple brake on a BDS driveline takes the sum of the braking and
    /// steering inputs (see [Self::synchronize]) and [Self::inertia] is the
    /// compiled one.
    pub fn install_along(
        model: &TrackedModel,
        world: &mut System,
        train: &mut Train,
        links: &mut Couplings,
        directions: [Vec3; 2],
    ) -> Result<Self, TrackedModelError> {
        let invalid = TrackedModelError::Invalid;
        if !unit_directions(&directions) {
            return Err(invalid);
        }
        let (parts, vehicle, placement) = model.selection(world)?;
        let power = match (parts.engine, parts.transmission) {
            (Some(engine), Some(transmission)) => {
                let engine = super::json(engine).ok_or(invalid)?;
                Some((engine, super::json(transmission).ok_or(invalid)?))
            }
            _ => None,
        };
        let power = power.as_ref().map(|(e, g)| [e.as_str(), g.as_str()]);
        let systems = (world, train, links);
        Self::install_parts((parts, vehicle), placement, power, directions, systems)
    }

    /// Initialize a JSON TrackedVehicle without a powertrain, as in the file
    /// constructor. The vehicle owns neither the system nor its contact method.
    /// A nonzero speed is applied to the chassis only. For ANCF track limits see [InstalledTracked::install].
    pub fn install_json(
        json: &str,
        mut read: impl FnMut(&str) -> Option<String>,
        position: Frame,
        speed: f64,
        systems: (&mut System, &mut Train, &mut Couplings),
    ) -> Result<Self, TrackedModelError> {
        let invalid = TrackedModelError::Invalid;
        let norm = position.rotation.norm();
        if !speed.is_finite()
            || !position.position.is_finite()
            || !norm.is_finite()
            || (norm - 1.).abs() > 1e-10
        {
            return Err(invalid);
        }
        let vehicle = crate::driveline::track::TrackedVehicleDescription::from_json(json)
            .and_then(|description| description.load(&mut read))
            .ok_or(invalid)?;
        let materials = if systems.0.smc().is_some() {
            let mut side = |index: usize| {
                vehicle.tracks[index]
                    .description
                    .contact_materials(&mut read)
                    .ok_or(invalid)
            };
            Some([side(0)?, side(1)?])
        } else {
            None
        };
        let placement = TrackedPlacement {
            position,
            speed,
            materials,
            ..Default::default()
        };
        Self::install_parts(
            (TrackedParts::of_files(&vehicle), vehicle),
            placement,
            None,
            [Vec3::X, Vec3::Y],
            systems,
        )
    }

    /// [Self::install_along] for the vehicle of the given parts, with their
    /// classes, and the texts of the engine and the transmission file of its
    /// powertrain (`InitializePowertrain`), if it has one.
    /// [TrackedPlacement::compiled_quirks] is the switch of
    /// [TrackedModel::set_compiled_quirks].
    pub fn install_parts(
        (parts, vehicle): (TrackedParts, TrackedVehicleParts),
        placement: TrackedPlacement,
        power: Option<[&str; 2]>,
        directions: [Vec3; 2],
        (world, train, links): (&mut System, &mut Train, &mut Couplings),
    ) -> Result<Self, TrackedModelError> {
        let invalid = TrackedModelError::Invalid;
        if !unit_directions(&directions) {
            return Err(invalid);
        }
        let quirks = placement.compiled_quirks;
        let (mut w, mut t, mut l) = (world.clone(), train.clone(), links.clone());
        let axles = [t.shafts.len(), t.shafts.len() + 1];
        let systems = (&mut w, &mut t, &mut l);
        let installed = InstalledTracked::install(parts, vehicle, placement, systems)?;
        let chassis = installed.chassis.body;
        if let (TrackShoe::DoublePin(shoe), true) = (&installed.vehicle.tracks[0].shoe, quirks) {
            for &c in installed
                .tracks
                .iter()
                .flat_map(|a| a.connectors.iter().flatten())
            {
                w.body_mut(c).ok_or(invalid)?.inertia = shoe.connector_body(true).1;
            }
        }
        let bds = matches!(installed.vehicle.driveline, TrackDriveline::Bds(_));
        let range = if bds && quirks { 2. } else { 1. };
        let mut brakes = Vec::new();
        for (side, track) in installed.tracks.iter().enumerate() {
            brakes.push(match installed.vehicle.tracks[side].brake {
                TrackBrake::Simple(spec) => {
                    let spec = SimpleBrakeSpec {
                        max_torque: spec.max_torque * range,
                        ..spec
                    };
                    let joint = spec
                        .install(&mut w, track.sprocket_joint, false)
                        .ok_or(invalid)?;
                    InstalledTrackBrake::Simple { joint, range }
                }
                TrackBrake::Shafts(spec) => InstalledTrackBrake::Shafts(
                    spec.install(&w, &mut t, &mut l, chassis, axles[side])
                        .ok_or(invalid)?,
                ),
            });
        }
        let brakes = brakes.try_into().map_err(|_| invalid)?;
        let line = match installed.vehicle.driveline {
            TrackDriveline::Simple { bias } => InstalledTrackLine::Simple {
                bias,
                speed: 0.,
                torques: [0.; 2],
            },
            TrackDriveline::Bds(spec) => InstalledTrackLine::Bds(
                spec.install_along(&w, &mut t, &mut l, chassis, axles, directions)
                    .ok_or(invalid)?,
            ),
        };
        let power = match power {
            Some([e, g]) => Some(if let Some(p) = ShaftPowertrainSpec::from_json(e, g) {
                let p = p.install_assembly(&w, &mut t, &mut l, chassis);
                TrackedPowertrain::Shafts(p.ok_or(invalid)?)
            } else if let Some(p) = ConfiguredPowertrain::from_json(e, g) {
                TrackedPowertrain::Simple(p)
            } else {
                let mixed = MixedTrackedPowertrain::install(e, g, &mut t, &mut l, chassis).ok_or(
                    TrackedModelError::Unsupported("tracked powertrain combination"),
                )?;
                TrackedPowertrain::Mixed(Box::new(mixed))
            }),
            None => None,
        };
        let mut shoe_loads = [Vec::new(), Vec::new()];
        for (track, list) in installed.tracks.iter().zip(&mut shoe_loads) {
            for &shoe in &track.shoes {
                let at = w.body(shoe).ok_or(invalid)?.position;
                let force = w.add_load(world_load(shoe, Some(at))).ok_or(invalid)?;
                let torque = w.add_load(world_load(shoe, None)).ok_or(invalid)?;
                list.push([force, torque]);
            }
        }
        let mut loads = Vec::new();
        if let Some(drag) = installed.aerodynamic_drag {
            add_chassis_load(&mut loads, &installed.chassis, &mut w, Ok(drag)).ok_or(invalid)?;
        }
        (*world, *train, *links) = (w, t, l);
        Ok(Self {
            installed,
            brakes,
            line,
            power,
            axles,
            disconnected: false,
            residue: [0.; 2],
            drive_mode: DriveMode::Forward,
            shoe_loads,
            loads,
            lag: false,
            compiled_quirks: quirks,
            stepped: false,
            last_update: None,
            last_pair: None,
            held: Vec::new(),
        })
    }

    /// Solve the joints with the direct solver of [System] and let every
    /// clutch of the vehicle decide between sticking and slipping at the start
    /// of a step, as `ChShaftsClutch` does in a system with a linear solver
    /// such as `ChSolverSparseLU` ([Train::set_linear_clutch]). False, with the
    /// systems unchanged, for IDs that do not match the train.
    pub fn set_direct_solver(&self, world: &mut System, train: &mut Train) -> bool {
        let mut trial = train.clone();
        let ok = self
            .clutches()
            .iter()
            .all(|&id| trial.set_linear_clutch(id, true));
        if ok {
            world.joint_solver = Solver::default();
            *train = trial;
        }
        ok
    }

    fn clutches(&self) -> Vec<usize> {
        let mut ids = Vec::new();
        for b in &self.brakes {
            if let InstalledTrackBrake::Shafts(b) = b {
                ids.push(b.clutch);
            }
        }
        if let InstalledTrackLine::Bds(line) = &self.line {
            ids.extend(&line.locks);
        }
        if let Some(TrackedPowertrain::Shafts(p)) = &self.power {
            ids.extend(p.clutch);
        }
        ids
    }

    /// Apply the forces of each step as a compiled step without contacts does:
    /// `ChSystem::DoStepDynamics` runs no Update at the start of a step unless
    /// an NSC system has contacts (ChSystem.cpp:1661), so the brake torque, the
    /// engine and converter torques, the drag and the shoe forces that
    /// Synchronize sets act from the step after. A step with contacts, the
    /// first one and one in which a clutch of the direct solver changes between
    /// sticking and slipping take the present values. Off by default: every
    /// step takes the present values. False, with everything unchanged, when a
    /// brake no longer matches the world.
    pub fn set_lag(&mut self, world: &mut System, lag: bool) -> bool {
        let mut trial = world.clone();
        for b in &self.brakes {
            if let InstalledTrackBrake::Simple { joint, .. } = *b {
                if !set_brake_lag(&mut trial, joint, lag) {
                    return false;
                }
            }
        }
        for (id, vector, point) in self.held.drain(..) {
            trial.loads[id].vector = vector;
            trial.loads[id].point = point;
        }
        *world = trial;
        self.lag = lag;
        true
    }

    /// `Synchronize(time, driver_inputs)`: the track-terrain forces are those
    /// of the contacts of the system. None, with everything unchanged, for IDs
    /// that do not match the systems.
    ///
    /// A BDS driveline adds the steering to the braking input of the inside
    /// track. A brake takes an input between 0 and 1, the maximum braking
    /// torque (ChTrackBrake.h:43), so the sum is limited to 1. With
    /// `compiled_quirks` a simple brake takes the sum, up to twice its maximum
    /// torque (ChTrackBrakeSimple.cpp:72 with ChTrackDrivelineBDS.cpp:122); a
    /// shaft brake limits it either way.
    pub fn synchronize(
        &mut self,
        world: &mut System,
        train: &mut Train,
        driver: &DriverCommands,
    ) -> Option<()> {
        self.sync(world, train, driver, None)
    }

    /// `Synchronize(time, driver_inputs, shoe_forces_left, shoe_forces_right)`:
    /// the terrain force and moment on each shoe, in world axes at a world
    /// point. They act until the next call; [Self::synchronize] keeps them, as
    /// the compiled loads do. None, with everything unchanged, when the counts
    /// differ from the shoes of a track or a value is not finite.
    pub fn synchronize_with_forces(
        &mut self,
        world: &mut System,
        train: &mut Train,
        driver: &DriverCommands,
        forces: &[Vec<TerrainForce>; 2],
    ) -> Option<()> {
        self.sync(world, train, driver, Some(forces))
    }

    fn sync(
        &mut self,
        world: &mut System,
        train: &mut Train,
        driver: &DriverCommands,
        forces: Option<&[Vec<TerrainForce>; 2]>,
    ) -> Option<()> {
        let inputs = driver.inputs();
        let mut next = self.clone();
        let (mut w, mut t) = (world.clone(), train.clone());
        // Loads: with the lag the step that follows keeps the present ones.
        let before: Vec<(usize, Vec3, Option<Vec3>)> = next
            .load_ids()
            .map(|id| Some((id, w.loads.get(id)?.vector, w.loads[id].point)))
            .collect::<Option<_>>()?;
        for (id, vector, point) in next.held.drain(..) {
            w.loads[id].vector = vector;
            w.loads[id].point = point;
        }
        if let Some(forces) = forces {
            for (list, ids) in forces.iter().zip(&next.shoe_loads) {
                if list.len() != ids.len() {
                    return None;
                }
                for (f, &[force, torque]) in list.iter().zip(ids) {
                    if ![f.force, f.point, f.moment].iter().all(|v| v.is_finite()) {
                        return None;
                    }
                    w.loads[force].vector = f.force;
                    w.loads[force].point = Some(f.point);
                    w.loads[torque].vector = f.moment;
                }
            }
        }
        // Brakes. ChTrackAssembly::Synchronize clears the axle loads first.
        for axle in next.axles {
            t.shafts.get_mut(axle)?.torque = 0.;
        }
        let [left, right] = match next.line {
            InstalledTrackLine::Simple { .. } => [inputs.brake; 2],
            InstalledTrackLine::Bds(_) if self.compiled_quirks => [
                inputs.brake + inputs.steering.max(0.),
                inputs.brake - inputs.steering.min(0.),
            ],
            InstalledTrackLine::Bds(_) => brake_inputs(inputs.steering, inputs.brake)?,
        };
        for (brake, input) in next.brakes.iter().zip([left, right]) {
            match *brake {
                InstalledTrackBrake::Simple { joint, range } => {
                    set_braking(&mut w, joint, input / range).then_some(())?
                }
                InstalledTrackBrake::Shafts(b) => b.set(&mut t, input.min(1.)).then_some(())?,
            }
        }
        // Powertrain and driveline exchange the values of the last step.
        let torque = next.powertrain_torque(&t)?;
        let speed = next.driveshaft_speed(&t)?;
        match &mut next.power {
            Some(TrackedPowertrain::Shafts(p)) => {
                let engine = if w.full_marker_rows() {
                    Some(
                        t.engines
                            .get(p.engine)?
                            .evaluate_ordered(&t.shafts, true)?
                            .torque,
                    )
                } else {
                    None
                };
                p.synchronize(&mut t, inputs.throttle, inputs.clutch, None, speed)?;
                if let Some(torque) = engine {
                    t.shafts[p.motor].torque = torque;
                }
            }
            Some(TrackedPowertrain::Simple(p)) => {
                p.synchronize(speed, inputs.throttle, next.drive_mode)?;
            }
            Some(TrackedPowertrain::Mixed(p)) => {
                p.assembly.synchronize(
                    &mut t,
                    inputs.throttle,
                    inputs.clutch,
                    speed,
                    next.drive_mode,
                )?;
            }
            None => {}
        }
        match &mut next.line {
            InstalledTrackLine::Simple { .. } if next.disconnected => {}
            InstalledTrackLine::Simple {
                bias,
                speed,
                torques,
            } => {
                let speeds = next.axles.map(|a| t.shafts[a].speed);
                let gyration = next.installed.gyration;
                let [mean, tl, tr] =
                    simple_split(speeds, torque, inputs.steering, *bias, gyration)?;
                *speed = mean;
                *torques = [tl, tr];
                for (axle, torque) in next.axles.into_iter().zip(*torques) {
                    t.shafts[axle].torque = -torque;
                }
            }
            // A disconnected driveshaft takes no load.
            InstalledTrackLine::Bds(line) => {
                let open = next.disconnected && !next.compiled_quirks;
                line.synchronize(&mut t, if open { 0. } else { torque })?
            }
        }
        update_chassis_loads(&next.loads, &next.installed.chassis, &mut w, None)?;
        // The state of the first step is updated before it starts.
        if next.lag && next.stepped {
            for (id, vector, point) in before {
                let load = &mut w.loads[id];
                next.held.push((id, load.vector, load.point));
                load.vector = vector;
                load.point = point;
            }
        }
        *self = next;
        *world = w;
        *train = t;
        Some(())
    }

    fn load_ids(&self) -> impl Iterator<Item = usize> + '_ {
        let shoes = self.shoe_loads.iter().flatten();
        shoes
            .chain(self.loads.iter().map(|l| &l.ids))
            .flatten()
            .copied()
    }

    /// `Advance(step)`: one coupled step of `dt` seconds of the bodies and the
    /// shafts, with the contacts that [System::set_custom_contacts] holds.
    /// Failure leaves the systems and the vehicle unchanged.
    pub fn advance(
        &mut self,
        world: &mut System,
        train: &mut Train,
        links: &mut Couplings,
        dt: f64,
    ) -> Result<(), Error> {
        let slips = |t: &Train| -> Vec<Option<bool>> {
            // A disabled clutch takes no part in the step.
            let state = |&id: &usize| {
                let disabled = t.clutch_state(id).is_some_and(|c| c.disabled);
                let state = t.linear_clutch_state(id).filter(|_| !disabled);
                state.map(|c| c.slipping)
            };
            self.clutches().iter().map(state).collect()
        };
        let mut braked = world.clone();
        for b in &self.brakes {
            if let InstalledTrackBrake::Simple { joint, .. } = *b {
                self.tie(&mut braked, joint);
            }
        }
        let start = &braked;
        let mut done = None;
        if self.lag && self.stepped && world.custom_contacts().is_empty() {
            let (mut w, mut t, mut l) = (start.clone(), train.clone(), links.clone());
            match (&self.power, self.last_update) {
                (Some(TrackedPowertrain::Shafts(p)), Some(torques)) => {
                    p.advance_split(&mut w, &mut t, &mut l, dt, torques, self.last_pair)?
                }
                (Some(TrackedPowertrain::Mixed(p)), Some(torques)) => {
                    p.assembly.advance(&mut w, &mut t, &mut l, dt, torques)?
                }
                _ => l.step(&mut w, &mut t, dt)?,
            }
            // ChShaftsClutch::Setup asks for an Update when its decision changes.
            if slips(&t) == slips(train) {
                self.release(&mut w);
                done = Some((w, t, l));
            }
        }
        let (w, t, l) = match done {
            Some(done) => done,
            None => {
                let (mut w, mut t, mut l) = (start.clone(), train.clone(), links.clone());
                self.release(&mut w);
                if self.lag {
                    for b in &self.brakes {
                        if let InstalledTrackBrake::Simple { joint, .. } = *b {
                            set_brake_lagged_command(&mut w, joint, None);
                        }
                    }
                }
                l.step(&mut w, &mut t, dt)?;
                (w, t, l)
            }
        };
        self.last_pair = None;
        self.last_update = match &mut self.power {
            Some(TrackedPowertrain::Shafts(p)) if w.full_marker_rows() => {
                let state = t.engines[p.engine]
                    .evaluate_ordered(&t.shafts, true)
                    .ok_or(Error::InvalidEngine(p.engine))?;
                self.last_pair = Some([state.drive, state.loss]);
                let converter = match p.converter {
                    Some(id) => {
                        t.converters[id]
                            .evaluate_ordered(&t.shafts, true)
                            .ok_or(Error::InvalidConverter(id))?
                            .torques
                    }
                    None => [0.; 3],
                };
                Some(ShaftTorques {
                    engine: state.torque,
                    converter,
                })
            }
            Some(TrackedPowertrain::Shafts(p)) => p.element_torques(&t),
            Some(TrackedPowertrain::Mixed(p)) => p.assembly.after_step(&t),
            _ => None,
        };
        self.held.clear();
        self.stepped = true;
        (*world, *train, *links) = (w, t, l);
        Ok(())
    }

    // ChLinkLockBrake turns a hub at rest about the axis of its first body. The hub of a sprocket goes from the chassis to
    // the gear (ChSprocket.cpp:78) and that of a wheel from the spindle to the upright, whose direction the drive takes.
    fn tie(&self, world: &mut System, joint: usize) {
        if let Some(Joint::Drive(drive)) = world.joints.get(joint) {
            if drive.brake_tie().is_none() && brake_speed(world, joint) == Some(0.) {
                set_brake_tie(world, joint, Some(1.));
            }
        }
    }

    // Set the loads that the lag held back.
    fn release(&self, world: &mut System) {
        for &(id, vector, point) in &self.held {
            world.loads[id].vector = vector;
            world.loads[id].point = point;
        }
    }

    /// `DisconnectDriveline`: the sprockets turn free of the driveline. A BDS
    /// driveline also loses its driveshaft load and its locking clutch; with
    /// `compiled_quirks` it keeps both, as the C++ did before #989. A
    /// simple driveline keeps the driveshaft speed of its last
    /// synchronization. A second call changes nothing. None, with everything
    /// unchanged, for IDs that do not match the train.
    pub fn disconnect_driveline(&mut self, train: &mut Train) -> Option<()> {
        if !self.disconnected {
            if let InstalledTrackLine::Bds(line) = &self.line {
                let torques = self.sprocket_torques(train)?;
                let mut trial = train.clone();
                line.disconnect_sprockets(&mut trial)?;
                if self.compiled_quirks {
                    self.residue = torques;
                } else {
                    for &lock in &line.locks {
                        trial.set_clutch_disabled(lock, true).then_some(())?;
                    }
                    trial.shafts.get_mut(line.drive)?.torque = 0.;
                }
                *train = trial;
            }
            self.disconnected = true;
        }
        Some(())
    }

    /// `LockDifferential`: engage or release the locking clutch of a BDS
    /// driveline. A simple driveline has none (false), as
    /// `ChDrivelineTV::LockDifferential` prints a warning. After
    /// [Self::disconnect_driveline] a BDS driveline takes the request (true),
    /// but its disabled clutch stays open, unless `compiled_quirks`.
    pub fn lock_differential(&self, train: &mut Train, lock: bool) -> bool {
        match &self.line {
            InstalledTrackLine::Simple { .. } => false,
            InstalledTrackLine::Bds(line) => {
                line.lock_axle_differential(train, None, lock).is_some()
            }
        }
    }

    /// `EnableTrackBendingStiffness` of the track of side 0 (left) or 1
    /// ([TrackAssembly::enable_track_bending_stiffness]):
    /// a model without `SetTrackStiffness` has no bending springs and keeps its
    /// tracks. False, with `world` unchanged, for another side or a system that
    /// does not hold the vehicle.
    pub fn enable_track_bending_stiffness(
        &self,
        world: &mut System,
        side: usize,
        enable: bool,
    ) -> bool {
        self.installed
            .tracks
            .get(side)
            .is_some_and(|t| t.enable_track_bending_stiffness(world, enable, self.compiled_quirks))
    }

    /// `ReportSuspensionForce` of every suspension of the left and the right
    /// track at the current state
    /// ([TrackAssembly::suspension_force]). `M113_Suspension` and
    /// `Marder_Suspension` have no damper element beside the spring, so the
    /// compiled report counts its angle once.
    pub fn suspension_forces(&self, world: &System) -> Option<[Vec<SuspensionForce>; 2]> {
        let of = |t: &TrackAssembly| {
            (0..t.arms.len())
                .map(|i| t.suspension_force(world, i, false))
                .collect::<Option<Vec<_>>>()
        };
        let [left, right] = &self.installed.tracks;
        Some([of(left)?, of(right)?])
    }

    /// `GetTransmission()->asAutomatic()->SetDriveMode`, forward at first.
    /// None, with everything unchanged, without an automatic transmission.
    pub fn set_drive_mode(&mut self, train: &mut Train, mode: DriveMode) -> Option<()> {
        match self.power.as_mut()? {
            TrackedPowertrain::Simple(p) => p.set_drive_mode(mode),
            TrackedPowertrain::Mixed(p) => p.assembly.select(train, mode)?,
            TrackedPowertrain::Shafts(p) if self.drive_mode != mode => {
                p.select_drive_mode(train, mode)?;
            }
            TrackedPowertrain::Shafts(p) => p.converter.map(|_| ())?,
        }
        self.drive_mode = mode;
        Some(())
    }

    /// `GetDriveMode`: the mode of the last [Self::set_drive_mode], forward at first.
    pub fn drive_mode(&self) -> DriveMode {
        self.drive_mode
    }

    /// True after [Self::disconnect_driveline].
    pub fn is_driveline_disconnected(&self) -> bool {
        self.disconnected
    }

    /// `ChDrivelineTV::GetOutputDriveshaftSpeed` in rad/s.
    pub fn driveshaft_speed(&self, train: &Train) -> Option<f64> {
        match &self.line {
            InstalledTrackLine::Simple { speed, .. } => Some(*speed),
            InstalledTrackLine::Bds(line) => line.output_driveshaft_speed(train),
        }
    }

    /// `ChPowertrainAssembly::GetOutputTorque` in N·m, zero without powertrain.
    pub fn powertrain_torque(&self, train: &Train) -> Option<f64> {
        match &self.power {
            Some(TrackedPowertrain::Shafts(p)) => p.output_torque(train),
            Some(TrackedPowertrain::Mixed(p)) => p.assembly.output(train),
            Some(TrackedPowertrain::Simple(p)) => Some(p.queries().driveshaft_torque),
            None => Some(0.),
        }
    }

    /// The queries of the engine and the transmission; None without powertrain.
    pub fn powertrain_queries(
        &self,
        train: &Train,
        links: &Couplings,
    ) -> Option<PowertrainQueries> {
        match self.power.as_ref()? {
            TrackedPowertrain::Shafts(p) => p.queries(train, links),
            TrackedPowertrain::Mixed(p) => p.queries(train, links),
            TrackedPowertrain::Simple(p) => Some(p.queries()),
        }
    }

    /// `ChDrivelineTV::GetSprocketTorque` of the left and right sprocket in
    /// N·m, positive forward: the torque of the last synchronization of a
    /// simple driveline, or of the differential of a BDS driveline in the last
    /// step, without its locking clutch. Zero once disconnected; with
    /// `compiled_quirks` a BDS driveline keeps the torques of the step before,
    /// as the C++ did before #989: `SetDisabled` leaves the reaction of the
    /// differential in place.
    pub fn sprocket_torques(&self, train: &Train) -> Option<[f64; 2]> {
        match &self.line {
            _ if self.disconnected => Some(self.residue),
            InstalledTrackLine::Simple { torques, .. } => Some(*torques),
            InstalledTrackLine::Bds(_) if !self.stepped => Some([0.; 2]),
            InstalledTrackLine::Bds(line) => sprocket_torques(train, *line.differentials.first()?),
        }
    }

    /// `ChDrivelineTV::GetSprocketSpeed` of the left and right sprocket in
    /// rad/s, positive forward.
    pub fn sprocket_speeds(&self, train: &Train) -> Option<[f64; 2]> {
        let [l, r] = self.axles;
        Some([-train.shafts.get(l)?.speed, -train.shafts.get(r)?.speed])
    }

    /// `ChTrackBrake::GetBrakeTorque` of the left and right brake in N·m: the
    /// torque that the brake input commands.
    pub fn brake_torques(&self, world: &System, train: &Train) -> Option<[f64; 2]> {
        let torque = |b: &InstalledTrackBrake| match b {
            InstalledTrackBrake::Simple { joint, .. } => Some(brake_state(world, *joint)?.capacity),
            InstalledTrackBrake::Shafts(b) => b.limit(train),
        };
        Some([torque(&self.brakes[0])?, torque(&self.brakes[1])?])
    }

    /// `ChTrackBrakeSimple::GetBrakeSpeed` of side 0 (left) or 1: the angular
    /// speed of the sprocket relative to the chassis in rad/s. None for a
    /// `ChTrackBrakeShafts`, which has no such query.
    pub fn brake_speed(&self, world: &System, side: usize) -> Option<f64> {
        match self.brakes.get(side)? {
            InstalledTrackBrake::Simple { joint, .. } => brake_speed(world, *joint),
            InstalledTrackBrake::Shafts(_) => None,
        }
    }

    /// `InitializeInertiaProperties` and `UpdateInertiaProperties`: the mass
    /// (`GetMass`), the reference frame of the chassis, the centre of mass frame
    /// in it (`GetCOMFrame`) and the inertia about the centre of mass
    /// (`GetInertia`) of the chassis and the two track assemblies. With
    /// `compiled_quirks` as compiled: ChTrackedVehicle.cpp:350 subtracts the
    /// parallel-axis term of the mass-weighted centre without the division by the
    /// mass and :344 gives the frame the rotation of the chassis in the world.
    pub fn inertia(&self, world: &System) -> Option<PartInertia> {
        let quirks = self.compiled_quirks;
        let transform: Frame = self.installed.chassis.reference_frame(world)?;
        let [left, right] = &self.installed.tracks;
        let parts = [
            PartInertia::body(world, self.installed.chassis.body)?,
            left.inertia(world, quirks)?,
            right.inertia(world, quirks)?,
        ];
        PartInertia::composite(&parts, transform, quirks)
    }
}
