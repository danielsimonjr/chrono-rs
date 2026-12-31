//! ChPowertrainAssembly of a ChEngineShafts and a ChAutomaticTransmissionShafts
//! or ChManualTransmissionShafts on separate shafts. The engine, the
//! transmission and the driveline only exchange one speed or torque each at
//! Synchronize, so every exchanged value is the one of the previous step.
use super::{shaft_controls, Connection, ShaftPowertrainSpec};
use crate::{
    coupled::{Coupling, Couplings},
    physics::System,
    powertrain::{ConverterQueries, DriveMode, PowertrainQueries},
    shaft::{
        automatic::Automatic, checkpoint::Train, converter::Converter, engine::Engine, Error, Link,
        Shaft,
    },
    vehicle_core::NEUTRAL_GEAR_RATIO,
};

/// Shaft, element and coupling IDs of a staggered powertrain. Retain these
/// alongside a checkpoint of the train and the couplings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShaftPowertrainAssembly {
    /// ChEngineShafts motorshaft: the crankshaft and flywheel.
    pub engine_motor: usize,
    /// ChEngineShafts motor block, turning with the chassis about its X axis.
    pub engine_block: usize,
    /// Transmission motorshaft that receives the engine torque.
    pub motor: usize,
    /// Transmission output shaft, whose speed follows the driveline.
    pub drive: usize,
    /// Transmission block, turning with the chassis about its X axis.
    pub block: usize,
    /// Ingear shaft between the torque converter or clutch and the gearbox.
    pub input: usize,
    /// ChShaftsThermalEngine with its losses map.
    pub engine: usize,
    /// Gearbox and its shift logic.
    pub transmission: usize,
    /// Torque converter of an automatic transmission.
    pub converter: Option<usize>,
    /// Clutch of a manual transmission.
    pub clutch: Option<usize>,
    /// Block-to-chassis rotation couplings: engine block, transmission block.
    pub couplings: [usize; 2],
}

/// The torques of the ChShaftsThermalEngine pair (drive and losses, on the
/// engine motorshaft; the block takes the opposite) and of the
/// ChShaftsTorqueConverter (pump, turbine, stator) in N·m, as
/// `ChSystem::Update` leaves them at the end of a step:
/// [ShaftPowertrainAssembly::advance] applies them through the next step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShaftTorques {
    pub engine: f64,
    pub converter: [f64; 3],
}

impl ShaftPowertrainSpec {
    /// `ChPowertrainAssembly::Initialize`: the engine shafts first, then the
    /// transmission shafts, in the order of ChEngineShafts::Initialize and
    /// ChAutomaticTransmissionShafts::Initialize. Every shaft starts at rest,
    /// as Chrono creates them, in first gear with automatic shifting. Both
    /// blocks follow the chassis about its local X axis. Invalid input
    /// leaves the train and the couplings unchanged.
    pub fn install_assembly(
        &self,
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
    ) -> Option<ShaftPowertrainAssembly> {
        world.body(chassis)?.validate().ok()?;
        if !self.valid() || train.shafts.len() > usize::MAX - 6 {
            return None;
        }
        let engine_spec = super::json::ShaftEngine {
            motor: self.motor_inertias[0],
            block: self.block_inertias[0],
            torque: self.torque.clone(),
            losses: self.losses.clone(),
        };
        let transmission_spec = super::json::ShaftTransmission {
            motor: self.motor_inertias[1],
            block: self.block_inertias[1],
            input: self.input_inertia,
            drive: self.drive_inertia,
            forward: self.forward.clone(),
            reverse: self.reverse,
            connection: self.connection.clone(),
        };
        let ids = [couplings.links.len(), couplings.links.len() + 1];
        let (engine, [engine_motor, engine_block]) =
            engine_spec.append(train, couplings, chassis, self.block_axis);
        let (transmission, [motor, drive, block, input], converter, clutch) =
            transmission_spec.append(train, couplings, chassis, self.block_axis);
        Some(ShaftPowertrainAssembly {
            engine_motor,
            engine_block,
            motor,
            drive,
            block,
            input,
            engine,
            transmission,
            converter,
            clutch,
            couplings: ids,
        })
    }
}

impl ShaftPowertrainAssembly {
    fn engine<'a>(&self, train: &'a Train) -> Option<&'a Engine> {
        train
            .engines
            .get(self.engine)
            .filter(|e| e.shafts == [self.engine_motor, self.engine_block])
    }

    fn gearbox<'a>(&self, train: &'a Train) -> Option<&'a Automatic> {
        train
            .transmissions
            .get(self.transmission)
            .filter(|t| t.shafts == [self.input, self.drive, self.block])
    }

    /// `ChPowertrainAssembly::GetOutputTorque`: the torque in N·m that the
    /// gearbox applied to the transmission driveshaft in the last step.
    pub fn output_torque(&self, train: &Train) -> Option<f64> {
        Some(self.gearbox(train)?.output_torque)
    }

    /// `ChEngineShafts::GetOutputMotorshaftTorque`: drive and losses torque
    /// in N·m at the present shaft speeds and throttle.
    pub fn motorshaft_torque(&self, train: &Train) -> Option<f64> {
        Some(self.engine(train)?.evaluate(&train.shafts)?.torque)
    }

    /// The engine speed (motorshaft relative to block) in rad/s.
    pub fn engine_speed(&self, train: &Train) -> Option<f64> {
        Some(self.engine(train)?.evaluate(&train.shafts)?.speed)
    }

    /// The queries of ChEngineShafts and of ChAutomaticTransmissionShafts or
    /// ChManualTransmissionShafts after a step of the train and the
    /// couplings: shaft speeds, the engine, losses and converter torques at
    /// the present speeds, the last gearbox output torque and the last
    /// block-to-chassis reactions. None for IDs that do not match.
    pub fn queries(&self, train: &Train, couplings: &Couplings) -> Option<PowertrainQueries> {
        let gearbox = self.gearbox(train)?;
        let speed = |id: usize| train.shafts.get(id).map(|s| s.speed);
        let reaction = |i: usize| -> Option<f64> {
            let id = self.couplings[i];
            couplings.links.get(id)?;
            Some(couplings.reactions.get(id).copied().unwrap_or(0.))
        };
        let converter = match self.converter {
            Some(id) => {
                let state = train.converters.get(id)?.evaluate(&train.shafts)?;
                ConverterQueries {
                    slippage: state.slippage(),
                    input_torque: -state.torques[0],
                    output_torque: state.torques[1],
                    output_speed: speed(self.input)?,
                }
            }
            None => ConverterQueries::default(),
        };
        let gear_ratio = match gearbox.gear {
            0 => NEUTRAL_GEAR_RATIO,
            gear => gearbox.ratio(gear)?,
        };
        Some(PowertrainQueries {
            motor_speed: speed(self.engine_motor)?,
            motorshaft_torque: self.motorshaft_torque(train)?,
            engine_reaction_torque: reaction(0)?,
            converter,
            driveshaft_torque: gearbox.output_torque,
            motorshaft_speed: speed(self.motor)?,
            transmission_reaction_torque: reaction(1)?,
            gear: gearbox.gear,
            gear_ratio,
        })
    }

    /// The torques of the engine and converter elements at the present
    /// speeds and throttle; read them before [Self::synchronize] changes
    /// either and hand them to [Self::advance].
    pub fn element_torques(&self, train: &Train) -> Option<ShaftTorques> {
        let engine = self.motorshaft_torque(train)?;
        let converter = match self.converter {
            Some(id) => train.converters.get(id)?.evaluate(&train.shafts)?.torques,
            None => [0.; 3],
        };
        Some(ShaftTorques { engine, converter })
    }

    /// One coupled step of the bodies and shafts in which the engine and the
    /// converter apply `torques`, as a compiled ChSystem step applies the
    /// element torques of the last Update: the speeds that Synchronize set
    /// and its throttle act on these torques from the next step on. The
    /// engine and converter definitions and the applied shaft loads are
    /// those of `train` after the step. When the stick/slip decision of a
    /// linear-solver clutch changes in the step, ChShaftsClutch forces an
    /// Update at its start and the torques of the present state act instead.
    /// Failure leaves both systems unchanged.
    pub fn advance(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        dt: f64,
        torques: ShaftTorques,
    ) -> Result<(), Error> {
        self.advance_split(world, train, couplings, dt, torques, None)
    }
    pub(crate) fn advance_split(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        dt: f64,
        torques: ShaftTorques,
        split: Option<[f64; 2]>,
    ) -> Result<(), Error> {
        self.engine(train)
            .ok_or(Error::InvalidEngine(self.engine))?;
        self.gearbox(train)
            .ok_or(Error::InvalidTransmission(self.transmission))?;
        Lagged {
            engine: Some(self.engine),
            converter: self.converter,
            clutch: self.clutch,
        }
        .advance_split(world, train, couplings, dt, torques, split)
    }

    /// Current gear: −1 reverse, 0 neutral, 1 and up forward.
    pub fn gear(&self, train: &Train) -> Option<i32> {
        Some(self.gearbox(train)?.gear)
    }

    /// The shift of `ChAutomaticTransmission::SetDriveMode` once the mode
    /// has changed: first gear for [DriveMode::Forward], neutral or reverse.
    /// As `ChTransmission::SetGear`, it changes the ratio only: the shift
    /// mode, the latency clock of the automatic shifts and the last output
    /// torque stay. The caller keeps the mode ([crate::wheeled::WheeledVehicle]).
    /// None, with the train unchanged, for a manual transmission or IDs that
    /// do not match the train.
    pub fn select_drive_mode(&self, train: &mut Train, mode: DriveMode) -> Option<()> {
        self.converter?;
        self.gearbox(train)?;
        let gearbox = &mut train.transmissions[self.transmission];
        let gear = match mode {
            DriveMode::Forward => 1,
            DriveMode::Neutral => 0,
            DriveMode::Reverse => -1,
        };
        let (automatic, elapsed, torque) =
            (gearbox.automatic, gearbox.elapsed, gearbox.output_torque);
        if !gearbox.select(gear, automatic) {
            return None;
        }
        gearbox.elapsed = elapsed;
        gearbox.output_torque = torque;
        Some(())
    }

    /// `ChPowertrainAssembly::Synchronize` with the driveline speed of the
    /// previous step in rad/s. The transmission motorshaft takes the engine
    /// torque and the engine motorshaft the transmission motorshaft speed,
    /// both read before either is changed; the transmission driveshaft takes
    /// `driveshaft_speed`. Throttle and clutch are fractions in [0, 1]; the
    /// clutch acts on a manual transmission only. `gear` selects a fixed
    /// gear (−1, 0 or a forward gear) with manual shifting; None keeps the
    /// gear and the shift mode as they are, as the C++ Synchronize does: a
    /// reverse or neutral selection ([Self::select_drive_mode]) stays, and an
    /// automatic gearbox shifts only forward gears in automatic mode.
    /// Invalid input leaves the train unchanged.
    pub fn synchronize(
        &self,
        train: &mut Train,
        throttle: f64,
        clutch: f64,
        gear: Option<i32>,
        driveshaft_speed: f64,
    ) -> Option<()> {
        let torque = self.motorshaft_torque(train)?;
        self.gearbox(train)?;
        let ids = [self.motor, self.drive, self.engine_motor];
        if !driveshaft_speed.is_finite() || ids.iter().any(|&i| i >= train.shafts.len()) {
            return None;
        }
        let speed = train.shafts[self.motor].speed;
        let gearbox = &train.transmissions[self.transmission];
        let (current, automatic) = (gearbox.gear, gearbox.automatic);
        let mut trial = train.clone();
        if !shaft_controls(
            &mut trial,
            (self.engine, self.transmission, self.converter, self.clutch),
            throttle,
            Some(gear.unwrap_or(current)),
            clutch,
        ) {
            return None;
        }
        if gear.is_none() {
            trial.transmissions[self.transmission].automatic = automatic;
        }
        trial.shafts[self.motor].torque = torque;
        trial.shafts[self.engine_motor].speed = speed;
        trial.shafts[self.drive].speed = driveshaft_speed;
        *train = trial;
        Some(())
    }
}

impl super::json::ShaftEngine {
    pub(super) fn append(
        self,
        train: &mut Train,
        links: &mut Couplings,
        body: usize,
        axis: crate::math::Vec3,
    ) -> (usize, [usize; 2]) {
        let motor = train.shafts.len();
        for inertia in [self.motor, self.block] {
            train.shafts.push(Shaft {
                inertia,
                ..Shaft::default()
            });
        }
        let shafts = [motor, motor + 1];
        links.links.push(Coupling::Rotation {
            shaft: motor + 1,
            body,
            axis,
        });
        let index = train.engines.len();
        train.engines.push(Engine {
            shafts,
            torque: self.torque,
            losses: self.losses,
            throttle: 0.,
        });
        (index, shafts)
    }
}

impl super::json::ShaftTransmission {
    pub(super) fn append(
        self,
        train: &mut Train,
        links: &mut Couplings,
        body: usize,
        axis: crate::math::Vec3,
    ) -> (usize, [usize; 4], Option<usize>, Option<usize>) {
        let first = train.shafts.len();
        let [motor, drive, block, input] = std::array::from_fn(|i| first + i);
        for inertia in [self.motor, self.drive, self.block, self.input] {
            train.shafts.push(Shaft {
                inertia,
                ..Shaft::default()
            });
        }
        links.links.push(Coupling::Rotation {
            shaft: block,
            body,
            axis,
        });
        let transmission = train.transmissions.len();
        let (downshift, upshift, latency) = self.connection.shifts();
        let gearbox = Automatic {
            shafts: [input, drive, block],
            forward: self.forward,
            reverse: self.reverse,
            downshift,
            upshift,
            latency,
            gear: 1,
            automatic: true,
            elapsed: 0.,
            output_torque: 0.,
        };
        let (converter, clutch) = match self.connection {
            Connection::Automatic { .. } => (Some(train.converters.len()), None),
            Connection::Manual { .. } => (None, Some(train.links.len())),
        };
        match self.connection {
            Connection::Automatic {
                capacity,
                torque_ratio,
                ..
            } => train.converters.push(Converter {
                shafts: [motor, input, block],
                capacity,
                torque_ratio,
            }),
            Connection::Manual { limit } => train.links.push(Link::Clutch {
                a: motor,
                b: input,
                capacity: limit,
                modulation: 1.,
            }),
        }
        train.transmissions.push(Automatic {
            automatic: converter.is_some(),
            ..gearbox
        });
        (
            transmission,
            [motor, drive, block, input],
            converter,
            clutch,
        )
    }
}

// A mixed assembly has only one of these two torque-producing elements.
pub(super) struct Lagged {
    pub engine: Option<usize>,
    pub converter: Option<usize>,
    pub clutch: Option<usize>,
}

impl Lagged {
    pub(super) fn advance(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        dt: f64,
        torques: ShaftTorques,
    ) -> Result<(), Error> {
        self.advance_split(world, train, couplings, dt, torques, None)
    }
    fn advance_split(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        dt: f64,
        torques: ShaftTorques,
        split: Option<[f64; 2]>,
    ) -> Result<(), Error> {
        if let Some(id) = self.engine {
            if !torques.engine.is_finite() || !torques.converter.iter().all(|t| t.is_finite()) {
                return Err(Error::InvalidEngine(id));
            }
        } else if let Some(id) = self.converter {
            if !torques.converter.iter().all(|t| t.is_finite()) {
                return Err(Error::InvalidConverter(id));
            }
        }
        let mut trial = train.clone();
        let mut loads = Vec::new();
        if let Some(id) = self.engine {
            let engine = trial.engines.get_mut(id).ok_or(Error::InvalidEngine(id))?;
            let [motor, block] = engine.shafts;
            engine.throttle = 0.;
            engine.torque = vec![[0., 0.]];
            engine.losses = vec![[0., 0.]];
            if let Some(pair) = split {
                for t in pair {
                    loads.extend([(motor, t), (block, -t)]);
                }
            } else {
                loads.extend([(motor, torques.engine), (block, -torques.engine)]);
            }
        }
        if let Some(id) = self.converter {
            let converter = trial
                .converters
                .get_mut(id)
                .ok_or(Error::InvalidConverter(id))?;
            // A capacity factor of f64::MAX turns the squared pump torque
            // into zero, so only the given torques act.
            converter.capacity = vec![[0., f64::MAX]];
            for (&shaft, &t) in converter.shafts.iter().zip(&torques.converter) {
                loads.push((shaft, t));
            }
        }
        if split.is_none() {
            for &(shaft, t) in &loads {
                trial
                    .shafts
                    .get_mut(shaft)
                    .ok_or(Error::InvalidShaft(shaft))?
                    .torque += t;
            }
        }
        let slipping = |t: &Train| {
            self.clutch
                .and_then(|id| t.linear_clutch_state(id))
                .is_some_and(|c| c.slipping)
        };
        let before = slipping(train);
        let mut links = couplings.clone();
        let mut bodies = world.clone();
        if split.is_some() {
            links.step_impl(&mut bodies, &mut trial, dt, false, &loads)?;
        } else {
            links.step(&mut bodies, &mut trial, dt)?;
        }
        if slipping(&trial) != before {
            // A change of the stick/slip decision of a linear-solver clutch
            // makes ChShaftsClutch call ChSystem::ForceUpdate: the step then
            // starts with an Update, and the element torques of the state
            // after Synchronize act.
            let (mut fresh, mut links_fresh, mut bodies_fresh) =
                (train.clone(), couplings.clone(), world.clone());
            links_fresh.step(&mut bodies_fresh, &mut fresh, dt)?;
            *world = bodies_fresh;
            *couplings = links_fresh;
            *train = fresh;
            return Ok(());
        }
        if let Some(id) = self.engine {
            trial.engines[id] = train.engines[id].clone();
        }
        if let Some(id) = self.converter {
            trial.converters[id] = train.converters[id].clone();
        }
        for &(shaft, _) in &loads {
            trial.shafts[shaft].torque = train.shafts[shaft].torque;
        }
        *world = bodies;
        *couplings = links;
        *train = trial;
        Ok(())
    }
}
