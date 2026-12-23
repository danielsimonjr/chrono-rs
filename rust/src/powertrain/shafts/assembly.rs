//! ChPowertrainAssembly of a ChEngineShafts and a ChAutomaticTransmissionShafts
//! or ChManualTransmissionShafts on separate shafts. The engine, the
//! transmission and the driveline only exchange one speed or torque each at
//! Synchronize, so every exchanged value is the one of the previous step.
use super::{shaft_controls, Connection, ShaftPowertrainSpec};
use crate::{
    coupled::{Coupling, Couplings},
    math::Vec3,
    physics::System,
    powertrain::DriveMode,
    shaft::{
        automatic::Automatic, checkpoint::Train, converter::Converter, engine::Engine, Link, Shaft,
    },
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
        let first = train.shafts.len();
        let [engine_motor, engine_block, motor, drive, block, input] =
            std::array::from_fn(|i| first + i);
        let [engine_motor_inertia, motor_inertia] = self.motor_inertias;
        let [engine_block_inertia, block_inertia] = self.block_inertias;
        let mut shafts = train.shafts.clone();
        let mut links = couplings.links.clone();
        for inertia in [
            engine_motor_inertia,
            engine_block_inertia,
            motor_inertia,
            self.drive_inertia,
            block_inertia,
            self.input_inertia,
        ] {
            shafts.push(Shaft {
                inertia,
                ..Shaft::default()
            });
        }
        let ids = [links.len(), links.len() + 1];
        for shaft in [engine_block, block] {
            links.push(Coupling::Rotation {
                shaft,
                body: chassis,
                axis: Vec3::X,
            });
        }
        let engine = train.engines.len();
        let transmission = train.transmissions.len();
        let (downshift, upshift, latency) = self.shifts();
        let gearbox = Automatic {
            shafts: [input, drive, block],
            forward: self.forward.clone(),
            reverse: self.reverse,
            downshift,
            upshift,
            latency,
            gear: 1,
            automatic: true,
            elapsed: 0.,
            output_torque: 0.,
        };
        let (converter, clutch) = match &self.connection {
            Connection::Automatic { .. } => (Some(train.converters.len()), None),
            Connection::Manual { .. } => (None, Some(train.links.len())),
        };
        train.shafts = shafts;
        couplings.links = links;
        train.engines.push(Engine {
            shafts: [engine_motor, engine_block],
            torque: self.torque.clone(),
            losses: self.losses.clone(),
            throttle: 0.,
        });
        match &self.connection {
            Connection::Automatic {
                capacity,
                torque_ratio,
                ..
            } => train.converters.push(Converter {
                shafts: [motor, input, block],
                capacity: capacity.clone(),
                torque_ratio: torque_ratio.clone(),
            }),
            Connection::Manual { limit } => train.links.push(Link::Clutch {
                a: motor,
                b: input,
                capacity: *limit,
                modulation: 1.,
            }),
        }
        train.transmissions.push(Automatic {
            automatic: converter.is_some(),
            ..gearbox
        });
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
        let pedal = if self.clutch.is_some() { clutch } else { 0. };
        if !(0.0..=1.).contains(&clutch)
            || !shaft_controls(
                &mut trial,
                (self.engine, self.transmission, self.converter, self.clutch),
                throttle,
                Some(gear.unwrap_or(current)),
                pedal,
            )
        {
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
