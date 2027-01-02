//! ChTrackedVehicle::Synchronize and ChPowertrainAssembly::Synchronize
//! for the M113 simple engine and four-speed automatic map transmission.
use super::{M113BdsControls, M113TrackPair, ShoeLoad, Vec3};
use crate::powertrain::{ConfiguredPowertrain, DriveMode};

/// Driver commands. Positive steering brakes the left side, both brakes
/// receive the service demand, and the throttle must lie in `[0,1]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M113Driver {
    pub throttle: f64,
    pub steering: f64,
    pub braking: f64,
    pub lock: bool,
    pub mode: DriveMode,
}

impl Default for M113Driver {
    fn default() -> Self {
        Self {
            throttle: 0.,
            steering: 0.,
            braking: 0.,
            lock: false,
            mode: DriveMode::Forward,
        }
    }
}

/// Speeds in rad/s and torques in N·m. Gear is −1 in reverse, 0 in
/// neutral and 1–4 in forward. The ratio is driveshaft to motor speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M113Powertrain {
    pub gear: i32,
    pub ratio: f64,
    /// Speed used by the engine at this update.
    pub engine_speed: f64,
    pub engine_torque: f64,
    /// Transmission output to the engine for its next update.
    pub motor_speed: f64,
    /// Transmission output to the driveline for its next update.
    pub shaft_torque: f64,
    /// Driveshaft torque handed to the driveline at this step. A disconnected
    /// driveline does not apply it ([M113TrackPair::disconnect_bds]).
    pub applied_torque: f64,
}

impl M113TrackPair {
    /// Attach both BDS and the hardcoded 445 N·m M113 simple engine
    /// with its automatic map transmission to an unpowered rig at assembly.
    pub fn with_powertrain(self) -> Option<Self> {
        let mut pair = self.with_bds()?;
        let initial = M113Powertrain {
            gear: 1,
            ratio: 0.24,
            engine_speed: 0.,
            engine_torque: 0.,
            motor_speed: 0.,
            shaft_torque: 0.,
            applied_torque: 0.,
        };
        pair.engine = Some((ConfiguredPowertrain::m113()?, initial));
        Some(pair)
    }

    pub fn powertrain(&self) -> Option<&M113Powertrain> {
        self.engine.as_ref().map(|(_, state)| state)
    }

    /// Synchronize the engine, transmission and driveline, then advance
    /// the suspended or bare rig. Chrono reads both outputs before each
    /// exchange. A throttle change first affects the driveshaft two steps
    /// later. On failure neither the transmission nor the tracks advance.
    pub fn step_powered(
        &mut self,
        dt: f64,
        driver: M113Driver,
        gravity: Vec3,
        loads: Option<[&[ShoeLoad]; 2]>,
    ) -> Option<&M113Powertrain> {
        let (mut engine, old) = self.engine.clone()?;
        let out = engine.synchronize(self.bds()?.drive_speed, driver.throttle, driver.mode)?;
        let controls = M113BdsControls {
            torque: old.shaft_torque,
            steering: driver.steering,
            braking: driver.braking,
            lock: driver.lock,
        };
        self.advance_bds(dt, controls, gravity, loads)?;
        let state = M113Powertrain {
            gear: engine.gear(),
            ratio: out.ratio,
            engine_speed: old.motor_speed,
            engine_torque: out.motor_torque,
            motor_speed: out.motor_speed,
            shaft_torque: out.shaft_torque,
            applied_torque: old.shaft_torque,
        };
        self.engine = Some((engine, state));
        self.powertrain()
    }
}
