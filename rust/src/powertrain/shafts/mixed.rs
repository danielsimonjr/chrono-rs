//! A powertrain with only one component represented by shafts. At synchronization
//! each component receives the other component's *previous* output.
use super::{
    json::{ShaftEngine, ShaftTransmission},
    Couplings, Link, Train, Vec3,
};
use crate::{
    powertrain::{DriveMode, EngineModel, TransmissionModel},
    vehicle_core::GearBox,
};

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Mixed {
    ShaftEngine {
        engine: usize,
        motor: usize,
        map: TransmissionModel,
        gears: GearBox,
        reaction: Option<f64>,
        speed: f64,
        torque: f64,
    },
    ShaftTransmission {
        engine: EngineModel,
        transmission: usize,
        motor: usize,
        drive: usize,
        clutch: Option<usize>,
        speed: f64,
        torque: f64,
    },
}
impl Mixed {
    pub(crate) fn install(
        engine: &str,
        transmission: &str,
        train: &mut Train,
        links: &mut Couplings,
        body: usize,
        axis: Vec3,
    ) -> Option<Self> {
        if let Some(component) = ShaftEngine::parse(engine) {
            let map = TransmissionModel::from_json(transmission)?;
            map.cvt().is_none().then_some(())?;
            let gears = map.gear_box();
            let (engine, [motor, _]) = component.append(train, links, body, axis);
            Some(Self::ShaftEngine {
                engine,
                motor,
                map,
                gears,
                reaction: Some(0.),
                speed: 0.,
                torque: 0.,
            })
        } else {
            let engine = EngineModel::from_json(engine)?;
            let component = ShaftTransmission::parse(transmission)?;
            let (transmission, [motor, drive, _, _], _, clutch) =
                component.append(train, links, body, axis);
            Some(Self::ShaftTransmission {
                engine,
                transmission,
                motor,
                drive,
                clutch,
                speed: 0.,
                torque: 0.,
            })
        }
    }
    // ChEngineShafts reads the last thermal-engine reactions. Synchronizing
    // twice without a physics update must not recalculate them at the new throttle.
    pub(crate) fn after_step(&mut self, train: &Train) {
        if let Self::ShaftEngine {
            engine, reaction, ..
        } = self
        {
            *reaction = train
                .engines
                .get(*engine)
                .and_then(|e| e.evaluate(&train.shafts))
                .map(|e| e.torque);
        }
    }

    pub(crate) fn synchronize(
        &mut self,
        train: &mut Train,
        throttle: f64,
        pedal: f64,
        shaft_speed: f64,
        mode: DriveMode,
    ) -> Option<()> {
        match self {
            Self::ShaftEngine {
                engine,
                motor,
                map,
                gears,
                reaction,
                speed,
                torque,
            } => {
                let e = train.engines.get_mut(*engine)?;
                let old = (*reaction)?;
                e.set_throttle(throttle).then_some(())?;
                train.shafts.get_mut(*motor)?.speed = *speed;
                let ratio = map.select(gears, mode, *speed, shaft_speed);
                *speed = shaft_speed.abs() / ratio;
                *torque = old / ratio;
                (speed.is_finite() && torque.is_finite()).then_some(())
            }
            Self::ShaftTransmission {
                engine,
                motor,
                drive,
                clutch,
                speed,
                torque,
                transmission,
            } => {
                let m = train.shafts.get_mut(*motor)?;
                m.torque = *torque;
                *speed = engine.reported_speed(m.speed);
                *torque = engine.torque(m.speed, throttle)?;
                train.shafts.get_mut(*drive)?.speed = shaft_speed;
                if let Some(id) = clutch {
                    let Link::Clutch { modulation, .. } = train.links.get_mut(*id)? else {
                        return None;
                    };
                    *modulation = if train.transmissions.get(*transmission)?.gear == 0 {
                        0.
                    } else {
                        1. - pedal
                    };
                }
                Some(())
            }
        }
    }
    pub(crate) fn select(&mut self, train: &mut Train, mode: DriveMode) -> Option<()> {
        match self {
            Self::ShaftEngine { gears, .. } => {
                gears.set_drive_mode(mode);
            }
            Self::ShaftTransmission {
                transmission,
                clutch,
                ..
            } => {
                if clutch.is_some() {
                    return None;
                }
                let g = train.transmissions.get_mut(*transmission)?;
                let target = match mode {
                    DriveMode::Forward => 1,
                    DriveMode::Reverse => -1,
                    DriveMode::Neutral => 0,
                };
                if g.gear.signum() != target {
                    g.gear = target;
                }
            }
        }
        Some(())
    }
    pub(crate) fn output(&self, train: &Train) -> Option<f64> {
        match self {
            Self::ShaftEngine { torque, .. } => Some(*torque),
            Self::ShaftTransmission { transmission, .. } => {
                Some(train.transmissions.get(*transmission)?.output_torque)
            }
        }
    }
    pub(crate) fn gear(&self, train: &Train) -> Option<i32> {
        match self {
            Self::ShaftEngine { gears, .. } => Some(gears.gear()),
            Self::ShaftTransmission { transmission, .. } => {
                Some(train.transmissions.get(*transmission)?.gear)
            }
        }
    }
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn speeds(&self, train: &Train) -> Option<(f64, f64)> {
        match self {
            Self::ShaftEngine { motor, speed, .. } => {
                Some((train.shafts.get(*motor)?.speed, *speed))
            }
            Self::ShaftTransmission { motor, speed, .. } => {
                Some((*speed, train.shafts.get(*motor)?.speed))
            }
        }
    }
}
