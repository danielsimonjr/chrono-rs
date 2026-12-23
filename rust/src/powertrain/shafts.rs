//! Vehicle engines and transmissions connected directly in one shaft train.
use crate::{
    coupled::{Coupling, Couplings},
    math::Vec3,
    physics::System,
    shaft::{
        automatic::{valid_parameters, Automatic},
        checkpoint::Train,
        converter::{valid_map, Converter},
        engine::Engine,
        Link, Shaft,
    },
};

mod assembly;
mod json;
pub use assembly::ShaftPowertrainAssembly;

/// Validated vehicle component files. [ShaftPowertrainSpec::install] puts
/// the two motor inertias and the two housing inertias each on a common shaft
/// in the coupled solve; [ShaftPowertrainSpec::install_assembly] keeps them apart.
#[derive(Clone, Debug)]
pub struct ShaftPowertrainSpec {
    /// Engine and transmission motorshaft inertias in kg·m².
    motor_inertias: [f64; 2],
    /// Engine block and transmission block inertias in kg·m².
    block_inertias: [f64; 2],
    input_inertia: f64,
    drive_inertia: f64,
    torque: Vec<[f64; 2]>,
    losses: Vec<[f64; 2]>,
    forward: Vec<f64>,
    reverse: f64,
    connection: Connection,
}

#[derive(Clone, Debug)]
enum Connection {
    Automatic {
        capacity: Vec<[f64; 2]>,
        torque_ratio: Vec<[f64; 2]>,
        downshift: f64,
        upshift: f64,
        latency: f64,
    },
    Manual {
        limit: f64,
    },
}

/// Component IDs in a coupled scene. Retain these alongside the checkpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShaftPowertrain {
    /// Crankshaft shared with the transmission's motor shaft.
    pub motor: usize,
    /// Combined engine and transmission housing.
    pub block: usize,
    /// Gearbox input downstream of the converter or clutch.
    pub input: usize,
    pub engine: usize,
    pub transmission: usize,
    /// Torque converter ID for an automatic transmission.
    pub converter: Option<usize>,
    /// Clutch link ID for a manual transmission.
    pub clutch: Option<usize>,
    /// Rotation coupling between the block and the chassis.
    pub coupling: usize,
}

impl ShaftPowertrainSpec {
    fn shifts(&self) -> (f64, f64, f64) {
        match self.connection {
            Connection::Automatic {
                downshift,
                upshift,
                latency,
                ..
            } => (downshift, upshift, latency),
            // Manual selection uses the same gearbox row with shifting disabled.
            Connection::Manual { .. } => (0., f64::MAX, 0.),
        }
    }

    // The parser has already validated the engine curves and each individual
    // inertia. Adding two positive inertias can still overflow.
    fn valid(&self) -> bool {
        let (down, up, latency) = self.shifts();
        (self.motor_inertias[0] + self.motor_inertias[1]).is_finite()
            && (self.block_inertias[0] + self.block_inertias[1]).is_finite()
            && valid_parameters(&self.forward, self.reverse, down, up, latency)
            && match &self.connection {
                Connection::Automatic {
                    capacity,
                    torque_ratio,
                    ..
                } => valid_map(capacity, true) && valid_map(torque_ratio, false),
                Connection::Manual { limit } => *limit > 0.,
            }
    }

    /// Attach to an existing output shaft, adding the transmission's
    /// driveshaft inertia and preserving any applied load. Both the motor
    /// and gearbox input start synchronized in first gear at zero throttle.
    /// The block tracks chassis-local X. Invalid inputs leave the scene intact.
    pub fn install(
        &self,
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        drive: usize,
    ) -> Option<ShaftPowertrain> {
        let body = world.body(chassis)?;
        body.validate().ok()?;
        let output = train.shafts.get(drive)?;
        let inertia = output.inertia + self.drive_inertia;
        if !output.valid() || !inertia.is_finite() {
            return None;
        }
        let housing = if body.fixed {
            0.
        } else {
            body.angular_velocity.dot(body.direction_to_world(Vec3::X))
        };
        let speed = if output.fixed { 0. } else { output.speed };
        let ingear = housing + (speed - housing) / self.forward[0];
        if !housing.is_finite() || !ingear.is_finite() {
            return None;
        }
        let motor = train.shafts.len();
        let block = motor + 1;
        let input = motor + 2;
        train.shafts[drive].inertia = inertia;
        for (inertia, speed) in [
            (self.motor_inertias[0] + self.motor_inertias[1], ingear),
            (self.block_inertias[0] + self.block_inertias[1], housing),
            (self.input_inertia, ingear),
        ] {
            train.shafts.push(Shaft {
                inertia,
                speed,
                angle: 0.,
                torque: 0.,
                fixed: false,
            });
        }
        let coupling = couplings.links.len();
        couplings.links.push(Coupling::Rotation {
            shaft: block,
            body: chassis,
            axis: Vec3::X,
        });
        let engine = train.engines.len();
        train.engines.push(Engine {
            shafts: [motor, block],
            torque: self.torque.clone(),
            losses: self.losses.clone(),
            throttle: 0.,
        });
        let (converter, clutch) = match &self.connection {
            Connection::Automatic {
                capacity,
                torque_ratio,
                ..
            } => {
                let id = train.converters.len();
                train.converters.push(Converter {
                    shafts: [motor, input, block],
                    capacity: capacity.clone(),
                    torque_ratio: torque_ratio.clone(),
                });
                (Some(id), None)
            }
            Connection::Manual { limit } => {
                let id = train.links.len();
                train.links.push(Link::Clutch {
                    a: motor,
                    b: input,
                    capacity: *limit,
                    modulation: 1.,
                });
                (None, Some(id))
            }
        };
        let (downshift, upshift, latency) = self.shifts();
        let transmission = train.transmissions.len();
        train.transmissions.push(Automatic {
            shafts: [input, drive, block],
            forward: self.forward.clone(),
            reverse: self.reverse,
            downshift,
            upshift,
            latency,
            gear: 1,
            automatic: converter.is_some(),
            elapsed: 0.,
            output_torque: 0.,
        });
        Some(ShaftPowertrain {
            motor,
            block,
            input,
            engine,
            transmission,
            converter,
            clutch,
            coupling,
        })
    }
}

impl ShaftPowertrain {
    /// Select automatic forward shifting with None, or a fixed gear with
    /// Some(-1) for reverse, Some(0) for neutral and Some(1) for first.
    /// Throttle and clutch pedal are fractions. The manual clutch opens
    /// in neutral and when fully depressed. Leave the pedal at zero for
    /// a torque converter. Invalid controls leave the train unchanged.
    pub fn set_controls(
        &self,
        train: &mut Train,
        throttle: f64,
        gear: Option<i32>,
        clutch_pedal: f64,
    ) -> bool {
        if !matches!(train.engines.get(self.engine), Some(e) if e.shafts == [self.motor, self.block])
            || !matches!(train.transmissions.get(self.transmission), Some(t) if t.shafts[0] == self.input)
        {
            return false;
        }
        shaft_controls(
            train,
            (self.engine, self.transmission, self.converter, self.clutch),
            throttle,
            gear,
            clutch_pedal,
        )
    }
}

pub(crate) fn shaft_controls(
    train: &mut Train,
    ids: (usize, usize, Option<usize>, Option<usize>),
    throttle: f64,
    gear: Option<i32>,
    clutch_pedal: f64,
) -> bool {
    let (engine, transmission, converter, clutch) = ids;
    let (Some(engine), Some(gearbox)) = (
        train.engines.get_mut(engine),
        train.transmissions.get_mut(transmission),
    ) else {
        return false;
    };
    // The converter or clutch joins a motorshaft to the gearbox input; the
    // converter reacts on the gearbox housing. The engine may sit on its own
    // shafts (ShaftPowertrainAssembly) or share them (ShaftPowertrain).
    let [input, _, housing] = gearbox.shafts;
    if !(0.0..=1.).contains(&throttle) || !(0.0..=1.).contains(&clutch_pedal) {
        return false;
    }
    let pedal = match (converter, clutch) {
        (Some(id), None)
            if clutch_pedal == 0.
                && matches!(train.converters.get(id), Some(c) if c.shafts[1..] == [input, housing]) =>
        {
            None
        }
        (None, Some(id)) if gear.is_some() => match train.links.get_mut(id) {
            Some(
                Link::ControlledClutch { b, modulation, .. } | Link::Clutch { b, modulation, .. },
            ) if *b == input => Some(modulation),
            _ => return false,
        },
        _ => return false,
    };
    let selected = gear.unwrap_or_else(|| gearbox.gear.max(1));
    if !gearbox.select(selected, gear.is_none()) {
        return false;
    }
    if let Some(modulation) = pedal {
        *modulation = if selected == 0 { 0. } else { 1. - clutch_pedal };
    }
    engine.throttle = throttle;
    true
}
