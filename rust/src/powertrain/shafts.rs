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
mod mixed;
use super::{
    engine::RPM_TO_RAD_S,
    queries::{push_map, push_ratios, EngineTemplate, TransmissionTemplate},
};
pub use assembly::{ShaftPowertrainAssembly, ShaftTorques};
pub(crate) use mixed::Mixed;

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
    /// The axis of the blocks in the axes of the chassis body: X, unless [Self::in_chassis_frame] turned it.
    block_axis: Vec3,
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
    /// The engine and transmission classes of the two files.
    pub fn templates(&self) -> (EngineTemplate, TransmissionTemplate) {
        let transmission = match self.connection {
            Connection::Automatic { .. } => TransmissionTemplate::AutomaticShafts,
            Connection::Manual { .. } => TransmissionTemplate::ManualShafts,
        };
        (EngineTemplate::Shafts, transmission)
    }

    /// `ChEngineShafts::GetMotorBlockInertia` and `GetMotorshaftInertia`, in kg·m².
    pub fn engine_inertias(&self) -> [f64; 2] {
        [self.block_inertias[0], self.motor_inertias[0]]
    }

    /// `ChEngineShafts::SetEngineTorqueMap` and `SetEngineLossesMap`: the
    /// knots (speed in rad/s, torque in N·m) of the full-throttle torque
    /// and of the losses.
    pub fn engine_maps(&self) -> [&[[f64; 2]]; 2] {
        [&self.torque, &self.losses]
    }

    /// `GetTransmissionBlockInertia`, `GetIngearShaftInertia`,
    /// `GetMotorshaftInertia` and `GetDriveshaftInertia` of
    /// ChAutomaticTransmissionShafts and ChManualTransmissionShafts, in kg·m².
    pub fn transmission_inertias(&self) -> [f64; 4] {
        [
            self.block_inertias[1],
            self.input_inertia,
            self.motor_inertias[1],
            self.drive_inertia,
        ]
    }

    /// `ChTransmission::SetGearRatios`: the forward ratios and the reverse ratio.
    pub fn gear_ratios(&self) -> (&[f64], f64) {
        (&self.forward, self.reverse)
    }

    /// `GetUpshiftRPM` and `GetDownshiftRPM` of
    /// ChAutomaticTransmissionShafts, in RPM; None for a manual transmission.
    pub fn shift_rpm(&self) -> Option<[f64; 2]> {
        match self.connection {
            Connection::Automatic {
                downshift, upshift, ..
            } => Some([upshift / RPM_TO_RAD_S, downshift / RPM_TO_RAD_S]),
            Connection::Manual { .. } => None,
        }
    }

    /// `ChAutomaticTransmissionShafts::GetGearShiftLatency` in s; None for a
    /// manual transmission.
    pub fn gear_shift_latency(&self) -> Option<f64> {
        match self.connection {
            Connection::Automatic { latency, .. } => Some(latency),
            Connection::Manual { .. } => None,
        }
    }

    /// `SetTorqueConverterCapacityFactorMap` and `SetTorqeConverterTorqueRatioMap`
    /// of ChAutomaticTransmissionShafts: knots over the speed ratio; None
    /// for a manual transmission.
    pub fn converter_maps(&self) -> Option<[&[[f64; 2]]; 2]> {
        match &self.connection {
            Connection::Automatic {
                capacity,
                torque_ratio,
                ..
            } => Some([capacity, torque_ratio]),
            Connection::Manual { .. } => None,
        }
    }

    /// The parameters of both classes in one list: the engine inertias
    /// ([Self::engine_inertias]), the torque and losses maps (each as its
    /// knot count and pairs), the transmission inertias, then for an
    /// automatic transmission the upshift and downshift RPM, the shift
    /// latency, the reverse ratio, the forward count and ratios and the two
    /// converter maps; for a manual one the clutch torque limit, the reverse
    /// ratio, the forward count and ratios.
    pub fn parameters(&self) -> Vec<f64> {
        let mut out = Vec::new();
        out.extend(self.engine_inertias());
        for map in self.engine_maps() {
            push_map(&mut out, map);
        }
        out.extend(self.transmission_inertias());
        match &self.connection {
            Connection::Automatic {
                capacity,
                torque_ratio,
                ..
            } => {
                out.extend(self.shift_rpm().unwrap_or_default());
                out.extend(self.gear_shift_latency());
                push_ratios(&mut out, &self.forward, self.reverse);
                push_map(&mut out, capacity);
                push_map(&mut out, torque_ratio);
            }
            Connection::Manual { limit } => {
                out.push(*limit);
                push_ratios(&mut out, &self.forward, self.reverse);
            }
        }
        out
    }

    /// `ChManualTransmissionShafts::GetClutchTorqueLimit` in N·m; None for
    /// an automatic transmission.
    pub fn clutch_torque_limit(&self) -> Option<f64> {
        match self.connection {
            Connection::Manual { limit } => Some(limit),
            Connection::Automatic { .. } => None,
        }
    }

    /// Convert the axis of the blocks from the reference frame of the vehicle to the principal axes of its body.
    pub(crate) fn in_chassis_frame(mut self, rotation: crate::math::Quat) -> Self {
        self.block_axis = rotation.rotate(Vec3::X);
        self
    }

    // The parser has already validated the engine curves and each individual
    // inertia. Adding two positive inertias can still overflow.
    fn valid(&self) -> bool {
        (self.motor_inertias[0] + self.motor_inertias[1]).is_finite()
            && (self.block_inertias[0] + self.block_inertias[1]).is_finite()
            && self.connection.valid(&self.forward, self.reverse)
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
            body.angular_velocity
                .dot(body.direction_to_world(self.block_axis))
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
            axis: self.block_axis,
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
        let (downshift, upshift, latency) = self.connection.shifts();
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
    /// Some(-1) for reverse, Some(0) for neutral and Some(1) for first. With a
    /// manual clutch None keeps the gear. Throttle and clutch pedal are
    /// fractions. The manual clutch opens in neutral and when fully
    /// depressed; a torque converter ignores the pedal, as
    /// ChAutomaticTransmissionShafts::Synchronize does. Invalid controls
    /// leave the train unchanged.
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
        (Some(id), None) if matches!(train.converters.get(id), Some(c) if c.shafts[1..] == [input, housing]) => {
            None
        }
        (None, Some(id)) => match train.links.get_mut(id) {
            Some(
                Link::ControlledClutch { b, modulation, .. } | Link::Clutch { b, modulation, .. },
            ) if *b == input => Some(modulation),
            _ => return false,
        },
        _ => return false,
    };
    // ChManualTransmissionShafts never shifts by itself: without a gear it keeps its own.
    let manual = pedal.is_some();
    let selected = gear.unwrap_or(match manual {
        true => gearbox.gear,
        false => gearbox.gear.max(1),
    });
    if !gearbox.select(selected, gear.is_none() && !manual) {
        return false;
    }
    if let Some(modulation) = pedal {
        *modulation = if selected == 0 { 0. } else { 1. - clutch_pedal };
    }
    engine.throttle = throttle;
    true
}

impl Connection {
    fn shifts(&self) -> (f64, f64, f64) {
        match *self {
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

    fn valid(&self, forward: &[f64], reverse: f64) -> bool {
        let (down, up, latency) = self.shifts();
        valid_parameters(forward, reverse, down, up, latency)
            && match self {
                Connection::Automatic {
                    capacity,
                    torque_ratio,
                    ..
                } => valid_map(capacity, true) && valid_map(torque_ratio, false),
                Connection::Manual { limit } => *limit > 0.,
            }
    }
}
