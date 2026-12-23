//! JSON powertrain assembly following ChPowertrainAssembly and
//! ChAutomaticTransmissionSimpleMap. Each control update reads the
//! other component's previous result.
use super::{Cvt, DriveMode, DriveOutput, EngineModel};
use crate::vehicle_json::Object;

#[derive(Clone, Debug)]
struct Gear {
    ratio: f64,
    down: f64,
    up: f64,
}

#[derive(Clone, Debug)]
enum Transmission {
    Map { reverse: f64, forward: Vec<Gear> },
    Cvt(Cvt),
}

/// Validated Chrono automatic transmission configuration.
#[derive(Clone, Debug)]
pub struct TransmissionModel(Transmission);

impl TransmissionModel {
    /// Import shift thresholds in RPM and convert to rad/s. CVT speed
    /// endpoints are already in rad/s.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let g = root.object("Gear Box")?;
        let model = match root.part()? {
            ("Transmission", "AutomaticTransmissionSimpleCVT") => Transmission::Cvt(Cvt::new(
                g.number("Driveshaft Speed Begin")?,
                g.number("Minimum Gear Ratio")?,
                g.number("Driveshaft Speed End")?,
                g.number("Maximum Gear Ratio")?,
                g.number("Efficiency")?.clamp(0.8, 1.),
            )?),
            ("Transmission", "AutomaticTransmissionSimpleMap") => {
                let reverse = g.number("Reverse Gear Ratio")?;
                let ratios = g.numbers("Forward Gear Ratios")?;
                // ChAutomaticTransmissionSimpleMap::Initialize asks for shift
                // bands only with more than one forward gear; the JSON template
                // reads the key in any case, so one gear may give an empty list.
                let shifts = g.pairs("Shift Points Map RPM")?;
                let bands =
                    shifts.len() == ratios.len() || (ratios.len() == 1 && shifts.is_empty());
                if reverse >= 0. || ratios.is_empty() || !bands || ratios.len() > i32::MAX as usize
                {
                    return None;
                }
                let rpm = std::f64::consts::TAU / 60.;
                let mut forward = Vec::with_capacity(ratios.len());
                for (i, &ratio) in ratios.iter().enumerate() {
                    // A single gear never shifts: no band.
                    let [down, up] = shifts.get(i).copied().unwrap_or([0., f64::INFINITY]);
                    if ratio <= 0. || down < 0. || down >= up || up.is_nan() {
                        return None;
                    }
                    forward.push(Gear {
                        ratio,
                        down: down * rpm,
                        up: up * rpm,
                    });
                }
                Transmission::Map { reverse, forward }
            }
            _ => return None,
        };
        Some(Self(model))
    }

    fn select(
        &self,
        mode: DriveMode,
        gear: i32,
        previous_speed: f64,
        shaft_speed: f64,
    ) -> (i32, f64) {
        let requested = match mode {
            DriveMode::Reverse => -1,
            DriveMode::Neutral => 0,
            DriveMode::Forward => 1,
        };
        match &self.0 {
            Transmission::Cvt(cvt) => (requested, cvt.ratio(shaft_speed)),
            Transmission::Map { reverse, forward } => match mode {
                DriveMode::Reverse => (-1, *reverse),
                // Match CHRONO_NEUTRAL_GEAR_RATIO in ChTransmission.cpp.
                DriveMode::Neutral => (0, 1e20),
                DriveMode::Forward => {
                    let mut i = (gear.max(1) - 1) as usize;
                    // ChTransmission selects first on entry to forward mode.
                    // Use strict thresholds and at most one shift per update.
                    if previous_speed > forward[i].up && i + 1 < forward.len() {
                        i += 1;
                    } else if previous_speed < forward[i].down && i > 0 {
                        i -= 1;
                    }
                    (i as i32 + 1, forward[i].ratio)
                }
            },
        }
    }
}

/// Stateful engine and automatic transmission with staggered synchronization.
#[derive(Debug, Clone)]
pub struct ConfiguredPowertrain {
    engine: EngineModel,
    transmission: TransmissionModel,
    gear: i32,
    speed: f64,
    torque: f64,
}

impl ConfiguredPowertrain {
    /// M113_EngineSimple and M113_AutomaticTransmissionSimpleMap as
    /// specified in C++. The M113 JSON engine has different torque limits.
    pub fn m113() -> Self {
        let rpm = std::f64::consts::PI / 30.;
        let engine = EngineModel::Simple(super::SimpleEngine {
            max_torque: 445.,
            max_power: 156_000.,
            max_speed: 10_000.,
        });
        let transmission = TransmissionModel(Transmission::Map {
            reverse: -0.151,
            forward: [0.240, 0.427, 0.685, 0.962]
                .map(|ratio| Gear {
                    ratio,
                    down: 750. * rpm,
                    up: 1500. * rpm,
                })
                .into(),
        });
        Self::new(engine, transmission)
    }

    pub fn from_json(engine: &str, transmission: &str) -> Option<Self> {
        Some(Self::new(
            EngineModel::from_json(engine)?,
            TransmissionModel::from_json(transmission)?,
        ))
    }

    pub fn new(engine: EngineModel, transmission: TransmissionModel) -> Self {
        Self {
            engine,
            transmission,
            gear: 1,
            speed: 0.,
            torque: 0.,
        }
    }

    /// Return to first gear with the initial zero engine and transmission outputs.
    pub fn reset(&mut self) {
        self.gear = 1;
        self.speed = 0.;
        self.torque = 0.;
    }

    /// Positive forward gear, zero for neutral or −1 for reverse.
    pub fn gear(&self) -> i32 {
        self.gear
    }

    /// Supply driveshaft speed in rad/s and throttle in [0, 1]. The first
    /// output has zero driveshaft torque. Invalid updates leave state unchanged.
    pub fn synchronize(
        &mut self,
        shaft_speed: f64,
        throttle: f64,
        mode: DriveMode,
    ) -> Option<DriveOutput> {
        if !shaft_speed.is_finite() {
            return None;
        }
        let motor_torque = self.engine.torque(self.speed, throttle)?;
        let (gear, ratio) = self
            .transmission
            .select(mode, self.gear, self.speed, shaft_speed);
        let motor_speed = shaft_speed.abs() / ratio;
        let shaft_torque = match &self.transmission.0 {
            Transmission::Map { .. } => self.torque / ratio,
            Transmission::Cvt(cvt) => cvt.shaft_torque(self.torque, ratio, mode),
        };
        if !motor_speed.is_finite() || !shaft_torque.is_finite() {
            return None;
        }
        self.gear = gear;
        self.torque = motor_torque;
        self.speed = motor_speed;
        Some(DriveOutput {
            ratio,
            motor_speed,
            motor_torque,
            shaft_torque,
        })
    }
}
