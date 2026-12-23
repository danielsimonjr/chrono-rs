//! JSON powertrain assembly following ChPowertrainAssembly and
//! ChAutomaticTransmissionSimpleMap. Each control update reads the
//! other component's previous result. The gear state is the
//! `ChTransmission` state machine of [GearBox].
use super::{Cvt, DriveMode, DriveOutput, EngineModel};
use crate::vehicle_core::{GearBox, ShiftMode, TransmissionKind};
use crate::vehicle_json::Object;

#[derive(Clone, Debug)]
enum Transmission {
    /// The gear box of `ChTransmission::Initialize` and the shift points
    /// (downshift, upshift) of each forward gear, in rad/s.
    Map {
        gears: GearBox,
        shifts: Vec<(f64, f64)>,
    },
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
                // ChTransmission::Initialize negates a positive reverse ratio.
                let reverse = g.number("Reverse Gear Ratio")?;
                let ratios = g.numbers("Forward Gear Ratios")?;
                let shifts = g.pairs("Shift Points Map RPM")?;
                if reverse == 0. || ratios.len() != shifts.len() {
                    return None;
                }
                let rpm = std::f64::consts::TAU / 60.;
                let mut points = Vec::with_capacity(ratios.len());
                for (&ratio, &[down, up]) in ratios.iter().zip(shifts) {
                    if ratio <= 0. || down < 0. || down >= up {
                        return None;
                    }
                    points.push((down * rpm, up * rpm));
                }
                Transmission::Map {
                    gears: GearBox::new(TransmissionKind::Automatic, ratios, reverse)?,
                    shifts: points,
                }
            }
            _ => return None,
        };
        Some(Self(model))
    }

    /// The gear box in first gear: the map ratios, or the single forward
    /// ratio 1 and reverse ratio -1 of `ChAutomaticTransmissionSimpleCVT`.
    fn gear_box(&self) -> GearBox {
        match &self.0 {
            Transmission::Map { gears, .. } => gears.clone(),
            Transmission::Cvt(_) => GearBox::new(TransmissionKind::Automatic, &[1.], -1.)
                .expect("one finite forward ratio"),
        }
    }

    /// `SetDriveMode`, then the automatic shift of
    /// `ChAutomaticTransmissionSimpleMap::Synchronize` on the motorshaft speed
    /// of the previous update: at most one gear per update, strict thresholds.
    /// Returns the ratio of the selected gear.
    fn select(
        &self,
        gears: &mut GearBox,
        mode: DriveMode,
        previous_speed: f64,
        shaft_speed: f64,
    ) -> f64 {
        gears.set_drive_mode(mode);
        match &self.0 {
            Transmission::Cvt(cvt) => cvt.ratio(shaft_speed),
            Transmission::Map { shifts, .. } => {
                let gear = gears.gear();
                if gears.shift_mode() == Some(ShiftMode::Automatic)
                    && mode == DriveMode::Forward
                    && gear > 0
                {
                    let (down, up) = shifts[(gear - 1) as usize];
                    if gear < gears.max_gear() && previous_speed > up {
                        gears.set_gear(gear + 1);
                    } else if gear > 1 && previous_speed < down {
                        gears.set_gear(gear - 1);
                    }
                }
                gears.ratio()
            }
        }
    }
}

/// Stateful engine and automatic transmission with staggered synchronization.
#[derive(Debug, Clone)]
pub struct ConfiguredPowertrain {
    engine: EngineModel,
    transmission: TransmissionModel,
    gears: GearBox,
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
            gears: GearBox::new(
                TransmissionKind::Automatic,
                &[0.240, 0.427, 0.685, 0.962],
                -0.151,
            )
            .expect("four finite forward ratios"),
            shifts: vec![(750. * rpm, 1500. * rpm); 4],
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
            gears: transmission.gear_box(),
            transmission,
            speed: 0.,
            torque: 0.,
        }
    }

    /// Return to first gear with the initial zero engine and transmission outputs.
    pub fn reset(&mut self) {
        self.gears = self.transmission.gear_box();
        self.speed = 0.;
        self.torque = 0.;
    }

    /// Positive forward gear, zero for neutral or −1 for reverse.
    pub fn gear(&self) -> i32 {
        self.gears.gear()
    }

    /// The `ChTransmission` gear state. `None` for a CVT, whose ratio does
    /// not come from the gear box.
    pub fn gear_box(&self) -> Option<&GearBox> {
        matches!(self.transmission.0, Transmission::Map { .. }).then_some(&self.gears)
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
        let mut gears = self.gears.clone();
        let ratio = self
            .transmission
            .select(&mut gears, mode, self.speed, shaft_speed);
        let motor_speed = shaft_speed.abs() / ratio;
        let shaft_torque = match &self.transmission.0 {
            Transmission::Map { .. } => self.torque / ratio,
            Transmission::Cvt(cvt) => cvt.shaft_torque(self.torque, ratio, mode),
        };
        if !motor_speed.is_finite() || !shaft_torque.is_finite() {
            return None;
        }
        self.gears = gears;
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
