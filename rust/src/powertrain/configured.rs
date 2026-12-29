//! JSON powertrain assembly following ChPowertrainAssembly and
//! ChAutomaticTransmissionSimpleMap. Each control update reads the
//! other component's previous result. The gear state is the
//! `ChTransmission` state machine of [GearBox].
use super::{
    queries::{push_map, push_ratios},
    Cvt, DriveMode, DriveOutput, EngineModel, PowertrainQueries, TransmissionTemplate,
};
use crate::vehicle_core::{GearBox, ShiftMode, TransmissionKind};
use crate::vehicle_json::Object;

#[derive(Clone, Debug, PartialEq)]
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
#[derive(Clone, Debug, PartialEq)]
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
                // ChAutomaticTransmissionSimpleMap::Initialize asks for shift
                // bands only with more than one forward gear; the JSON template
                // reads the key in any case, so one gear may give an empty list.
                let shifts = g.pairs("Shift Points Map RPM")?;
                let bands =
                    shifts.len() == ratios.len() || (ratios.len() == 1 && shifts.is_empty());
                if reverse == 0. || !bands {
                    return None;
                }
                let rpm = std::f64::consts::TAU / 60.;
                let mut points = Vec::with_capacity(ratios.len());
                for (i, &ratio) in ratios.iter().enumerate() {
                    // A single gear never shifts: no band.
                    let [down, up] = shifts.get(i).copied().unwrap_or([0., f64::INFINITY]);
                    if ratio <= 0. || down < 0. || down >= up || up.is_nan() {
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

    /// `GetTemplateName` of the transmission class.
    pub fn template(&self) -> TransmissionTemplate {
        match self.0 {
            Transmission::Map { .. } => TransmissionTemplate::AutomaticSimpleMap,
            Transmission::Cvt(_) => TransmissionTemplate::AutomaticSimpleCvt,
        }
    }

    /// `SetGearRatios`: the forward ratios and the reverse ratio; for the
    /// CVT the placeholders 1 and −1 of ChAutomaticTransmissionSimpleCVT.
    pub fn gear_ratios(&self) -> (Vec<f64>, f64) {
        let gears = self.gear_box();
        let ratios = gears.ratios();
        (ratios[1..].to_vec(), ratios[0])
    }

    /// The CVT of a ChAutomaticTransmissionSimpleCVT; None for a map.
    pub fn cvt(&self) -> Option<&Cvt> {
        match &self.0 {
            Transmission::Cvt(cvt) => Some(cvt),
            Transmission::Map { .. } => None,
        }
    }

    /// The gear box in first gear: the map ratios, or the single forward
    /// ratio 1 and reverse ratio -1 of `ChAutomaticTransmissionSimpleCVT`.
    pub(super) fn gear_box(&self) -> GearBox {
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
    pub(super) fn select(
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
#[derive(Debug, Clone, PartialEq)]
pub struct ConfiguredPowertrain {
    engine: EngineModel,
    transmission: TransmissionModel,
    gears: GearBox,
    speed: f64,
    torque: f64,
    last: PowertrainQueries,
}

impl ConfiguredPowertrain {
    /// `M113_EngineSimple` and `M113_AutomaticTransmissionSimpleMap`, read from
    /// the model table ([crate::vehicle_models]). The M113 JSON engine of
    /// `data/vehicle` has different torque limits.
    pub fn m113() -> Option<Self> {
        let read = crate::vehicle_models::json;
        Self::from_json(
            &read("M113_EngineSimple")?,
            &read("M113_AutomaticTransmissionSimpleMap")?,
        )
    }

    pub fn from_json(engine: &str, transmission: &str) -> Option<Self> {
        Some(Self::new(
            EngineModel::from_json(engine)?,
            TransmissionModel::from_json(transmission)?,
        ))
    }

    pub fn new(engine: EngineModel, transmission: TransmissionModel) -> Self {
        let mut this = Self {
            engine,
            gears: transmission.gear_box(),
            transmission,
            speed: 0.,
            torque: 0.,
            last: PowertrainQueries::default(),
        };
        let ratio = this.gears.ratio();
        this.last = PowertrainQueries {
            gear: this.gears.gear(),
            gear_ratio: ratio,
            ..PowertrainQueries::default()
        };
        this
    }

    /// `ChEngineSimple::Advance`, `ChEngineSimpleMap::Advance` and the
    /// `Advance` of the simple transmissions: nothing to integrate, the
    /// state stays. Rejects a step that is not positive and finite.
    pub fn advance(&mut self, step: f64) -> Option<()> {
        (step.is_finite() && step > 0.).then_some(())
    }

    /// The engine model.
    pub fn engine(&self) -> &EngineModel {
        &self.engine
    }

    /// The transmission model.
    pub fn transmission(&self) -> &TransmissionModel {
        &self.transmission
    }

    /// The parameters of both classes in one list: for ChEngineSimple the
    /// maximum torque, power and speed; for ChEngineSimpleMap the maximum
    /// engine speed and the zero- and full-throttle maps (each as its knot
    /// count and pairs); then for ChAutomaticTransmissionSimpleMap the
    /// reverse ratio, the forward count and ratios, for
    /// ChAutomaticTransmissionSimpleCVT the efficiency and the ratio map.
    pub fn parameters(&self) -> Vec<f64> {
        let mut out = Vec::new();
        match &self.engine {
            EngineModel::Simple(e) => out.extend([e.max_torque(), e.max_power(), e.max_speed()]),
            EngineModel::Map(m) => {
                out.push(m.max_engine_speed());
                for map in m.torque_maps() {
                    push_map(&mut out, map);
                }
            }
        }
        match self.transmission.cvt() {
            Some(cvt) => {
                out.push(cvt.efficiency());
                push_map(&mut out, &cvt.ratio_map());
            }
            None => {
                let (forward, reverse) = self.transmission.gear_ratios();
                push_ratios(&mut out, &forward, reverse);
            }
        }
        out
    }

    /// The queries of the engine and the transmission after the last
    /// [Self::synchronize]: `GetMotorSpeed` is the motorshaft speed that the
    /// engine received (the transmission output of the update before),
    /// `GetOutputMotorshaftTorque` the torque the engine computed with it.
    /// The simple classes have no converter and no chassis reaction, and
    /// report zero for them.
    pub fn queries(&self) -> PowertrainQueries {
        self.last
    }

    /// Return to first gear with the initial zero engine and transmission outputs.
    pub fn reset(&mut self) {
        *self = Self::new(self.engine.clone(), self.transmission.clone());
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

    /// `ChAutomaticTransmission::SetDriveMode` at once: forward selects first
    /// gear, neutral gear 0 and reverse gear -1; the present mode changes
    /// nothing. [Self::synchronize] takes the mode again at each update.
    pub fn set_drive_mode(&mut self, mode: DriveMode) {
        self.gears.set_drive_mode(mode);
    }

    /// Take back the state of an update, as a checkpoint restores it: the
    /// drive mode, the gear and the queries of [Self::queries], whose
    /// motorshaft speed and torque are what the next [Self::synchronize]
    /// reads. A map transmission takes the ratio of the gear, a CVT the
    /// given ratio. None, with the powertrain unchanged, for a gear that the
    /// drive mode and the gear box do not allow, a gear that differs from
    /// `last.gear`, or a value that is not finite.
    pub fn resume(&mut self, mode: DriveMode, gear: i32, last: PowertrainQueries) -> Option<()> {
        let values = [
            last.motor_speed,
            last.motorshaft_torque,
            last.driveshaft_torque,
            last.motorshaft_speed,
            last.gear_ratio,
        ];
        if !values.iter().all(|v| v.is_finite()) || last.gear != gear {
            return None;
        }
        let mut gears = self.transmission.gear_box();
        gears.set_drive_mode(mode)?;
        if gears.gear() != gear {
            gears.set_gear(gear)?;
        }
        if gears.gear() != gear {
            return None;
        }
        let gear_ratio = match self.transmission.0 {
            Transmission::Map { .. } => gears.ratio(),
            Transmission::Cvt(_) => last.gear_ratio,
        };
        self.gears = gears;
        self.speed = last.motorshaft_speed;
        self.torque = last.motorshaft_torque;
        self.last = PowertrainQueries {
            motor_speed: last.motor_speed,
            motorshaft_torque: last.motorshaft_torque,
            driveshaft_torque: last.driveshaft_torque,
            motorshaft_speed: last.motorshaft_speed,
            gear,
            gear_ratio,
            ..PowertrainQueries::default()
        };
        Some(())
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
        self.last = PowertrainQueries {
            motor_speed: self.engine.reported_speed(self.speed),
            motorshaft_torque: motor_torque,
            driveshaft_torque: shaft_torque,
            motorshaft_speed: motor_speed,
            gear: gears.gear(),
            gear_ratio: ratio,
            ..PowertrainQueries::default()
        };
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
