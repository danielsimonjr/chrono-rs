//! Analytical wheel driveline models from ChSimpleDriveline and ChSimpleDrivelineXWD.
use crate::{
    powertrain::{differential_split, Driveline},
    shaft::checkpoint::Train,
    vehicle_json::Object,
};

/// The zero torque band of a new ChSimpleDriveline, in N·m.
pub const ZERO_TORQUE_BAND: f64 = 20.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SimpleDriveline {
    /// Two driven axles with front/rear weighting and conical gear ratios.
    Simple(Driveline),
    /// Equal torque per driven axle, with a shared maximum differential bias.
    Xwd { bias: f64 },
}

impl SimpleDriveline {
    /// Parse a flat Chrono SimpleDriveline or SimpleDrivelineXWD vehicle part.
    pub fn from_json(text: &str) -> Option<Self> {
        let data = Object::parse(text)?;
        match data.part()? {
            ("Driveline", "SimpleDriveline") => Some(Self::Simple(Driveline::new(
                data.number("Front Torque Fraction")?,
                [
                    data.number("Front Conical Gear Ratio")?,
                    data.number("Rear Conical Gear Ratio")?,
                ],
                [
                    data.number("Front Differential Max Bias")?,
                    data.number("Rear Differential Max Bias")?,
                ],
            )?)),
            ("Driveline", "SimpleDrivelineXWD") => {
                let bias = data.number("Differential Max Bias")?;
                (bias >= 1.).then_some(Self::Xwd { bias })
            }
            _ => None,
        }
    }

    /// Supply raw axle shaft speeds in rad/s, left then right for each
    /// driven axle, and input torque in N·m. Returns drive speed and spindle
    /// torques (opposite in sign to the loads applied to the axle shafts).
    ///
    /// Below 20 N·m in magnitude the two-axle Simple model returns no torque
    /// update. This stateless query still computes the current drive speed.
    pub fn evaluate(&self, speeds: &[f64], torque: f64) -> Option<(f64, Option<Vec<f64>>)> {
        self.evaluate_with_band(speeds, torque, ZERO_TORQUE_BAND)
    }

    /// [Self::evaluate] with the band (N·m) of ChSimpleDriveline::SetZeroTorqueBand in place of 20 N·m. The Xwd
    /// model has no band.
    pub fn evaluate_with_band(
        &self,
        speeds: &[f64],
        torque: f64,
        band: f64,
    ) -> Option<(f64, Option<Vec<f64>>)> {
        if !torque.is_finite() || !speeds.iter().all(|v| v.is_finite()) {
            return None;
        }
        match self {
            Self::Simple(model) => {
                let wheels = speeds.try_into().ok()?;
                let speed = model.shaft_speed(wheels);
                let torques = if torque.abs() < band {
                    None
                } else {
                    Some(model.split_torque(torque, wheels)?.to_vec())
                };
                speed.is_finite().then_some((speed, torques))
            }
            Self::Xwd { bias } => {
                if speeds.is_empty() || !speeds.len().is_multiple_of(2) {
                    return None;
                }
                let axles = speeds.as_chunks::<2>().0;
                let fraction = 1. / axles.len() as f64;
                let mut speed = 0.;
                let mut torques = Vec::new();
                torques.try_reserve_exact(speeds.len()).ok()?;
                for pair in axles {
                    speed += fraction * pair[0].midpoint(pair[1]);
                    let split = differential_split(fraction * torque, *bias, pair[0], pair[1]);
                    if !split.iter().all(|v| v.is_finite()) {
                        return None;
                    }
                    torques.extend(split);
                }
                speed.is_finite().then_some((speed, Some(torques)))
            }
        }
    }
}

/// ChSimpleDriveline or ChSimpleDrivelineXWD attached to the axle shafts of a train, with the state that the C++
/// classes hold between calls: the driveshaft speed of the last [Self::synchronize], the zero torque band and the
/// connection. Calls that fail leave the line and the train unchanged.
#[derive(Clone, Debug, PartialEq)]
pub struct SimpleLine {
    model: SimpleDriveline,
    axles: Vec<usize>,
    band: f64,
    speed: f64,
    connected: bool,
}

impl SimpleLine {
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn axle_shafts(&self) -> &[usize] {
        &self.axles
    }

    /// Largest number of driven axles.
    pub const MAX_AXLES: usize = 16;

    /// Initialize: connect the model to the axle shafts, left then right per driven axle in the order of the driven
    /// axles. The Simple model takes two axles (C++ asserts this) and the Xwd model one to [Self::MAX_AXLES]. None
    /// for another count, a repeated shaft or one outside the train.
    pub fn new(model: SimpleDriveline, train: &Train, axles: &[usize]) -> Option<Self> {
        let count = match model {
            SimpleDriveline::Simple(_) => axles.len() == 4,
            SimpleDriveline::Xwd { .. } => {
                axles.len().is_multiple_of(2) && (1..=Self::MAX_AXLES).contains(&(axles.len() / 2))
            }
        };
        let distinct = axles
            .iter()
            .enumerate()
            .all(|(i, id)| *id < train.shafts.len() && !axles[..i].contains(id));
        (count && distinct).then(|| Self {
            model,
            axles: axles.to_vec(),
            band: ZERO_TORQUE_BAND,
            speed: 0.,
            connected: true,
        })
    }

    /// GetTemplateName.
    pub fn template_name(&self) -> &'static str {
        match self.model {
            SimpleDriveline::Simple(_) => "SimpleDriveline",
            SimpleDriveline::Xwd { .. } => "SimpleDrivelineXWD",
        }
    }

    /// GetNumDrivenAxles.
    pub fn num_driven_axles(&self) -> usize {
        self.axles.len() / 2
    }

    /// GetDifferentialMaxBias of the Xwd model, or the front and rear biases of the Simple model.
    pub fn max_bias(&self) -> Vec<f64> {
        match &self.model {
            SimpleDriveline::Simple(line) => line.parameters().2.to_vec(),
            SimpleDriveline::Xwd { bias } => vec![*bias],
        }
    }

    /// SetZeroTorqueBand in N·m: a smaller driveshaft torque leaves the axle loads and the driveshaft speed as they
    /// were. None for a negative or non-finite band, or for the Xwd model, which has none.
    pub fn set_zero_torque_band(&mut self, band: f64) -> Option<()> {
        let simple = matches!(self.model, SimpleDriveline::Simple(_));
        (simple && band.is_finite() && band >= 0.).then(|| self.band = band)
    }

    /// Synchronize: split the driveshaft torque (N·m) over the axle shafts and update the driveshaft speed. The
    /// loads stay until the next call. A disconnected line does nothing.
    pub fn synchronize(&mut self, train: &mut Train, torque: f64) -> Option<()> {
        torque.is_finite().then_some(())?;
        if !self.connected {
            return Some(());
        }
        let speeds: Option<Vec<f64>> = self
            .axles
            .iter()
            .map(|&id| train.shafts.get(id).map(|s| s.speed))
            .collect();
        let (speed, torques) = self.model.evaluate_with_band(&speeds?, torque, self.band)?;
        if let Some(torques) = torques {
            self.speed = speed;
            for (&id, spindle) in self.axles.iter().zip(torques) {
                // Suspension shafts turn about the spindle's negative Y axis.
                train.shafts[id].torque = -spindle;
            }
        }
        Some(())
    }

    /// GetOutputDriveshaftSpeed in rad/s: the speed at the last call of [Self::synchronize] past the band.
    pub fn output_driveshaft_speed(&self) -> f64 {
        self.speed
    }

    /// Set the driveshaft speed (rad/s) and the connection that a recorded state holds between two calls of
    /// [Self::synchronize]. None, with the line unchanged, for a speed that is not finite.
    pub fn resume(&mut self, speed: f64, connected: bool) -> Option<()> {
        speed.is_finite().then_some(())?;
        self.speed = speed;
        self.connected = connected;
        Some(())
    }

    /// GetSpindleTorque in N·m, left then right per driven axle; zero once disconnected.
    pub fn spindle_torques(&self, train: &Train) -> Option<Vec<f64>> {
        self.axles
            .iter()
            .map(|&id| {
                let shaft = train.shafts.get(id)?;
                Some(if self.connected { -shaft.torque } else { 0. })
            })
            .collect()
    }

    /// Disconnect the driven wheels: [Self::synchronize] has no effect from then on. The compiled classes
    /// (`compiled_quirks`) leave the last loads on the axle shafts, which keep driving the wheels; by default they
    /// are removed.
    pub fn disconnect(&mut self, train: &mut Train, compiled_quirks: bool) -> Option<()> {
        self.axles
            .iter()
            .all(|&id| id < train.shafts.len())
            .then_some(())?;
        if self.connected && !compiled_quirks {
            for &id in &self.axles {
                train.shafts[id].torque = 0.;
            }
        }
        self.connected = false;
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GENERIC: &str =
        include_str!("../../../data/vehicle/generic/driveline/DrivelineSimple.json");
    const TRUCK: &str =
        include_str!("../../../data/vehicle/truck/json/truck_DrivelineSimpleXWD.json");

    #[test]
    fn simple_vehicle_maps_weight_speed_and_torque() {
        for text in [
            GENERIC,
            include_str!("../../../data/vehicle/hmmwv/driveline/HMMWV_DrivelineSimple.json"),
            include_str!("../../../data/vehicle/Polaris/Polaris_DrivelineSimple.json"),
        ] {
            let model = SimpleDriveline::from_json(text).unwrap();
            let speeds = [-2., -4., -8., -8.];
            assert_eq!(
                model.evaluate(&speeds, 120.),
                Some((-1.375, Some(vec![160., 80., 120., 120.])))
            );
            assert_eq!(model.evaluate(&speeds, -19.99), Some((-1.375, None)));
            assert_eq!(
                model.evaluate(&[1.; 4], -20.),
                Some((0.25, Some(vec![-20.; 4])))
            );
        }
        let man = SimpleDriveline::from_json(include_str!(
            "../../../data/vehicle/MAN/driveline/MAN_5t_DrivelineSimple.json"
        ))
        .unwrap();
        let (speed, torques) = man.evaluate(&[4., 4., 8., 8.], 100.).unwrap();
        assert!((speed - 1.67).abs() < 1e-14);
        assert_eq!(torques.unwrap(), [66., 66., 134., 134.]);
    }

    #[test]
    fn xwd_splits_even_small_torques_between_any_number_of_axles() {
        for text in [
            TRUCK,
            include_str!("../../../data/vehicle/MAN/driveline/MAN_5t_DrivelineSimpleXWD.json"),
        ] {
            let model = SimpleDriveline::from_json(text).unwrap();
            assert_eq!(
                model.evaluate(&[1., 3.], 9.),
                Some((2., Some(vec![6., 3.])))
            );
            let speeds = [-3., -1., 4., 4., 1., 3.];
            let (speed, torques) = model.evaluate(&speeds, -18.).unwrap();
            assert!((speed - 4. / 3.).abs() < 1e-14);
            assert_eq!(torques.unwrap(), [-2., -4., -3., -3., -4., -2.]);
            assert_eq!(
                model.evaluate(&[0.; 10], 0.),
                Some((0., Some(vec![0.; 10])))
            );
        }
    }

    #[test]
    fn invalid_maps_dimensions_and_arithmetic_fail() {
        for text in [
            GENERIC.replace("Front Torque Fraction", "Fraction"),
            GENERIC.replace("0.25", "0"),
            TRUCK.replace("2.0", "0.9"),
            TRUCK.replace("SimpleDrivelineXWD", "Other"),
            TRUCK.replace(r#""Driveline""#, r#""TrackDriveline""#),
        ] {
            assert!(SimpleDriveline::from_json(&text).is_none());
        }
        for text in [TRUCK, GENERIC] {
            let model = SimpleDriveline::from_json(text).unwrap();
            assert!(model.evaluate(&[], 100.).is_none());
            assert!(model.evaluate(&[1.; 3], 100.).is_none());
            assert!(model.evaluate(&[1.; 4], f64::INFINITY).is_none());
            assert!(model.evaluate(&[f64::NAN; 4], 0.).is_none());
        }
        let simple = SimpleDriveline::from_json(GENERIC).unwrap();
        assert!(simple.evaluate(&[1.; 6], 100.).is_none());
        assert!(simple.evaluate(&[1.; 4], f64::MAX).is_none());
    }
}
