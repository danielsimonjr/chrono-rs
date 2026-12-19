//! Analytical wheel driveline models from ChSimpleDriveline and ChSimpleDrivelineXWD.
use crate::{
    powertrain::{differential_split, Driveline},
    vehicle_json::Object,
};

#[derive(Clone, Copy, Debug)]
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
        if !torque.is_finite() || !speeds.iter().all(|v| v.is_finite()) {
            return None;
        }
        match self {
            Self::Simple(model) => {
                let wheels = speeds.try_into().ok()?;
                let speed = model.shaft_speed(wheels);
                let torques = if torque.abs() < 20. {
                    None
                } else {
                    Some(model.spindle_torques(torque, wheels)?.to_vec())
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
