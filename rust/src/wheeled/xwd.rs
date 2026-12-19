//! Apply ChSimpleDrivelineXWD loads to selected suspension shafts.
use crate::{driveline::SimpleDriveline, shaft::checkpoint::Train};

/// Equal input torque per driven axle, with a limited-slip differential on each.
#[derive(Clone, Debug, PartialEq)]
pub struct XwdDrive {
    /// Maximum slow-to-fast wheel torque ratio.
    pub bias: f64,
    /// Left and right shaft IDs for each driven axle, in output order.
    pub axles: Vec<usize>,
}

impl XwdDrive {
    /// Select one to four pairs of distinct shafts. IDs are checked against
    /// the train each time loads are applied or released.
    pub fn new(bias: f64, axles: Vec<usize>) -> Option<Self> {
        let drive = Self { bias, axles };
        drive.valid().then_some(drive)
    }

    fn valid(&self) -> bool {
        self.bias.is_finite()
            && self.bias >= 1.
            && matches!(self.axles.len(), 2 | 4 | 6 | 8)
            && self
                .axles
                .iter()
                .enumerate()
                .all(|(i, id)| !self.axles[..i].contains(id))
    }

    fn valid_for(&self, train: &Train) -> bool {
        self.valid()
            && self
                .axles
                .iter()
                .all(|&id| train.shafts.get(id).is_some_and(|s| s.valid()))
    }

    /// Return drive speed in rad/s and spindle torques in N·m. Every command,
    /// including zero, replaces the selected loads. Errors preserve all loads.
    pub fn apply(&self, train: &mut Train, torque: f64) -> Option<(f64, Vec<f64>)> {
        if !self.valid_for(train) {
            return None;
        }
        let mut speeds = [0.; 8];
        for (speed, &id) in speeds.iter_mut().zip(&self.axles) {
            let shaft = &train.shafts[id];
            if !shaft.fixed {
                *speed = shaft.speed;
            }
        }
        let model = SimpleDriveline::Xwd { bias: self.bias };
        let (speed, torques) = model.evaluate(&speeds[..self.axles.len()], torque)?;
        let torques = torques?;
        for (&id, &spindle) in self.axles.iter().zip(&torques) {
            // Suspension shafts turn about the spindle's negative Y axis.
            train.shafts[id].torque = -spindle;
        }
        Some((speed, torques))
    }

    /// Clear only the driven shaft loads. Invalid handles leave the train intact.
    pub fn release(&self, train: &mut Train) -> bool {
        if !self.valid_for(train) {
            return false;
        }
        for &id in &self.axles {
            train.shafts[id].torque = 0.;
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shaft::Shaft;

    fn train(speeds: &[f64]) -> Train {
        Train {
            shafts: speeds
                .iter()
                .map(|&speed| Shaft {
                    inertia: 1.,
                    speed,
                    fixed: false,
                    angle: 0.,
                    torque: 7.,
                })
                .collect(),
            ..Train::default()
        }
    }

    #[test]
    fn split_by_pair_in_selected_order_for_one_to_four_axles() {
        let mut train = train(&[-1., 2., -4., 10., -3., 2.375, -4., 1., -1.]);
        let ids = [4, 0, 6, 2, 1, 5, 7, 8];
        // Full bias to the right, equal, half-way up the bias ramp, then
        // equal magnitudes with opposite signs (right gets the slow share).
        let expected = [3., 9., 6., 6., 8., 4., 3., 9.];
        for n in 1..=4 {
            let drive = XwdDrive::new(3., ids[..2 * n].to_vec()).unwrap();
            for sign in [-1., 1.] {
                let (speed, torques) = drive.apply(&mut train, sign * 12. * n as f64).unwrap();
                let total = [-2., -4., 2.1875, 0.][..n].iter().sum::<f64>();
                assert!((speed - total / n as f64).abs() < 1e-14);
                assert_eq!(torques.len(), 2 * n);
                for (i, &torque) in torques.iter().enumerate() {
                    assert_eq!(torque, sign * expected[i]);
                    assert_eq!(train.shafts[ids[i]].torque, -torque);
                }
                assert_eq!(train.shafts[3].torque, 7.);
            }
        }
    }

    #[test]
    fn fixed_shaft_and_zero_command_or_release() {
        let mut train = train(&[40., 9., -2.]);
        train.shafts[0].fixed = true;
        let drive = XwdDrive::new(3., vec![0, 2]).unwrap();
        for release in [false, true] {
            assert_eq!(drive.apply(&mut train, 12.), Some((-1., vec![9., 3.])));
            if release {
                assert!(drive.release(&mut train));
            } else {
                assert_eq!(drive.apply(&mut train, 0.), Some((-1., vec![0., 0.])));
            }
            assert_eq!(train.shafts[0].torque, 0.);
            assert_eq!(train.shafts[1].torque, 7.);
            assert_eq!(train.shafts[2].torque, 0.);
        }
    }

    #[test]
    fn reject_invalid_configuration_handles_and_commands_before_writing() {
        let mut train = train(&[1., 2., 3., 4.]);
        let drive = XwdDrive::new(1., vec![0, 1, 2, 3]).unwrap();
        let reject = |bad: XwdDrive, train: &mut Train| {
            let before = train.shafts.clone();
            assert!(bad.apply(train, 0.).is_none());
            assert!(!bad.release(train));
            assert_eq!(train.shafts, before);
        };
        for axles in [vec![], vec![0, 1, 2], vec![0, 1, 2, 0], (0..10).collect()] {
            assert!(XwdDrive::new(1., axles.clone()).is_none());
            reject(XwdDrive { bias: 1., axles }, &mut train);
        }
        for bias in [0.99, f64::INFINITY, f64::NAN] {
            assert!(XwdDrive::new(bias, drive.axles.clone()).is_none());
            reject(
                XwdDrive {
                    bias,
                    ..drive.clone()
                },
                &mut train,
            );
        }
        for id in [4, usize::MAX] {
            reject(XwdDrive::new(1., vec![0, 1, 2, id]).unwrap(), &mut train);
        }
        let before = train.shafts.clone();
        for torque in [f64::INFINITY, f64::NAN] {
            assert!(drive.apply(&mut train, torque).is_none());
            assert_eq!(train.shafts, before);
        }
        train.shafts[3].speed = f64::INFINITY;
        reject(drive, &mut train);
    }
}
