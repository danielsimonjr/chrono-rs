//! Apply ChSimpleDriveline loads directly to the suspension axle shafts.
use super::NO_PART;
use crate::{
    driveline::ShaftDriveline,
    powertrain::Driveline,
    shaft::{checkpoint::Train, Shaft},
};

/// Analytical drive attached to four existing suspension shafts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimpleDrive {
    pub model: Driveline,
    /// Shaft IDs in front left, front right, rear left, rear right order.
    pub axles: [usize; 4],
}

impl SimpleDrive {
    /// The shafts of a driveline that has none.
    pub(super) const NO_SHAFTS: ShaftDriveline = ShaftDriveline {
        drive: NO_PART,
        branches: Vec::new(),
        carriers: Vec::new(),
        groups: Vec::new(),
        differentials: Vec::new(),
        locks: Vec::new(),
        gears: Vec::new(),
        hang_on: None,
    };

    fn shafts<'a>(&self, train: &'a mut Train) -> Option<[&'a mut Shaft; 4]> {
        let shafts = train.shafts.get_disjoint_mut(self.axles).ok()?;
        shafts.iter().all(|s| s.valid()).then_some(shafts)
    }

    /// Return the current drive speed in rad/s and any new spindle torques in N·m.
    /// Below 20 N·m in magnitude, previous shaft loads persist. Invalid input
    /// or overflow leaves every shaft unchanged.
    pub fn apply(&self, train: &mut Train, torque: f64) -> Option<(f64, Option<[f64; 4]>)> {
        if !torque.is_finite() {
            return None;
        }
        let shafts = self.shafts(train)?;
        let speeds = shafts
            .each_ref()
            .map(|s| if s.fixed { 0. } else { s.speed });
        let speed = self.model.shaft_speed(speeds);
        if !speed.is_finite() {
            return None;
        }
        if torque.abs() < 20. {
            return Some((speed, None));
        }
        let torques = self.model.spindle_torques(torque, speeds)?;
        for (shaft, spindle) in shafts.into_iter().zip(torques) {
            // The suspension couples shafts to the spindle's negative Y axis.
            shaft.torque = -spindle;
        }
        Some((speed, Some(torques)))
    }

    /// Explicitly remove the four persistent axle loads.
    pub fn release(&self, train: &mut Train) -> bool {
        let Some(shafts) = self.shafts(train) else {
            return false;
        };
        for shaft in shafts {
            shaft.torque = 0.;
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn setup() -> (SimpleDrive, Train) {
        let drive = SimpleDrive {
            model: Driveline::new(0.25, [0.25, 0.5], [2., 3.]).unwrap(),
            axles: [3, 1, 4, 0],
        };
        let train = Train {
            shafts: [-6., -4., 0., -2., -8.]
                .map(|speed| Shaft {
                    inertia: 1.,
                    speed,
                    fixed: false,
                    angle: 0.,
                    torque: 7.,
                })
                .to_vec(),
            ..Train::default()
        };
        (drive, train)
    }

    #[test]
    fn writes_negated_spindle_torques_and_holds_until_release() {
        let (drive, mut train) = setup();
        assert_eq!(drive.model.parameters(), (0.25, [0.25, 0.5], [2., 3.]));
        // Front: 120 N·m split 2:1. Rear: 180 N·m split 1:3.
        assert_eq!(
            drive.apply(&mut train, 120.),
            Some((-2.8125, Some([80., 40., 45., 135.])))
        );
        let loads = |t: &Train| t.shafts.iter().map(|s| s.torque).collect::<Vec<_>>();
        assert_eq!(loads(&train), [-135., -40., 7., -80., -45.]);
        train.shafts[1].speed = -2.;
        train.shafts[0].speed = -8.;
        for torque in [19.99, 0., -19.99] {
            assert_eq!(drive.apply(&mut train, torque), Some((-3.125, None)));
            assert_eq!(loads(&train), [-135., -40., 7., -80., -45.]);
        }
        for torque in [-20., 20.] {
            let half = 0.5 * torque;
            let rear = 0.75 * torque;
            assert_eq!(
                drive.apply(&mut train, torque),
                Some((-3.125, Some([half, half, rear, rear])))
            );
            assert_eq!(loads(&train), [-rear, -half, 7., -half, -rear]);
        }
        assert!(drive.release(&mut train));
        assert_eq!(loads(&train), [0., 0., 7., 0., 0.]);
    }

    #[test]
    fn fixed_shaft_uses_zero_speed() {
        let (drive, mut train) = setup();
        train.shafts[3].fixed = true;
        assert_eq!(
            drive.apply(&mut train, 120.),
            Some((-2.75, Some([80., 40., 45., 135.])))
        );
    }

    #[test]
    fn invalid_handles_states_and_overflow_leave_every_load_unchanged() {
        let (drive, mut train) = setup();
        let before = train.shafts.clone();
        for axles in [[3, 1, 4, 3], [3, 1, 4, 5]] {
            let bad = SimpleDrive { axles, ..drive };
            assert!(bad.apply(&mut train, 120.).is_none());
            assert!(!bad.release(&mut train));
            assert_eq!(train.shafts, before);
        }
        // The front split still fits, but the rear reduction overflows.
        for torque in [f64::NAN, f64::INFINITY, f64::MAX] {
            assert!(drive.apply(&mut train, torque).is_none());
            assert_eq!(train.shafts, before);
        }
        let huge = SimpleDrive {
            model: Driveline::new(0.5, [1., f64::MAX], [1.; 2]).unwrap(),
            ..drive
        };
        assert!(huge.apply(&mut train, 0.).is_none());
        assert_eq!(train.shafts, before);
        train.shafts[0].speed = f64::INFINITY;
        let before = train.shafts.clone();
        assert!(drive.apply(&mut train, 0.).is_none());
        assert!(!drive.release(&mut train));
        assert_eq!(train.shafts, before);
    }
}
