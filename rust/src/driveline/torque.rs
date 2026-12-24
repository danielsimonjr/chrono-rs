//! Reaction signs follow ChShaftsDriveline4WD::GetSpindleTorque.
use super::{Driveline4WD, ShaftDriveline};
use crate::shaft::{checkpoint::Train, Link};

/// Signed torque at one spindle (N·m) after a successful solve. The axle
/// differential must connect the carrier, left and right shafts in that
/// order. Its locking clutch must connect left to right.
pub fn spindle_torque(
    train: &Train,
    differential: usize,
    clutch: usize,
    right: bool,
) -> Option<f64> {
    let planetary = *train.links.get(differential)?;
    let Link::Planetary { a, b, c, ratios } = planetary else {
        return None;
    };
    let (left, right_shaft, _, _) = train.links.get(clutch)?.clutch_parts()?;
    if ratios != [-2., 1., 1.]
        || [b, c] != [left, right_shaft]
        || [a, b, c].iter().any(|&shaft| shaft >= train.shafts.len())
    {
        return None;
    }
    let [_, left_torque, right_torque] =
        planetary.planetary_torques(*train.reactions.get(differential)?)?;
    let lock = *train.reactions.get(clutch)?;
    // Shaft reactions oppose spindle torque. The clutch applies its
    // multiplier to the left shaft and its negative to the right shaft.
    let torque = if right {
        -right_torque + lock
    } else {
        -left_torque - lock
    };
    torque.is_finite().then_some(torque)
}

fn axle_torques(train: &Train, differential: usize, clutch: usize) -> Option<[f64; 2]> {
    Some([
        spindle_torque(train, differential, clutch, false)?,
        spindle_torque(train, differential, clutch, true)?,
    ])
}

/// Signed instantaneous power in watts at a symmetric axle differential.
/// Uses current speeds and the most recent reactions. Query immediately
/// after stepping, before changing shaft speeds or the link topology.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DifferentialPower {
    /// Power entering from the carrier. Excludes the carrier's own inertia.
    pub input: f64,
    /// Power delivered to the left and right half-shafts, including the lock.
    pub outputs: [f64; 2],
    /// Power dissipated by sliding at the locking clutch, positive for loss.
    /// Unclamped to expose roundoff and inconsistent input states.
    pub lock_loss: f64,
}

/// Measure the power split using the same pair of link IDs as [spindle_torque].
/// For a satisfied planetary row, input equals both outputs plus locking loss.
/// Half-shaft speeds have the opposite sign to spindle speeds.
pub fn differential_power(
    train: &Train,
    differential: usize,
    clutch: usize,
) -> Option<DifferentialPower> {
    let [left, right] = axle_torques(train, differential, clutch)?;
    let link = *train.links.get(differential)?;
    let Link::Planetary { a, b, c, .. } = link else {
        return None;
    };
    let [carrier, _, _] = link.planetary_torques(*train.reactions.get(differential)?)?;
    let [wc, wl, wr] = [a, b, c].map(|i| {
        let shaft = train.shafts[i];
        if shaft.fixed {
            0.
        } else {
            shaft.speed
        }
    });
    let input = -carrier * wc;
    let outputs = [-left * wl, -right * wr];
    let lock_loss = train.reactions[clutch] * (wr - wl);
    [input, outputs[0], outputs[1], lock_loss]
        .into_iter()
        .all(f64::is_finite)
        .then_some(DifferentialPower {
            input,
            outputs,
            lock_loss,
        })
}

impl ShaftDriveline {
    /// Left then right spindle torques (N·m) for each driven axle in assembly order, zero after a disconnect.
    pub fn spindle_torques(&self, train: &Train) -> Option<Vec<f64>> {
        let axles = self.gears.len();
        // Only wheel differentials contribute. The center and any group
        // differentials precede them. The 6WD hang-on clutch is separate.
        let first = match axles {
            1 => 0,
            2 | 3 => 1,
            4 => 3,
            _ => return None,
        };
        if self.differentials.len() != first + axles || self.locks.len() != first + axles {
            return None;
        }
        let mut torques = Vec::with_capacity(2 * axles);
        for i in first..first + axles {
            // A disconnected axle (ShaftDriveline::disconnect) transmits nothing.
            let disconnected = train
                .phased_planetary_state(self.differentials[i])
                .is_some_and(|s| s.disabled);
            torques.extend(if disconnected {
                [0.; 2]
            } else {
                axle_torques(train, self.differentials[i], self.locks[i])?
            });
        }
        Some(torques)
    }
}

impl Driveline4WD {
    /// Front-left, front-right, rear-left and rear-right spindle torques (N·m).
    pub fn spindle_torques(&self, train: &Train) -> Option<[f64; 4]> {
        let [fl, fr] = axle_torques(train, self.differentials[1], self.locks[1])?;
        let [rl, rr] = axle_torques(train, self.differentials[2], self.locks[2])?;
        Some([fl, fr, rl, rr])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        coupled::Couplings,
        math::Vec3,
        physics::{Body, System},
        shaft::Shaft,
    };

    const SHAFT: Shaft = Shaft {
        inertia: 1.,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    };

    fn axle(modulation: f64) -> Train {
        Train {
            shafts: vec![
                Shaft {
                    torque: 6.,
                    ..SHAFT
                },
                Shaft { speed: 1., ..SHAFT },
                Shaft {
                    speed: -1.,
                    ..SHAFT
                },
            ],
            links: vec![
                Link::Planetary {
                    a: 0,
                    b: 1,
                    c: 2,
                    ratios: [-2., 1., 1.],
                },
                Link::Clutch {
                    a: 1,
                    b: 2,
                    capacity: 4.,
                    modulation,
                },
            ],
            ..Train::default()
        }
    }

    #[test]
    fn clutch_redistributes_torque_without_changing_total() {
        for (modulation, expected) in [(0., [-2., -2.]), (0.125, [-1.5, -2.5]), (1., [-1., -3.])] {
            let mut train = axle(modulation);
            assert!(differential_power(&train, 0, 1).is_none());
            train.step(1.).unwrap();
            let p = differential_power(&train, 0, 1).unwrap();
            assert!((p.input - 8.).abs() < 1e-9);
            assert!((p.input - p.outputs.iter().sum::<f64>() - p.lock_loss).abs() < 1e-9);
            let loss = if modulation == 0.125 { 0.5 } else { 0. };
            assert!((p.lock_loss - loss).abs() < 1e-9);
            assert!(differential_power(&train, 1, 0).is_none());
            for (right, target) in [false, true].into_iter().zip(expected) {
                let torque = spindle_torque(&train, 0, 1, right).unwrap();
                assert!((torque - target).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn mrole_layouts_report_only_wheel_links_in_axle_order() {
        let mut world = System::new(Vec3::ZERO);
        let chassis = world.add_body(Body::new(10., Vec3::ZERO).unwrap());
        for wheels in [2, 4, 6, 8] {
            let mut train = Train {
                shafts: vec![SHAFT; wheels],
                ..Train::default()
            };
            let wheel_ids: Vec<_> = (0..wheels).collect();
            let mut drive = ShaftDriveline::mrole(
                &world,
                &mut train,
                &mut Couplings::default(),
                chassis,
                &wheel_ids,
            )
            .unwrap();
            assert_eq!(drive.spindle_torques(&train), None);
            // Mark reactions by the wheel shaft that receives them, independent
            // of the center, group or hang-on link indices.
            train.reactions = train
                .links
                .iter()
                .map(|link| match *link {
                    Link::Planetary { b, .. } if b < wheels => -(b as f64 + 0.5),
                    Link::Clutch { a, .. } if a < wheels => 0.5,
                    _ => 123.,
                })
                .collect();
            let expected: Vec<_> = wheel_ids.iter().map(|&id| id as f64).collect();
            assert_eq!(drive.spindle_torques(&train), Some(expected));
            drive.locks.pop();
            assert_eq!(drive.spindle_torques(&train), None);
        }
    }

    #[test]
    fn four_wheel_order_excludes_center_reactions() {
        let mut train = axle(1.);
        train.shafts.push(train.shafts[1]);
        let mut world = System::new(Vec3::ZERO);
        let chassis = world.add_body(Body::new(10., Vec3::ZERO).unwrap());
        let drive = Driveline4WD::hmmwv(
            &world,
            &mut train,
            &mut Couplings::default(),
            chassis,
            [0, 1, 2, 3],
        )
        .unwrap();
        assert_eq!(drive.spindle_torques(&train), None);
        // Two preexisting link reactions, then center, front and rear pairs.
        train.reactions = vec![0., 0., 20., 3., -10., 1., -6., -2.];
        assert_eq!(drive.spindle_torques(&train), Some([9., 11., 8., 4.]));
        train.reactions.pop();
        assert_eq!(drive.spindle_torques(&train), None);
    }

    #[test]
    fn requires_solved_matching_axle_and_finite_torque() {
        let mut train = axle(1.);
        let left = |train: &Train| spindle_torque(train, 0, 1, false);
        assert_eq!(left(&train), None);
        train.reactions = vec![2.];
        assert_eq!(left(&train), None);
        train.reactions.push(f64::NAN);
        assert_eq!(left(&train), None);
        train.reactions = vec![f64::MAX / 2., f64::MAX];
        assert_eq!(left(&train), None);
        train.reactions = vec![2., 1.];
        assert_eq!(spindle_torque(&train, 1, 0, true), None);
        assert_eq!(spindle_torque(&train, 0, 2, true), None);
        assert_eq!(left(&train), Some(-3.));
        train.links[0] = Link::Planetary {
            a: 0,
            b: 1,
            c: 2,
            ratios: [-3., 1., 2.],
        };
        assert_eq!(left(&train), None);
        train.links[0] = Link::Planetary {
            a: 0,
            b: 2,
            c: 1,
            ratios: [-2., 1., 1.],
        };
        assert_eq!(left(&train), None);
        train.links[0] = Link::Planetary {
            a: 3,
            b: 1,
            c: 2,
            ratios: [-2., 1., 1.],
        };
        assert_eq!(left(&train), None);
    }
}
