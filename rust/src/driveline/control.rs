//! The run-time interface of ChShaftsDriveline2WD, 4WD, 6WD and 8WD: GetTemplateName, GetNumDrivenAxles,
//! Synchronize, GetOutputDriveshaftSpeed, LockAxleDifferential, LockCentralDifferential, Disconnect and the compiled
//! GetSpindleTorque of ChShaftsDriveline8WD. Every call that fails leaves the train unchanged.
use super::ShaftDriveline;
use crate::shaft::checkpoint::Train;

/// `ChShaftsPlanetary::SetDisabled(true)` of the planetary link `id`: it transmits nothing from then on. None for
/// another link or one that is disabled already.
pub(super) fn disable_planetary(train: &mut Train, id: usize) -> Option<()> {
    if train.phased_planetary_state(id)?.disabled {
        return None;
    }
    train.set_planetary_disabled(id, true).then_some(())
}

impl ShaftDriveline {
    /// GetTemplateName: "ShaftsDriveline2WD" to "ShaftsDriveline8WD" by the number of driven axles.
    pub fn template_name(&self) -> Option<&'static str> {
        let names = [
            "ShaftsDriveline2WD",
            "ShaftsDriveline4WD",
            "ShaftsDriveline6WD",
            "ShaftsDriveline8WD",
        ];
        names.get(self.carriers.len().checked_sub(1)?).copied()
    }

    /// GetNumDrivenAxles.
    pub fn num_driven_axles(&self) -> usize {
        self.carriers.len()
    }

    /// Synchronize: the torque (N·m) that the transmission applies to the driveshaft in the next steps. None for a
    /// non-finite torque or a driveshaft outside the train.
    pub fn synchronize(&self, train: &mut Train, torque: f64) -> Option<()> {
        torque.is_finite().then_some(())?;
        train.shafts.get_mut(self.drive)?.torque = torque;
        Some(())
    }

    /// GetOutputDriveshaftSpeed in rad/s.
    pub fn output_driveshaft_speed(&self, train: &Train) -> Option<f64> {
        Some(train.shafts.get(self.drive)?.speed)
    }

    /// True when the IDs have the layout of a shaft driveline that [Self::hmmwv], [Self::mrole] or [ShaftSpec::install]
    /// built in `train`: one to four driven axles with one carrier, branch and gear coupling each, the center and group
    /// differentials before the axle differentials, two group shafts on the 8WD driveline only, the hang-on clutch on
    /// the 6WD driveline only, every differential a planetary link, every lock and the hang-on clutch a clutch of the
    /// train and every shaft in the train. The run-time calls take a driveline that was rebuilt from its IDs, as after
    /// a restore of the train, only when it matches.
    ///
    /// [ShaftSpec::install]: super::ShaftSpec::install
    pub fn matches(&self, train: &Train) -> bool {
        let n = self.carriers.len();
        let first = match n {
            1 => 0,
            2 | 3 => 1,
            4 => 3,
            _ => return false,
        };
        let shafts = std::iter::once(&self.drive)
            .chain(&self.branches)
            .chain(&self.carriers)
            .chain(&self.groups);
        let planetary = |id: &usize| matches!(train.links.get(*id), Some(l) if l.planetary_torques(0.).is_some());
        let clutch = |id: &usize| train.clutch_state(*id).is_some();
        self.gears.len() == n
            && self.branches.len() == n
            && self.groups.len() == if n == 4 { 2 } else { 0 }
            && self.hang_on.is_some() == (n == 3)
            && self.differentials.len() == first + n
            && self.locks.len() == first + n
            && shafts.into_iter().all(|&id| id < train.shafts.len())
            && self.differentials.iter().all(planetary)
            && self.locks.iter().chain(&self.hang_on).all(clutch)
    }

    /// The axle differentials (planetary and locking clutch), front to back. The center and group differentials
    /// precede them.
    fn axle_differentials(&self) -> Option<(&[usize], &[usize])> {
        let first = self.differentials.len().checked_sub(self.carriers.len())?;
        (self.locks.len() == self.differentials.len()).then_some(())?;
        Some((&self.differentials[first..], &self.locks[first..]))
    }

    fn set_modulation(train: &mut Train, clutches: &[usize], lock: bool) -> Option<()> {
        let mut trial = train.clone();
        for &id in clutches {
            trial
                .set_clutch_modulation(id, if lock { 1. } else { 0. })
                .then_some(())?;
        }
        *train = trial;
        Some(())
    }

    /// LockAxleDifferential: engage (modulation 1) or release (0) the locking clutch of driven axle `axle` (its
    /// index among the driven axles, front first), or of every axle for None (-1 in C++). The 2WD driveline has one
    /// clutch and ignores the index, as compiled. None for an index past the driven axles (C++ prints a warning).
    pub fn lock_axle_differential(
        &self,
        train: &mut Train,
        axle: Option<usize>,
        lock: bool,
    ) -> Option<()> {
        let (_, clutches) = self.axle_differentials()?;
        let chosen = match (clutches, axle) {
            ([one], _) => std::slice::from_ref(one),
            (all, None) => all,
            (all, Some(k)) => std::slice::from_ref(all.get(k)?),
        };
        Self::set_modulation(train, chosen, lock)
    }

    /// LockCentralDifferential. 4WD: the central clutch whatever `which`. 6WD: 0 the hang-on clutch of the front
    /// axle, 1 the central clutch of the rear axles. 8WD: 0 and 1 the front and rear group clutches, 2 the central
    /// clutch. None (-1 in C++) locks them all. None for the 2WD driveline, which has no central differential (C++
    /// prints a warning), or an unknown `which`.
    pub fn lock_central_differential(
        &self,
        train: &mut Train,
        which: Option<usize>,
        lock: bool,
    ) -> Option<()> {
        let first = self.differentials.len().checked_sub(self.carriers.len())?;
        let central = self.locks.get(..first)?;
        let mut chosen: Vec<usize> = match self.carriers.len() {
            2 => central.to_vec(),
            3 => {
                let hang_on = self.hang_on?;
                match which {
                    Some(0) => vec![hang_on],
                    Some(1) => central.to_vec(),
                    None => [&[hang_on][..], central].concat(),
                    _ => return None,
                }
            }
            4 => match which {
                // locks: central, front group, rear group.
                Some(k @ (0 | 1)) => vec![*central.get(k + 1)?],
                Some(2) => vec![*central.first()?],
                None => central.to_vec(),
                _ => return None,
            },
            _ => return None,
        };
        chosen.dedup();
        (!chosen.is_empty()).then_some(())?;
        Self::set_modulation(train, &chosen, lock)
    }

    /// Disconnect: disable the axle differentials and their locking clutches, so that the wheels turn freely of the
    /// driveshaft. The center and group differentials stay connected, as compiled. [Self::spindle_torques] is zero
    /// from then on. The compiled GetSpindleTorque keeps reporting the reactions of the last solve, which this
    /// returns: [Self::compiled_spindle_torques] at the call, left then right per axle, zero before the first solve of the driveline links.
    pub fn disconnect(&self, train: &mut Train) -> Option<Vec<f64>> {
        // Before the first solve of its links the compiled reactions are still zero.
        let solved = self
            .differentials
            .iter()
            .chain(&self.locks)
            .all(|&id| id < train.reactions.len());
        let frozen = match solved {
            true => self.compiled_spindle_torques(train)?,
            false => vec![0.; 2 * self.carriers.len()],
        };
        let (planetaries, clutches) = self.axle_differentials()?;
        let mut trial = train.clone();
        for (&planetary, &clutch) in planetaries.iter().zip(clutches) {
            disable_planetary(&mut trial, planetary)?;
            trial.set_clutch_disabled(clutch, true).then_some(())?;
        }
        *train = trial;
        Some(frozen)
    }

    /// GetSpindleTorque as compiled, left then right per axle, before a Disconnect (see [Self::disconnect]). It
    /// equals [Self::spindle_torques] but for ChShaftsDriveline8WD.cpp GetSpindleTorque: there the left torque
    /// subtracts the reaction of the differential box shaft and the right torque the left one, in place of the
    /// locking clutch reactions. None before a solve or for IDs that do not match the train.
    pub fn compiled_spindle_torques(&self, train: &Train) -> Option<Vec<f64>> {
        if self.carriers.len() != 4 {
            return self.spindle_torques(train);
        }
        let (planetaries, _) = self.axle_differentials()?;
        let mut torques = Vec::with_capacity(8);
        for &id in planetaries {
            let link = *train.links.get(id)?;
            let [box_torque, left, right] = link.planetary_torques(*train.reactions.get(id)?)?;
            torques.extend([-left - box_torque, -right - left]);
        }
        torques.iter().all(|t| t.is_finite()).then_some(torques)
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

    /// A chassis and `n` axle shafts, left and right per axle.
    fn scene(n: usize) -> (System, Train, Couplings, Vec<usize>) {
        let mut world = System::new(Vec3::ZERO);
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let mut train = Train::default();
        let axles = (0..n)
            .map(|_| {
                train.shafts.push(Shaft {
                    inertia: 1.,
                    angle: 0.,
                    speed: 0.,
                    torque: 0.,
                    fixed: false,
                });
                train.shafts.len() - 1
            })
            .collect();
        (world, train, Couplings::default(), axles)
    }

    #[test]
    fn the_installed_drivelines_match_and_other_ids_do_not() {
        type Build =
            fn(&System, &mut Train, &mut Couplings, usize, &[usize]) -> Option<ShaftDriveline>;
        let builds: [(Build, &[usize]); 2] = [
            (ShaftDriveline::hmmwv, &[2, 4]),
            (ShaftDriveline::mrole, &[2, 4, 6, 8]),
        ];
        for (build, counts) in builds {
            for &n in counts {
                let (world, mut train, mut couplings, axles) = scene(n);
                let line = build(&world, &mut train, &mut couplings, 0, &axles).unwrap();
                assert!(line.matches(&train), "{n} wheels");
                let swapped = ShaftDriveline {
                    locks: line.differentials.clone(),
                    ..line.clone()
                };
                let outside = ShaftDriveline {
                    drive: train.shafts.len(),
                    ..line.clone()
                };
                let short = ShaftDriveline {
                    gears: Vec::new(),
                    ..line.clone()
                };
                let hang_on = ShaftDriveline {
                    hang_on: line.hang_on.xor(line.locks.first().copied()),
                    ..line.clone()
                };
                for wrong in [swapped, outside, short, hang_on] {
                    assert!(!wrong.matches(&train), "{n} wheels: {wrong:?}");
                }
            }
        }
    }

    /// ChShaftsPlanetary::IntLoadConstraint_C adds the violation of the shaft angles to its row (m_avoid_phase_drift is
    /// true by default): a drift of the angles goes back in one step.
    #[test]
    fn the_differentials_recover_the_drift_of_their_shaft_angles() {
        for n in [2, 4, 6, 8] {
            let (world, mut train, mut couplings, axles) = scene(n);
            train.shafts[axles[1]].angle = 0.3;
            let line =
                ShaftDriveline::mrole(&world, &mut train, &mut couplings, 0, &axles).unwrap();
            let id = line.differentials[line.differentials.len() - n / 2];
            assert_eq!(train.phased_planetary_state(id).unwrap().violation, 0.);
            train.shafts[axles[1]].angle += 1e-4;
            let drift = train.phased_planetary_state(id).unwrap().violation;
            assert!((drift - 1e-4).abs() < 1e-15);
            train.step(1e-3).unwrap();
            let after = train.phased_planetary_state(id).unwrap();
            assert!((after.rate + 0.1).abs() < 1e-9, "{n} shafts: {after:?}");
            assert!(after.violation.abs() < 1e-12, "{n} shafts: {after:?}");
        }
    }
}
