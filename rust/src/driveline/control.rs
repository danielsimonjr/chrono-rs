//! The run-time interface of ChShaftsDriveline2WD, 4WD, 6WD and 8WD: GetTemplateName, GetNumDrivenAxles,
//! Synchronize, GetOutputDriveshaftSpeed, LockAxleDifferential, LockCentralDifferential, Disconnect and the compiled
//! GetSpindleTorque of ChShaftsDriveline8WD. Every call that fails leaves the train unchanged.
use super::ShaftDriveline;
use crate::shaft::{checkpoint::Train, Link};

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
            let Some(&Link::Planetary { a, b, c, ratios }) = trial.links.get(planetary) else {
                return None;
            };
            // A disabled ChShaftsPlanetary: the phased form carries the flag and takes the planetary's place.
            let id = trial.add_phased_planetary([a, b, c], ratios)?;
            trial.set_planetary_disabled(id, true).then_some(())?;
            let disabled = trial.links.pop()?;
            trial.links[planetary] = disabled;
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
