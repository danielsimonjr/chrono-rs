//! `LockAxleDifferential`, `LockCentralDifferential` and `Disconnect` of the
//! shaft drivelines with one to four driven axles.

use super::ShaftDriveline;
use crate::shaft::{checkpoint::Train, Link};

impl ShaftDriveline {
    /// Index of the first axle differential; the longitudinal ones precede it.
    fn first_axle(&self) -> Option<usize> {
        let axles = self.carriers.len();
        let first = match axles {
            1 => 0,
            2 | 3 => 1,
            4 => 3,
            _ => return None,
        };
        let count = first + axles;
        (self.locks.len() == count && self.differentials.len() == count).then_some(first)
    }

    /// The locking clutches that `LockAxleDifferential(axle, lock)` addresses:
    /// all for None (`axle = -1`), else that of vehicle axle `axle`, where
    /// `driven` lists the driven axles. ChShaftsDriveline2WD ignores the axle.
    /// None for an axle that is not driven, for which C++ changes nothing.
    pub fn axle_locks(&self, driven: &[usize], axle: Option<usize>) -> Option<Vec<usize>> {
        let clutches = &self.locks[self.first_axle()?..];
        match (clutches, axle) {
            ([_], _) | (_, None) => Some(clutches.to_vec()),
            (_, Some(axle)) => {
                let k = driven.iter().position(|&a| a == axle)?;
                Some(vec![*clutches.get(k)?])
            }
        }
    }

    /// The locking clutches that `LockCentralDifferential(which, lock)`
    /// addresses, all for None (`which = -1`). Two axles have one center
    /// differential and ignore `which`. Three axles have the clutch that hangs
    /// the front axle on the drive shaft (0) and the center differential of the
    /// rear axles (1). Four axles have the front and the rear group (0 and 1) and
    /// the center (2). None for another index, for which C++ changes nothing, and
    /// for one driven axle, which has none.
    pub fn central_locks(&self, which: Option<usize>) -> Option<Vec<usize>> {
        let first = self.first_axle()?;
        let clutches = match (self.carriers.len(), self.hang_on) {
            (2, _) => return Some(self.locks[..first].to_vec()),
            (3, Some(hang_on)) => vec![hang_on, self.locks[0]],
            (4, _) => vec![self.locks[1], self.locks[2], self.locks[0]],
            _ => return None,
        };
        match which {
            None => Some(clutches),
            Some(k) => Some(vec![*clutches.get(k)?]),
        }
    }

    /// Engage (modulation 1) or release (0) each clutch, all or none.
    pub fn lock(train: &mut Train, clutches: &[usize], lock: bool) -> Option<()> {
        let mut trial = train.clone();
        for &id in clutches {
            trial
                .set_clutch_modulation(id, f64::from(u8::from(lock)))
                .then_some(())?;
        }
        *train = trial;
        Some(())
    }

    /// `Disconnect`: disable the axle differentials and their locking clutches
    /// (`SetDisabled`, which keeps the modulation). The longitudinal clutches stay
    /// enabled, as in C++. None, with the train unchanged, for IDs that do not
    /// match it or a second call.
    pub fn disconnect_axles(&self, train: &mut Train) -> Option<()> {
        let first = self.first_axle()?;
        let mut trial = train.clone();
        for (&planetary, &clutch) in self.differentials[first..].iter().zip(&self.locks[first..]) {
            let Some(&Link::Planetary { a, b, c, ratios }) = trial.links.get(planetary) else {
                return None;
            };
            let id = trial.add_phased_planetary([a, b, c], ratios)?;
            if !trial.set_planetary_disabled(id, true) {
                return None;
            }
            let disabled = trial.links.pop()?;
            trial.links[planetary] = disabled;
            if !trial.set_clutch_disabled(clutch, true) {
                return None;
            }
        }
        *train = trial;
        Some(())
    }
}
