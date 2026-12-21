//! Optional ChShaft controls. Tracking is separate from the five-field shaft
//! so older snapshots and trains without controls have no extra storage per DOF.
use super::{checkpoint::Train, Error, Shaft};

/// Chrono stores settings and the last motion timestamp at single precision.
/// As in ChShaft::Update, stepping clamps speed but does not try to sleep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftMotion {
    /// Last acceleration in rad/s², before limiting the solved speed.
    pub acceleration: f64,
    pub limit_speed: bool,
    pub max_speed: f32,
    pub sleeping_allowed: bool,
    pub sleeping: bool,
    pub sleep_time: f32,
    pub sleep_min_speed: f32,
    /// Timestamp of the last explicit sleep check at or above the threshold.
    pub sleep_start: f32,
}

impl Default for ShaftMotion {
    fn default() -> Self {
        Self {
            acceleration: 0.,
            limit_speed: false,
            max_speed: 10.,
            sleeping_allowed: true,
            sleeping: false,
            sleep_time: 0.6,
            sleep_min_speed: 0.1,
            sleep_start: 0.,
        }
    }
}

impl ShaftMotion {
    pub(crate) fn valid(&self) -> bool {
        self.acceleration.is_finite()
            && [
                self.max_speed,
                self.sleep_time,
                self.sleep_min_speed,
                self.sleep_start,
            ]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.)
    }

    fn clamp(&self, shaft: &mut Shaft) {
        if self.limit_speed {
            let cap = f64::from(self.max_speed);
            shaft.speed = shaft.speed.clamp(-cap, cap);
        }
    }
}

impl Train {
    /// Start tracking acceleration and ChShaft controls for this shaft.
    /// Calling again returns the same settings. Motion is saved by save_train.
    pub fn track_shaft(&mut self, id: usize) -> Option<&mut ShaftMotion> {
        self.shafts.get(id)?;
        Some(self.motion.entry(id).or_default())
    }

    pub fn shaft_active(&self, id: usize) -> Option<bool> {
        Some(!self.shafts.get(id)?.fixed && !self.motion.get(&id).is_some_and(|m| m.sleeping))
    }

    /// Reset velocity and acceleration without changing angle, load or flags.
    pub fn force_to_rest(&mut self, id: usize) -> bool {
        let Some(shaft) = self.shafts.get_mut(id) else {
            return false;
        };
        shaft.speed = 0.;
        self.motion.entry(id).or_default().acceleration = 0.;
        true
    }

    /// Apply an enabled speed limit immediately. No effect on acceleration.
    pub fn clamp_speed(&mut self, id: usize) -> bool {
        let Some(shaft) = self.shafts.get_mut(id) else {
            return false;
        };
        if let Some(m) = self.motion.get(&id) {
            if !m.valid() || !shaft.speed.is_finite() {
                return false;
            }
            m.clamp(shaft);
        }
        true
    }

    /// Explicit ChShaft::TrySleeping at the supplied simulation time in seconds.
    /// Only a strict dwell-time excess at strictly sub-threshold speed qualifies.
    /// Disabling sleep checks does not wake a previously sleeping shaft.
    pub fn try_sleeping(&mut self, id: usize, time: f64) -> Option<bool> {
        let speed = self.shafts.get(id)?.speed;
        if !speed.is_finite() || !(0.0..=f64::from(f32::MAX)).contains(&time) {
            return None;
        }
        let m = self.motion.entry(id).or_default();
        if !m.valid() {
            return None;
        }
        if !m.sleeping_allowed {
            return Some(false);
        }
        if !m.sleeping {
            if speed.abs() < f64::from(m.sleep_min_speed) {
                m.sleeping = time - f64::from(m.sleep_start) > f64::from(m.sleep_time);
            } else {
                m.sleep_start = time as f32;
            }
        }
        Some(m.sleeping)
    }

    pub(super) fn step_tracked(
        &mut self,
        dt: f64,
        driver: Option<crate::coupled::Driver<'_>>,
    ) -> Result<(), Error> {
        // All trial changes, including link history, must roll back if a
        // nonrepresentable acceleration is detected after solving.
        let mut trial = self.clone();
        for (&id, m) in &self.motion {
            let shaft = trial.shafts.get_mut(id).ok_or(Error::InvalidShaft(id))?;
            if !m.valid() || !shaft.valid() {
                return Err(Error::InvalidShaft(id));
            }
            shaft.fixed |= m.sleeping;
            if !shaft.fixed {
                m.clamp(shaft);
            }
        }
        trial.step_mechanical(dt, driver)?;
        for (&id, m) in &mut trial.motion {
            let shaft = &mut trial.shafts[id];
            let mut old = self.shafts[id];
            if shaft.fixed {
                // A disabled variable is absent from Chrono's state vector.
                // Keep the user's stored speed and acceleration until release.
                *shaft = old;
            } else {
                m.clamp(&mut old);
                // EulerImplicitLinearized scatters the solved acceleration and
                // integrates the angle before ChShaft::Update clamps pos_dt.
                m.acceleration = (shaft.speed - old.speed) / dt;
                if !m.acceleration.is_finite() {
                    return Err(Error::Overflow);
                }
                m.clamp(shaft);
            }
        }
        *self = trial;
        Ok(())
    }
}
