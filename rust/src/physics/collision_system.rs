//! Settings of ChCollisionSystemBullet that belong to the whole system.
use super::{Error, System};

/// Default of `gContactBreakingThreshold` in cbtPersistentManifold.cpp (m).
const BREAKING_THRESHOLD: f64 = 0.004;

#[derive(Clone, Debug)]
pub(super) struct Engine {
    breaking_threshold: f64,
}

impl Default for Engine {
    fn default() -> Self {
        Self {
            breaking_threshold: BREAKING_THRESHOLD,
        }
    }
}

impl System {
    /// `ChCollisionSystemBullet::SetContactBreakingThreshold`, in meters.
    /// Bullet as Chrono changes it breaks a contact at 0.3 times the smaller
    /// margin of its two shapes (cbtCollisionShape.cpp:46) and leaves this
    /// distance out of the broadphase boxes (cbtCollisionWorld.cpp:163), so
    /// the setting moves no contact. It widens the boxes that
    /// [`Self::collision_lines`] draws. In C++ the value is one global for
    /// all systems; here each system has its own, and a checkpoint omits it.
    /// An error, with nothing changed, for a negative value or one beyond
    /// the range of `f32`.
    pub fn set_contact_breaking_threshold(&mut self, threshold: f64) -> Result<(), Error> {
        if !(threshold >= 0. && (threshold as f32).is_finite()) {
            return Err(Error::InvalidBody);
        }
        self.collision_engine.breaking_threshold = threshold;
        Ok(())
    }

    /// The contact breaking threshold in effect, 0.004 m by default.
    pub fn contact_breaking_threshold(&self) -> f64 {
        self.collision_engine.breaking_threshold
    }
}
