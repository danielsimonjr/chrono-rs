//! Settings of ChCollisionSystemBullet that belong to the whole system.
use super::contact::{self, Dispatch};
use super::{Body, Error, Hit, System};
use crate::collision::query::CollisionTimers;

/// Default of `gContactBreakingThreshold` in cbtPersistentManifold.cpp (m).
const BREAKING_THRESHOLD: f64 = 0.004;

#[derive(Clone, Debug)]
pub(super) struct Engine {
    breaking_threshold: f64,
    box_cylinder_faces: bool,
    /// Nanoseconds from a fixed instant; no clock reads as 0.
    clock: Option<fn() -> u64>,
    timers: CollisionTimers,
    /// The bodies and settings of a broadphase whose narrow phase is due.
    staged: Option<(Vec<Body>, Dispatch)>,
}

impl Default for Engine {
    fn default() -> Self {
        Self {
            breaking_threshold: BREAKING_THRESHOLD,
            box_cylinder_faces: false,
            clock: None,
            timers: CollisionTimers::default(),
            staged: None,
        }
    }
}

impl Engine {
    /// The settings and timers, without the pairs of removed bodies.
    pub(super) fn cleared(mut self) -> Self {
        self.staged = None;
        self
    }

    pub(super) fn reset_timers(&mut self) {
        self.timers.reset();
    }

    fn timed<T>(&self, seconds: &mut f64, run: impl FnOnce() -> T) -> T {
        let now = || self.clock.map_or(0, |read| read());
        let start = now();
        let out = run();
        *seconds += now().saturating_sub(start) as f64 * 1e-9;
        out
    }

    /// Run the broadphase under its timer. It replaces the pairs that a
    /// staged narrow phase would read.
    pub(super) fn find_pairs<T>(&mut self, run: impl FnOnce() -> T) -> T {
        self.staged = None;
        let mut seconds = self.timers.broad;
        let out = self.timed(&mut seconds, run);
        self.timers.broad = seconds;
        out
    }

    /// Run the narrow phase under its timer.
    pub(super) fn detect<T>(&mut self, run: impl FnOnce() -> T) -> T {
        let mut seconds = self.timers.narrow;
        let out = self.timed(&mut seconds, run);
        self.timers.narrow = seconds;
        out
    }
}

impl System {
    /// Enable Bullet's optional interior-face query on scalar box-cylinder pairs.
    /// Other pairs and uncertified witnesses keep their ordinary collision algorithm.
    /// Select this before the first collision pass. A staged pass or cached manifold
    /// prevents changing the policy. Checkpoints retain this per-system setting.
    pub fn set_box_cylinder_faces(&mut self, enabled: bool) -> bool {
        if enabled != self.box_cylinder_faces()
            && (self.collision_engine.staged.is_some() || !self.child_pairs.is_empty())
        {
            return false;
        }
        self.collision_engine.box_cylinder_faces = enabled;
        true
    }

    /// Whether the optional interior-face query is enabled. The default is false.
    pub fn box_cylinder_faces(&self) -> bool {
        self.collision_engine.box_cylinder_faces
    }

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

    /// The clock of the collision timers, in nanoseconds from a fixed
    /// instant. The default `None` leaves the timers as they are.
    pub fn set_collision_clock(&mut self, clock: Option<fn() -> u64>) {
        self.collision_engine.clock = clock;
    }

    /// `ChCollisionSystemBullet::GetTimerCollisionBroad` and
    /// `GetTimerCollisionNarrow`: seconds in both phases since the last
    /// reset. Each step resets them first, as `ChSystem` does;
    /// [`Self::contacts`] adds to them.
    pub fn collision_timers(&self) -> CollisionTimers {
        self.collision_engine.timers
    }

    /// `ChCollisionSystemBullet::ResetTimers`.
    pub fn reset_collision_timers(&mut self) {
        self.collision_engine.reset_timers();
    }

    pub(super) fn dispatch(&self) -> Dispatch {
        Dispatch {
            solver: self.nsc.as_ref().map(|_| self.joint_solver),
            smc: self.smc.is_some(),
            mesh_mode: self.mesh_contact_mode,
            box_cylinder_faces: self.box_cylinder_faces(),
        }
    }

    /// The broadphase of [`Self::contacts`] alone, for a caller that reads
    /// its own clock between the phases. [`Self::staged_contacts`] ends it.
    pub fn stage_contacts(&mut self) -> Result<(), Error> {
        self.sweep.callbacks = None;
        self.collision_engine.staged = None;
        for body in &self.bodies {
            body.validate()?;
        }
        let dispatch = self.dispatch();
        contact::find_pairs(&mut self.sweep, &self.bodies, dispatch)?;
        self.collision_engine.staged = Some((self.bodies.to_vec(), dispatch));
        Ok(())
    }

    /// The narrow phase after [`Self::stage_contacts`], for the bodies as
    /// they were then. An error when another query or a step came between, or
    /// a body was added or removed.
    pub fn staged_contacts(&mut self) -> Result<&[Hit], Error> {
        let (bodies, dispatch) = (self.collision_engine.staged.take())
            .filter(|(bodies, _)| {
                bodies
                    .iter()
                    .map(Body::is_removed)
                    .eq(self.bodies.iter().map(Body::is_removed))
            })
            .ok_or(Error::InvalidBody)?;
        self.hits.clear();
        contact::detect(
            &mut self.sweep,
            &bodies,
            &mut self.hits,
            dispatch,
            &self.child_pairs,
        )?;
        Ok(&self.hits)
    }
}
