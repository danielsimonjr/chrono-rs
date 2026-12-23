//! Sleeping bodies of ChBody and ChSystem::ManageSleepingBodies.
//!
//! An asleep body is inactive as a fixed one (ChBody::IsActive): it keeps its
//! pose and its stored velocities, which SMC contacts and springs still read,
//! and the step leaves it out of the dynamics. The thresholds are floats, as in
//! ChBody.

use super::Body;
use crate::math::{Quat, Vec3};

/// Sleep state and thresholds of a body (ChBody sleeping members).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sleep {
    /// ChBody::SetSleeping: the body is asleep.
    pub asleep: bool,
    /// ChBody::SetSleepingAllowed: the body may fall asleep (default true).
    /// Automatic sleeping also needs [super::System::set_sleeping_allowed].
    pub allowed: bool,
    /// ChBody::SetSleepTime: seconds below both thresholds before the body
    /// can fall asleep (default 0.6 s).
    pub time: f32,
    /// ChBody::SetSleepMinLinVel: bound on the largest velocity component in
    /// m/s (default 0.1 m/s).
    pub min_speed: f32,
    /// ChBody::SetSleepMinAngVel: bound on twice the largest component of the
    /// rotation quaternion derivative in 1/s (default 0.04).
    pub min_angular_speed: f32,
    /// Time in s when the body last moved faster than a threshold
    /// (ChBody::sleep_starttime, a float).
    pub(crate) start: f32,
}

impl Default for Sleep {
    fn default() -> Self {
        Self {
            asleep: false,
            allowed: true,
            time: 0.6,
            min_speed: 0.1,
            min_angular_speed: 0.04,
            start: 0.,
        }
    }
}

impl Sleep {
    /// Finite, nonnegative thresholds.
    pub(crate) fn is_valid(&self) -> bool {
        [
            self.time,
            self.min_speed,
            self.min_angular_speed,
            self.start,
        ]
        .iter()
        .all(|x| x.is_finite() && *x >= 0.)
    }
}

fn largest_component(v: Vec3) -> f64 {
    v.x.abs().max(v.y.abs()).max(v.z.abs())
}

impl Body {
    /// ChBody::IsActive: neither asleep nor fixed.
    pub fn is_active(&self) -> bool {
        !self.fixed && !self.sleep.asleep
    }

    /// ChBody::TrySleeping at time `time` in s: whether the body is a candidate
    /// to fall asleep. Restarts the sleep clock while it moves.
    fn try_sleeping(&mut self, time: f64) -> bool {
        if !self.sleep.allowed || !self.is_active() {
            return false;
        }
        let q = self.orientation;
        let w = q.conjugate().rotate(self.angular_velocity);
        let qdt = q * Quat::new(0., w.x, w.y, w.z);
        let rate = 0.5 * qdt.w.abs().max(largest_component(qdt.vector()));
        if largest_component(self.velocity) < f64::from(self.sleep.min_speed)
            && 2. * rate < f64::from(self.sleep.min_angular_speed)
        {
            return time - f64::from(self.sleep.start) > f64::from(self.sleep.time);
        }
        self.sleep.start = time as f32;
        false
    }
}

/// ChSystem::ManageSleepingBodies at time `time` in s: mark candidates, wake
/// bodies through `links` (every ChLink requires waking, also one to a fixed
/// body) and through contact `pairs` (a fixed body does not wake its partner),
/// then put the remaining candidates to sleep. A link partner of `None` is the
/// world, a fixed body that is neither asleep nor a candidate. Indices refer to
/// valid bodies; a link may name one body twice, which changes nothing.
pub(crate) fn manage(
    bodies: &mut [Body],
    time: f64,
    links: impl IntoIterator<Item = (usize, Option<usize>)>,
    pairs: impl IntoIterator<Item = [usize; 2]>,
) {
    let mut candidate: Vec<bool> = bodies.iter_mut().map(|b| b.try_sleeping(time)).collect();
    for (i, partner) in links {
        match partner {
            Some(j) => visit(bodies, &mut candidate, [i, j], false),
            None => {
                // ChLink to a fixed body: it wakes and keeps awake the other one.
                bodies[i].sleep.asleep = false;
                candidate[i] = false;
            }
        }
    }
    for pair in pairs {
        visit(bodies, &mut candidate, pair, true);
    }
    for (body, candidate) in bodies.iter_mut().zip(candidate) {
        if candidate {
            body.sleep.asleep = true;
        }
    }
}

// One link or contact of ChSystem::ManageSleepingBodies. `ground`: a fixed body does not wake its partner.
fn visit(bodies: &mut [Body], candidate: &mut [bool], [i, j]: [usize; 2], ground: bool) {
    let (s1, s2) = (bodies[i].sleep.asleep, bodies[j].sleep.asleep);
    let (c1, c2) = (candidate[i], candidate[j]);
    let (g1, g2) = (ground && bodies[i].fixed, ground && bodies[j].fixed);
    if s1 && !(s2 || c2) && !g2 {
        bodies[i].sleep.asleep = false;
    }
    if s2 && !(s1 || c1) && !g1 {
        bodies[j].sleep.asleep = false;
    }
    if c1 && !(s2 || c2) && !g2 {
        candidate[i] = false;
    }
    if c2 && !(s1 || c1) && !g1 {
        candidate[j] = false;
    }
}
