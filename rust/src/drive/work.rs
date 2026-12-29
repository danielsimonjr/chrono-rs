//! Signed mechanical power at motor markers and integrated work.
//!
//! Use the accepted velocities and marker frames, including drift correction
//! and the residual of the actual velocity solve. A speed command alone
//! cannot account for power exchanged with a moving support.

use super::{Body, Drive, Kind};
use crate::{
    archive::{Reader, Writer},
    joints::Joint,
    physics::{Error, System},
};

/// Last accepted sample and right-endpoint sums since enabling a speed motor's
/// meter. Positive power adds energy to the bodies. A is the support, B the
/// driven body. These are actuator powers only, excluding any separate guides.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorWork {
    /// Signed force on B (N) or torque on B (N·m).
    pub effort: f64,
    /// Measured B-relative-to-A speed in m/s or rad/s.
    pub speed: f64,
    /// Net mechanical power in watts.
    pub power: f64,
    /// Net signed work in joules.
    pub work: f64,
    pub power_a: f64,
    pub power_b: f64,
    pub work_a: f64,
    pub work_b: f64,
}

impl MotorWork {
    pub(crate) fn values(self) -> [f64; 8] {
        [
            self.effort,
            self.speed,
            self.power,
            self.work,
            self.power_a,
            self.power_b,
            self.work_a,
            self.work_b,
        ]
    }
}

impl Drive {
    fn measure(
        &self,
        previous: MotorWork,
        bodies: &[Body],
        effort: f64,
        dt: f64,
    ) -> Option<MotorWork> {
        let (a, b) = (bodies.get(self.a)?, bodies.get(self.b)?);
        let n = a.direction_to_world(self.axis_a);
        let (va, vb) = match self.kind {
            Kind::Rotation { .. } => (a.angular_velocity, b.angular_velocity),
            Kind::Linear { local_b, .. }
            | Kind::TrackedLinear { local_b, .. }
            | Kind::PositionLinear { local_b, .. } => {
                // Differentiate the displacement along the moving axis.
                // As in Drive::append, A's reaction line passes through B's marker.
                let rb = b.direction_to_world(local_b);
                let ra = (b.position - a.position) + rb;
                (
                    a.velocity + a.angular_velocity.cross(ra),
                    b.velocity + b.angular_velocity.cross(rb),
                )
            }
            _ => return None,
        };
        let speed = n.dot(vb - va);
        let power = effort * speed;
        let power_a = -effort * n.dot(va);
        let power_b = effort * n.dot(vb);
        let sample = MotorWork {
            effort,
            speed,
            power,
            power_a,
            power_b,
            work: previous.work + dt * power,
            work_a: previous.work_a + dt * power_a,
            work_b: previous.work_b + dt * power_b,
        };
        sample
            .values()
            .into_iter()
            .all(f64::is_finite)
            .then_some(sample)
    }
}

impl System {
    /// Start measuring a rotational or linear speed motor. Re-enabling retains
    /// its sums. Disabling discards them. New meters start with a zero sample.
    pub fn set_motor_work_enabled(&mut self, id: usize, enabled: bool) -> bool {
        let Some(Joint::Drive(drive)) = self.joints.get_mut(id) else {
            return false;
        };
        if !drive.is_motor() {
            return false;
        }
        if enabled {
            drive.work.get_or_insert_with(MotorWork::default);
        } else {
            drive.work = None;
        }
        true
    }

    /// Returns the latest sample for an enabled meter.
    pub fn motor_work(&self, id: usize) -> Option<MotorWork> {
        let Joint::Drive(drive) = self.joints.get(id)? else {
            return None;
        };
        drive.work
    }
}

pub(crate) fn commit_motor_work(
    joints: &mut [Joint],
    bodies: &[Body],
    efforts: &[f64],
    dt: f64,
) -> Result<(), Error> {
    // Defer every write until even the last meter's energy sum is finite.
    let mut pending = Vec::new();
    for (id, joint) in joints.iter_mut().enumerate() {
        let Joint::Drive(drive) = joint else { continue };
        let Some(previous) = drive.work else { continue };
        let effort = *efforts.get(id).ok_or(Error::ConstraintFailure)?;
        let next = drive
            .measure(previous, bodies, effort, dt)
            .ok_or(Error::ConstraintFailure)?;
        pending.push((drive, next));
    }
    for (drive, next) in pending {
        drive.work = Some(next);
    }
    Ok(())
}

pub(crate) const MOTOR_WORK_TAG: [u8; 4] = *b"MW01";

pub(crate) fn write_motor_work(w: &mut Writer, system: &System) -> Option<()> {
    let meters = (0..system.joints.len()).filter_map(|id| system.motor_work(id).map(|m| (id, m)));
    let count = meters.clone().count();
    if count == 0 {
        return Some(());
    }
    for byte in MOTOR_WORK_TAG {
        w.u8(byte)?;
    }
    w.usize(count)?;
    for (id, meter) in meters {
        w.usize(id)?;
        for value in meter.values() {
            w.f64(value)?;
        }
    }
    Some(())
}

pub(crate) fn read_motor_work(r: &mut Reader<'_>, system: &mut System) -> Option<()> {
    let count = r.count(4 + 8 * 8)?;
    if count == 0 || count > system.joints.len() {
        return None;
    }
    let mut prev = None;
    for _ in 0..count {
        let id = r.usize()?;
        if prev.is_some_and(|last| id <= last) {
            return None;
        }
        let Joint::Drive(drive) = system.joints.get_mut(id)? else {
            return None;
        };
        let sample = MotorWork {
            effort: r.f64()?,
            speed: r.f64()?,
            power: r.f64()?,
            work: r.f64()?,
            power_a: r.f64()?,
            power_b: r.f64()?,
            work_a: r.f64()?,
            work_b: r.f64()?,
        };
        if !drive.is_motor() || sample.power != sample.effort * sample.speed {
            return None;
        }
        drive.work = Some(sample);
        prev = Some(id);
    }
    Some(())
}
