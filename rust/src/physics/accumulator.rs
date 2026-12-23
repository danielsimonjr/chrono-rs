//! Persistent, independently clearable loads following ChBodyFrame.
use super::{Body, Vec3};

/// Resultant stored at the center of mass. The two vectors use different frames.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyAccumulator {
    /// Force in world axes, in N.
    pub force: Vec3,
    /// Torque in body axes, in N m.
    pub torque: Vec3,
}

impl Body {
    /// Maximum number of persistent load slots on one rigid body.
    pub const MAX_ACCUMULATORS: usize = 1 << 16;

    /// Allocate a zeroed slot and return its stable, body-local index.
    pub fn add_accumulator(&mut self) -> Option<usize> {
        let index = self.accumulators.len();
        if index >= Self::MAX_ACCUMULATORS {
            return None;
        }
        self.accumulators.try_reserve(1).ok()?;
        self.accumulators.push(BodyAccumulator::default());
        Some(index)
    }

    /// Includes empty slots, which can be reused.
    pub fn accumulator_count(&self) -> usize {
        self.accumulators.len()
    }

    /// Read the current world force and local torque without consuming them.
    pub fn accumulator(&self, index: usize) -> Option<BodyAccumulator> {
        self.accumulators.get(index).copied()
    }

    /// Zero the force and torque without removing the slot.
    pub fn empty_accumulator(&mut self, index: usize) -> bool {
        let Some(slot) = self.accumulators.get_mut(index) else {
            return false;
        };
        *slot = BodyAccumulator::default();
        true
    }

    fn add_wrench(&mut self, index: usize, force: Vec3, torque: Vec3) -> bool {
        let Some(slot) = self.accumulators.get_mut(index) else {
            return false;
        };
        let force = slot.force + force;
        let torque = slot.torque + torque;
        if !force.is_finite() || !torque.is_finite() {
            return false;
        }
        *slot = BodyAccumulator { force, torque };
        true
    }

    /// Accumulate a concentrated force and its moment at the center of mass.
    /// Both arguments use body coordinates when local is true, world coordinates
    /// otherwise. Conversion happens once, using the body's current pose.
    pub fn accumulate_force(
        &mut self,
        index: usize,
        force: Vec3,
        point: Vec3,
        local: bool,
    ) -> bool {
        if !self.orientation.norm().is_normal() {
            return false;
        }
        let q = self.orientation.normalized();
        let (force, arm) = if local {
            (q.rotate(force), q.rotate(point))
        } else {
            (force, point - self.position)
        };
        self.add_wrench(index, force, q.conjugate().rotate(arm.cross(force)))
    }

    /// Apply a body-local force at a body-local point using the stored
    /// ChFrame rotation matrix. This keeps the original scatter quaternion
    /// for assemblies sensitive to load rounding, e.g. hydraulic Jacobians.
    pub fn accumulate_frame_force(&mut self, index: usize, force: Vec3, point: Vec3) -> bool {
        if !self.orientation.norm().is_normal() {
            return false;
        }
        let rotation = crate::joints::contact::rotation(self);
        let basis = crate::mbd_matrix::Matrix(crate::rotation::raw_quat_matrix(rotation));
        let force = basis * force;
        let moment = (basis * point).cross(force);
        self.add_wrench(index, force, basis.transpose() * moment)
    }

    /// Add a pure torque in body axes if local is true, world axes otherwise.
    pub fn accumulate_torque(&mut self, index: usize, torque: Vec3, local: bool) -> bool {
        let torque = if local {
            torque
        } else {
            if !self.orientation.norm().is_normal() {
                return false;
            }
            self.orientation.normalized().conjugate().rotate(torque)
        };
        self.add_wrench(index, Vec3::ZERO, torque)
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Body, System};
    use crate::math::Vec3;

    fn loaded_body() -> Body {
        let mut body = Body::new(2., Vec3::ZERO).unwrap();
        let k = body.add_accumulator().unwrap();
        assert!(body.accumulate_force(k, Vec3::new(1., 2., 3.), Vec3::ZERO, false));
        body
    }

    #[test]
    fn a_copied_body_starts_without_accumulators() {
        // ChBodyFrame(const ChBodyFrame&): accumulators are not copied.
        let body = loaded_body();
        let copy = body.clone();
        assert_eq!(copy.accumulator_count(), 0);
        assert_eq!(body.accumulator_count(), 1);
        assert_eq!(copy.mass(), body.mass());
        assert_eq!(copy.position, body.position);
    }

    #[test]
    fn a_system_snapshot_keeps_the_accumulators() {
        let mut system = System::new(Vec3::new(0., 0., -9.81));
        let id = system.add_body(loaded_body());
        let snapshot = system.clone();
        let body = snapshot.body(id).unwrap();
        assert_eq!(body.accumulator_count(), 1);
        assert_eq!(body.accumulator(0).unwrap().force, Vec3::new(1., 2., 3.));
        system.step(1e-3).unwrap();
        let load = system.applied_load(id).unwrap();
        assert_eq!(load.force.x, 1.);
        assert_eq!(load.force.z, 3. - 2. * 9.81);
    }
}
