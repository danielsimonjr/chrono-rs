//! ChFrameMoving and ChBody helpers for rigid-body kinematics and dynamics.
//! Local coordinates are relative to the center of mass in principal axes.

mod moving;

use crate::{
    math::{Frame, Quat, Vec3},
    physics::{Body, Error},
};

/// Pose and motion of a frame relative to its parent. All vectors,
/// including both angular quantities, are expressed in parent axes.
/// Use a unit quaternion for the frame rotation.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MovingFrame {
    pub frame: Frame,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub acceleration: Vec3,
    pub angular_acceleration: Vec3,
}

impl From<Frame> for MovingFrame {
    /// A rigid attachment with no motion relative to its parent.
    fn from(frame: Frame) -> Self {
        Self {
            frame,
            ..Self::default()
        }
    }
}

impl MovingFrame {
    pub fn is_finite(self) -> bool {
        self.frame.position.is_finite()
            && self.frame.rotation.is_finite()
            && self.velocity.is_finite()
            && self.angular_velocity.is_finite()
            && self.acceleration.is_finite()
            && self.angular_acceleration.is_finite()
    }

    fn acceleration_at_offset(self, arm: Vec3) -> Vec3 {
        let w = self.angular_velocity;
        self.acceleration + self.angular_acceleration.cross(arm) + w.cross(w.cross(arm))
    }

    /// Compose a child with this moving frame, including the transport
    /// of its relative angular velocity by the parent's rotation.
    #[must_use]
    pub fn to_world(self, local: Self) -> Self {
        let q = self.frame.rotation;
        let arm = q.rotate(local.frame.position);
        let v = q.rotate(local.velocity);
        let w = q.rotate(local.angular_velocity);
        Self {
            frame: self.frame * local.frame,
            velocity: self.velocity + self.angular_velocity.cross(arm) + v,
            angular_velocity: self.angular_velocity + w,
            acceleration: self.acceleration_at_offset(arm)
                + 2. * self.angular_velocity.cross(v)
                + q.rotate(local.acceleration),
            angular_acceleration: self.angular_acceleration
                + self.angular_velocity.cross(w)
                + q.rotate(local.angular_acceleration),
        }
    }

    /// Express another frame relative to this one. Subtract origin
    /// positions before rotation to preserve small offsets far from zero.
    #[must_use]
    pub fn to_local(self, world: Self) -> Self {
        let q = self.frame.rotation.conjugate();
        let arm = world.frame.position - self.frame.position;
        let v = world.velocity - (self.velocity + self.angular_velocity.cross(arm));
        let w = world.angular_velocity - self.angular_velocity;
        Self {
            frame: Frame::new(q.rotate(arm), q * world.frame.rotation),
            velocity: q.rotate(v),
            angular_velocity: q.rotate(w),
            acceleration: q.rotate(
                world.acceleration
                    - self.acceleration_at_offset(arm)
                    - 2. * self.angular_velocity.cross(v),
            ),
            angular_acceleration: q.rotate(
                world.angular_acceleration
                    - self.angular_acceleration
                    - self.angular_velocity.cross(w),
            ),
        }
    }

    /// Motion of the parent expressed in this frame.
    #[must_use]
    pub fn inverse(self) -> Self {
        self.to_local(Self::default())
    }
}

fn checked_pose(frame: Frame) -> Result<Frame, Error> {
    let norm = frame.rotation.norm();
    if !frame.position.is_finite() || !norm.is_finite() || norm < f64::MIN_POSITIVE {
        return Err(Error::InvalidBody);
    }
    Ok(Frame::new(frame.position, frame.rotation))
}

impl Body {
    /// World pose used by the body's collision shape. Like
    /// ChCollisionModelBullet::SyncPosition, which builds the rotation matrix
    /// of the frame from the stored quaternion, it keeps the orientation
    /// as set when it is a unit one to roundoff: on a flat patch one unit in
    /// the last place of a component moves a Bullet witness by millimetres.
    pub fn collision_frame(&self) -> Frame {
        let rotation = self.collision_rotation();
        if self.reference_to_com == Frame::IDENTITY && (rotation.norm() - 1.).abs() < 1e-12 {
            Frame {
                position: self.position,
                rotation,
            }
        } else if self.reference_to_com == Frame::IDENTITY {
            self.frame()
        } else {
            self.frame() * self.reference_to_com
        }
    }

    /// World pose of the collision object that Bullet has for the shape: the
    /// pose of the shape, or of the compound that holds it.
    pub(crate) fn object_frame(&self) -> Frame {
        let Some(compound) = self.compound else {
            return self.collision_frame();
        };
        let body = Frame {
            position: self.position,
            rotation: self.collision_rotation(),
        };
        if compound == Frame::IDENTITY {
            body
        } else {
            body * compound
        }
    }

    /// Pose of the shape in its compound.
    pub(crate) fn compound_child(&self) -> Option<Frame> {
        Some(match self.compound? {
            Frame::IDENTITY => self.reference_to_com,
            compound => compound.inverse() * self.reference_to_com,
        })
    }

    /// Quaternion that the collision uses. ChBody::IntStateIncrement stores
    /// the product q_old * rel_q without a normalization, and SyncPosition
    /// builds the Bullet basis from it. After a coupled NSC step that raw
    /// product is kept beside the normalized orientation, and the collision
    /// uses it while it stays valid.
    pub(crate) fn collision_rotation(&self) -> Quat {
        self.raw_quaternion().unwrap_or(self.orientation)
    }

    /// World motion at the auxiliary reference origin, including centripetal
    /// and tangential acceleration. Derived on demand after edits or steps.
    pub fn reference_moving_frame(&self) -> MovingFrame {
        self.moving_frame().to_world(self.reference_to_com.into())
    }

    /// Change the reference attachment while leaving COM motion unchanged.
    pub fn set_reference_to_com(&mut self, pose: Frame) -> Result<(), Error> {
        let pose = checked_pose(pose)?;
        if !self.moving_frame().to_world(pose.into()).is_finite() {
            return Err(Error::InvalidBody);
        }
        self.reference_to_com = pose;
        Ok(())
    }

    /// ChBody::GetInertia: the tensor about the center of mass in the axes of the reference frame, in kg m². These are
    /// the axes that [Self::from_local_inertia] takes, while [Self::inertia] holds the principal moments.
    pub fn inertia_tensor(&self) -> [[f64; 3]; 3] {
        self.reference_tensor(self.inertia)
    }

    /// ChBody::GetInvInertia: the inverse of [Self::inertia_tensor], in 1/(kg m²).
    pub fn inverse_inertia_tensor(&self) -> [[f64; 3]; 3] {
        let i = self.inertia;
        self.reference_tensor(Vec3::new(1. / i.x, 1. / i.y, 1. / i.z))
    }

    /// ChBody::ComputeQInertia: `Glᵀ J Gl`, the inertia for the derivative of the quaternion (w, x, y, z).
    pub fn quaternion_inertia(&self) -> [[f64; 4]; 4] {
        let gl = crate::mbd_matrix::gl(self.orientation * self.reference_to_com.rotation);
        (gl.transpose() * crate::mbd_matrix::Matrix(self.inertia_tensor()) * gl).0
    }

    // `Rᵀ diag(d) R` for the rotation R from the reference axes to the principal axes. The upper triangle is mirrored.
    fn reference_tensor(&self, d: Vec3) -> [[f64; 3]; 3] {
        let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| self.reference_to_com.rotation.rotate(v));
        let entry = |i: usize, j: usize| {
            let (a, b) = (axes[i.min(j)], axes[i.max(j)]);
            a.x * d.x * b.x + a.y * d.y * b.y + a.z * d.z * b.z
        };
        [0, 1, 2].map(|i| [0, 1, 2].map(|j| entry(i, j)))
    }

    /// Relocate COM while preserving the current world motion of REF.
    /// Configure before attaching COM-local joints, loads or sensor mounts.
    /// Inertia and existing COM-local coordinates are not recomputed.
    pub fn set_com_to_reference(&mut self, pose: Frame) -> Result<(), Error> {
        self.validate()?;
        let pose = checked_pose(pose)?;
        let reference = pose.inverse();
        let com = self.reference_moving_frame().to_world(pose.into());
        if !com.is_finite() || !reference.position.is_finite() {
            return Err(Error::InvalidBody);
        }
        self.reference_to_com = reference;
        self.position = com.frame.position;
        self.orientation = com.frame.rotation;
        self.velocity = com.velocity;
        self.acceleration = com.acceleration;
        Ok(())
    }

    /// Place REF in the world, preserving COM linear and angular velocities
    /// and accelerations in world axes.
    pub fn set_reference_to_world(&mut self, pose: Frame) -> Result<(), Error> {
        self.validate()?;
        let mut com = checked_pose(pose)? * self.reference_to_com.inverse();
        if !com.position.is_finite() {
            return Err(Error::InvalidBody);
        }
        // ChBody::SetRot stores a quaternion as given, and the collision
        // uses it so. Keep one that is a unit to roundoff unchanged.
        if self.reference_to_com == Frame::IDENTITY && (pose.rotation.norm() - 1.).abs() < 1e-12 {
            com.rotation = pose.rotation;
        }
        self.position = com.position;
        self.orientation = com.rotation;
        Ok(())
    }

    /// Current center-of-mass pose and motion in world axes.
    pub fn moving_frame(&self) -> MovingFrame {
        MovingFrame {
            frame: self.frame(),
            velocity: self.velocity,
            angular_velocity: self.angular_velocity,
            acceleration: self.acceleration,
            angular_acceleration: self.angular_acceleration,
        }
    }

    pub fn point_to_world(&self, local: Vec3) -> Vec3 {
        self.frame().transform_point(local)
    }

    pub fn point_to_local(&self, world: Vec3) -> Vec3 {
        self.frame().inverse_transform_point(world)
    }

    pub fn direction_to_world(&self, local: Vec3) -> Vec3 {
        self.frame().rotation.rotate(local)
    }

    pub fn direction_to_local(&self, world: Vec3) -> Vec3 {
        self.frame().rotation.conjugate().rotate(world)
    }

    /// World velocity of a material point given its body-local coordinates.
    pub fn point_velocity(&self, local: Vec3) -> Vec3 {
        self.moving_frame().point_velocity(local)
    }

    /// Velocity of the body at a given world point, in world axes.
    pub fn velocity_at(&self, world: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(world - self.position)
    }

    /// Convert a moving point's local velocity into world velocity.
    pub fn velocity_to_world(&self, local_point: Vec3, local_velocity: Vec3) -> Vec3 {
        self.moving_frame()
            .velocity_to_world(local_point, local_velocity)
    }

    /// Velocity relative to this body, expressed in its local axes.
    pub fn velocity_to_local(&self, world_point: Vec3, world_velocity: Vec3) -> Vec3 {
        self.moving_frame()
            .velocity_to_local(world_point, world_velocity)
    }

    /// World acceleration of a body-fixed point given its local coordinates.
    pub fn point_acceleration(&self, local: Vec3) -> Vec3 {
        self.moving_frame().point_acceleration(local)
    }

    /// World acceleration of the material point at a world position.
    pub fn acceleration_at(&self, world: Vec3) -> Vec3 {
        self.moving_frame()
            .acceleration_at_offset(world - self.position)
    }

    /// World acceleration of a point moving relative to the body. All inputs are local.
    pub fn acceleration_to_world(&self, p: Vec3, v: Vec3, a: Vec3) -> Vec3 {
        self.moving_frame().acceleration_to_world(p, v, a)
    }

    /// Acceleration relative to this body in local axes. All inputs are world vectors.
    pub fn acceleration_to_local(&self, p: Vec3, v: Vec3, a: Vec3) -> Vec3 {
        self.moving_frame().acceleration_to_local(p, v, a)
    }

    pub fn linear_momentum(&self) -> Vec3 {
        self.velocity * self.mass()
    }

    /// Angular momentum about the center of mass, expressed in world axes.
    pub fn angular_momentum(&self) -> Vec3 {
        let w = self.direction_to_local(self.angular_velocity);
        let i = self.inertia;
        self.direction_to_world(Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z))
    }

    /// Angular momentum about a world-space origin, including orbital motion.
    pub fn angular_momentum_about(&self, origin: Vec3) -> Vec3 {
        self.angular_momentum() + (self.position - origin).cross(self.linear_momentum())
    }

    /// Translational and rotational kinetic energy in joules.
    pub fn kinetic_energy(&self) -> f64 {
        0.5 * (self.velocity.dot(self.linear_momentum())
            + self.angular_velocity.dot(self.angular_momentum()))
    }

    /// Accumulate force for the next successful step. Both arguments are local.
    /// See [Body::apply_force_at] for world coordinates.
    pub fn apply_local_force_at(&mut self, force: Vec3, point: Vec3) {
        self.apply_force(self.direction_to_world(force));
        self.apply_torque(self.direction_to_world(point.cross(force)));
    }

    /// Apply a world-space impulse in N s immediately at a world point.
    /// Preserves the current pose and pending loads. Fixed bodies do not move.
    pub fn apply_impulse_at(&mut self, impulse: Vec3, world_point: Vec3) -> Result<(), Error> {
        let norm = self.orientation.norm();
        let i = self.inertia;
        if !impulse.is_finite()
            || !world_point.is_finite()
            || !self.position.is_finite()
            || !norm.is_finite()
            || norm == 0.
            || !i.is_finite()
            || i.x <= 0.
            || i.y <= 0.
            || i.z <= 0.
        {
            return Err(Error::InvalidBody);
        }
        if self.fixed {
            return Ok(());
        }
        let velocity = self.velocity + impulse / self.mass();
        let spin = self.direction_to_local((world_point - self.position).cross(impulse));
        let delta = Vec3::new(spin.x / i.x, spin.y / i.y, spin.z / i.z);
        let angular_velocity = self.angular_velocity + self.direction_to_world(delta);
        if !velocity.is_finite() || !angular_velocity.is_finite() {
            return Err(Error::InvalidBody);
        }
        self.velocity = velocity;
        self.angular_velocity = angular_velocity;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::System;

    fn rotating_body() -> Body {
        let mut body = Body::new(2., Vec3::new(4., 1., -1.)).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        body.inertia = Vec3::new(2., 4., 6.);
        body.velocity = Vec3::Y;
        body.angular_velocity = 2. * Vec3::Z;
        body
    }

    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-12, "{a:?} vs {b:?}");
    }

    // ChBody::SetRot stores the quaternion as given and SyncPosition builds the
    // Bullet basis from it: keep one that is a unit one to roundoff bit for bit.
    #[test]
    fn reference_pose_keeps_a_unit_quaternion_as_set() {
        let set = Quat::new(0.6, 0.8000000000000005, 0., 0.);
        assert!(set.norm() != 1. && (set.norm() - 1.).abs() < 1e-12);
        let mut body = rotating_body();
        body.set_reference_to_world(Frame::new(Vec3::Z, Quat::IDENTITY))
            .unwrap();
        let pose = Frame {
            position: Vec3::Z,
            rotation: set,
        };
        body.set_reference_to_world(pose).unwrap();
        assert_eq!(body.orientation, set);
        assert_eq!(body.collision_frame(), pose);
        // Farther from a unit quaternion than roundoff: normalized.
        let scaled = Quat::new(set.w * 2., set.x * 2., 0., 0.);
        body.set_reference_to_world(Frame {
            position: Vec3::Z,
            rotation: scaled,
        })
        .unwrap();
        assert_eq!(body.orientation, scaled.normalized());
        // A reference offset composes the frames, which normalizes.
        body.set_reference_to_com(Frame::new(Vec3::X, Quat::IDENTITY))
            .unwrap();
        body.set_reference_to_world(pose).unwrap();
        assert_eq!(body.orientation, set.normalized());
    }

    #[test]
    fn moving_point_round_trip() {
        let body = rotating_body();
        let world = body.point_to_world(Vec3::X);
        near(world, body.position + Vec3::Y);
        near(body.point_to_local(world), Vec3::X);
        near(body.direction_to_local(Vec3::Y), Vec3::X);
        near(body.point_velocity(Vec3::X), Vec3::Y - 2. * Vec3::X);
        near(body.velocity_at(world), body.point_velocity(Vec3::X));
        let v = body.velocity_to_world(Vec3::X, Vec3::Y);
        near(v, Vec3::Y - 3. * Vec3::X);
        near(body.velocity_to_local(world, v), Vec3::Y);
    }

    #[test]
    fn off_center_impulse_changes_momentum_in_rotated_axes() {
        let mut body = rotating_body();
        let origin = Vec3::X;
        let p = body.position + Vec3::Y;
        let initial = body.angular_momentum_about(origin);
        let impulse = 4. * Vec3::Z;
        body.apply_impulse_at(impulse, p).unwrap();
        near(body.linear_momentum(), 2. * Vec3::Y + impulse);
        near(body.angular_velocity, Vec3::X + 2. * Vec3::Z);
        near(body.angular_momentum(), 4. * Vec3::X + 12. * Vec3::Z);
        near(
            body.angular_momentum_about(origin) - initial,
            (p - origin).cross(impulse),
        );
        assert!((body.kinetic_energy() - 19.).abs() < 1e-12);
    }

    #[test]
    fn local_force_preserved_across_impulse() {
        let mut body = rotating_body();
        body.angular_velocity = Vec3::ZERO;
        body.apply_local_force_at(Vec3::Y, Vec3::X);
        body.apply_impulse_at(2. * Vec3::Z, body.position).unwrap();
        let mut system = System::default();
        let id = system.add_body(body);
        system.step(0.6).unwrap();
        let after = system.body(id).unwrap();
        near(after.velocity, Vec3::Y + Vec3::Z - 0.3 * Vec3::X);
        near(after.angular_velocity, 0.1 * Vec3::Z);
    }

    #[test]
    fn rejected_impulse_has_no_partial_effect() {
        let mut body = rotating_body();
        let p = body.position + 2. * Vec3::X;
        assert_eq!(
            body.apply_impulse_at(f64::MAX * Vec3::Z, p),
            Err(Error::InvalidBody)
        );
        body.fixed = true;
        body.apply_impulse_at(Vec3::Y, p).unwrap();
        near(body.velocity, Vec3::Y);
        near(body.angular_velocity, 2. * Vec3::Z);
    }
}
