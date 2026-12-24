// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChFrameMoving operations independent of a rigid system.
//! "World" denotes the parent frame, which can itself be moving.
use super::MovingFrame;
use crate::{
    math::{Frame, Quat, Vec3},
    mbd_matrix::{fm, fp, Matrix, Matrix33},
    quaternion_rate::QuaternionRate,
};
use core::ops::{Mul, MulAssign};

impl MovingFrame {
    /// World velocity of a material point given its frame-local coordinates.
    pub fn point_velocity(&self, local: Vec3) -> Vec3 {
        self.velocity
            + self
                .angular_velocity
                .cross(self.frame.rotation.rotate(local))
    }

    /// Velocity of the frame at a given world point, in world axes.
    pub fn velocity_at(&self, world: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(world - self.frame.position)
    }

    /// Convert a moving point's local velocity into world velocity.
    pub fn velocity_to_world(&self, local_point: Vec3, local_velocity: Vec3) -> Vec3 {
        self.point_velocity(local_point) + self.frame.rotation.rotate(local_velocity)
    }

    /// Velocity relative to this frame, expressed in its local axes.
    pub fn velocity_to_local(&self, world_point: Vec3, world_velocity: Vec3) -> Vec3 {
        self.frame
            .rotation
            .conjugate()
            .rotate(world_velocity - self.velocity_at(world_point))
    }

    /// World acceleration of a frame-fixed point given its local coordinates.
    pub fn point_acceleration(&self, local: Vec3) -> Vec3 {
        self.acceleration_at_offset(self.frame.rotation.rotate(local))
    }

    /// World acceleration of the material point at a world position.
    pub fn acceleration_at(&self, world: Vec3) -> Vec3 {
        self.acceleration_at_offset(world - self.frame.position)
    }

    /// World acceleration of a point moving relative to the frame. All inputs
    /// are local. The Coriolis term uses the point's relative velocity.
    pub fn acceleration_to_world(
        &self,
        local_point: Vec3,
        local_velocity: Vec3,
        local_acceleration: Vec3,
    ) -> Vec3 {
        let relative = self.frame.rotation.rotate(local_velocity);
        self.point_acceleration(local_point)
            + 2. * self.angular_velocity.cross(relative)
            + self.frame.rotation.rotate(local_acceleration)
    }

    /// Acceleration relative to this frame in local axes. All inputs are world vectors.
    pub fn acceleration_to_local(
        &self,
        world_point: Vec3,
        world_velocity: Vec3,
        world_acceleration: Vec3,
    ) -> Vec3 {
        let relative = world_velocity - self.velocity_at(world_point);
        self.frame.rotation.conjugate().rotate(
            world_acceleration
                - self.acceleration_at(world_point)
                - 2. * self.angular_velocity.cross(relative),
        )
    }

    /// Construct from the pose and its time derivatives, including signed
    /// WXYZ quaternion derivatives. Both linear vectors use the parent axes.
    pub fn from_derivatives(
        frame: Frame,
        velocity: Vec3,
        rotation_dt: Quat,
        acceleration: Vec3,
        rotation_dt2: Quat,
    ) -> Option<Self> {
        let rotation = QuaternionRate::from_derivatives(frame.rotation, rotation_dt, rotation_dt2)?;
        Self::with_rate(frame, velocity, acceleration, rotation)
    }

    fn with_rate(
        frame: Frame,
        velocity: Vec3,
        acceleration: Vec3,
        rotation: QuaternionRate,
    ) -> Option<Self> {
        let (angular_velocity, angular_acceleration) = rotation.parent();
        let motion = Self {
            frame,
            velocity,
            angular_velocity,
            acceleration,
            angular_acceleration,
        };
        motion.is_finite().then_some(motion)
    }

    /// Construct from parent linear rates and local angular rates, as for
    /// SetAngVelLocal followed by SetAngAccLocal in ChFrameMoving.
    pub fn from_local_rates(
        frame: Frame,
        velocity: Vec3,
        angular_velocity: Vec3,
        acceleration: Vec3,
        angular_acceleration: Vec3,
    ) -> Option<Self> {
        let rotation =
            QuaternionRate::from_local(frame.rotation, angular_velocity, angular_acceleration)?;
        Self::with_rate(frame, velocity, acceleration, rotation)
    }

    /// Move the origin by a fixed translation in parent axes. The frame
    /// orientation and both orders of motion remain unchanged.
    #[must_use]
    pub fn translated(mut self, offset: Vec3) -> Self {
        self.frame.position += offset;
        self
    }

    /// Assign a stationary pose as in ChFrameMoving::operator=(ChFrame).
    /// Linear velocity and acceleration survive assignment. Construct
    /// `MovingFrame::from(frame)` to start with all rates zero instead.
    pub fn assign_pose(&mut self, frame: Frame) {
        self.frame = frame;
        self.angular_velocity = Vec3::ZERO;
        self.angular_acceleration = Vec3::ZERO;
    }

    /// Compare pose and both derivatives component by component using
    /// Chrono's strict absolute tolerance. The angular comparison is made
    /// on the signed quaternion derivatives. Use `==` for exact equality.
    pub fn equals_within(self, other: Self, tolerance: f64) -> bool {
        let (Some(a), Some(b)) = (self.quaternion_rate(), other.quaternion_rate()) else {
            return false;
        };
        let near =
            |v: Vec3| v.x.abs() < tolerance && v.y.abs() < tolerance && v.z.abs() < tolerance;
        let same =
            |q: Quat, r: Quat| (q.w - r.w).abs() < tolerance && near(q.vector() - r.vector());
        tolerance.is_finite()
            && near(self.frame.position - other.frame.position)
            && near(self.velocity - other.velocity)
            && near(self.acceleration - other.acceleration)
            && same(a.rotation(), b.rotation())
            && same(a.dt(), b.dt())
            && same(a.dt2(), b.dt2())
    }

    /// First and second time derivatives of the local-to-parent rotation
    /// matrix, in row-major order. The second includes the quadratic term
    /// from spin, even for constant angular velocity.
    pub fn rotation_matrix_derivatives(self) -> Option<(Matrix33, Matrix33)> {
        let q = self.quaternion_rate()?;
        let m = fm(q.rotation()).transpose();
        let p = fp(q.dt());
        let first = p * m;
        let linear = fp(q.dt2()) * m;
        let spin = p * fm(q.dt()).transpose();
        let dt = Matrix(first.0.map(|row| row.map(|x| 2. * x)));
        let dt2 = Matrix(std::array::from_fn(|i| {
            std::array::from_fn(|j| 2. * (linear.0[i][j] + spin.0[i][j]))
        }));
        dt.0.iter()
            .chain(&dt2.0)
            .flatten()
            .all(|x| x.is_finite())
            .then_some((dt, dt2))
    }
}

impl Mul for MovingFrame {
    type Output = Self;
    fn mul(self, local: Self) -> Self {
        self.to_world(local)
    }
}

impl MulAssign for MovingFrame {
    fn mul_assign(&mut self, local: Self) {
        *self = self.to_world(local);
    }
}

/// The C++ mixed product with a static right operand returns only the pose.
/// Promote the operand with `MovingFrame::from` for the moving attachment.
impl Mul<Frame> for MovingFrame {
    type Output = Frame;
    fn mul(self, local: Frame) -> Frame {
        self.frame * local
    }
}

impl Mul<MovingFrame> for Frame {
    type Output = MovingFrame;
    fn mul(self, local: MovingFrame) -> MovingFrame {
        MovingFrame::from(self).to_world(local)
    }
}

impl Mul<MovingFrame> for Vec3 {
    type Output = MovingFrame;
    fn mul(self, local: MovingFrame) -> MovingFrame {
        local.translated(self)
    }
}

impl Mul<MovingFrame> for Quat {
    type Output = MovingFrame;
    fn mul(self, local: MovingFrame) -> MovingFrame {
        Frame {
            position: Vec3::ZERO,
            rotation: self,
        } * local
    }
}
