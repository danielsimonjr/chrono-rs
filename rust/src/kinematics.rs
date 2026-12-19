//! ChFrameMoving and ChBody helpers for rigid-body kinematics and dynamics.
//! Local coordinates are relative to the center of mass in principal axes.

use crate::{
    math::Vec3,
    physics::{Body, Error},
};

impl Body {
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
        self.velocity + self.angular_velocity.cross(self.direction_to_world(local))
    }

    /// Velocity of the body at a given world point, in world axes.
    pub fn velocity_at(&self, world: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(world - self.position)
    }

    /// Convert a moving point's local velocity into world velocity.
    pub fn velocity_to_world(&self, local_point: Vec3, local_velocity: Vec3) -> Vec3 {
        self.point_velocity(local_point) + self.direction_to_world(local_velocity)
    }

    /// Velocity relative to this body, expressed in its local axes.
    pub fn velocity_to_local(&self, world_point: Vec3, world_velocity: Vec3) -> Vec3 {
        self.direction_to_local(world_velocity - self.velocity_at(world_point))
    }

    fn acceleration_at_offset(&self, arm: Vec3) -> Vec3 {
        let w = self.angular_velocity;
        self.acceleration + self.angular_acceleration.cross(arm) + w.cross(w.cross(arm))
    }

    /// World acceleration of a body-fixed point given its local coordinates.
    pub fn point_acceleration(&self, local: Vec3) -> Vec3 {
        self.acceleration_at_offset(self.direction_to_world(local))
    }

    /// World acceleration of the material point at a world position.
    pub fn acceleration_at(&self, world: Vec3) -> Vec3 {
        self.acceleration_at_offset(world - self.position)
    }

    /// World acceleration of a point moving relative to the body. All inputs
    /// are local. The Coriolis term uses the point's relative velocity.
    pub fn acceleration_to_world(
        &self,
        local_point: Vec3,
        local_velocity: Vec3,
        local_acceleration: Vec3,
    ) -> Vec3 {
        let relative = self.direction_to_world(local_velocity);
        self.point_acceleration(local_point)
            + 2. * self.angular_velocity.cross(relative)
            + self.direction_to_world(local_acceleration)
    }

    /// Acceleration relative to this body in local axes. All inputs are world vectors.
    pub fn acceleration_to_local(
        &self,
        world_point: Vec3,
        world_velocity: Vec3,
        world_acceleration: Vec3,
    ) -> Vec3 {
        let relative = world_velocity - self.velocity_at(world_point);
        self.direction_to_local(
            world_acceleration
                - self.acceleration_at(world_point)
                - 2. * self.angular_velocity.cross(relative),
        )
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
    use crate::{math::Quat, physics::System};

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
