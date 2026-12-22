//! ChBodyAuxRef uses the body pose and rates for COM, and a second moving
//! frame for the reference origin. Both rotations are signed WXYZ.
use super::{
    body::{coordinates, frame, save_coordinates, stationary},
    fields, Body, Object, Quat, Vec3,
};
use crate::kinematics::MovingFrame;

#[derive(Clone, Copy, Debug)]
pub(super) struct CachedAcceleration {
    linear: Vec3,
    second: Quat,
}

impl CachedAcceleration {
    pub(super) fn read(record: &Object, body: &mut Body, time: f64) -> Option<Self> {
        let reference = |name| {
            let o = record.object(name)?;
            fields(o, &["m_csys", "m_csys_dt", "m_csys_dtdt"]).then_some(o)
        };
        let local = reference("ref_to_com")?;
        if !stationary(local.object("m_csys_dt")?) || !stationary(local.object("m_csys_dtdt")?) {
            return None;
        }
        body.set_reference_to_com(frame(local.object("m_csys")?)?)
            .ok()?;
        let world = reference("ref_to_abs")?;
        let expected = body.reference_moving_frame();
        let pose = frame(world.object("m_csys")?)?;
        let (velocity, rate) = coordinates(world.object("m_csys_dt")?)?;
        let (linear, second) = coordinates(world.object("m_csys_dtdt")?)?;
        let close = |a: Quat, b: Quat| {
            let diff = Quat::from_scalar_vector(a.w - b.w, a.vector() - b.vector());
            diff.norm() <= 1e-10 * b.norm().max(1.)
        };
        if (pose.position - expected.frame.position).norm()
            > 1e-10 * expected.frame.position.norm().max(1.)
            || !close(pose.rotation, expected.frame.rotation)
            || (velocity - expected.velocity).norm() > 1e-10 * expected.velocity.norm().max(1.)
            || !close(rate, expected.quaternion_rate()?.dt())
            || ((time == 0. || body.fixed) && !stationary(world.object("m_csys_dtdt")?))
        {
            return None;
        }
        // At a moving checkpoint the older COM acceleration is no longer
        // available. Preserve its finite REF cache, never feed it into COM.
        let cache = Self { linear, second };
        cache.motion(body)?;
        Some(cache)
    }

    pub(super) fn motion(self, body: &Body) -> Option<MovingFrame> {
        let mut frame = body.reference_moving_frame();
        frame.acceleration = self.linear;
        frame.angular_acceleration = 2. * (self.second * frame.frame.rotation.conjugate()).vector();
        frame.is_finite().then_some(frame)
    }

    // EulerImplicitLinearized scatters the new pose and speed, calling
    // ChBodyAuxRef::Update, *before* it scatters the new acceleration.
    // ChFrameMoving::PointAccelerationLocalToParent therefore uses the
    // incoming raw q'' with outgoing q and q'. These three quaternions do
    // not satisfy the derivative constraints of a single instant.
    pub(super) fn advance(old: &Body, new: &Body) -> Option<Self> {
        let cache = Self::rigid(old, new, new.reference_to_com)?;
        cache.motion(new)?;
        Some(cache)
    }

    fn rigid(old: &Body, new: &Body, local: super::Frame) -> Option<Self> {
        let second = old.moving_frame().quaternion_rate()?.dt2();
        let rate = new.moving_frame().quaternion_rate()?.dt();
        let arm = Quat::from_scalar_vector(0., local.position);
        let cache = Self {
            linear: old.acceleration
                + 2. * (second * arm * new.orientation.conjugate()).vector()
                + 2. * (rate * arm * rate.conjugate()).vector(),
            second: second * local.rotation,
        };
        Some(cache)
    }

    // A moving marker also needs the relative and Coriolis accelerations.
    pub(super) fn scatter(old: &Body, new: &Body, local: MovingFrame) -> Option<MovingFrame> {
        let cache = Self::rigid(old, new, local.frame)?;
        let mut world = new.moving_frame().to_world(local);
        let rotate = |v| new.orientation.rotate(v);
        world.acceleration = cache.linear
            + rotate(local.acceleration)
            + 2. * new.angular_velocity.cross(rotate(local.velocity));
        world.angular_acceleration = 2.
            * (cache.second * world.frame.rotation.conjugate()).vector()
            + rotate(local.angular_acceleration)
            + new.angular_velocity.cross(rotate(local.angular_velocity));
        world.is_finite().then_some(world)
    }

    pub(super) fn save(self, record: &mut Object, body: &Body) -> Option<()> {
        let world = record.object_mut("ref_to_abs")?;
        let current = body.reference_moving_frame();
        save_coordinates(
            world.object_mut("m_csys")?,
            current.frame.position,
            current.frame.rotation,
        )?;
        save_coordinates(
            world.object_mut("m_csys_dt")?,
            current.velocity,
            current.quaternion_rate()?.dt(),
        )?;
        save_coordinates(world.object_mut("m_csys_dtdt")?, self.linear, self.second)
    }
}
