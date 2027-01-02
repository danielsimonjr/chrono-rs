//! The frame setters of `ChBodyFrame` (ChBodyFrame.h, the assignments that it takes from `ChFrameMoving`) and
//! `ChBodyAuxRef` (ChBodyAuxRef.h): `SetRot`, `SetCoordsys`, `SetRotDt`, `SetAngVelLocal` and `SetCoordsysDt`.
//!
//! A [Body] stores its center-of-mass pose with the angular velocity and acceleration in world axes, where
//! `ChFrameMoving` stores the first and second derivatives of the quaternion. The setters convert so that each one
//! has the effect of the C++ setter on the stored derivatives: a new rotation keeps the quaternion derivatives, so
//! the angular velocity and acceleration in world axes follow `Gw(q) q̇` and `Gw(q) q̈` of the new rotation. The
//! reference frame of a `ChBodyAuxRef` is the center-of-mass frame times [Body::reference_to_com]; it moves with
//! every setter, as `ChBodyAuxRef` refreshes `ref_to_abs` in each of them. Units: m, s, rad.
use super::{Body, Error, System};
use crate::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    quaternion_rate::QuaternionRate,
};

/// `2 vec(d q*)`: the angular rate in parent axes of the quaternion derivative `d` at the rotation `q` (`Gw(q) d`).
fn parent_rate(q: Quat, d: Quat) -> Vec3 {
    (d * q.conjugate()).vector() * 2.
}

fn finite_quat(q: Quat) -> Option<Quat> {
    let norm = q.norm();
    (q.is_finite() && norm.is_finite() && norm >= f64::MIN_POSITIVE).then_some(q)
}

impl Body {
    // The part of q̇ along q while the pose and the angular velocity are those that the setter left.
    fn along(&self) -> f64 {
        self.rate_along
            .filter(|&(q, w, _)| q == self.orientation && w == self.angular_velocity)
            .map_or(0., |(_, _, s)| s)
    }

    /// The first and second quaternion derivatives that `ChFrameMoving` stores for this body.
    pub(super) fn quaternion_derivatives(&self) -> Result<(Quat, Quat), Error> {
        let dd = self.retained_qddot();
        let rate = QuaternionRate::from_parent(
            self.orientation,
            self.angular_velocity,
            self.angular_acceleration,
        )
        .ok_or(Error::InvalidBody)?;
        Ok((
            rate.dt() + self.orientation * self.along(),
            dd.unwrap_or(rate.dt2()),
        ))
    }

    /// [Self::reference_moving_frame] with the point speed and acceleration of ChFrameMoving::TransformLocalToParent
    /// for the stored quaternion derivatives (see [super::CompiledQuirks::rotation_rate_along]).
    pub(super) fn compiled_reference_frame(&self) -> MovingFrame {
        let mut frame = self.reference_moving_frame();
        let along = self.along();
        if along != 0. {
            if let Ok((dt, dt2)) = self.quaternion_derivatives() {
                let arm = Quat::from_scalar_vector(0., self.reference_to_com.position);
                let q = self.orientation.conjugate();
                frame.velocity = self.velocity + (dt * arm * q).vector() * 2.;
                frame.acceleration = self.acceleration
                    + (dt2 * arm * q).vector() * 2.
                    + (dt * arm * dt.conjugate()).vector() * 2.;
            }
        }
        frame
    }

    /// `ChBodyAuxRef::SetCoordsys` (and `SetFrameCOMToAbs`, `SetCoordsys(v, q)`): the pose of the center of mass in
    /// world coordinates, in m. The quaternion derivatives are kept, as `ChFrame::SetCoordsys` keeps them: the
    /// angular velocity and acceleration in world axes become `Gw(q) q̇` and `Gw(q) q̈` of the new rotation. Set the
    /// angular velocity after the rotation to give it in world axes. The linear velocity and acceleration stay. A
    /// non-finite pose or a rotation without length is rejected and the body kept.
    pub fn set_coordsys(&mut self, pose: Frame) -> Result<(), Error> {
        let q = finite_quat(pose.rotation).ok_or(Error::InvalidBody)?;
        if !pose.position.is_finite() {
            return Err(Error::InvalidBody);
        }
        let q = q.normalized();
        let (dt, dt2) = self.quaternion_derivatives()?;
        let (w, a) = (parent_rate(q, dt), parent_rate(q, dt2));
        if !w.is_finite() || !a.is_finite() {
            return Err(Error::InvalidBody);
        }
        self.position = pose.position;
        self.orientation = q;
        self.angular_velocity = w;
        self.angular_acceleration = a;
        self.scatter_qddot = Some(dt2);
        self.keep_along(dt);
        Ok(())
    }

    /// `ChBodyAuxRef::SetRot(const ChMatrix33&)`: the rotation of the center of mass from a rotation matrix whose
    /// columns are the body axes in world coordinates, with the quaternion derivatives kept as
    /// [Self::set_coordsys] keeps them. A matrix that is no rotation is rejected and the body kept.
    pub fn set_rotation_matrix(&mut self, rotation: Matrix33) -> Result<(), Error> {
        let pose =
            Frame::from_rotation_matrix(self.position, rotation).ok_or(Error::InvalidBody)?;
        self.set_coordsys(pose)
    }

    /// `ChBodyAuxRef::SetRotDt`: the first derivative of the quaternion, in 1/s. The body stores the angular
    /// velocity `Gw(q) q̇` in world axes, to which the part of `q̇` along `q` adds nothing; a later rotation turns the
    /// whole derivative, and only [super::CompiledQuirks::rotation_rate_along] shows that part in a speed. The
    /// angular acceleration stays. A non-finite derivative is rejected and the body kept.
    pub fn set_rot_dt(&mut self, q_dt: Quat) -> Result<(), Error> {
        let w = parent_rate(self.orientation, q_dt);
        if !q_dt.is_finite() || !w.is_finite() {
            return Err(Error::InvalidBody);
        }
        let (_, dt2) = self.quaternion_derivatives()?;
        self.angular_velocity = w;
        self.scatter_qddot = Some(dt2);
        self.keep_along(q_dt);
        Ok(())
    }

    /// `ChFrameMoving::SetCoordsysDt2`: the linear acceleration of the center of mass in m/s² and the second derivative of
    /// the quaternion in 1/s², as an archive holds them. The speeds stay. Rejected with the body kept when either is not
    /// finite.
    pub fn set_coordsys_dt2(&mut self, acceleration: Vec3, q_dtdt: Quat) -> Result<(), Error> {
        let angular = parent_rate(self.orientation, q_dtdt);
        if !acceleration.is_finite() || !q_dtdt.is_finite() || !angular.is_finite() {
            return Err(Error::InvalidBody);
        }
        self.acceleration = acceleration;
        self.angular_acceleration = angular;
        self.scatter_qddot = Some(q_dtdt);
        Ok(())
    }

    /// Set the rotation's second derivative without changing the linear acceleration.
    pub fn set_rot_dt2(&mut self, q_dtdt: Quat) -> Result<(), Error> {
        self.set_coordsys_dt2(self.acceleration, q_dtdt)
    }

    /// `ChBodyAuxRef::SetAngAccLocal` in the COM axes, in rad/s².
    pub fn set_angular_acceleration_local(&mut self, a: Vec3) -> Result<(), Error> {
        let (dt, _) = self.quaternion_derivatives()?;
        let q = self.orientation;
        self.set_rot_dt2(dt * q.conjugate() * dt + q * Quat::from_scalar_vector(0., a * 0.5))
    }

    fn keep_along(&mut self, q_dt: Quat) {
        let s = (q_dt * self.orientation.conjugate()).w;
        self.rate_along = (s != 0.).then_some((self.orientation, self.angular_velocity, s));
    }

    /// `ChBodyAuxRef::SetAngVelLocal`: the angular velocity in the axes of the center-of-mass frame, in rad/s. The
    /// angular acceleration stays. A non-finite velocity is rejected and the body kept.
    pub fn set_angular_velocity_local(&mut self, w: Vec3) -> Result<(), Error> {
        if !w.is_finite() {
            return Err(Error::InvalidBody);
        }
        self.set_rot_dt(self.orientation * Quat::from_scalar_vector(0., w * 0.5))
    }

    /// `ChBodyAuxRef::SetCoordsysDt`: the linear velocity of the center of mass in m/s and the first derivative of
    /// the quaternion in 1/s, as [Self::set_rot_dt] takes it. Rejected with the body kept when either is not finite.
    pub fn set_coordsys_dt(&mut self, velocity: Vec3, q_dt: Quat) -> Result<(), Error> {
        if !velocity.is_finite() {
            return Err(Error::InvalidBody);
        }
        self.set_rot_dt(q_dt)?;
        self.velocity = velocity;
        Ok(())
    }

    /// `ChBodyFrame::operator=(const ChFrameMoving&)` (the `using` of ChBodyFrame.h): the center-of-mass pose, the
    /// velocities and the accelerations of `frame`, all in world axes. The accumulators stay, as the assignment of
    /// the base class leaves them. A non-finite frame or a rotation without length is rejected and the body kept.
    pub fn set_moving_frame(&mut self, frame: MovingFrame) -> Result<(), Error> {
        let q = finite_quat(frame.frame.rotation).ok_or(Error::InvalidBody)?;
        if !frame.is_finite() {
            return Err(Error::InvalidBody);
        }
        self.position = frame.frame.position;
        self.orientation = q.normalized();
        self.velocity = frame.velocity;
        self.angular_velocity = frame.angular_velocity;
        self.acceleration = frame.acceleration;
        self.angular_acceleration = frame.angular_acceleration;
        self.scatter_qddot = None;
        self.rate_along = None;
        Ok(())
    }

    /// `ChBodyFrame::operator=(const ChFrame&)`: the pose of `frame`; the quaternion derivatives become zero
    /// (`QNULL`), so the angular velocity and acceleration are zero, while the linear velocity and acceleration stay.
    /// A non-finite pose or a rotation without length is rejected and the body kept.
    pub fn assign_frame(&mut self, frame: Frame) -> Result<(), Error> {
        self.set_moving_frame(MovingFrame {
            frame,
            velocity: self.velocity,
            acceleration: self.acceleration,
            ..MovingFrame::default()
        })
    }
}

impl System {
    /// `ChBodyAuxRef::GetFrameRefToAbs`: the reference frame of body `id` with its rates in world axes
    /// ([Body::reference_moving_frame]); [super::CompiledQuirks::rotation_rate_along] gives the speed and
    /// acceleration that the C++ compiles after a frame setter. None for a missing or removed body.
    pub fn reference_moving_frame(&self, id: usize) -> Option<MovingFrame> {
        let body = self.body(id)?;
        Some(if self.compiled_quirks.rotation_rate_along {
            body.compiled_reference_frame()
        } else {
            body.reference_moving_frame()
        })
    }
}
