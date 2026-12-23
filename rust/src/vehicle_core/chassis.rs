// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The kinematic queries of `ChChassis` and `ChChassisRear`
//! (`src/chrono_vehicle/ChChassis.cpp`) and the attitude queries of
//! `ChVehicle` (`src/chrono_vehicle/ChVehicle.cpp`) on the state of a chassis
//! body with an auxiliary reference frame (`ChBodyAuxRef`).
//!
//! `GetSpeed`, `GetCOMSpeed`, the drag force and `GetSlipAngle` use the axes of
//! the COM frame; the rates, point queries and angles use the REF frame. The
//! two coincide when the COM frame is not rotated relative to REF, as in
//! `RigidChassis`. Lengths are in m, speeds in m/s, angles in rad.

use super::WorldFrame;
use crate::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
};

fn valid_frame(f: &Frame) -> bool {
    f.position.is_finite() && f.rotation.is_finite() && f.rotation.norm() >= f64::MIN_POSITIVE
}

/// `ChSignum`: -1, 0 or 1.
fn signum(x: f64) -> f64 {
    f64::from(i8::from(x > 0.) - i8::from(x < 0.))
}

/// `ChVector3::Normalize`: a vector shorter than the smallest normal double
/// becomes +X.
fn normalize(v: Vec3) -> Vec3 {
    let length = v.dot(v).sqrt();
    if length < f64::MIN_POSITIVE {
        Vec3::X
    } else {
        v * (1. / length)
    }
}

/// The chassis body: the motion of its COM frame in world coordinates and
/// the REF frame relative to the COM frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChassisKinematics {
    /// Pose, velocity and acceleration of the COM frame, in world axes.
    pub com: MovingFrame,
    /// `GetFrameRefToCOM`.
    pub reference_in_com: Frame,
}

impl ChassisKinematics {
    /// The body that `ChChassis::Initialize` creates: the REF frame at
    /// `position` with orientation `rotation · R_world^T` (the pose is given
    /// in the world frame), `com_in_reference` from `GetBodyCOMFrame`, and the
    /// COM velocity `forward_speed` along REF X. Returns `None` for a
    /// non-finite input or a zero quaternion.
    pub fn initialize(
        world: &WorldFrame,
        position: Vec3,
        rotation: Quat,
        forward_speed: f64,
        com_in_reference: Frame,
    ) -> Option<Self> {
        if !valid_frame(&Frame { position, rotation })
            || !forward_speed.is_finite()
            || !valid_frame(&com_in_reference)
        {
            return None;
        }
        let matrix =
            Matrix33::from_quaternion(rotation.normalized())? * world.rotation().transpose();
        let reference = Frame::from_rotation_matrix(position, matrix)?;
        let mut com = MovingFrame::from(reference * com_in_reference);
        com.velocity = forward_speed * reference.rotation.rotate(Vec3::X);
        Some(Self {
            com,
            reference_in_com: com_in_reference.inverse(),
        })
    }

    /// `ChChassisRear::Initialize`: the rear REF frame has the orientation of
    /// the front REF frame and puts its front connector at the rear connector
    /// of the front chassis. The rear body starts at rest. Connector points
    /// are in the REF frames of their chassis.
    pub fn initialize_rear(
        front: &Self,
        front_rear_connector: Vec3,
        rear_front_connector: Vec3,
        com_in_reference: Frame,
    ) -> Option<Self> {
        if !front_rear_connector.is_finite()
            || !rear_front_connector.is_finite()
            || !valid_frame(&com_in_reference)
        {
            return None;
        }
        let front_reference = front.reference().frame;
        let reference = front_reference
            * Frame::new(front_rear_connector - rear_front_connector, Quat::IDENTITY);
        Some(Self {
            com: MovingFrame::from(reference * com_in_reference),
            reference_in_com: com_in_reference.inverse(),
        })
    }

    /// `GetFrameRefToAbs`: pose and motion of the REF frame.
    pub fn reference(&self) -> MovingFrame {
        self.com.to_world(self.reference_in_com.into())
    }

    /// `ChChassis::GetPos`.
    pub fn position(&self) -> Vec3 {
        self.reference().frame.position
    }

    /// `ChChassis::GetRot`: the REF rotation followed by the world rotation.
    pub fn rotation(&self, world: &WorldFrame) -> Quat {
        self.reference().frame.rotation * world.quaternion()
    }

    /// `GetDriverPos` and `GetPointLocation`: a REF-frame point in world coordinates.
    pub fn point_location(&self, local: Vec3) -> Vec3 {
        self.reference().frame.transform_point(local)
    }

    /// `GetPointVelocity`: world velocity of a REF-frame point, in world axes.
    pub fn point_velocity(&self, local: Vec3) -> Vec3 {
        self.reference().point_velocity(local)
    }

    /// `GetPointAcceleration`: acceleration of a REF-frame point, expressed in
    /// the REF axes (not the world axes), as documented.
    pub fn point_acceleration(&self, local: Vec3) -> Vec3 {
        let reference = self.reference();
        let world = reference.point_acceleration(local);
        reference.frame.rotation.conjugate().rotate(world)
    }

    /// `GetLinearVelocity`: velocity of the REF origin in world axes.
    pub fn linear_velocity(&self) -> Vec3 {
        self.reference().velocity
    }

    /// `GetAngularVelocity`: in the REF axes.
    pub fn angular_velocity(&self) -> Vec3 {
        let reference = self.reference();
        reference
            .frame
            .rotation
            .conjugate()
            .rotate(reference.angular_velocity)
    }

    fn com_x(&self) -> Vec3 {
        self.com.frame.rotation.rotate(Vec3::X)
    }

    /// `GetSpeed`: the velocity of the REF origin along the COM X axis.
    pub fn speed(&self) -> f64 {
        self.linear_velocity().dot(self.com_x())
    }

    /// `GetCOMSpeed`: the COM velocity along the COM X axis.
    pub fn com_speed(&self) -> f64 {
        self.com.velocity.dot(self.com_x())
    }

    /// `GetRollRate`, `GetPitchRate` and `GetYawRate`: the components of
    /// [Self::angular_velocity].
    pub fn rates(&self) -> Vec3 {
        self.angular_velocity()
    }

    /// `GetTurnRate`: the angular velocity along the world vertical.
    pub fn turn_rate(&self, world: &WorldFrame) -> f64 {
        self.com.angular_velocity.dot(world.vertical())
    }

    /// The force of `SetAerodynamicDrag`, in the COM axes at the COM:
    /// `-½ Cd A ρ Vx² sign(Vx)` along X, with `Vx` the COM velocity along the
    /// COM X axis. Drag coefficient, area in m² and air density in kg/m³ must
    /// be finite; the force is in N.
    pub fn drag_force(&self, cd: f64, area: f64, air_density: f64) -> Option<Vec3> {
        if ![cd, area, air_density].iter().all(|x| x.is_finite()) {
            return None;
        }
        let vx = self
            .com
            .frame
            .rotation
            .conjugate()
            .rotate(self.com.velocity)
            .x;
        let fx = 0.5 * cd * area * air_density * vx * vx;
        Some(Vec3::new(-fx * signum(vx), 0., 0.))
    }

    /// The REF rotation seen from the ISO frame: `R_world q_REF`, which maps
    /// the vehicle axes (X forward, Y left, Z up) to ISO axes.
    pub fn attitude(&self, world: &WorldFrame) -> Quat {
        world.quaternion() * self.reference().frame.rotation
    }

    /// `ChVehicle::GetRoll` and `GetPitch`, and the yaw: the rotations about
    /// X (roll, left side up is positive), Y (pitch, front down is positive)
    /// and Z (yaw) of the Z-Y-X Cardan sequence of [Self::attitude], in rad.
    ///
    /// C++ takes the Cardan angles of the raw REF rotation, which in a world
    /// frame other than ISO holds the world rotation too: in a Y-up world a
    /// level vehicle has a roll of -π/2 (ChVehicle.cpp:287 and :292). The
    /// header documents the ISO angles, which this function returns in
    /// every world frame; `compiled_quirks` gives the C++ angles. Both agree
    /// in an ISO world.
    pub fn roll_pitch_yaw(
        &self,
        world: &WorldFrame,
        compiled_quirks: bool,
    ) -> Option<(f64, f64, f64)> {
        let rotation = if compiled_quirks {
            self.reference().frame.rotation
        } else {
            self.attitude(world)
        };
        let angles = rotation.cardan_zyx()?;
        Some((angles.y, angles.x, angles.z))
    }

    /// `ChVehicle::GetRoll(terrain)` and `GetPitch(terrain)`: the signed
    /// angles between the REF Y (X) axis and the terrain Y (X) direction in
    /// the plane normal to the REF X (Y) axis, for the terrain `normal` below
    /// the REF origin. As in C++, a cross product longer than 1 by rounding
    /// gives NaN.
    pub fn roll_pitch_on(&self, normal: Vec3) -> Option<(f64, f64)> {
        if !normal.is_finite() {
            return None;
        }
        let rotation = self.reference().frame.rotation;
        let vx = rotation.rotate(Vec3::X);
        let vy = rotation.rotate(Vec3::Y);
        let signed = |t: Vec3, v: Vec3, axis: Vec3| {
            let cross = t.cross(v);
            let magnitude = cross.dot(cross).sqrt().asin();
            if cross.dot(axis) > 0. {
                magnitude
            } else {
                -magnitude
            }
        };
        let roll = signed(normalize(normal.cross(vx)), vy, vx);
        let pitch = signed(normalize(vy.cross(normal)), vx, vy);
        Some((roll, pitch))
    }

    /// `ChVehicle::GetSlipAngle`: `atan(Vy / |Vx|)` of the REF velocity in the
    /// COM axes; 0 when `|Vx|` is at most 1e-4 m/s.
    pub fn slip_angle(&self) -> f64 {
        let v = self
            .com
            .frame
            .rotation
            .conjugate()
            .rotate(self.linear_velocity());
        let vx = v.x.abs();
        if vx > 1e-4 {
            (v.y / vx).atan()
        } else {
            0.
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rest_pose_and_drag_sign() {
        let k = ChassisKinematics::initialize(
            &WorldFrame::iso(),
            Vec3::new(1., 2., 3.),
            Quat::IDENTITY,
            -4.,
            Frame::new(Vec3::new(0.5, 0., 0.), Quat::IDENTITY),
        )
        .unwrap();
        assert_eq!(k.position(), Vec3::new(1., 2., 3.));
        assert_eq!(k.speed(), -4.);
        assert_eq!(k.drag_force(0.5, 2., 1.), Some(Vec3::new(8., 0., 0.)));
        assert_eq!(k.slip_angle(), 0.);
        assert_eq!(signum(0.), 0.);
        assert_eq!(normalize(Vec3::ZERO), Vec3::X);
        assert!(k.drag_force(f64::NAN, 1., 1.).is_none());
        assert!(k.roll_pitch_on(Vec3::new(0., f64::INFINITY, 0.)).is_none());
    }
}
