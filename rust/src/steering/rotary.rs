//! Single-arm steering for suspensions with a drag link, following ChRotaryArm.
use super::{motor_hinge, mounting_frame, Drive, Frame, Joint, System, Vec3};
use crate::{composite::MassProperties, math::Quat, physics::Body, vehicle_json::Object};

/// RotaryArm geometry and inertia in the steering mount's local coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotarySpec {
    pub mass: f64,
    pub inertia: Vec3,
    /// Signed off-diagonal entries in XY, XZ, YZ order.
    pub products: Vec3,
    /// Visualization radius.
    pub radius: f64,
    pub pivot: Vec3,
    pub axis: Vec3,
    pub draglink: Vec3,
    /// Full lock in radians.
    pub max_angle: f64,
    /// SetVehicleFrameInertiaFlag: the inertia is given in a centroidal frame
    /// aligned with the chassis, not with the steering frame.
    pub vehicle_frame_inertia: bool,
}

/// Component IDs and the drag link attachment point in arm body coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotaryArm {
    pub link: usize,
    pub hinge: usize,
    pub actuator: usize,
    pub draglink: Vec3,
}

impl RotarySpec {
    /// Read a Chrono RotaryArm definition, converting the steering limit to radians.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_vehicle(text)?;
        if root.part()? != ("Steering", "RotaryArm") {
            return None;
        }
        let part = root.object("Pitman Arm")?;
        let spec = Self {
            mass: part.number("Mass")?,
            inertia: part.vector("Inertia")?,
            products: part.vector("Inertia Products")?,
            radius: part.number("Radius")?,
            pivot: part.vector("Point of Rotation")?,
            axis: part.vector("Axis of Rotation")?,
            draglink: part.vector("Point to Draglink")?,
            max_angle: part.number("Maximum Angle (deg)")?.to_radians(),
            vehicle_frame_inertia: root.contains("Vehicle-Frame Inertia")
                && root.boolean("Vehicle-Frame Inertia")?,
        };
        spec.body(Quat::IDENTITY)?;
        Some(spec)
    }

    /// The moments and products of the arm in steering axes. `mount` is the
    /// rotation of the steering frame in the chassis.
    pub(super) fn tensor(&self, mount: Quat) -> crate::composite::Tensor {
        let (d, p) = (self.inertia, self.products);
        super::in_steering_axes(
            [[d.x, p.x, p.y], [p.x, d.y, p.z], [p.y, p.z, d.z]],
            self.vehicle_frame_inertia.then_some(mount),
        )
    }

    fn body(self, mount: Quat) -> Option<Body> {
        let span = self.draglink - self.pivot;
        if !self.radius.is_finite()
            || self.radius <= 0.
            || !self.max_angle.is_finite()
            || self.max_angle <= 0.
            || self.max_angle >= std::f64::consts::PI
            || !self.axis.norm().is_normal()
            || !span.norm().is_normal()
            || self.axis.normalized().cross(span.normalized()).norm() <= 1e-10
        {
            return None;
        }
        MassProperties {
            mass: self.mass,
            com: self.pivot + 0.5 * span,
            inertia: self.tensor(mount),
        }
        .principal_body()
    }

    /// Mount in chassis-local coordinates. The arm starts at zero angle
    /// and inherits its point velocity and angular velocity from the chassis.
    pub fn install(self, world: &mut System, chassis: usize, frame: Frame) -> Option<RotaryArm> {
        let base = world.body(chassis)?;
        let mount = mounting_frame(base, frame)?;
        let mut body = self.body(frame.rotation)?;
        let local = body.frame();
        let draglink = local.inverse_transform_point(self.draglink);
        if !draglink.is_finite() {
            return None;
        }
        let pose = mount * local;
        body.position = pose.position;
        body.orientation = pose.rotation;
        if !base.fixed {
            body.velocity = base.velocity_at(body.position);
            body.angular_velocity = base.angular_velocity;
        }
        body.validate().ok()?;
        let mut trial = world.clone();
        let link = trial.add_body(body);
        let axis = mount.rotation.rotate(self.axis.normalized());
        let pivot = mount.transform_point(self.pivot);
        let end = mount.transform_point(self.draglink);
        let joint = motor_hinge(chassis, link, pivot, axis, end, trial.bodies())?;
        // Chrono's motor prescribes the chassis angle relative to the arm.
        let motor = Drive::angular_steering(chassis, link, axis, -self.max_angle, trial.bodies())?;
        let hinge = trial.joints.len();
        trial.joints.extend([joint, Joint::Drive(motor)]);
        *world = trial;
        Some(RotaryArm {
            link,
            hinge,
            actuator: hinge + 1,
            draglink,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::Quat,
        steering::{set_steering, steering_state},
    };

    const MAN: &str = include_str!("../../../data/vehicle/MAN/steering/MAN_5t_RotaryArm.json");

    #[test]
    fn oblique_arm_moves_around_the_declared_pivot_in_a_rotated_frame() {
        let mut world = System::new(Vec3::ZERO);
        let mut base = Body::new(700., Vec3::new(2., 1., -3.)).unwrap();
        base.orientation = Quat::from_axis_angle(Vec3::Y, 0.8);
        base.fixed = true;
        let local = Frame::new(
            Vec3::new(0.5, -0.4, 1.),
            Quat::from_axis_angle(Vec3::X, -0.2),
        );
        let mount = base.frame() * local;
        let chassis = world.add_body(base);
        let mut spec = RotarySpec::from_json(MAN).unwrap();
        assert_eq!(spec.max_angle, 39_f64.to_radians());
        // Also exercise a non-diagonal inertia. Local drag link coordinates
        // depend on the principal axes, but the world trajectory must not.
        spec.products = Vec3::new(0.00005, 0., -0.0001);
        let arm = spec.install(&mut world, chassis, local).unwrap();
        // The motor holds the setpoint of the step plus its backward difference times the step, and removes at most
        // 0.6 of the residual per second (ChLinkMotorRotationAngle with a ChFunctionSetpoint). The residual is that of the
        // last Update, with the previous setpoint; the first step updates afresh.
        let (mut angle, mut previous) = (0., 0.);
        for i in 1..=120 {
            let input = 0.5 * (1. - (std::f64::consts::PI * i as f64 / 120.).cos());
            assert!(set_steering(&mut world, arm.actuator, input));
            world.step(0.001).unwrap();
            let state = steering_state(&world, arm.actuator).unwrap();
            let rate = if i > 1 {
                -spec.max_angle * (input - previous) / 0.001
            } else {
                0.
            };
            let residual_input = if i > 1 { previous } else { input };
            let half = 0.5 * (angle + residual_input * spec.max_angle);
            angle += 0.001 * (rate - 2. * (half.sin() / 0.001).clamp(-0.6, 0.6)) / half.cos();
            previous = input;
            assert!((state.displacement - angle).abs() < 1e-8);
            let expected = spec.pivot
                + Quat::from_axis_angle(spec.axis, angle).rotate(spec.draglink - spec.pivot);
            let point = world
                .body(arm.link)
                .unwrap()
                .frame()
                .transform_point(arm.draglink);
            assert!((point - mount.transform_point(expected)).norm() < 1e-5);
        }
        let bytes = world.checkpoint().unwrap();
        assert_eq!(
            System::from_checkpoint(&bytes)
                .unwrap()
                .checkpoint()
                .unwrap(),
            bytes
        );
    }

    #[test]
    fn inherits_chassis_motion_and_rejects_degenerate_arms_atomically() {
        let mut world = System::new(Vec3::ZERO);
        let mut base = Body::new(10., Vec3::Y).unwrap();
        base.velocity = 4. * Vec3::X;
        base.angular_velocity = Vec3::Z;
        let chassis = world.add_body(base);
        let spec = RotarySpec::from_json(MAN).unwrap();
        let arm = spec.install(&mut world, chassis, Frame::IDENTITY).unwrap();
        let body = world.body(arm.link).unwrap();
        assert_eq!(body.angular_velocity, Vec3::Z);
        assert_eq!(
            body.velocity,
            world.body(chassis).unwrap().velocity_at(body.position)
        );
        let saved = world.checkpoint().unwrap();
        for bad in [
            RotarySpec {
                axis: Vec3::ZERO,
                ..spec
            },
            RotarySpec {
                axis: spec.draglink - spec.pivot,
                ..spec
            },
            RotarySpec {
                draglink: spec.pivot,
                ..spec
            },
            RotarySpec {
                products: Vec3::Y,
                ..spec
            },
            RotarySpec {
                max_angle: f64::NAN,
                ..spec
            },
        ] {
            assert!(bad.install(&mut world, chassis, Frame::IDENTITY).is_none());
            assert_eq!(saved, world.checkpoint().unwrap());
        }
        assert!(RotarySpec::from_json(&MAN.replace("RotaryArm", "PitmanArm")).is_none());
    }
}
