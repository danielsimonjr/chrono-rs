//! Rack-and-pinion steering for rigid chassis and suspension tie rods.
//! The rack is a translating body with a position-controlled actuator.
pub use crate::drive::SteeringState;
use crate::{
    drive::Drive,
    joints::Joint,
    math::{Frame, Vec3},
    physics::{Body, System},
};

mod json;

/// Chrono RackPinion parameters in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RackSpec {
    pub mass: f64,
    /// Link center of mass along the steering frame's Y axis.
    pub com: f64,
    pub inertia: Vec3,
    /// Link radius and length describe the visual geometry only.
    pub radius: f64,
    pub length: f64,
    /// Signed radius, allowing either pinion orientation.
    pub pinion_radius: f64,
    /// Pinion rotation at full lock in radians.
    pub max_angle: f64,
}

/// Save the link body and both joint IDs alongside a world checkpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rack {
    /// Attach the inboard ends of the tie rods to this body.
    pub link: usize,
    pub guide: usize,
    pub actuator: usize,
}

impl RackSpec {
    fn valid(&self) -> bool {
        let travel = self.max_angle * self.pinion_radius;
        self.com.is_finite()
            && travel.is_finite()
            && travel != 0.
            && [
                self.mass,
                self.inertia.x,
                self.inertia.y,
                self.inertia.z,
                self.radius,
                self.length,
                self.max_angle,
            ]
            .iter()
            .all(|x| x.is_finite() && *x > 0.)
    }

    /// Mount the rack at a chassis-local frame with zero initial command.
    /// The guide constrains translation to the mounting frame's Y axis.
    pub fn install(self, world: &mut System, chassis: usize, frame: Frame) -> Option<Rack> {
        if !self.valid()
            || !frame.position.is_finite()
            || !frame.rotation.is_finite()
            || frame.rotation.norm() < f64::MIN_POSITIVE
        {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        let mount = base.frame() * Frame::new(frame.position, frame.rotation);
        let point = mount.transform_point(self.com * Vec3::Y);
        let axis = mount.rotation.rotate(Vec3::Y);
        let mut body = Body::new(self.mass, point).ok()?;
        body.orientation = mount.rotation;
        body.inertia = self.inertia;
        if !base.fixed {
            body.velocity = base.velocity_at(point);
            body.angular_velocity = base.angular_velocity;
        }
        body.validate().ok()?;

        let mut trial = world.clone();
        let link = trial.add_body(body);
        let slider = Joint::prismatic(chassis, link, point, axis, trial.bodies())?;
        // ChRackPinion places the moving marker on the negative Y side.
        // Increasing marker separation therefore decreases the Y coordinate.
        let travel = -self.pinion_radius * self.max_angle;
        let drive = Drive::steering(chassis, link, axis, travel, trial.bodies())?;
        let guide = trial.joints.len();
        trial.joints.push(slider);
        let actuator = trial.joints.len();
        trial.joints.push(Joint::Drive(drive));
        *world = trial;
        Some(Rack {
            link,
            guide,
            actuator,
        })
    }
}

/// Set normalized steering in [-1, 1] for the next step. Ramp the command
/// continuously to limit speed and reaction force at the actuator.
pub fn set_steering(world: &mut System, actuator: usize, input: f64) -> bool {
    match world.joints.get_mut(actuator) {
        Some(Joint::Drive(drive)) => drive.set_steering(input),
        _ => false,
    }
}

/// Measure signed rack motion relative to the moving chassis.
pub fn steering_state(world: &System, actuator: usize) -> Option<SteeringState> {
    match world.joints.get(actuator)? {
        Joint::Drive(drive) => drive.steering_state(world.bodies()),
        _ => None,
    }
}
