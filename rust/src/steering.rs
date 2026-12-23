//! Rack-and-pinion, Pitman arm and rotary arm steering. Each model takes
//! normalized position commands and exposes the moving link body.
pub use crate::drive::SteeringState;
use crate::{
    composite::{rotate_inertia, Tensor},
    drive::Drive,
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};

mod column;
mod json;
mod pitman;
mod report;
mod rotary;
pub use column::{ColumnSpec, PitmanColumn};
pub use pitman::{PitmanArm, PitmanPart, PitmanSpec};
pub use report::{Components, Subsystem, SubsystemShapes, VisualBox};
pub use rotary::{RotaryArm, RotarySpec};

/// ChPart::TransformInertiaMatrix: a centroidal tensor given in chassis axes, in the axes of the steering frame that
/// `mount` turns in the chassis. Without `mount` the tensor is already in steering axes.
fn in_steering_axes(tensor: Tensor, mount: Option<Quat>) -> Tensor {
    let Some(q) = mount else {
        return tensor;
    };
    let q = q.normalized().conjugate();
    let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| q.rotate(e));
    let turn = [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]];
    let Some(mut t) = rotate_inertia(&tensor, &turn) else {
        return [[f64::NAN; 3]; 3];
    };
    // The principal axes need the exact symmetry that rounding breaks.
    for (i, j) in [(1, 0), (2, 0), (2, 1)] {
        t[i][j] = t[j][i];
    }
    t
}

fn mounting_frame(base: &Body, frame: Frame) -> Option<Frame> {
    base.validate().ok()?;
    if !frame.position.is_finite()
        || !frame.rotation.is_finite()
        || frame.rotation.norm() < f64::MIN_POSITIVE
    {
        return None;
    }
    Some(base.frame() * Frame::new(frame.position, frame.rotation))
}

fn moving_part(base: &Body, mount: Frame, com: Vec3, mass: f64, inertia: Vec3) -> Option<Body> {
    let point = mount.transform_point(com);
    let mut body = Body::new(mass, point).ok()?;
    body.orientation = mount.rotation;
    body.inertia = inertia;
    if !base.fixed {
        body.velocity = base.velocity_at(point);
        body.angular_velocity = base.angular_velocity;
    }
    body.validate().ok()?;
    Some(body)
}

/// The hinge rows of the ChLinkMotorRotationAngle that holds a steering arm: body 1 is the chassis and body 2 is the arm.
/// The ChLinkLockRevolute of an arm with a steering column has the same rows.
/// Chrono writes the position rows in the axes of the arm, so they turn with it. A gap `g` between the two pivots then adds
/// `omega x g` to the velocity of the arm, against rows in world axes. Z is the axis of the motor and X points from the
/// pivot to `toward`, both in world coordinates.
fn motor_hinge(
    chassis: usize,
    arm: usize,
    pivot: Vec3,
    axis: Vec3,
    toward: Vec3,
    bodies: &[Body],
) -> Option<Joint> {
    let [x, y, z] = axis.direction_axes_as_z(Some(toward - pivot))?;
    let frame = Frame::new(pivot, Quat::from_axes(x, y, z));
    Joint::lock_revolute(chassis, arm, frame, bodies)
}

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
        if !self.valid() {
            return None;
        }
        let base = world.body(chassis)?;
        let mount = mounting_frame(base, frame)?;
        let body = moving_part(base, mount, self.com * Vec3::Y, self.mass, self.inertia)?;
        let point = body.position;
        let axis = mount.rotation.rotate(Vec3::Y);
        let mut trial = world.clone();
        let link = trial.add_body(body);
        // ChLinkLock measures the chassis marker in the frame of its second body: the guide turns with the link.
        let slider = Joint::prismatic(link, chassis, point, axis, trial.bodies())?;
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

/// Limit the rack position correction to a positive speed in metres per second.
/// Chrono's default NSC correction clamp is 0.6 m/s. Racks start with no limit
/// for compatibility. Pass None to remove a limit. Angular drives are rejected.
pub fn set_rack_speed_limit(world: &mut System, actuator: usize, limit: Option<f64>) -> bool {
    match world.joints.get_mut(actuator) {
        Some(Joint::Drive(drive)) => drive.set_rack_speed_limit(limit),
        _ => false,
    }
}

/// Measure rack travel (metres) or steering rotation (radians) relative to the chassis.
pub fn steering_state(world: &System, actuator: usize) -> Option<SteeringState> {
    match world.joints.get(actuator)? {
        Joint::Drive(drive) => drive.steering_state(world.bodies()),
        _ => None,
    }
}
