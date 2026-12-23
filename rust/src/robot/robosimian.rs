//! RoboSimian quadruped following `RoboSimian`, `RS_Chassis`, `RS_Sled` and
//! `RS_Limb` (`src/chrono_models/robot/robosimian/RoboSimian.cpp`).
//!
//! The robot has a chassis (torso), an optional sled welded below it and four
//! limbs: front right, rear right, rear left and front left (`LimbID`
//! `FR`, `RR`, `RL`, `FL`). Each limb is a chain of eleven links: `link0`, a
//! massless frame fixed to the chassis that is not a body, the six pitch and
//! roll links of joints 1 to 6, the force-torque adapter and sensor, the
//! wheel mount (`link7`) and the wheel (`link8`). The rear limbs use the roll
//! link with the wheel shape as `link6`.
//!
//! Bodies follow the creation order of the C++ class: chassis, sled, then
//! the ten bodies of each limb in the order FR, RR, RL, FL. Each body is a
//! `ChBodyAuxRef` with the tabulated mass, center of mass in the reference
//! frame and moments and products of inertia about the center of mass in
//! the reference axes (`SetInertiaXX`, `SetInertiaXY`). The C++ file also
//! defines `InertiaConverter`, which moves a reference-frame tensor to the
//! center of mass, but never calls it; the tables are used as centroidal.
//!
//! Links follow the C++ order too: the sled weld (`ChLinkLockLock`), then for
//! each limb ten joints. Joints 1 to 7 are `ChLinkMotorRotationAngle`, the two
//! force-torque joints are welds and joint 8, the wheel, is a
//! `ChLinkMotorRotationSpeed` or, in angle actuation mode, a
//! `ChLinkMotorRotationAngle`. Each joint frame has its Z axis along the
//! joint axis (`calcJointFrame`). The first joint of a limb connects the
//! chassis to `link1`. Units are meters, kilograms, seconds and radians.
//!
//! [`RoboSimian::step`] advances the robot in the air: each weld is a
//! revolute lock with a held rotation about its axis (the ChLinkLock rows),
//! each motor a revolute lock with a drive row. Without a driver the motion
//! matches the C++ to 1e-11 over 400 steps of 1 ms. The C++ angle motor
//! takes its position residual from the last `Update`, after the previous
//! step, so it holds the previous setpoint while the rate is the backward
//! difference of the current one; the port feeds the drive that pair. With
//! the driving tables the replay holds to 1e-11 except near the fastest
//! swing of the pose phase (steps 110 to 140), where the chassis velocity
//! differs by up to 7.0e-10 through a second-order term that is not
//! isolated. Contact and the collision shapes are not modeled; [`RoboSimian::override_contact`] and
//! [`default_contact_material`] give the contact materials.
//!
//! The C++ `RoboSimian::GetMass` dereferences the sled body without a check,
//! so a robot without a sled crashes there (`RoboSimian.cpp:650`).
//! [`RoboSimian::mass`] adds the sled only when it exists.

use super::actuation::{Phase, RobotActuation};
use super::part::{self, PartState};
use crate::drive::Drive;
use crate::joints::{Joint as SystemJoint, Solver};
use crate::math::{Frame, Quat, Vec3};
use crate::mbd_matrix::Matrix33;
use crate::physics::{Nsc, System};
use crate::setpoint::Setpoint;
use std::fmt;

/// Limb of `LimbID`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limb {
    /// `FR`, front right, `limb1`.
    FrontRight = 0,
    /// `RR`, rear right, `limb2`.
    RearRight = 1,
    /// `RL`, rear left, `limb3`.
    RearLeft = 2,
    /// `FL`, front left, `limb4`.
    FrontLeft = 3,
}

impl Limb {
    /// The four limbs in `LimbID` order.
    pub const ALL: [Limb; 4] = [
        Limb::FrontRight,
        Limb::RearRight,
        Limb::RearLeft,
        Limb::FrontLeft,
    ];

    /// Limb from its `LimbID` value, 0 to 3.
    pub fn from_index(index: usize) -> Option<Limb> {
        Limb::ALL.get(index).copied()
    }
}

/// Wheel motor actuation of `ActuationMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActuationMode {
    /// `ANGLE`: the wheel motor is an angle motor.
    Angle,
    /// `SPEED`: the wheel motor is a speed motor, the C++ default.
    Speed,
}

/// Link kind of the RoboSimian assembly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    /// `ChLinkLockLock`, a weld.
    Lock,
    /// `ChLinkMotorRotationAngle` about frame Z.
    AngleMotor,
    /// `ChLinkMotorRotationSpeed` about frame Z.
    SpeedMotor,
}

/// Link between two bodies of the robot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Joint {
    /// Joint name without the limb prefix, as in the C++ joint table
    /// (`joint1` to `joint8`, `ftadapter_joint`, `ft_joint`), or `sled`.
    pub name: &'static str,
    /// Limb of the joint, `None` for the sled weld.
    pub limb: Option<Limb>,
    /// Link kind.
    pub kind: JointKind,
    /// Body 1 index (the parent).
    pub first: usize,
    /// Body 2 index (the child).
    pub second: usize,
    /// World frame of the joint; Z is the joint axis.
    pub frame: Frame,
}

/// Reason the robot cannot be built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RoboSimianError {
    /// The base pose is not finite.
    Pose,
    /// A body is invalid.
    Assembly,
    /// An actuation value or time is not finite, or a driver has the wrong
    /// number of motors.
    Actuation,
    /// A step is not positive and finite, or the solve failed.
    Step,
}

impl fmt::Display for RoboSimianError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RoboSimianError::Pose => f.write_str("the base pose is not finite"),
            RoboSimianError::Assembly => f.write_str("the robot assembly is invalid"),
            RoboSimianError::Actuation => f.write_str("the actuation is invalid"),
            RoboSimianError::Step => f.write_str("the step failed"),
        }
    }
}

impl std::error::Error for RoboSimianError {}

/// Mass in kg, center of mass in the reference frame, moments and products
/// of inertia about the center of mass in kg m^2 (`Link`).
#[derive(Clone, Copy, Debug)]
struct LinkMass {
    mass: f64,
    com: [f64; 3],
    xx: [f64; 3],
    xy: [f64; 3],
}

const PITCH: LinkMass = LinkMass {
    mass: 0.428770,
    com: [-0.050402, 0.012816, 0.000000],
    xx: [0.000670, 0.000955, 0.000726],
    xy: [0.000062, 0.000000, 0.000000],
};
const ROLL: LinkMass = LinkMass {
    mass: 4.078540,
    com: [0.066970, -0.090099, -0.000084],
    xx: [0.010580, 0.025014, 0.031182],
    xy: [-0.008765, -0.000002, 0.000007],
};
const FT_ADAPTER: LinkMass = LinkMass {
    mass: 0.253735,
    com: [-0.00531, -0.00060, -0.001873],
    xx: [0.00042, 0.00024, 0.00023],
    xy: [0., 0., 0.],
};
const FT: LinkMass = LinkMass {
    mass: 0.195418,
    com: [-0.000135, 0.000118, 0.000084],
    xx: [0.000086, 0.000056, 0.000057],
    xy: [0., 0., 0.],
};
const WHEEL_MOUNT: LinkMass = LinkMass {
    mass: 3.1775,
    com: [-0.005260, 0.042308, 0.000088],
    xx: [0.010977, 0.005330, 0.011405],
    xy: [0.000702, 0.000026, -0.000028],
};
const WHEEL: LinkMass = LinkMass {
    mass: 1.499326,
    com: [0.0, 0.0, -0.000229],
    xx: [0.006378, 0.006377, 0.009155],
    xy: [0., 0., 0.],
};
const CHASSIS: LinkMass = LinkMass {
    mass: 46.658335,
    com: [0.040288, -0.001937, -0.073574],
    xx: [1.272134, 2.568776, 3.086984],
    xy: [0.008890, -0.13942, 0.000325],
};
const SLED: LinkMass = LinkMass {
    mass: 2.768775,
    com: [0.000000, 0.000000, 0.146762],
    xx: [0.034856, 0.082427, 0.105853],
    xy: [0.000007, -0.000002, 0.],
};

/// Names of the ten limb bodies, `link1` to `link8` with the force-torque
/// adapter and sensor between `link6` and `link7`. The rear limbs differ
/// from the front ones only in the collision shapes of `link6`.
pub const LINK_NAMES: [&str; 10] = [
    "link1",
    "link2",
    "link3",
    "link4",
    "link5",
    "link6",
    "ftadapter_link",
    "ft_link",
    "link7",
    "link8",
];
const LINK_MASSES: [LinkMass; 10] = [
    PITCH,
    ROLL,
    PITCH,
    ROLL,
    PITCH,
    ROLL,
    FT_ADAPTER,
    FT,
    WHEEL_MOUNT,
    WHEEL,
];

/// One row of the C++ joint table: name, parent and child link (0 is
/// `link0`, 1 to 10 the limb bodies in [`LINK_NAMES`] order), weld flag,
/// position, roll-pitch-yaw and axis in the parent reference frame.
struct JointData {
    name: &'static str,
    parent: usize,
    child: usize,
    fixed: bool,
    xyz: [f64; 3],
    rpy: [f64; 3],
    axis: [f64; 3],
}

// The C++ tables give pi and pi/2 to five or six digits; the port keeps them.
#[allow(clippy::approx_constant)]
const JOINTS: [JointData; 10] = [
    JointData {
        name: "joint1",
        parent: 0,
        child: 1,
        fixed: false,
        xyz: [0.17203, 0., 0.],
        rpy: [3.14159, 0., 0.],
        axis: [1., 0., 0.],
    },
    JointData {
        name: "joint2",
        parent: 1,
        child: 2,
        fixed: false,
        xyz: [0., 0., 0.],
        rpy: [0., 0., 0.],
        axis: [0., -1., 0.],
    },
    JointData {
        name: "joint3",
        parent: 2,
        child: 3,
        fixed: false,
        xyz: [0.28650, -0.11700, 0.],
        rpy: [0., 0., 0.],
        axis: [1., 0., 0.],
    },
    JointData {
        name: "joint4",
        parent: 3,
        child: 4,
        fixed: false,
        xyz: [0., 0., 0.],
        rpy: [0., 0., 0.],
        axis: [0., -1., 0.],
    },
    JointData {
        name: "joint5",
        parent: 4,
        child: 5,
        fixed: false,
        xyz: [0.28650, -0.11700, 0.],
        rpy: [0., 0., 0.],
        axis: [1., 0., 0.],
    },
    JointData {
        name: "joint6",
        parent: 5,
        child: 6,
        fixed: false,
        xyz: [0., 0., 0.],
        rpy: [0., 0., 0.],
        axis: [0., -1., 0.],
    },
    JointData {
        name: "ftadapter_joint",
        parent: 6,
        child: 7,
        fixed: true,
        xyz: [0.20739, -0.12100, 0.],
        rpy: [0., 0., 0.],
        axis: [1., 0., 0.],
    },
    JointData {
        name: "ft_joint",
        parent: 7,
        child: 8,
        fixed: true,
        xyz: [0.0263755, 0., 0.],
        rpy: [0., 0., 0.],
        axis: [1., 0., 0.],
    },
    JointData {
        name: "joint7",
        parent: 6,
        child: 9,
        fixed: false,
        xyz: [0.19250, -0.11700, 0.],
        rpy: [0., 0., 0.],
        axis: [1., 0., 0.],
    },
    JointData {
        name: "joint8",
        parent: 9,
        child: 10,
        fixed: false,
        xyz: [0.12024, 0.17200, 0.],
        rpy: [-1.57000, 0., 0.],
        axis: [0., 0., 1.],
    },
];

/// Position and roll-pitch-yaw of `link0` of each limb in the chassis frame.
#[allow(clippy::approx_constant)]
const LIMB_MOUNTS: [([f64; 3], [f64; 3]); 4] = [
    ([0.29326, 0.20940, 0.03650], [0., -1.57080, -0.26180]),
    ([-0.29326, 0.20940, 0.03650], [0., -1.57080, 0.26180]),
    ([-0.29326, -0.20940, 0.03650], [0., -1.57080, 2.87979]),
    ([0.29326, -0.20940, 0.03650], [0., -1.57080, 3.40339]),
];
/// Position and roll-pitch-yaw of the sled in the chassis frame.
#[allow(clippy::approx_constant)]
const SLED_MOUNT: ([f64; 3], [f64; 3]) = ([0., 0., 0.21], [1.570796, 0., 0.]);

/// Motor index 0 to 7 of a joint name `joint1` to `joint8`.
fn motor_index(name: &str) -> Option<usize> {
    let n: usize = name.strip_prefix("joint")?.parse().ok()?;
    (1..=8).contains(&n).then(|| n - 1)
}

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// `rpy2quat`: rotation `QuatFromAngleZ(yaw) * QuatFromAngleY(pitch) *
/// QuatFromAngleX(roll)`.
pub fn rpy_to_quat(rpy: Vec3) -> Quat {
    Quat::from_axis_angle(Vec3::Z, rpy.z)
        * Quat::from_axis_angle(Vec3::Y, rpy.y)
        * Quat::from_axis_angle(Vec3::X, rpy.x)
}

/// `calcJointFrame`: the frame at the origin of `base` whose Z axis is `axis`
/// in the `base` axes. For an axis with |x| > 0.5 the Y axis of the joint is
/// the Y axis of `base`; otherwise the X axis of the joint is the X axis of
/// `base`. The C++ assumes an axis along X, Y or Z. Returns `None` for an
/// axis that does not give a proper rotation.
pub fn joint_frame(base: Frame, axis: Vec3) -> Option<Frame> {
    let w = axis;
    let (u, v) = if axis.x.abs() > 0.5 {
        let v = Vec3::Y;
        (v.cross(w), v)
    } else {
        let u = Vec3::X;
        (u, w.cross(u))
    };
    let a = Matrix33::from_columns(u, v, w);
    let b = Matrix33::from_quaternion(base.rotation)? * a;
    Frame::from_rotation_matrix(base.position, b)
}

/// A RoboSimian robot.
#[derive(Clone, Debug)]
pub struct RoboSimian {
    has_sled: bool,
    wheel_mode: ActuationMode,
    parts: Vec<PartState>,
    names: Vec<String>,
    joints: Vec<Joint>,
    setpoints: [[Setpoint; 8]; 4],
    wheel_angles: [f64; 4],
    driver: Option<RobotActuation>,
    compiled_quirks: bool,
    // The C++ actuation vector of the driver after the wheel angles were
    // written into it, read by the compiled quirk.
    written: Vec<f64>,
    system: System,
    // Index of the drive row of each motor in the system joints.
    drives: [[usize; 8]; 4],
    // Each drive as assembled, before any setpoint history.
    assembled: Vec<Drive>,
    // True after the first step.
    stepped: bool,
    // Motor function values of the last step, which the C++ residual holds.
    applied: [[f64; 8]; 4],
    // Sled and wheel friction of `SetFrictionCoefficients`.
    friction: (f32, f32),
    // Body 1 (the parent) and body 2 (the child) of each motor, and the joint
    // frame on each, in the center-of-mass frames of the bodies.
    motor_frames: [[MotorFrames; 8]; 4],
    // Multi-turn motor angle `mrot` of `ChLinkMotorRotation` after the last step.
    motor_turns: [[f64; 8]; 4],
}

// Bodies and joint frames of a motor, see `RoboSimian::motor_frames`.
#[derive(Clone, Copy, Debug)]
struct MotorFrames {
    bodies: (usize, usize),
    first: Frame,
    second: Frame,
}

impl Default for MotorFrames {
    fn default() -> Self {
        MotorFrames {
            bodies: (0, 0),
            first: Frame::IDENTITY,
            second: Frame::IDENTITY,
        }
    }
}

pub use crate::mbs_yaml::utils::ContactMaterial;

/// `DefaultContactMaterial`, as `ChContactMaterialData` in the single
/// precision of the C++ fields: friction 0.8, restitution 0, Young's
/// modulus 2e7 Pa, Poisson ratio 0.3, normal stiffness 2e5 N/m and damping
/// 40 N s/m, tangential stiffness 2e5 N/m and damping 20 N s/m. All five
/// materials of the robot (chassis, sled, wheels, links and the unused
/// direct-drive wheels) take these values. An NSC system
/// (`ChContactMaterialNSC`) uses the friction and the restitution, an SMC
/// system (`ChContactMaterialSMC`) all eight.
pub fn default_contact_material() -> ContactMaterial {
    ContactMaterial {
        cr: 0.,
        ..ContactMaterial::default()
    }
}

/// Composite material of an NSC contact, `ChContactMaterialCompositeNSC`, in
/// single precision.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NscComposite {
    /// Static friction coefficient.
    pub static_friction: f32,
    /// Sliding friction coefficient.
    pub sliding_friction: f32,
    /// Rolling friction length in m.
    pub rolling_friction: f32,
    /// Spinning friction length in m.
    pub spinning_friction: f32,
    /// Restitution coefficient.
    pub restitution: f32,
    /// Cohesion force in N.
    pub cohesion: f32,
    /// Damping factor of the compliance.
    pub dampingf: f32,
    /// Normal compliance in m/N.
    pub compliance: f32,
    /// Tangential compliance in m/N.
    pub compliance_t: f32,
    /// Rolling compliance in rad/(N m).
    pub compliance_roll: f32,
    /// Spinning compliance in rad/(N m).
    pub compliance_spin: f32,
}

// State after a driver update, applied only when the whole call succeeds.
#[derive(Debug)]
struct Actuated {
    driver: RobotActuation,
    change: Option<(Phase, Phase)>,
    setpoints: [[Setpoint; 8]; 4],
    angles: [f64; 4],
    values: Vec<f64>,
}

/// Largest joint angle in rad that an angle motor reaches, a little below pi
/// because the motor measures the relative rotation in (-pi, pi].
pub const MAX_MOTOR_ANGLE: f64 = 3.;
/// Standard gravity of the `RoboSimian` system, along -Z in m/s^2.
pub const GRAVITY: f64 = 9.81;

/// Number of motors of a limb: joints 1 to 7 and the wheel motor, joint 8.
pub const LIMB_MOTORS: usize = 8;
/// Motors of the robot, the actuation count of the RoboSimian data tables.
pub const MOTORS: usize = 4 * LIMB_MOTORS;

impl RoboSimian {
    /// Builds the robot as the `RoboSimian` constructor and `Initialize` do,
    /// with the chassis reference frame at `position` and `rotation`.
    /// `has_sled` adds the sled body and its weld; `wheel_mode` selects the
    /// wheel motor (`SetMotorActuationMode` before `Initialize`).
    pub fn new(
        position: Vec3,
        rotation: Quat,
        has_sled: bool,
        wheel_mode: ActuationMode,
    ) -> Result<RoboSimian, RoboSimianError> {
        let base = part::base_pose(position, rotation).ok_or(RoboSimianError::Pose)?;
        let mut parts = Vec::with_capacity(42);
        let mut names = Vec::with_capacity(42);
        let mut joints = Vec::with_capacity(41);
        let mut system = System::new(Vec3::new(0., 0., -GRAVITY));
        let mut add = |name: String, data: &LinkMass, reference: Frame| {
            let body =
                part::centroidal_body(data.mass, v(data.com), v(data.xx), v(data.xy), reference)
                    .ok_or(RoboSimianError::Assembly)?;
            parts.push(part::state(&body));
            names.push(name);
            Ok::<usize, RoboSimianError>(system.add_body(body))
        };
        let chassis = add("chassis_body".into(), &CHASSIS, base)?;
        if has_sled {
            let reference = base * Frame::new(v(SLED_MOUNT.0), rpy_to_quat(v(SLED_MOUNT.1)));
            let sled = add("sled_body".into(), &SLED, reference)?;
            joints.push(Joint {
                name: "sled",
                limb: None,
                kind: JointKind::Lock,
                first: chassis,
                second: sled,
                frame: joint_frame(reference, Vec3::X).ok_or(RoboSimianError::Assembly)?,
            });
        }
        for limb in Limb::ALL {
            let (xyz, rpy) = LIMB_MOUNTS[limb as usize];
            // Reference frames of link0 to link8 (index 0 is link0).
            let mut frames = [Frame::IDENTITY; 11];
            frames[0] = base * Frame::new(v(xyz), rpy_to_quat(v(rpy)));
            for j in &JOINTS {
                frames[j.child] = frames[j.parent] * Frame::new(v(j.xyz), rpy_to_quat(v(j.rpy)));
            }
            let mut first = usize::MAX;
            for (k, name) in LINK_NAMES.iter().enumerate() {
                let index = add(
                    format!("limb{}_{name}_body", limb as usize + 1),
                    &LINK_MASSES[k],
                    frames[k + 1],
                )?;
                first = first.min(index);
            }
            for j in &JOINTS {
                let kind = if j.fixed {
                    JointKind::Lock
                } else if j.name == "joint8" && wheel_mode == ActuationMode::Speed {
                    JointKind::SpeedMotor
                } else {
                    JointKind::AngleMotor
                };
                let parent = if j.parent == 0 {
                    chassis
                } else {
                    first + j.parent - 1
                };
                joints.push(Joint {
                    name: j.name,
                    limb: Some(limb),
                    kind,
                    first: parent,
                    second: first + j.child - 1,
                    frame: joint_frame(frames[j.child], v(j.axis))
                        .ok_or(RoboSimianError::Assembly)?,
                });
            }
        }
        if !system.set_nsc(Some(Nsc::default())) {
            return Err(RoboSimianError::Assembly);
        }
        system.joint_solver = Solver::BarzilaiBorwein;
        let mut drives = [[0; 8]; 4];
        let mut motor_frames = [[MotorFrames::default(); 8]; 4];
        let mut assembled = Vec::with_capacity(32);
        let mut rows = Vec::with_capacity(80);
        for joint in &joints {
            let bodies = system.bodies();
            let (a, b, frame) = (joint.first, joint.second, joint.frame);
            let axis = frame.rotation.rotate(Vec3::Z);
            if joint.kind == JointKind::Lock {
                // ChLinkLockLock is the ChLinkLockRevolute rows and a held
                // rotation about frame Z. `Joint::weld_at` leaves the
                // -omega_B x C term out of its translation rows, which the
                // ChLinkLock rows and `Joint::lock_revolute` have; the
                // force-torque welds of a swinging limb then leave the C++
                // motion by 5e-7.
                rows.push(
                    SystemJoint::lock_revolute(a, b, frame, bodies)
                        .ok_or(RoboSimianError::Assembly)?,
                );
                rows.push(SystemJoint::Drive(
                    Drive::angular_constant(a, b, axis, MAX_MOTOR_ANGLE, bodies)
                        .ok_or(RoboSimianError::Assembly)?,
                ));
                continue;
            }
            rows.push(
                SystemJoint::lock_revolute(a, b, frame, bodies).ok_or(RoboSimianError::Assembly)?,
            );
            let drive = if joint.kind == JointKind::AngleMotor {
                Drive::angular_steering(a, b, axis, MAX_MOTOR_ANGLE, bodies)
            } else {
                Drive::rotation(a, b, axis, 0., None, bodies)
            }
            .ok_or(RoboSimianError::Assembly)?;
            let (Some(limb), Some(motor)) = (joint.limb, motor_index(joint.name)) else {
                return Err(RoboSimianError::Assembly);
            };
            drives[limb as usize][motor] = rows.len();
            motor_frames[limb as usize][motor] = MotorFrames {
                bodies: (a, b),
                first: bodies[a].frame().inverse() * frame,
                second: bodies[b].frame().inverse() * frame,
            };
            assembled.push(drive);
            rows.push(SystemJoint::Drive(drive));
        }
        system.joints = rows;
        Ok(RoboSimian {
            has_sled,
            wheel_mode,
            parts,
            names,
            joints,
            system,
            drives,
            assembled,
            stepped: false,
            applied: [[0.; 8]; 4],
            friction: (0.8, 0.8),
            motor_frames,
            motor_turns: [[0.; 8]; 4],
            setpoints: [[Setpoint::default(); 8]; 4],
            wheel_angles: [0.; 4],
            driver: None,
            compiled_quirks: false,
            written: vec![0.; MOTORS],
        })
    }

    /// `SetFixed` on the chassis body, as the `is_fixed` argument of the
    /// constructor does.
    pub fn set_chassis_fixed(&mut self, fixed: bool) {
        if let Some(body) = self.system.body_mut(0) {
            body.fixed = fixed;
        }
    }

    /// `RoboSimian::Translate(shift)`: moves every body of the robot by
    /// `shift` in m (`SetPos` on the chassis, the sled and the limb links),
    /// keeping orientations and velocities. [`Self::parts`] and
    /// [`Self::joints`] keep the assembly pose. Rejects a shift that is not
    /// finite or that makes a position overflow, and changes nothing.
    pub fn translate(&mut self, shift: Vec3) -> bool {
        let bodies = self.system.bodies();
        if !shift.is_finite() || !bodies.iter().all(|b| (b.position + shift).is_finite()) {
            return false;
        }
        for i in 0..bodies.len() {
            if let Some(body) = self.system.body_mut(i) {
                body.position += shift;
            }
        }
        true
    }

    /// Gravity of the system in m/s^2, (0, 0, -9.81) by default. Rejects a
    /// vector that is not finite and changes nothing.
    pub fn set_gravity(&mut self, gravity: Vec3) -> bool {
        gravity.is_finite() && {
            self.system.gravity = gravity;
            true
        }
    }

    /// The rigid-body system of the robot: bodies in creation order, each
    /// weld as a revolute lock with a held rotation row, each motor as a
    /// revolute lock with a drive row. The
    /// solve of the drive rows has no iteration limit, so the converged
    /// result of the C++ iterative solver is the reference.
    pub fn system(&self) -> &System {
        &self.system
    }

    /// Simulation time in seconds.
    pub fn time(&self) -> f64 {
        self.system.time()
    }

    /// `RoboSimian::DoStepDynamics(step)`: [`Self::update_actuation`] at the
    /// current time when a driver is attached, then the motor functions on
    /// the drives, then one step of `step` seconds. An angle motor takes
    /// the setpoint value as its angle and the backward difference as its
    /// rate; a speed motor takes the value as its speed. Rejects a step that
    /// is not positive and finite, an angle beyond [`MAX_MOTOR_ANGLE`] or a
    /// failed solve, and keeps the state.
    pub fn step(&mut self, step: f64) -> Result<(), RoboSimianError> {
        if !(step.is_finite() && step > 0.) {
            return Err(RoboSimianError::Step);
        }
        let next = self.actuate(self.time(), step)?;
        let setpoints = next.as_ref().map_or(self.setpoints, |n| n.setpoints);
        let mut system = self.system.clone();
        for (limb, drives) in self.drives.iter().enumerate() {
            for (motor, &index) in drives.iter().enumerate() {
                let [value, rate, _] = setpoints[limb][motor].sample(0.).unwrap_or_default();
                let mut drive = self.assembled[8 * limb + motor];
                let accepted = if motor == 7 && self.wheel_mode == ActuationMode::Speed {
                    // The speed motor turns frame 2 at f about frame 1 Z in the
                    // opposite sense of the drive, as the angle motor does.
                    drive.set_speed(-value)
                } else {
                    // ChLinkMotorRotationAngle turns frame 1 by -f about Z, so the
                    // joint angle is the negated motor function. The drive corrects
                    // toward the input of its last step, as the residual of the last
                    // Update holds the setpoint of that time (the first step updates
                    // afresh), and its rate is the backward difference of the input.
                    // The drive is rebuilt every step, so give it that history: the
                    // held input one step back, then the input that has the rate of
                    // the current setpoint.
                    let held = if self.stepped {
                        self.applied[limb][motor]
                    } else {
                        value
                    };
                    let input = -held / MAX_MOTOR_ANGLE;
                    let after = input - rate * step / MAX_MOTOR_ANGLE;
                    drive.set_stale_residual(true) && drive.set_steering(input) && {
                        drive.advance_target(step);
                        drive.set_steering(after)
                    }
                };
                if !accepted {
                    return Err(RoboSimianError::Actuation);
                }
                system.joints[index] = SystemJoint::Drive(drive);
            }
        }
        system.step(step).map_err(|_| RoboSimianError::Step)?;
        let mut turns = self.motor_turns;
        for (limb, angles) in turns.iter_mut().enumerate() {
            for (motor, angle) in angles.iter_mut().enumerate() {
                let rotation = self
                    .relative_motor_frame(&system, limb, motor)
                    .ok_or(RoboSimianError::Step)?;
                *angle = unwrap_turns(*angle, rotation.rotation_vector().map_or(0., |r| r.z));
            }
        }
        self.system = system;
        self.motor_turns = turns;
        self.stepped = true;
        self.applied = setpoints.map(|limb| limb.map(|p| p.sample(0.).unwrap_or_default()[0]));
        if let Some(next) = next {
            self.commit(next);
        }
        Ok(())
    }

    // Rotation of the motor frame on body 1 relative to the frame on body 2
    // (`aframe12` of `ChLinkMotorRotation::Update`).
    fn relative_motor_frame(&self, system: &System, limb: usize, motor: usize) -> Option<Quat> {
        let m = self.motor_frames.get(limb)?.get(motor)?;
        let bodies = system.bodies();
        let q1 = bodies.get(m.bodies.0)?.frame().rotation * m.first.rotation;
        let q2 = bodies.get(m.bodies.1)?.frame().rotation * m.second.rotation;
        let q = q2.conjugate() * q1;
        q.is_finite().then_some(q)
    }

    /// `RS_Limb::GetMotorAngles`: `ChLinkMotorRotation::GetMotorAngle` of the
    /// eight motors of `limb` in rad, the rotation of the joint frame on the
    /// parent body relative to the frame on the child body about the joint
    /// axis, counted over whole turns since the start. It is zero at
    /// assembly and is updated at the end of each step, as the C++ `Update`
    /// does; it follows the negated motor function.
    pub fn motor_angles(&self, limb: Limb) -> [f64; 8] {
        self.motor_turns[limb as usize]
    }

    /// `RS_Limb::GetMotorOmegas`: `ChLinkMotorRotation::GetMotorAngleDt` of
    /// the eight motors of `limb` in rad/s, the angular velocity of the
    /// parent body relative to the child body about the Z axis of the joint
    /// frame on the parent. `None` when a body state is not finite.
    pub fn motor_omegas(&self, limb: Limb) -> Option<[f64; 8]> {
        let bodies = self.system.bodies();
        let mut out = [0.; 8];
        for (motor, omega) in out.iter_mut().enumerate() {
            let m = self.motor_frames[limb as usize][motor];
            let (a, b) = m.bodies;
            let spin = |i: usize| {
                bodies.get(i).map(|body| {
                    if body.fixed {
                        Vec3::ZERO
                    } else {
                        body.angular_velocity
                    }
                })
            };
            let q1 = bodies.get(a)?.frame().rotation * m.first.rotation;
            *omega = q1.conjugate().rotate(spin(a)? - spin(b)?).z;
            if !omega.is_finite() {
                return None;
            }
        }
        Some(out)
    }

    /// `SetFrictionCoefficients(sled_friction, wheel_friction)`, 0.8 and
    /// 0.8 by default. Rejects a value that is negative or not finite and
    /// changes nothing.
    pub fn set_friction_coefficients(&mut self, sled: f32, wheel: f32) -> bool {
        let valid = |v: f32| v.is_finite() && v >= 0.;
        (valid(sled) && valid(wheel)) && {
            self.friction = (sled, wheel);
            true
        }
    }

    /// `ContactMaterial::OnAddContact`, the composite material override
    /// that the C++ registers on an NSC system: for a contact of the bodies
    /// `a` and `b` (indices in creation order, `None` for a body outside the
    /// robot), a contact with the sled takes the sled friction as static and
    /// sliding friction, else a contact with a wheel takes the wheel
    /// friction; both set cohesion, restitution and normal compliance to
    /// zero and keep the other fields. Returns true when the material
    /// changed.
    ///
    /// Without a sled the C++ dereferences the missing sled body on every
    /// contact (`RoboSimian.cpp:345`) and crashes; here the wheel rule
    /// still applies.
    pub fn override_contact(
        &self,
        a: Option<usize>,
        b: Option<usize>,
        material: &mut NscComposite,
    ) -> bool {
        let involves = |body: usize| a == Some(body) || b == Some(body);
        let friction = if self.has_sled && involves(1) {
            self.friction.0
        } else if Limb::ALL
            .iter()
            .any(|&limb| involves(self.wheel_body(limb)))
        {
            self.friction.1
        } else {
            return false;
        };
        material.static_friction = friction;
        material.sliding_friction = friction;
        material.cohesion = 0.;
        material.restitution = 0.;
        material.compliance = 0.;
        true
    }

    /// `SetDriver`: attaches a driver of [`MOTORS`] motors, eight per limb in
    /// `LimbID` order. Rejects a driver of another size and keeps the
    /// previous one.
    pub fn set_driver(&mut self, driver: RobotActuation) -> Result<(), RoboSimianError> {
        if driver.motors() != MOTORS {
            return Err(RoboSimianError::Actuation);
        }
        self.written = driver.actuation().to_vec();
        self.driver = Some(driver);
        Ok(())
    }

    /// Selects the compiled C++ wheel actuation in angle mode (false by
    /// default). `RoboSimian::DoStepDynamics` writes the integrated wheel
    /// angles into the actuation vector of the driver itself
    /// (`RoboSimian.cpp:591`). On an `Update` call that returns before it
    /// interpolates (the change from `Start` to `Cycle`, a restart of the
    /// cycle table, every call after the end of a cycle table that does not
    /// repeat, and every call in driving mode after `Hold`), the vector still
    /// holds those angles, and the next integration adds the last angle times
    /// the step instead of the wheel speed. By default the wheel speed of the
    /// latest table values is integrated. The quirk reproduces all four
    /// cases; driving mode is read from the driver, whether it was set before
    /// or after [`Self::set_driver`].
    pub fn set_compiled_quirks(&mut self, quirks: bool) {
        self.compiled_quirks = quirks;
    }

    /// The attached driver.
    pub fn driver(&self) -> Option<&RobotActuation> {
        self.driver.as_ref()
    }

    /// `ChRobotActuation::SetPhase` on the attached driver. Returns false
    /// without a driver.
    pub fn set_phase(&mut self, phase: Phase) -> bool {
        self.driver.as_mut().map(|d| d.set_phase(phase)).is_some()
    }

    /// `ChRobotActuation::SetDrivingMode` on the attached driver: in driving
    /// mode the tables no longer change the actuations after `Hold`.
    /// Returns false without a driver.
    pub fn set_driving_mode(&mut self, driven: bool) -> bool {
        let Some(driver) = self.driver.as_mut() else {
            return false;
        };
        driver.set_driving_mode(driven);
        true
    }

    /// `ChRobotActuation::SetActuation` on the attached driver, eight values
    /// per limb in `LimbID` order. Rejects a missing driver, a wrong length
    /// or a value that is not finite and changes nothing.
    pub fn set_actuation(&mut self, values: &[f64]) -> Result<(), RoboSimianError> {
        let driver = self.driver.as_mut().ok_or(RoboSimianError::Actuation)?;
        driver
            .set_actuation(values)
            .map_err(|_| RoboSimianError::Actuation)?;
        self.written = values.to_vec();
        Ok(())
    }

    /// `RS_Limb::Activate(motor_name, time, val)`: sets the motor function of
    /// motor `motor` (0 to 7 for `joint1` to `joint8`) of `limb` to `-val`
    /// at `time` (`ChFunctionSetpoint::SetSetpoint`). Rejects an unknown
    /// motor, a value or time that is not finite and changes nothing.
    pub fn activate(
        &mut self,
        limb: Limb,
        motor: usize,
        time: f64,
        value: f64,
    ) -> Result<(), RoboSimianError> {
        let point = self.setpoints[limb as usize]
            .get_mut(motor)
            .ok_or(RoboSimianError::Actuation)?;
        let mut next = *point;
        if !next.set(-value, time) {
            return Err(RoboSimianError::Actuation);
        }
        *point = next;
        Ok(())
    }

    /// `RS_Limb::Activate(time, vals)`: [`Self::activate`] for the eight
    /// motors of `limb`. Rejects the call as a whole and changes nothing when
    /// one value fails.
    pub fn activate_limb(
        &mut self,
        limb: Limb,
        time: f64,
        values: &[f64; 8],
    ) -> Result<(), RoboSimianError> {
        let mut next = self.setpoints[limb as usize];
        for (point, value) in next.iter_mut().zip(values) {
            if !point.set(-value, time) {
                return Err(RoboSimianError::Actuation);
            }
        }
        self.setpoints[limb as usize] = next;
        Ok(())
    }

    /// `RS_Limb::GetMotorActuations`: value and first derivative of the motor
    /// function of each motor of `limb`, in rad and rad/s for an angle motor
    /// and rad/s and rad/s^2 for a speed motor.
    pub fn motor_actuations(&self, limb: Limb) -> [[f64; 2]; 8] {
        self.setpoints[limb as usize].map(|p| {
            let [value, rate, _] = p.sample(0.).unwrap_or_default();
            [value, rate]
        })
    }

    /// Value, first and second derivative of every motor function, eight per
    /// limb in `LimbID` order.
    pub fn motor_functions(&self) -> [[f64; 3]; MOTORS] {
        std::array::from_fn(|i| self.setpoints[i / 8][i % 8].sample(0.).unwrap_or_default())
    }

    /// The driver part of `RoboSimian::DoStepDynamics(step)` at `time`, the
    /// time before the step: `Update` of the driver, then in angle mode the
    /// wheel speeds of the tables (every eighth actuation) integrated into
    /// wheel angles, `angle += speed * step`, then the actuations of the four
    /// limbs. Returns the phase change of the driver. Without a driver
    /// nothing changes and the result is `None`. Rejects a time that is not
    /// finite, a step that is not positive and finite or an actuation that
    /// is not finite, and changes nothing.
    ///
    /// The C++ keeps the wheel angles in a function-static array that every
    /// robot shares and never resets (`RoboSimian.cpp:576`); here each robot
    /// has its own angles, starting at zero.
    pub fn update_actuation(
        &mut self,
        time: f64,
        step: f64,
    ) -> Result<Option<(Phase, Phase)>, RoboSimianError> {
        if !(time.is_finite() && step.is_finite() && step > 0.) {
            return Err(RoboSimianError::Actuation);
        }
        let Some(next) = self.actuate(time, step)? else {
            return Ok(None);
        };
        let change = next.change;
        self.commit(next);
        Ok(change)
    }

    // The driver update of `update_actuation` on a copy of the driver.
    fn actuate(&self, time: f64, step: f64) -> Result<Option<Actuated>, RoboSimianError> {
        let Some(driver) = self.driver.as_ref() else {
            return Ok(None);
        };
        let mut driver = driver.clone();
        let phase = driver.phase();
        let change = driver
            .update(time)
            .map_err(|_| RoboSimianError::Actuation)?;
        let returned_early = !matches!(phase, Phase::Pose | Phase::Hold)
            && (driver.driving_mode()
                || matches!(change, Some((Phase::Start | Phase::Cycle, Phase::Cycle)))
                || (phase == Phase::Cycle && change.is_none() && driver.table_ended()));
        let mut values: Vec<f64> = if self.compiled_quirks && returned_early {
            self.written.clone()
        } else {
            driver.actuation().to_vec()
        };
        let mut angles = self.wheel_angles;
        if self.wheel_mode == ActuationMode::Angle {
            for (i, angle) in angles.iter_mut().enumerate() {
                let position = *angle + values[8 * i + 7] * step;
                values[8 * i + 7] = position;
                *angle = position;
            }
        }
        let mut setpoints = self.setpoints;
        for (limb, points) in setpoints.iter_mut().enumerate() {
            for (point, value) in points.iter_mut().zip(&values[8 * limb..8 * limb + 8]) {
                if !point.set(-value, time) {
                    return Err(RoboSimianError::Actuation);
                }
            }
        }
        Ok(Some(Actuated {
            driver,
            change,
            setpoints,
            angles,
            values,
        }))
    }

    fn commit(&mut self, next: Actuated) {
        self.setpoints = next.setpoints;
        self.wheel_angles = next.angles;
        self.written = next.values;
        self.driver = Some(next.driver);
    }

    /// True when the robot has the sled.
    pub fn has_sled(&self) -> bool {
        self.has_sled
    }

    /// Wheel motor actuation mode.
    pub fn wheel_mode(&self) -> ActuationMode {
        self.wheel_mode
    }

    /// Mass properties of the bodies in creation order.
    pub fn parts(&self) -> &[PartState] {
        &self.parts
    }

    /// Body names in creation order, as `ChBody::GetName` gives them
    /// (`chassis_body`, `sled_body`, `limb1_link1_body`, ...).
    pub fn part_names(&self) -> &[String] {
        &self.names
    }

    /// Links in C++ creation order.
    pub fn joints(&self) -> &[Joint] {
        &self.joints
    }

    /// Index of the first body of `limb`; its ten bodies follow in
    /// [`LINK_NAMES`] order.
    pub fn limb_first_body(&self, limb: Limb) -> usize {
        1 + usize::from(self.has_sled) + 10 * limb as usize
    }

    /// Index of the wheel body (`link8`) of `limb`.
    pub fn wheel_body(&self, limb: Limb) -> usize {
        self.limb_first_body(limb) + 9
    }

    /// `RS_Limb::GetMass`: the mass of the ten limb bodies in kg (`link0` is
    /// massless).
    pub fn limb_mass(&self, limb: Limb) -> f64 {
        let first = self.limb_first_body(limb);
        self.parts[first..first + 10].iter().map(|p| p.mass).sum()
    }

    /// `RoboSimian::GetMass`: chassis, sled and the four limbs in kg, summed
    /// in the C++ order (chassis, sled, FR, FL, RR, RL). Without a sled the
    /// C++ crashes; here the sled term is left out.
    pub fn mass(&self) -> f64 {
        let sled = if self.has_sled {
            self.parts[1].mass
        } else {
            0.
        };
        self.parts[0].mass
            + sled
            + self.limb_mass(Limb::FrontRight)
            + self.limb_mass(Limb::FrontLeft)
            + self.limb_mass(Limb::RearRight)
            + self.limb_mass(Limb::RearLeft)
    }
}

/// Multi-turn angle of `ChLinkMotorRotation::Update`: the new principal
/// angle `rotation` in rad, taken modulo 2 pi, keeps the whole turns of
/// `last` and moves by one turn when that is nearer to the last angle.
fn unwrap_turns(last: f64, rotation: f64) -> f64 {
    use std::f64::consts::TAU;
    let last_rot = libm_remainder(last, TAU);
    let turns = last - last_rot;
    let new_rot = libm_remainder(rotation, TAU);
    let mut angle = turns + new_rot;
    if (new_rot + TAU - last_rot).abs() < (new_rot - last_rot).abs() {
        angle = turns + new_rot + TAU;
    }
    if (new_rot - TAU - last_rot).abs() < (new_rot - last_rot).abs() {
        angle = turns + new_rot - TAU;
    }
    angle
}

/// IEEE `remainder(x, y)` for a positive `y`: `x - n y` with `n` the
/// integer nearest to `x / y`, ties to even. The truncated remainder is
/// exact, and so is the shift by `y` (Sterbenz).
fn libm_remainder(x: f64, y: f64) -> f64 {
    let r = x % y;
    let half = 0.5 * y;
    let odd = |r: f64| ((x - r) / y).rem_euclid(2.) == 1.;
    if r > half || (r == half && odd(r)) {
        r - y
    } else if r < -half || (r == -half && odd(r)) {
        r + y
    } else {
        r
    }
}

/// `RS_DriverCallback`: distance and time since the last start of the
/// cycle phase. Feed it the phase changes that
/// [`RoboSimian::update_actuation`] returns.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriverCallback {
    /// Chassis X position in m at the start of the current cycle phase.
    pub start_x: f64,
    /// Time in s at the start of the current cycle phase.
    pub start_time: f64,
}

impl DriverCallback {
    /// `OnPhaseChange`: on a change into `Cycle` from another phase, records
    /// the chassis X position `chassis_x` in m and the time `time` in s. A
    /// restart of the cycle table, `(Cycle, Cycle)`, keeps the record.
    pub fn on_phase_change(&mut self, old: Phase, new: Phase, chassis_x: f64, time: f64) {
        if new == Phase::Cycle && old != Phase::Cycle {
            self.start_x = chassis_x;
            self.start_time = time;
        }
    }

    /// `GetDistance`: chassis X travel since the record, in m.
    pub fn distance(&self, chassis_x: f64) -> f64 {
        chassis_x - self.start_x
    }

    /// `GetDuration`: time since the record, in s.
    pub fn duration(&self, time: f64) -> f64 {
        time - self.start_time
    }

    /// `GetAvgSpeed`: distance over duration in m/s. The C++ divides zero by
    /// zero at the moment of the record and returns NaN; here the result is
    /// `None` for a duration that is not positive.
    pub fn average_speed(&self, chassis_x: f64, time: f64) -> Option<f64> {
        let duration = self.duration(time);
        (duration > 0.).then(|| self.distance(chassis_x) / duration)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joint_frame_puts_z_on_the_axis_with_both_branches() {
        let base = Frame::new(Vec3::new(1., 2., 3.), Quat::from_axis_angle(Vec3::Z, 0.3));
        for axis in [Vec3::X, -Vec3::Y, Vec3::Z] {
            let f = joint_frame(base, axis).unwrap();
            let z = f.rotation.rotate(Vec3::Z);
            assert!((z - base.rotation.rotate(axis)).norm() < 1e-15);
        }
        // |x| > 0.5 keeps Y, otherwise X.
        let f = joint_frame(Frame::IDENTITY, Vec3::X).unwrap();
        assert!((f.rotation.rotate(Vec3::Y) - Vec3::Y).norm() < 1e-15);
        let f = joint_frame(Frame::IDENTITY, -Vec3::Y).unwrap();
        assert!((f.rotation.rotate(Vec3::X) - Vec3::X).norm() < 1e-15);
        assert!(joint_frame(Frame::IDENTITY, Vec3::ZERO).is_none());
    }

    #[test]
    fn motor_angles_count_whole_turns_as_chrono_motor_rotation_does() {
        use std::f64::consts::{PI, TAU};
        // IEEE remainder: nearest multiple, ties to even.
        assert_eq!(libm_remainder(3.5 * TAU, TAU), -0.5 * TAU);
        assert_eq!(libm_remainder(2.5 * TAU, TAU), 0.5 * TAU);
        assert_eq!(libm_remainder(-0.75 * TAU, TAU), 0.25 * TAU);
        assert_eq!(libm_remainder(0.25, TAU), 0.25);
        // Crossing +pi keeps counting instead of jumping to -pi, both ways.
        let past = unwrap_turns(PI - 0.1, -PI + 0.1);
        assert!((past - (PI + 0.1)).abs() < 1e-15, "{past}");
        let back = unwrap_turns(past, PI - 0.1);
        assert!((back - (PI - 0.1)).abs() < 1e-15, "{back}");
        let turns = unwrap_turns(3. * TAU + 0.2, 0.3);
        assert!((turns - (3. * TAU + 0.3)).abs() < 1e-14, "{turns}");
        let below = unwrap_turns(-PI + 0.05, PI - 0.05);
        assert!((below - (-PI - 0.05)).abs() < 1e-15, "{below}");
    }

    #[test]
    fn rejects_a_pose_that_is_not_finite() {
        let bad = RoboSimian::new(
            Vec3::new(f64::NAN, 0., 0.),
            Quat::IDENTITY,
            true,
            ActuationMode::Speed,
        );
        assert_eq!(bad.unwrap_err(), RoboSimianError::Pose);
        let zero = RoboSimian::new(
            Vec3::ZERO,
            Quat::new(0., 0., 0., 0.),
            true,
            ActuationMode::Speed,
        );
        assert_eq!(zero.unwrap_err(), RoboSimianError::Pose);
    }

    #[test]
    fn counts_bodies_and_joints() {
        let r = RoboSimian::new(Vec3::ZERO, Quat::IDENTITY, false, ActuationMode::Angle).unwrap();
        assert_eq!(r.parts().len(), 41);
        assert_eq!(r.joints().len(), 40);
        assert!(r.joints().iter().all(|j| j.kind != JointKind::SpeedMotor));
        assert_eq!(r.wheel_body(Limb::FrontLeft), 40);
        let total = 46.658335
            + 4. * (3. * 0.428770 + 3. * 4.078540 + 0.253735 + 0.195418 + 3.1775 + 1.499326);
        assert!((r.mass() - total).abs() < 1e-12);
    }
}
