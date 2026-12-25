//! Industrial robots on a rigid-body system: `IndustrialRobot` with the
//! procedural `IndustrialRobot6dof` and `IndustrialRobotSCARA` and the models of
//! imported CAD bodies, `IndustrialRobot6dofCAD` and `IndustrialRobotSCARA_CAD`
//! (`src/chrono_models/robot/industrial`).
//!
//! The robot owns its [`System`], which may hold other bodies already. Each joint
//! has a passive link (`CreatePassiveLinks`), which stays, and a motor with one row,
//! which [`IndustrialRobot::set_motors_disabled`] switches off. The rotation motors
//! are `ChLinkMotorRotationAngle` with the FREE spindle, the travel motor of the
//! SCARA is a `ChLinkMotorLinearPosition` with the FREE guide, and each follows a
//! `ChFunctionSetpoint`. Units are meters, kilograms, seconds and radians.
//!
//! [`crate::industrial_arm::IndustrialArm`] and [`crate::scara_model::ScaraModel`]
//! give the geometry here and the closed-form statics and dynamics of the arms.
//!
//! The compiled SCARA cannot move its screw. `SetupLinks` turns the travel motor by
//! `Q_ROTATE_X_TO_Z`, so its axis is the horizontal -X of the joint
//! (`IndustrialRobotSCARA.cpp:173`), and the passive revolute and prismatic links act
//! on the screw together and lock all six freedoms. Setpoints 3 and 4 then
//! contradict the links, and the result depends on the solver. Here the motor
//! travels along the joint axis and one passive cylindrical link leaves both
//! freedoms. [`IndustrialRobot::set_compiled_quirks`] welds the screw instead.

use super::{
    mate::{mate_rows, MateRow},
    motor::{held_setpoint, AngleDrive, MotorGauge},
    shapes::{PartShape, ShapeForm},
};
use crate::{
    basis::Basis3,
    color::Color,
    constrained_hht::{AssemblyExit, AssemblySettings},
    dense::Cholesky,
    drive::Drive,
    industrial_arm::IndustrialArm,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    rotation_spline::from_rot_vec,
    scara_model::ScaraModel,
    setpoint::Setpoint,
    shaft::MotorFunction,
};
use std::f64::consts::{FRAC_1_SQRT_2, TAU};
use std::fmt;

/// Largest number of iterations of [`IndustrialRobot::set_pose_tcp`].
pub const MAX_ASSEMBLY_ITERATIONS: usize = 256;

/// Rows x, y, z, rx, ry of a revolute link.
const REVOLUTE: [bool; 6] = [true, true, true, true, true, false];
/// Rows of a cylindrical link: turn about Z and travel along Z stay free.
const CYLINDRICAL: [bool; 6] = [true, true, false, true, true, false];
/// Rows of `ChLinkMateFix`.
const FIX: [bool; 6] = [true; 6];

/// Q_ROTATE_Z_TO_Y, by which the SCARA model turns its base frame.
const Z_TO_Y: Quat = Quat::new(FRAC_1_SQRT_2, -FRAC_1_SQRT_2, 0., 0.);

/// Q_ROTATE_X_TO_Z, by which the compiled SCARA turns its travel motor.
const X_TO_Z: Quat = Quat::new(FRAC_1_SQRT_2, 0., -FRAC_1_SQRT_2, 0.);

/// Kind of robot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Architecture {
    /// `IndustrialRobot6dof`: six revolute joints.
    SixAxis,
    /// `IndustrialRobotSCARA`: three revolute joints and one travel.
    Scara,
}

impl Architecture {
    /// Roles of the bodies from the base to the end effector.
    pub fn body_roles(self) -> &'static [&'static str] {
        match self {
            Architecture::SixAxis => &[
                "base",
                "shoulder",
                "biceps",
                "elbow",
                "forearm",
                "wrist",
                "end_effector",
            ],
            Architecture::Scara => &["base", "biceps", "forearm", "screw", "end_effector"],
        }
    }

    /// Roles of the markers in the order of `GetMarkers`, the tool center point last.
    pub fn marker_roles(self) -> &'static [&'static str] {
        match self {
            Architecture::SixAxis => &[
                "base_shoulder",
                "shoulder_biceps",
                "biceps_elbow",
                "elbow_forearm",
                "forearm_wrist",
                "wrist_end_effector",
                "TCP",
            ],
            Architecture::Scara => &[
                "ground_base",
                "base_biceps",
                "biceps_forearm",
                "forearm_screw",
                "TCP",
            ],
        }
    }

    /// Roles of the motors in the order of `GetMotors`.
    pub fn motor_roles(self) -> &'static [&'static str] {
        match self {
            Architecture::SixAxis => &self.marker_roles()[..6],
            Architecture::Scara => &[
                "base_biceps",
                "biceps_forearm",
                "forearm_screw_rot",
                "forearm_screw_transl",
            ],
        }
    }

    /// Body that carries marker `index`, as a place in [`Self::body_roles`].
    fn marker_body(self, index: usize) -> usize {
        match self {
            Architecture::SixAxis => index,
            Architecture::Scara => index.saturating_sub(usize::from(index < 4)),
        }
    }

    /// Default body names of the CAD constructors.
    pub fn cad_body_names(self) -> &'static [&'static str] {
        self.body_roles()
    }
}

/// Reason a call on the robot fails. The robot is unchanged then.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum IndustrialRobotError {
    /// A length, frame, number of values or value is not valid.
    Input,
    /// The system has no body or marker of this name.
    NotFound(String),
    /// A body index is unknown, or the body belongs to the robot.
    Body,
    /// A body is attached already, or another one than the given.
    Attachment,
    /// The assembly iteration met dependent rows, or the target needs a tilt that the
    /// arm does not have.
    Unreachable,
    /// The step is not positive and finite, or the solve failed.
    Step,
}

impl fmt::Display for IndustrialRobotError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            IndustrialRobotError::Input => f.write_str("invalid input"),
            IndustrialRobotError::NotFound(name) => write!(f, "{name} not found in the system"),
            IndustrialRobotError::Body => f.write_str("invalid body"),
            IndustrialRobotError::Attachment => f.write_str("wrong attached body"),
            IndustrialRobotError::Unreachable => f.write_str("unreachable tool frame"),
            IndustrialRobotError::Step => f.write_str("the step failed"),
        }
    }
}

impl std::error::Error for IndustrialRobotError {}

type Outcome<T> = Result<T, IndustrialRobotError>;

/// A named frame on a body, `ChMarker`.
#[derive(Clone, Debug, PartialEq)]
pub struct RobotMarker {
    /// Name in the system.
    pub name: String,
    /// Index of the body that carries the marker.
    pub body: usize,
    /// Frame in the center of mass frame of the body.
    pub local: Frame,
}

/// A marker of an imported CAD assembly, with its world frame.
#[derive(Clone, Debug, PartialEq)]
pub struct CadMarker {
    /// `MARKER_1` to `MARKER_6` of a six-axis robot, `MARKER_0` to `MARKER_3` of a SCARA, or `MARKER_TCP`.
    pub name: String,
    /// World frame in the assembly pose.
    pub frame: Frame,
}

/// State of the motors in joint order: radians for a rotation, meters for the travel.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotorsState {
    /// `GetMotorsPos`: angles counted over whole turns, and the travel.
    pub position: Vec<f64>,
    /// `GetMotorsPosDt`.
    pub velocity: Vec<f64>,
    /// `GetMotorsPosDt2`.
    pub acceleration: Vec<f64>,
    /// `GetMotorsForce`: torques in N m and the travel force in N on the outer body, from
    /// the last step. Zero for a disabled motor.
    pub force: Vec<f64>,
}

/// Drive of a motor.
#[derive(Clone, Debug)]
enum MotorDrive {
    Angle(Box<AngleDrive>),
    Travel(Box<Drive>),
    /// The compiled motors of the welded screw.
    Held,
}

#[derive(Clone, Debug)]
struct Motor {
    gauge: MotorGauge,
    drive: MotorDrive,
    /// Index of the row in the joints of the system.
    row: usize,
    setpoint: Setpoint,
    /// Setpoint at the last update of the system, toward which the next step corrects.
    held: Option<f64>,
    /// `GetMotorTorque` or `GetMotorForce` of the last step.
    force: f64,
    /// The same as compiled, which a disabled motor keeps.
    compiled_force: f64,
}

impl Motor {
    /// The motor row of the next step.
    fn joint(&self, disabled: bool, time: f64) -> Option<Joint> {
        let (a, b) = self.gauge.bodies;
        let [value, rate, _] = self.setpoint.sample(time)?;
        let held = self.held.unwrap_or(value);
        let drive = match &self.drive {
            _ if disabled => return Some(Joint::detached(a, b)),
            MotorDrive::Held => return Some(Joint::detached(a, b)),
            MotorDrive::Angle(drive) => drive.command(held, rate, time)?,
            MotorDrive::Travel(drive) => {
                let mut drive = **drive;
                drive
                    .set_setpoint(held_setpoint(held, rate, time))
                    .then_some(drive)?
            }
        };
        Some(Joint::Drive(drive))
    }

    fn position(&self, bodies: &[Body]) -> Option<f64> {
        if self.gauge.travel {
            Some(self.gauge.relative_motion(bodies)?.frame.position.z)
        } else {
            self.gauge.counted(bodies)
        }
    }
}

/// A passive link of the robot, for the assembly iteration.
#[derive(Clone, Copy, Debug)]
struct Link {
    bodies: [usize; 2],
    local: [Frame; 2],
    mask: [bool; 6],
}

#[derive(Clone, Copy, Debug)]
struct Attachment {
    body: usize,
    joint: usize,
    link: Link,
}

/// A six-axis or SCARA robot on a rigid-body system.
#[derive(Clone, Debug)]
pub struct IndustrialRobot {
    architecture: Architecture,
    system: System,
    /// Body indices in the order of [`Architecture::body_roles`].
    bodies: Vec<usize>,
    ground: Option<usize>,
    cad: bool,
    markers: Vec<RobotMarker>,
    motors: Vec<Motor>,
    links: Vec<Link>,
    /// Joint index of the link that holds the screw of a SCARA.
    screw: Option<usize>,
    lengths: Vec<f64>,
    base_frame: Frame,
    /// World points of the assembly pose that the schematic shapes connect.
    points: Vec<Vec3>,
    /// Center of mass frames of `bodies` in the assembly pose.
    rest: Vec<Frame>,
    /// Pose of the present base relative to the one of the assembly.
    moved: Frame,
    shapes: Vec<PartShape>,
    disabled: bool,
    attached: Option<Attachment>,
    encoder: Vec<f64>,
    encoder_previous: Vec<f64>,
    compiled_quirks: bool,
}

fn valid_frame(frame: Frame) -> bool {
    frame.position.is_finite()
        && frame.rotation.is_finite()
        && (frame.rotation.norm() - 1.).abs() <= 1e-10
}

impl IndustrialRobot {
    /// `IndustrialRobot6dof()`, `IndustrialRobotSCARA()` and the default constructors of the
    /// CAD classes: a robot without bodies, markers and motors, with zero lengths, on an
    /// empty system. The compiled object cannot be set up later, and most of its functions
    /// dereference null pointers.
    pub fn empty(architecture: Architecture) -> IndustrialRobot {
        let lengths = match architecture {
            Architecture::SixAxis => vec![0.; 4],
            Architecture::Scara => vec![0.; 5],
        };
        let system = System::new(Vec3::ZERO);
        IndustrialRobot::bare(architecture, system, Vec::new(), lengths)
    }

    fn bare(
        architecture: Architecture,
        system: System,
        bodies: Vec<usize>,
        lengths: Vec<f64>,
    ) -> IndustrialRobot {
        IndustrialRobot {
            architecture,
            system,
            bodies,
            ground: None,
            cad: false,
            markers: Vec::new(),
            motors: Vec::new(),
            links: Vec::new(),
            screw: None,
            lengths,
            base_frame: Frame::IDENTITY,
            points: Vec::new(),
            rest: Vec::new(),
            moved: Frame::IDENTITY,
            shapes: Vec::new(),
            disabled: false,
            attached: None,
            encoder: Vec::new(),
            encoder_previous: Vec::new(),
            compiled_quirks: false,
        }
    }

    /// `IndustrialRobot6dof`: shoulder height, biceps, forearm and wrist length up to the
    /// tool in m, on `system`, with the base at `base`. Each body has 1 kg and a unit
    /// inertia, and the base is fixed.
    pub fn six_axis(system: System, lengths: [f64; 4], base: Frame) -> Outcome<IndustrialRobot> {
        let arm = IndustrialArm::new(lengths, base).ok_or(IndustrialRobotError::Input)?;
        let frames = arm.kinematics().absolute_frames();
        let state = arm
            .sample([0.; 6], Vec3::ZERO)
            .ok_or(IndustrialRobotError::Input)?;
        let mut centers = vec![frames[0].position];
        centers.extend(state.centers);
        Self::procedural(
            Architecture::SixAxis,
            system,
            &lengths,
            base,
            &centers,
            frames,
            frames.map(|f| f.position).to_vec(),
        )
    }

    /// `IndustrialRobotSCARA`: base height, biceps, forearm, screw and end effector length
    /// in m, on `system`. As compiled, the base frame is turned from Z to Y before use,
    /// and the center of the end effector takes the tool's Y and a zero Z in world axes.
    pub fn scara(system: System, lengths: [f64; 5], base: Frame) -> Outcome<IndustrialRobot> {
        if !valid_frame(base) {
            return Err(IndustrialRobotError::Input);
        }
        let model = ScaraModel::new(lengths, base).ok_or(IndustrialRobotError::Input)?;
        let state = model
            .sample([0.; 4], Vec3::ZERO)
            .ok_or(IndustrialRobotError::Input)?;
        let mut points = state.markers.map(|f| f.position).to_vec();
        // The lower end of the screw.
        points.insert(4, model.kinematic_frames()[3].position);
        Self::procedural(
            Architecture::Scara,
            system,
            &lengths,
            base,
            &state.bodies.map(|f| f.position),
            &state.markers,
            points,
        )
    }

    fn procedural(
        architecture: Architecture,
        mut system: System,
        lengths: &[f64],
        base: Frame,
        centers: &[Vec3],
        markers: &[Frame],
        points: Vec<Vec3>,
    ) -> Outcome<IndustrialRobot> {
        let mut bodies = Vec::with_capacity(centers.len());
        for (role, &center) in architecture.body_roles().iter().zip(centers) {
            let mut body = Body::new(1., center).map_err(|_| IndustrialRobotError::Input)?;
            body.inertia = Vec3::new(1., 1., 1.);
            body.fixed = *role == "base";
            body.set_name(&format!("robot_{role}"));
            bodies.push(system.add_body(body));
        }
        let names = architecture.marker_roles().iter().map(|r| r.to_string());
        let markers: Vec<(String, Frame)> = names.zip(markers.iter().copied()).collect();
        let mut robot = Self::assemble(
            architecture,
            system,
            bodies,
            None,
            &markers,
            lengths.to_vec(),
        )?;
        robot.base_frame = base;
        robot.points = points;
        Ok(robot)
    }

    /// `IndustrialRobot6dofCAD` or `IndustrialRobotSCARA_CAD`: the robot of bodies that
    /// `system` holds already in the assembly pose. `body_names` are the names without the
    /// `-1` of the CAD export, from the base to the end effector; a six-axis robot may
    /// leave out the base and then stands on the body `SLDW_GROUND`. The bodies take
    /// the name `robot<id>_<role>`, and the whole robot is moved by `base`.
    ///
    /// The C++ SCARA dereferences a body or marker that is missing
    /// (`IndustrialRobotSCARA_CAD.cpp:43-93`), and the six-axis robot without a base has a
    /// null base body (`IndustrialRobot6dofCAD.cpp:73`); here a missing name is an error
    /// and the ground is the base.
    pub fn from_cad(
        architecture: Architecture,
        mut system: System,
        cad_markers: &[CadMarker],
        base: Frame,
        id: u32,
        body_names: &[&str],
    ) -> Outcome<IndustrialRobot> {
        let roles = architecture.body_roles();
        let without_base =
            architecture == Architecture::SixAxis && body_names.len() + 1 == roles.len();
        if !valid_frame(base) || !(without_base || body_names.len() == roles.len()) {
            return Err(IndustrialRobotError::Input);
        }
        let find = |name: &str| {
            system
                .search_body(name)
                .ok_or_else(|| IndustrialRobotError::NotFound(name.to_string()))
        };
        let ground = find("SLDW_GROUND")?;
        let mut bodies = if without_base {
            vec![ground]
        } else {
            Vec::new()
        };
        for name in body_names {
            bodies.push(find(&format!("{name}-1"))?);
        }
        let distinct = (0..bodies.len()).all(|i| !bodies[..i].contains(&bodies[i]));
        if !distinct || (!without_base && bodies.contains(&ground)) {
            return Err(IndustrialRobotError::Body);
        }
        let first = usize::from(architecture == Architecture::SixAxis);
        let mut markers = Vec::with_capacity(roles.len());
        for i in 0..architecture.marker_roles().len() {
            let name = if i + 1 == architecture.marker_roles().len() {
                "MARKER_TCP".to_string()
            } else {
                format!("MARKER_{}", i + first)
            };
            let marker = cad_markers
                .iter()
                .find(|m| m.name == name)
                .ok_or_else(|| IndustrialRobotError::NotFound(name.clone()))?;
            if !valid_frame(marker.frame) {
                return Err(IndustrialRobotError::Input);
            }
            markers.push((format!("robot{id}_{name}"), marker.frame));
        }
        let mut named = vec![(ground, "ground")];
        named.extend(bodies.iter().copied().zip(roles.iter().copied()));
        for (body, role) in named {
            // Without a base the ground keeps its own name.
            if role == "base" && without_base {
                continue;
            }
            if let Some(body) = system.body_mut(body) {
                body.set_name(&format!("robot{id}_{role}"));
            }
        }
        if architecture == Architecture::SixAxis {
            if let Some(body) = system.body_mut(ground) {
                body.fixed = true;
                // Negligible in the mass of the robot.
                body.set_mass(1e-10);
            }
        }
        let p = |i: usize| markers[i].1.position;
        let lengths = match architecture {
            Architecture::SixAxis => [(0, 1), (1, 2), (2, 4), (4, 6)]
                .map(|(a, b)| (p(b) - p(a)).norm())
                .to_vec(),
            Architecture::Scara => vec![
                (p(1) - p(0)).z,
                (p(2) - p(1)).x,
                (p(3) - p(2)).x,
                (p(4) - p(3)).z,
                (p(4) - p(3)).x,
            ],
        };
        let mut robot = Self::assemble(
            architecture,
            system,
            bodies,
            Some(ground),
            &markers,
            lengths,
        )?;
        robot.set_base_frame(base)?;
        Ok(robot)
    }

    /// `SetupMarkers`, `SetupLinks` and `CreatePassiveLinks` at the present poses.
    fn assemble(
        architecture: Architecture,
        mut system: System,
        bodies: Vec<usize>,
        ground: Option<usize>,
        frames: &[(String, Frame)],
        lengths: Vec<f64>,
    ) -> Outcome<IndustrialRobot> {
        use IndustrialRobotError::Input;
        if system.nsc().is_none() && system.smc().is_none() && !system.set_nsc(Some(Nsc::default()))
        {
            return Err(Input);
        }
        system.joint_solver = Solver::BarzilaiBorwein;
        let pose = |i: usize| system.bodies()[bodies[i]].frame();
        let rest: Vec<Frame> = (0..bodies.len()).map(pose).collect();
        let markers: Vec<RobotMarker> = frames
            .iter()
            .enumerate()
            .map(|(i, (name, frame))| {
                let on = architecture.marker_body(i);
                RobotMarker {
                    name: name.clone(),
                    body: bodies[on],
                    local: rest[on].inverse() * *frame,
                }
            })
            .collect();
        // Outer body, inner body, frame and kind of each motor.
        let specs: Vec<(usize, Frame, bool)> = match architecture {
            Architecture::SixAxis => (0..6).map(|i| (i, frames[i].1, false)).collect(),
            Architecture::Scara => vec![
                (0, frames[1].1, false),
                (1, frames[2].1, false),
                (2, frames[3].1, false),
                (2, frames[3].1, true),
            ],
        };
        let mut motors = Vec::with_capacity(specs.len());
        let mut links = Vec::new();
        let mut joints = Vec::new();
        let mut screw = None;
        let first = system.joints.len();
        for (inner, frame, travel) in specs {
            let (a, b) = (bodies[inner + 1], bodies[inner]);
            let world = system.bodies();
            let axis = frame.rotation.rotate(Vec3::Z);
            let mut gauge = MotorGauge::new(a, b, frame, world).ok_or(Input)?;
            gauge.travel = travel;
            let drive = if travel {
                let law = MotorFunction::Setpoint(Default::default());
                let recovery = Nsc::default().max_recovery_speed;
                Drive::linear_position(b, a, frame.position, axis, law, recovery, world)
                    .map(|d| MotorDrive::Travel(Box::new(d)))
            } else {
                AngleDrive::new(a, b, axis, world).map(|d| MotorDrive::Angle(Box::new(d)))
            };
            let motor = Motor {
                gauge,
                drive: drive.ok_or(Input)?,
                row: first + joints.len(),
                setpoint: Setpoint::default(),
                held: None,
                force: 0.,
                compiled_force: 0.,
            };
            joints.push(motor.joint(false, 0.).ok_or(Input)?);
            // One passive link holds the screw for both of its motors.
            if !travel {
                let mask = if architecture == Architecture::Scara && inner == 2 {
                    screw = Some(first + joints.len());
                    CYLINDRICAL
                } else {
                    REVOLUTE
                };
                let link = Link {
                    bodies: [a, b],
                    local: [gauge.first, gauge.second],
                    mask,
                };
                joints.push(link.joint(world).ok_or(Input)?);
                links.push(link);
            }
            motors.push(motor);
        }
        if architecture == Architecture::Scara {
            // The end effector is fixed to the screw.
            let [a, b] = [bodies[4], bodies[3]];
            let frame = if ground.is_some() {
                rest[4]
            } else {
                frames[4].1
            };
            let link = Link {
                bodies: [a, b],
                local: [rest[4].inverse() * frame, rest[3].inverse() * frame],
                mask: FIX,
            };
            joints.push(link.joint(system.bodies()).ok_or(Input)?);
            links.push(link);
        }
        system.joints.extend(joints);
        let count = motors.len();
        let robot = IndustrialRobot::bare(architecture, system, bodies, lengths);
        Ok(IndustrialRobot {
            ground,
            cad: ground.is_some(),
            markers,
            motors,
            links,
            screw,
            rest,
            encoder: vec![0.; count],
            encoder_previous: vec![0.; count],
            ..robot
        })
    }
}

impl Link {
    /// The link as a joint of the system, between the frames at the present poses.
    fn joint(&self, bodies: &[Body]) -> Option<Joint> {
        let [a, b] = self.bodies;
        let frame_a = bodies.get(a)?.frame() * self.local[0];
        let frame_b = bodies.get(b)?.frame() * self.local[1];
        Joint::mate(a, b, frame_a, frame_b, self.mask, bodies)
    }
}

/// Reads and settings.
impl IndustrialRobot {
    /// The kind of robot.
    pub fn architecture(&self) -> Architecture {
        self.architecture
    }

    /// `GetSystem`: the system of the robot, with every body and link.
    pub fn system(&self) -> &System {
        &self.system
    }

    /// Adds a body that is not a part of the robot and returns its index.
    pub fn add_body(&mut self, body: Body) -> usize {
        self.system.add_body(body)
    }

    /// Gravity of the system in m/s^2. Rejects a vector that is not finite.
    pub fn set_gravity(&mut self, gravity: Vec3) -> bool {
        gravity.is_finite() && {
            self.system.gravity = gravity;
            true
        }
    }

    /// `GetBodies`: indices of the bodies of the robot, with the CAD ground of a six-axis
    /// robot first.
    pub fn bodies(&self) -> Vec<usize> {
        let ground = self.ground.filter(|g| {
            self.architecture == Architecture::SixAxis && self.bodies.first() != Some(g)
        });
        ground
            .into_iter()
            .chain(self.bodies.iter().copied())
            .collect()
    }

    /// Index of the body with a role of [`Architecture::body_roles`] or `"ground"`, as
    /// `GetShoulder`, `GetBiceps` and the other getters return it.
    pub fn body(&self, role: &str) -> Option<usize> {
        if role == "ground" {
            return self.ground;
        }
        let roles = self.architecture.body_roles();
        self.bodies
            .get(roles.iter().position(|r| *r == role)?)
            .copied()
    }

    /// `GetBase`: the base, or the ground of a CAD robot without a base. `None` for an empty
    /// robot, as for [`Self::end_effector`] and [`Self::marker_tcp`].
    pub fn base(&self) -> Option<usize> {
        self.bodies.first().copied()
    }

    /// `GetEndEffector`.
    pub fn end_effector(&self) -> Option<usize> {
        self.bodies.last().copied()
    }

    /// `GetGround` of a CAD robot, `None` for a procedural one. The C++ SCARA leaves the
    /// member null (`IndustrialRobotSCARA_CAD.cpp:43`).
    pub fn ground(&self) -> Option<usize> {
        self.ground
    }

    /// `GetMarkers`: the joint markers and, last, the tool center point.
    pub fn markers(&self) -> &[RobotMarker] {
        &self.markers
    }

    /// World frame of the marker with a role of [`Architecture::marker_roles`], as
    /// `GetMarkerBaseShoulder` and the other getters return it.
    pub fn marker(&self, role: &str) -> Option<Frame> {
        let roles = self.architecture.marker_roles();
        self.marker_frame(roles.iter().position(|r| *r == role)?)
    }

    /// World frame of marker `index`.
    pub fn marker_frame(&self, index: usize) -> Option<Frame> {
        let marker = self.markers.get(index)?;
        Some(self.system.bodies()[marker.body].frame() * marker.local)
    }

    /// `GetMarkerTCP`: the world frame of the tool center point.
    pub fn marker_tcp(&self) -> Option<Frame> {
        self.marker_frame(self.markers.len().checked_sub(1)?)
    }

    /// Place in [`MotorsState`] of the motor with a role of [`Architecture::motor_roles`],
    /// as `GetMotorBaseShoulder`, `GetLinkBaseBiceps` and the other getters return it.
    pub fn motor(&self, role: &str) -> Option<usize> {
        let roles = self.architecture.motor_roles();
        roles.iter().position(|r| *r == role)
    }

    /// `GetMotors`: the outer and inner body of each motor, and whether it travels
    /// (`ChLinkMotorLinearPosition`) or turns (`ChLinkMotorRotationAngle`).
    pub fn motors(&self) -> Vec<(usize, usize, bool)> {
        let row = |m: &Motor| (m.gauge.bodies.0, m.gauge.bodies.1, m.gauge.travel);
        self.motors.iter().map(row).collect()
    }

    /// `GetMotionFunctions`: the `ChFunctionSetpoint` of each motor.
    pub fn motion_functions(&self) -> Vec<Setpoint> {
        self.motors.iter().map(|m| m.setpoint).collect()
    }

    /// `GetLengths`: H, L1, L2 and L3 of a six-axis robot, H, L1, L2, D and L3 of a SCARA,
    /// in m. A CAD SCARA reads them along the world axes of the assembly pose, where D is
    /// negative for a tool below the screw, as compiled.
    pub fn lengths(&self) -> &[f64] {
        &self.lengths
    }

    /// `GetMotorsPos(wrap_angles)`. Wrapped angles lie in [-pi, pi]; the compiled `fmod`
    /// leaves them in (-2 pi, 2 pi) (`ChLinkMotorRotation.h:53`), which the compiled quirks
    /// reproduce.
    pub fn motors_pos(&self, wrap_angles: bool) -> Vec<f64> {
        let bodies = self.system.bodies();
        let value = |m: &Motor| {
            if m.gauge.travel {
                return m.position(bodies).unwrap_or(f64::NAN);
            }
            match (wrap_angles, self.compiled_quirks) {
                (false, _) => m.gauge.angle,
                (true, true) => m.gauge.angle % TAU,
                (true, false) => super::motor::libm_remainder(m.gauge.angle, TAU),
            }
        };
        self.motors.iter().map(value).collect()
    }

    /// `GetMotorsPos`, `GetMotorsPosDt`, `GetMotorsPosDt2` and `GetMotorsForce`. `None`
    /// when a state is not finite.
    pub fn motors_state(&self) -> Option<MotorsState> {
        let bodies = self.system.bodies();
        let mut state = MotorsState {
            position: self.motors_pos(false),
            ..MotorsState::default()
        };
        for motor in &self.motors {
            let (velocity, acceleration) = if motor.gauge.travel {
                let motion = motor.gauge.relative_motion(bodies)?;
                (motion.velocity.z, motion.acceleration.z)
            } else {
                let acceleration = motor.gauge.angular_acceleration(bodies)?;
                (motor.gauge.rate(bodies)?, acceleration)
            };
            state.velocity.push(velocity);
            state.acceleration.push(acceleration);
            state.force.push(if self.compiled_quirks {
                motor.compiled_force
            } else {
                motor.force
            });
        }
        Some(state)
    }

    /// `GetMass`: the mass of the bodies of the robot in kg, the fixed base included.
    pub fn mass(&self) -> f64 {
        let bodies = self.system.bodies();
        let robot = self.bodies();
        robot.iter().fold(0., |sum, &i| sum + bodies[i].mass())
    }

    /// Mass in kg and principal moments of inertia in kg m^2 of body `index` of the system.
    /// Rejects an unknown body and values that are not positive and finite.
    pub fn set_mass_properties(&mut self, index: usize, mass: f64, inertia: Vec3) -> bool {
        let positive = |v: f64| v.is_normal() && v > 0. && v.recip().is_finite();
        if ![mass, inertia.x, inertia.y, inertia.z]
            .into_iter()
            .all(positive)
        {
            return false;
        }
        self.system.body_mut(index).is_some_and(|body| {
            let accepted = body.set_mass(mass);
            if accepted {
                body.inertia = inertia;
            }
            accepted
        })
    }

    /// The behaviour of the compiled classes where it leaves the documentation: the screw
    /// of a SCARA welded to the forearm, `fmod` for wrapped angles, `SetBaseFrame` as a
    /// relative motion, setpoints of [`Self::set_pose_tcp`] with the jump over the time since
    /// the last setpoint as their rate, with which the arm runs away from the pose
    /// (`IndustrialRobot.cpp:70`), efforts read with the quaternion after the step and kept by disabled
    /// motors, and schematic shapes in the axes and at the points of an unmoved
    /// robot. Returns false, with nothing changed, for a SCARA that has stepped, because
    /// its links then change.
    pub fn set_compiled_quirks(&mut self, on: bool) -> bool {
        if on == self.compiled_quirks {
            return true;
        }
        if let Some(index) = self.screw {
            if self.system.time() > 0. || self.motors[2..].iter().any(|m| m.gauge.angle != 0.) {
                return false;
            }
            let world = self.system.bodies();
            let mut link = self.links[2];
            link.mask = if on { FIX } else { CYLINDRICAL };
            let Some(joint) = link.joint(world) else {
                return false;
            };
            let (outer, inner) = self.motors[3].gauge.bodies;
            let frame = world[inner].frame() * self.motors[3].gauge.second;
            let axis = if on {
                Vec3::Z
            } else {
                (frame.rotation * X_TO_Z.conjugate()).rotate(Vec3::Z)
            };
            let law = MotorFunction::Setpoint(Default::default());
            let recovery = Nsc::default().max_recovery_speed;
            let drives = if on {
                Some([MotorDrive::Held, MotorDrive::Held])
            } else {
                AngleDrive::new(outer, inner, axis, world)
                    .zip(Drive::linear_position(
                        inner,
                        outer,
                        frame.position,
                        axis,
                        law,
                        recovery,
                        world,
                    ))
                    .map(|(turn, travel)| {
                        [
                            MotorDrive::Angle(Box::new(turn)),
                            MotorDrive::Travel(Box::new(travel)),
                        ]
                    })
            };
            let Some(drives) = drives else { return false };
            self.links[2] = link;
            self.system.joints[index] = joint;
            for (motor, drive) in self.motors[2..].iter_mut().zip(drives) {
                motor.drive = drive;
            }
            // The compiled motor reads the travel along its horizontal axis.
            let turn = Frame::new(Vec3::ZERO, if on { X_TO_Z } else { X_TO_Z.conjugate() });
            let gauge = &mut self.motors[3].gauge;
            (gauge.first, gauge.second) = (gauge.first * turn, gauge.second * turn);
        }
        self.compiled_quirks = on;
        true
    }

    /// `SetMotorsDisabled`: true leaves the joints to the passive links alone.
    pub fn set_motors_disabled(&mut self, disable: bool) {
        self.disabled = disable;
    }

    /// `GetMotorsDisabled`.
    pub fn motors_disabled(&self) -> bool {
        self.disabled
    }

    /// `SetSetpoints(setpoints, t)`: radians and meters in joint order at time `t` in s.
    /// The rate of each function is the difference to its last setpoint over the
    /// difference of the times. Rejects a wrong number of values and a value or time
    /// that is not finite, and changes nothing then.
    pub fn set_setpoints(&mut self, setpoints: &[f64], t: f64) -> Outcome<()> {
        if setpoints.len() != self.motors.len() {
            return Err(IndustrialRobotError::Input);
        }
        let mut next: Vec<Setpoint> = self.motion_functions();
        for (function, &value) in next.iter_mut().zip(setpoints) {
            if !function.set(value, t) {
                return Err(IndustrialRobotError::Input);
            }
        }
        for (motor, function) in self.motors.iter_mut().zip(next) {
            motor.setpoint = function;
        }
        Ok(())
    }

    /// `SetSetpoints(setpoint, t)`: one value for all motors.
    pub fn set_all_setpoints(&mut self, setpoint: f64, t: f64) -> Outcome<()> {
        self.set_setpoints(&vec![setpoint; self.motors.len()], t)
    }

    /// `UpdateEncoder`: adds the distance of each motor since the last call.
    pub fn update_encoder(&mut self) {
        let position = self.motors_pos(false);
        for i in 0..position.len() {
            self.encoder[i] += (position[i] - self.encoder_previous[i]).abs();
        }
        self.encoder_previous = position;
    }

    /// `GetEncoderReading`: radians and meters traveled, as [`Self::update_encoder`] adds them.
    pub fn encoder_reading(&self) -> &[f64] {
        &self.encoder
    }

    /// The base frame, as the constructor or [`Self::set_base_frame`] took it.
    pub fn base_frame(&self) -> Frame {
        self.base_frame
    }

    /// `SetBaseFrame`: moves the robot, with its velocities and an attached body, so that
    /// its base has the frame `base`. The compiled function applies `base` on top of the
    /// present frame (`IndustrialRobot.cpp:48-51`), which the compiled quirks reproduce;
    /// both agree for a robot at the identity. An attached body stays then. The compiled
    /// links keep the rows of the old place for one more step, which is not reproduced.
    pub fn set_base_frame(&mut self, base: Frame) -> Outcome<()> {
        if !valid_frame(base) {
            return Err(IndustrialRobotError::Input);
        }
        let motion = if self.compiled_quirks {
            base
        } else {
            let turn = match self.architecture {
                Architecture::Scara if !self.cad => Frame::new(Vec3::ZERO, Z_TO_Y),
                _ => Frame::IDENTITY,
            };
            turn * base * (turn * self.base_frame).inverse()
        };
        let mut moved = self.bodies();
        if !self.compiled_quirks {
            moved.extend(self.attached.map(|a| a.body));
        }
        let mut next = Vec::with_capacity(moved.len());
        for index in moved {
            let mut body = self.system.bodies()[index].clone();
            let mut frame = motion * body.frame();
            frame.rotation = frame.rotation.normalized();
            (body.position, body.orientation) = (frame.position, frame.rotation);
            let turn = |v: Vec3| motion.rotation.rotate(v);
            body.velocity = turn(body.velocity);
            body.angular_velocity = turn(body.angular_velocity);
            body.acceleration = turn(body.acceleration);
            body.angular_acceleration = turn(body.angular_acceleration);
            if !body.position.is_finite() {
                return Err(IndustrialRobotError::Input);
            }
            next.push((index, body));
        }
        for (index, body) in next {
            if let Some(place) = self.system.body_mut(index) {
                *place = body;
            }
        }
        self.refresh();
        self.moved = motion * self.moved;
        self.moved.rotation = self.moved.rotation.normalized();
        self.base_frame = if self.compiled_quirks {
            motion * self.base_frame
        } else {
            base
        };
        Ok(())
    }
}

/// Motion.
impl IndustrialRobot {
    /// One `DoStepDynamics` of `step` s of the whole system. Each motor corrects toward the
    /// setpoint of the last update with the rate of the present one, as compiled, so
    /// setpoints given every step at the time of the system are reached at its end. A
    /// failed step leaves the robot unchanged.
    pub fn step(&mut self, step: f64) -> Outcome<()> {
        if !(step.is_finite() && step > 0.) {
            return Err(IndustrialRobotError::Step);
        }
        let mut system = self.system.clone();
        for motor in &self.motors {
            system.joints[motor.row] = motor
                .joint(self.disabled, system.time())
                .ok_or(IndustrialRobotError::Input)?;
        }
        system.step(step).map_err(|_| IndustrialRobotError::Step)?;
        let mut motors = self.motors.clone();
        for motor in &mut motors {
            let angle = motor
                .gauge
                .counted(system.bodies())
                .ok_or(IndustrialRobotError::Step)?;
            let next = motor.setpoint.sample(0.).map(|s| s[0]);
            // The effort of a drive acts on its second body: the inner one of a rotation
            // and the outer one of the travel.
            let effort = system.drive_reaction(motor.row).unwrap_or(0.);
            motor.force = if motor.gauge.travel {
                effort
            } else {
                0. - effort
            };
            if !self.disabled {
                // The compiled torque has the scalar part of the residual quaternion after
                // the step in place of the one that the row was solved with.
                let ratio = match (&motor.drive, motor.held.or(next), next) {
                    (MotorDrive::Angle(drive), Some(solved), Some(next)) => drive
                        .residual_scalar(next, system.bodies())
                        .zip(drive.residual_scalar(solved, self.system.bodies()))
                        .map_or(1., |(after, before)| after / before),
                    _ => 1.,
                };
                motor.compiled_force = motor.force * ratio;
            }
            motor.gauge.angle = angle;
            motor.held = next;
        }
        self.system = system;
        self.motors = motors;
        Ok(())
    }

    /// `AttachBody`: links `body`, which must not belong to the robot, rigidly to the robot
    /// body `robot_body` at the world frame `frame`, in the present poses. `body` is
    /// free to move then. The compiled function adds its one link twice when a body
    /// is attached already; here that is an error.
    pub fn attach_body(&mut self, body: usize, robot_body: usize, frame: Frame) -> Outcome<()> {
        if self.attached.is_some() {
            return Err(IndustrialRobotError::Attachment);
        }
        let own = self.bodies();
        if own.contains(&body) || !own.contains(&robot_body) || self.system.body(body).is_none() {
            return Err(IndustrialRobotError::Body);
        }
        if !valid_frame(frame) {
            return Err(IndustrialRobotError::Input);
        }
        let world = self.system.bodies();
        let link = Link {
            bodies: [body, robot_body],
            local: [body, robot_body].map(|i| world[i].frame().inverse() * frame),
            mask: FIX,
        };
        let joint = link.joint(world).ok_or(IndustrialRobotError::Input)?;
        if let Some(body) = self.system.body_mut(body) {
            body.fixed = false;
        }
        let place = self.system.joints.len();
        self.system.joints.push(joint);
        self.attached = Some(Attachment {
            body,
            joint: place,
            link,
        });
        self.refresh();
        Ok(())
    }

    /// `DetachBody`: removes the link of the attached `body` and fixes the body to the
    /// world when `set_fixed` is true. The compiled function removes the link whatever body
    /// it is given and fixes that one (`IndustrialRobot.cpp:91-98`).
    pub fn detach_body(&mut self, body: usize, set_fixed: bool) -> Outcome<()> {
        let attached = self
            .attached
            .filter(|a| a.body == body)
            .ok_or(IndustrialRobotError::Attachment)?;
        if !self.system.remove_joint(attached.joint) {
            return Err(IndustrialRobotError::Attachment);
        }
        self.attached = None;
        if let Some(body) = self.system.body_mut(body) {
            body.fixed = set_fixed;
        }
        self.refresh();
        Ok(())
    }

    /// `IsBodyAttached`.
    pub fn is_body_attached(&self) -> bool {
        self.attached.is_some()
    }

    /// `ChSystem::Update`: the next step corrects toward the present setpoints.
    fn refresh(&mut self) {
        for motor in &mut self.motors {
            motor.held = None;
        }
    }

    /// `SetPoseTCP`: moves the arm so that the tool center point has the world frame
    /// `target`, by `ChSystem::DoAssembly` at position level with at most `max_iterations`
    /// iterations, and takes the joint values found as setpoints. The motors do not act
    /// meanwhile, and velocities stay. When the iteration does not converge the arm keeps
    /// the last iterate, as compiled. Only the robot and an attached body move; other
    /// links of the system are not solved. Not for following a trajectory.
    ///
    /// A SCARA cannot tilt its tool, so a target whose Z axis is not the one of the tool
    /// is an error, as is a singular pose. The robot is unchanged then.
    pub fn set_pose_tcp(&mut self, target: Frame, max_iterations: usize) -> Outcome<AssemblyExit> {
        if !valid_frame(target) || !(1..=MAX_ASSEMBLY_ITERATIONS).contains(&max_iterations) {
            return Err(IndustrialRobotError::Input);
        }
        let ends = self.base().zip(self.end_effector()).zip(self.marker_tcp());
        let ((base, tool), tcp) = ends.ok_or(IndustrialRobotError::Body)?;
        let mut links = self.links.clone();
        links.extend(self.attached.map(|a| a.link));
        let mut mask = FIX;
        if self.architecture == Architecture::Scara {
            let [z, wanted] = [tcp, target].map(|f| f.rotation.rotate(Vec3::Z));
            if self.compiled_quirks || z.cross(wanted).norm() > 1e-9 || z.dot(wanted) < 0. {
                return Err(IndustrialRobotError::Unreachable);
            }
            (mask[3], mask[4]) = (false, false);
        }
        let world = self.system.bodies();
        links.push(Link {
            bodies: [tool, base],
            local: [
                self.markers[self.markers.len() - 1].local,
                world[base].frame().inverse() * target,
            ],
            mask,
        });
        // The base and the ground do not move.
        let mut moving: Vec<usize> = self.bodies[1..].to_vec();
        moving.extend(self.attached.map(|a| a.body));
        let mut poses: Vec<Frame> = world.iter().map(Body::frame).collect();
        let mut angles: Vec<MotorGauge> = self.motors.iter().map(|m| m.gauge).collect();
        let settings = AssemblySettings::default();
        let mut exit = AssemblyExit::NotConverged;
        for _ in 0..max_iterations {
            let rows: Vec<([usize; 2], MateRow)> = links
                .iter()
                .flat_map(|link| {
                    let pose = link.bodies.map(|i| poses[i]);
                    mate_rows(pose, link.local, link.mask).map(|row| (link.bodies, row))
                })
                .collect();
            let residual = rows.iter().map(|r| r.1.residual.abs()).fold(0., f64::max);
            if residual < settings.absolute_tolerance_residual {
                exit = AssemblyExit::AbsTolResidual;
                break;
            }
            let change =
                correction(&rows, &moving, world).ok_or(IndustrialRobotError::Unreachable)?;
            let mut norm = 0_f64;
            for (&index, [shift, turn]) in moving.iter().zip(&change) {
                let pose = &mut poses[index];
                pose.position += *shift;
                pose.rotation = (pose.rotation * from_rot_vec(*turn)).normalized();
                for v in [shift, turn] {
                    norm = norm.max(v.x.abs()).max(v.y.abs()).max(v.z.abs());
                }
            }
            for gauge in &mut angles {
                let turn = gauge
                    .turn(&poses)
                    .ok_or(IndustrialRobotError::Unreachable)?;
                gauge.angle = turn;
            }
            if norm < settings.absolute_tolerance_update {
                exit = AssemblyExit::AbsTolUpdate;
                break;
            }
        }
        // The setpoints are taken at the time of the system, so check them first.
        let time = self.system.time();
        let mut found = Vec::with_capacity(angles.len());
        for gauge in &angles {
            let [a, b] = [gauge.bodies.0, gauge.bodies.1].map(|i| poses[i]);
            let frame = (b * gauge.second).inverse() * (a * gauge.first);
            found.push(if gauge.travel {
                frame.position.z
            } else {
                gauge.angle
            });
        }
        self.set_setpoints(&found, time)?;
        if !self.compiled_quirks {
            for (motor, &value) in self.motors.iter_mut().zip(&found) {
                motor.setpoint.set_with_derivatives(value, 0., 0.);
            }
        }
        for &index in &moving {
            if let Some(body) = self.system.body_mut(index) {
                let turn = poses[index].rotation * body.orientation.conjugate();
                (body.position, body.orientation) = (poses[index].position, poses[index].rotation);
                // The angular rates stay as they are in the axes of the body.
                body.angular_velocity = turn.rotate(body.angular_velocity);
                body.angular_acceleration = turn.rotate(body.angular_acceleration);
            }
        }
        for (motor, gauge) in self.motors.iter_mut().zip(angles) {
            motor.gauge = gauge;
        }
        // Removing the guide link has the next step update the system first.
        self.refresh();
        Ok(exit)
    }
}

/// Slot of a moving body, the linear and angular parts of a row, and the same over the mass.
type RowPart = (usize, [Vec3; 2], [Vec3; 2]);

/// The change of the poses of `moving` with the least kinetic norm that removes the
/// residuals to first order: `[M Cq'; Cq 0] [dx; -l] = [0; -C]`. World translation and
/// rotation vector in body axes. `None` for dependent rows.
fn correction(
    rows: &[([usize; 2], MateRow)],
    moving: &[usize],
    bodies: &[Body],
) -> Option<Vec<[Vec3; 2]>> {
    let scaled = |v: Vec3, i: Vec3| Vec3::new(v.x / i.x, v.y / i.y, v.z / i.z);
    // Parts of each row on the moving bodies, with the same parts over the mass.
    let parts: Vec<Vec<RowPart>> = rows
        .iter()
        .map(|(pair, row)| {
            let sides = pair.iter().zip([row.first, row.second]);
            sides
                .filter_map(|(index, [linear, angular])| {
                    let slot = moving.iter().position(|m| m == index)?;
                    let body = &bodies[*index];
                    let weighted = [linear / body.mass(), scaled(angular, body.inertia)];
                    Some((slot, [linear, angular], weighted))
                })
                .collect()
        })
        .collect();
    let n = rows.len();
    let mut gram = vec![0.; n * n];
    for i in 0..n {
        for j in 0..=i {
            let mut sum = 0.;
            for (slot, part, _) in &parts[i] {
                for (other, _, weighted) in &parts[j] {
                    if slot == other {
                        sum += part[0].dot(weighted[0]) + part[1].dot(weighted[1]);
                    }
                }
            }
            gram[i * n + j] = sum;
            gram[j * n + i] = sum;
        }
    }
    let rhs: Vec<f64> = rows.iter().map(|r| -r.1.residual).collect();
    let lambda = Cholesky::new(&gram).ok()?.solve(&rhs).ok()?;
    let mut change = vec![[Vec3::ZERO; 2]; moving.len()];
    for (parts, &l) in parts.iter().zip(&lambda) {
        for (slot, _, weighted) in parts {
            change[*slot][0] += weighted[0] * l;
            change[*slot][1] += weighted[1] * l;
        }
    }
    let finite = change.iter().flatten().all(|v| v.is_finite());
    finite.then_some(change)
}

/// Schematic shapes.
impl IndustrialRobot {
    /// The visual shapes of `Add1dShapes` and `Add3dShapes`, in the order of the calls.
    pub fn visual_shapes(&self) -> &[PartShape] {
        &self.shapes
    }

    /// Frame of body `role` in the assembly pose, in which the shapes are measured.
    fn shape_frame(&self, place: usize) -> Frame {
        if self.compiled_quirks {
            // The compiled functions take the assembly points with the present pose.
            self.system.bodies()[self.bodies[place]].frame()
        } else {
            self.rest[place]
        }
    }

    /// Turn of the axes of the schematic shapes from the world axes.
    fn shape_turn(&self) -> Quat {
        if self.compiled_quirks {
            return Quat::IDENTITY;
        }
        // The base frame at assembly.
        let base = self.moved.rotation.conjugate();
        match self.architecture {
            Architecture::SixAxis => base * self.base_frame.rotation,
            Architecture::Scara => base * Z_TO_Y * self.base_frame.rotation * Z_TO_Y.conjugate(),
        }
    }

    /// The points of a CAD robot are not known, and `Add1dShapes` and `Add3dShapes` of the CAD
    /// classes do nothing, because the bodies have their meshes.
    fn schematic(&self) -> bool {
        !self.cad && !self.bodies.is_empty()
    }

    /// `Add1dShapes`: one line for each arm.
    pub fn add_1d_shapes(&mut self, color: Color) {
        if !self.schematic() {
            return;
        }
        let p = self.points.clone();
        let mut lines = match self.architecture {
            Architecture::SixAxis => {
                vec![
                    (1, p[0], p[1]),
                    (2, p[1], p[2]),
                    (4, p[3], p[4]),
                    (5, p[5], p[6]),
                ]
            }
            Architecture::Scara => (0..5).map(|i| (i, p[i], p[i + 1])).collect(),
        };
        if let (Architecture::Scara, true) = (self.architecture, self.compiled_quirks) {
            let low = p[3] - Vec3::Y * self.lengths[3];
            (lines[3].2, lines[4].1) = (low, low);
        }
        for (place, a, b) in lines {
            let frame = self.shape_frame(place);
            let line = vec![a, b]
                .into_iter()
                .map(|q| frame.inverse_transform_point(q));
            let form = ShapeForm::Polyline(line.collect());
            let shape = PartShape::new(self.bodies[place], form, Frame::IDENTITY);
            self.shapes.push(shape.colored(color));
        }
    }

    /// `Add3dShapes`: cylinders and boxes of the characteristic radius `radius` in m. Rejects a
    /// radius that is negative or not finite.
    pub fn add_3d_shapes(&mut self, radius: f64, color: Color) -> bool {
        if !(radius.is_finite() && radius >= 0.) {
            return false;
        }
        if !self.schematic() {
            return true;
        }
        let p = self.points.clone();
        let turn = self.shape_turn();
        let mut shapes = Vec::with_capacity(9);
        let mut cylinder = |place: usize, a: Vec3, b: Vec3, radius: f64| {
            let frame = self.shape_frame(place);
            let [a, b] = [a, b].map(|q| frame.inverse_transform_point(q));
            let form = ShapeForm::Cylinder {
                radius,
                height: (b - a).norm(),
            };
            shapes.push((place, form, segment_frame(a, b)));
        };
        match self.architecture {
            Architecture::SixAxis => {
                let across = turn.rotate(Vec3::Z * (2. * radius));
                for (place, a, b) in [(1, 0, 1), (2, 1, 2), (4, 3, 4)] {
                    cylinder(place, p[a], p[b], radius);
                    cylinder(place, p[b] + across, p[b] - across, radius);
                }
                cylinder(5, p[5], p[6], radius);
                let cube = Vec3::new(2., 2., 2.) * radius;
                shapes.push((6, ShapeForm::Cuboid(cube), Frame::new(Vec3::ZERO, turn)));
            }
            Architecture::Scara => {
                let up = turn.rotate(Vec3::Y);
                let [_, l1, l2, d, l3] = [0, 1, 2, 3, 4].map(|i| self.lengths[i]);
                let (thick, thin) = (0.9 * radius, 0.8 * radius);
                cylinder(0, p[0], p[1], radius);
                cylinder(1, p[1] + up * thick, p[1] - up * thick, thick);
                cylinder(1, p[2] + up * thick, p[2] - up * thick, thick);
                cylinder(2, p[3] + up * thin, p[3] - up * thin, thin);
                let place = Frame::new(Vec3::ZERO, turn);
                let arm = |x: f64, y: f64, z: f64| ShapeForm::Cuboid(Vec3::new(x, y, z));
                shapes.insert(1, (1, arm(l1, thick, thick), place));
                shapes.insert(4, (2, arm(l2, thin, thin), place));
                let screw = ShapeForm::Cylinder {
                    radius: 0.3 * radius,
                    height: 2. * d,
                };
                shapes.push((3, screw, Frame::new(Vec3::ZERO, turn * Z_TO_Y)));
                shapes.push((4, arm(l3, 0.1 * radius, 0.5 * radius), place));
            }
        }
        if !shapes.iter().all(|s| s.1.is_valid()) {
            return false;
        }
        for (place, form, frame) in shapes {
            let shape = PartShape::new(self.bodies[place], form, frame);
            self.shapes.push(shape.colored(color));
        }
        true
    }

    /// `SetColor` of all visual shapes.
    pub fn set_color(&mut self, color: Color) {
        for shape in &mut self.shapes {
            shape.color = Some(color);
        }
    }

    /// `ClearShapes`. The compiled function dereferences the missing visual model of a body
    /// without shapes, so it crashes for every six-axis robot
    /// (`IndustrialRobot.cpp:112-115`).
    pub fn clear_shapes(&mut self) {
        self.shapes.clear();
    }
}

/// `ChLineSegment::GetFrame`: the middle of the segment with Z along it. The identity
/// rotation for a segment without a length.
fn segment_frame(a: Vec3, b: Vec3) -> Frame {
    let rotation = Basis3::from_axis_x(b - a, None).map_or(Quat::IDENTITY, |basis| {
        let [w, u, v] = basis.axes();
        Quat::from_axes(u, v, w)
    });
    Frame::new((a + b) * 0.5, rotation)
}
