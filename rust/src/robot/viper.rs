//! Viper lunar rover following `Viper` (`src/chrono_models/robot/viper`).
//!
//! The rover has 21 rigid bodies in the creation order of the C++ class: the
//! chassis, then for each wheel (left front, right front, left back, right
//! back) the wheel, the upper and the lower suspension arm and the upright,
//! then the four steering rods that `Initialize` adds. Mesh parts take their
//! mass properties from the collision meshes of `data/robot/viper/col` at
//! the part density: chassis 165, wheels 800, upper arms 2000, lower arms
//! and uprights 4500 kg/m^3. The steering rods are 0.1 m cubes of 1000
//! kg/m^3 placed at the wheel centers with world-aligned axes.
//!
//! Each wheel has, in C++ order, two universal joints between the arms and
//! the upright, a lift angle motor between the chassis and the lower arm, a
//! revolute joint between the chassis and the upper arm, the drive (a speed
//! motor, or a revolute joint under DC motor control) between the steering
//! rod and the wheel, a steering angle motor between the steering rod and
//! the upright, and a spring of 800000 N/m and 10000 N s/m between the
//! chassis and the upright. A drive shaft of inertia 0.1 kg m^2 connects to
//! each wheel (`ChShaftBodyRotation`) about the -Z axis of the wheel's
//! center of mass frame, whose axes are the principal axes of the mesh, as
//! in C++. Units are meters, kilograms, seconds and radians.
//!
//! The C++ wheel computes its mass properties in the constructor, before
//! the left wheels receive the mesh rotation of pi about Z, so all four
//! wheels share the properties of the unrotated mesh. The port keeps that.
//!
//! [`Viper::step`] is `Viper::Update` followed by `DoStepDynamics`: the
//! driver reads the simulation time and the drive shaft speeds, the speed
//! motors take the setpoint value, the steering and lift motors their
//! constant angles and the shafts the DC motor torque. In the rover's
//! system ([`Viper::system`]) each angle motor is a revolute lock with a
//! drive row ([`crate::drive::Drive::angular_constant`]), each speed motor a
//! six-row `ChLinkMotorRotationSpeed` ([`crate::joints::Joint::rotation_speed`])
//! and each spring a linear spring between the two points. A steering or
//! lift angle beyond [`MAX_MOTOR_ANGLE`] is not stepped.

use super::{
    part::{self, PartState},
    rover::{DriveMode, Link, LinkKind, RoverCommand, RoverControl, VIPER},
    rover_parts::{Role, RoverParts},
    rover_step::{Angle, RoverSystem},
};
pub use super::{
    rover_parts::{RoverModel, WheelType},
    rover_step::{default_system, MAX_MOTOR_ANGLE, SHAFT_INERTIA},
};
use crate::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    physics::{Spring, System},
};
use std::f64::consts::{FRAC_PI_2, PI};
use std::fmt;

/// Text of the collision meshes of `data/robot/viper/col`, in Wavefront OBJ format.
#[derive(Clone, Copy, Debug)]
pub struct Meshes<'a> {
    /// `viper_chassis.obj`
    pub chassis: &'a str,
    /// `viper_wheel.obj`, `viper_simplewheel.obj` or `viper_cylwheel.obj`
    pub wheel: &'a str,
    /// `viper_L_up_sus.obj`
    pub upper_left: &'a str,
    /// `viper_R_up_sus.obj`
    pub upper_right: &'a str,
    /// `viper_L_bt_sus.obj`
    pub lower_left: &'a str,
    /// `viper_R_bt_sus.obj`
    pub lower_right: &'a str,
    /// `viper_L_steer.obj`
    pub upright_left: &'a str,
    /// `viper_R_steer.obj`
    pub upright_right: &'a str,
}

/// Wheel of `ViperWheelID`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wheel {
    /// `V_LF`
    LeftFront,
    /// `V_RF`
    RightFront,
    /// `V_LB`
    LeftBack,
    /// `V_RB`
    RightBack,
}

impl Wheel {
    /// The four wheels in `ViperWheelID` order.
    pub const ALL: [Wheel; 4] = [
        Wheel::LeftFront,
        Wheel::RightFront,
        Wheel::LeftBack,
        Wheel::RightBack,
    ];
}

/// Part of the rover, for the `ViperPart` getters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// `GetChassis`
    Chassis,
    /// `GetWheel(id)`
    Wheel(Wheel),
    /// `GetUpperArm(id)`
    UpperArm(Wheel),
    /// `GetLowerArm(id)`
    LowerArm(Wheel),
    /// `GetUpright(id)`
    Upright(Wheel),
}

impl Part {
    /// Index of the part in [`Viper::parts`].
    pub fn index(self) -> usize {
        match self {
            Part::Chassis => 0,
            Part::Wheel(w) => 1 + 4 * w as usize,
            Part::UpperArm(w) => 2 + 4 * w as usize,
            Part::LowerArm(w) => 3 + 4 * w as usize,
            Part::Upright(w) => 4 + 4 * w as usize,
        }
    }
}

/// Reason the rover cannot be built or stepped.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ViperError {
    /// A mesh is not valid OBJ text, or it has no usable mass properties.
    Mesh(&'static str),
    /// The base pose is not finite.
    Pose,
    /// The drive mode is invalid.
    Driver,
    /// A body is invalid.
    Assembly,
    /// The step is not positive and finite, a driver input cannot be
    /// applied or the solve failed; the state is unchanged.
    Step,
}

impl fmt::Display for ViperError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ViperError::Mesh(name) => write!(f, "the {name} mesh is invalid"),
            ViperError::Pose => f.write_str("the base pose is not finite"),
            ViperError::Driver => f.write_str("the drive mode is invalid"),
            ViperError::Assembly => f.write_str("the rover assembly is invalid"),
            ViperError::Step => f.write_str("the rover step failed"),
        }
    }
}

impl std::error::Error for ViperError {}

const X: f64 = 0.5618 + 0.08;
const WHEEL_Y: f64 = 0.2067 + 0.32 + 0.0831;
const ARM_Y: f64 = 0.2067;
const ARM_Z: f64 = 0.0525;
const JOINT_Y: f64 = 0.2067 + 0.32;
// Sign of x and y for LF, RF, LB, RB.
const SIGNS: [[f64; 2]; 4] = [[1., 1.], [1., -1.], [-1., 1.], [-1., -1.]];
const SPRING_STIFFNESS: f64 = 800000.;
const SPRING_DAMPING: f64 = 10000.;

/// A Viper rover: parts, links, driver and the rigid-body system that steps them.
#[derive(Clone, Debug)]
pub struct Viper {
    parts: Vec<PartState>,
    links: Vec<Link>,
    control: RoverControl,
    compiled_quirks: bool,
    state: Box<RoverSystem>,
    // Indices of the steering and lift motors of each wheel among the angle
    // motors, and of the springs in the system.
    steer: [usize; 4],
    lift: [usize; 4],
    springs: [usize; 4],
}

impl Viper {
    /// Builds the rover at the chassis reference pose with `mode` in the
    /// [`default_system`], as the constructor, `SetDriver` and `Initialize`
    /// of `Viper` do.
    pub fn new(
        meshes: &Meshes<'_>,
        position: Vec3,
        rotation: Quat,
        mode: DriveMode,
    ) -> Result<Viper, ViperError> {
        Viper::in_system(default_system(), meshes, position, rotation, mode)
    }

    /// Builds the rover into `system`, after the bodies that it holds, as
    /// `Viper(&sys)`, `SetDriver` and `Initialize` do. The system keeps its
    /// gravity, contact and solver settings.
    pub fn in_system(
        mut system: System,
        meshes: &Meshes<'_>,
        position: Vec3,
        rotation: Quat,
        mode: DriveMode,
    ) -> Result<Viper, ViperError> {
        let base = part::base_pose(position, rotation).ok_or(ViperError::Pose)?;
        let control = RoverControl::new(VIPER, mode).ok_or(ViperError::Driver)?;
        let load = |text: &str, name: &'static str| {
            part::mesh_properties(text).ok_or(ViperError::Mesh(name))
        };
        let chassis = load(meshes.chassis, "chassis")?;
        let wheel = load(meshes.wheel, "wheel")?;
        let upper = [
            load(meshes.upper_left, "upper_left")?,
            load(meshes.upper_right, "upper_right")?,
        ];
        let lower = [
            load(meshes.lower_left, "lower_left")?,
            load(meshes.lower_right, "lower_right")?,
        ];
        let upright = [
            load(meshes.upright_left, "upright_left")?,
            load(meshes.upright_right, "upright_right")?,
        ];
        let first = system.bodies().len();
        let at = |p: Vec3, q: Quat| base * Frame::new(p, q);
        let mut parts = Vec::with_capacity(21);
        let add = |system: &mut System,
                   parts: &mut Vec<PartState>,
                   body: Option<crate::physics::Body>| {
            let body = body.ok_or(ViperError::Assembly)?;
            parts.push(part::state(&body));
            system.add_body(body);
            Ok::<_, ViperError>(())
        };
        let mesh_part = |props, density: f64, offset: Vec3| {
            part::mesh_body(props, density, at(offset, Quat::IDENTITY))
        };
        add(
            &mut system,
            &mut parts,
            mesh_part(&chassis, 165., Vec3::ZERO),
        )?;
        let point = |i: usize, y: f64, z: f64| Vec3::new(SIGNS[i][0] * X, SIGNS[i][1] * y, z);
        for i in 0..4 {
            let side = i % 2;
            let pieces = [
                (&wheel, 800., point(i, WHEEL_Y, 0.)),
                (&upper[side], 2000., point(i, ARM_Y, ARM_Z)),
                (&lower[side], 4500., point(i, ARM_Y, -ARM_Z)),
                (&upright[side], 4500., point(i, WHEEL_Y, 0.)),
            ];
            for (props, density, offset) in pieces {
                add(&mut system, &mut parts, mesh_part(props, density, offset))?;
            }
        }
        // ChBodyEasyBox(0.1, 0.1, 0.1, 1000) at the wheel position, world-aligned.
        let rod_inertia = 1. / 12. * (0.01 + 0.01);
        for i in 0..4 {
            let center = parts[1 + 4 * i].reference.position;
            let rod = part::fixed_body(
                1.,
                Vec3::new(rod_inertia, rod_inertia, rod_inertia),
                Frame::new(center, Quat::IDENTITY),
            );
            add(&mut system, &mut parts, rod)?;
        }

        let z2x = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        let z2y = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        let flip = Quat::from_axis_angle(Vec3::X, PI);
        let steer_rot = [Quat::IDENTITY, Quat::IDENTITY, flip, flip];
        let lift_rot = [Quat::IDENTITY, flip, Quat::IDENTITY, flip];
        let speed = control.speed_motors();
        let drive_kind = if speed {
            LinkKind::SpeedMotor
        } else {
            LinkKind::Revolute
        };
        let mut shapes = RoverParts::new("viper");
        shapes.push("chassis", "viper_chassis", Role::Chassis, false);
        for (i, wheel) in ["wheel_LF", "wheel_RF", "wheel_LB", "wheel_RB"]
            .into_iter()
            .enumerate()
        {
            let side = i % 2;
            let suspension = [
                ("upper_arm", ["viper_L_up_sus", "viper_R_up_sus"]),
                ("lower_arm", ["viper_L_bt_sus", "viper_R_bt_sus"]),
                ("upright", ["viper_L_steer", "viper_R_steer"]),
            ];
            shapes.push(wheel, "", Role::Wheel, side == 0);
            for (name, files) in suspension {
                shapes.push(name, files[side], Role::Suspension, false);
            }
        }
        let mut rs = RoverSystem::new(system, first, shapes, 17, speed);
        let mut links = Vec::with_capacity(28);
        let (mut steer, mut lift, mut springs) = ([0; 4], [0; 4], [0; 4]);
        let failed = ViperError::Assembly;
        for i in 0..4 {
            let (wheel, upper, lower, upright, rod) =
                (1 + 4 * i, 2 + 4 * i, 3 + 4 * i, 4 + 4 * i, 17 + i);
            let upright_lower = point(i, JOINT_Y, -ARM_Z);
            let upright_upper = point(i, JOINT_Y, ARM_Z);
            let arm_lower = point(i, ARM_Y, -ARM_Z);
            let arm_upper = point(i, ARM_Y, ARM_Z);
            let center = point(i, WHEEL_Y, 0.);
            for (arm, p) in [(lower, upright_lower), (upper, upright_upper)] {
                let frame = at(p, Quat::IDENTITY);
                rs.universal(arm, upright, frame).ok_or(failed.clone())?;
                links.push(Link::at(LinkKind::Universal, arm, upright, frame));
            }
            let lift_frame = at(arm_lower, z2x * lift_rot[i]);
            lift[i] = rs
                .angle_motor(0, lower, lift_frame, Angle::Lift(i))
                .ok_or(failed.clone())?;
            links.push(Link::at(LinkKind::AngleMotor, 0, lower, lift_frame));
            let hinge = at(arm_upper, z2x);
            rs.revolute(0, upper, hinge).ok_or(failed.clone())?;
            links.push(Link::at(LinkKind::Revolute, 0, upper, hinge));
            let drive_frame = at(center, z2y);
            // ChShaftBodyRotation about -Z of the wheel center of mass frame.
            rs.drive(rod, wheel, drive_frame).ok_or(failed.clone())?;
            links.push(Link::at(drive_kind, rod, wheel, drive_frame));
            let steer_frame = at(center, steer_rot[i]);
            steer[i] = rs
                .angle_motor(rod, upright, steer_frame, Angle::Steer(i))
                .ok_or(failed.clone())?;
            links.push(Link::at(LinkKind::AngleMotor, rod, upright, steer_frame));
            let spring = Link {
                kind: LinkKind::Spring,
                first: 0,
                second: upright,
                frame: Frame::new(base.transform_point(arm_upper), Quat::IDENTITY),
                end: base.transform_point(upright_lower),
            };
            let bodies = rs.system.bodies();
            let geometry = Spring {
                a: first,
                b: first + upright,
                local_a: bodies[first].point_to_local(spring.frame.position),
                local_b: bodies[first + upright].point_to_local(spring.end),
                rest_length: spring.rest_length(),
                stiffness: SPRING_STIFFNESS,
                damping: SPRING_DAMPING,
            };
            springs[i] = rs.system.spring_count();
            rs.system.add_link(geometry).map_err(|_| failed.clone())?;
            links.push(spring);
        }
        rs.shafts(-Vec3::Z).ok_or(failed)?;
        let mut viper = Viper {
            parts,
            links,
            control,
            compiled_quirks: false,
            state: Box::new(rs),
            steer,
            lift,
            springs,
        };
        viper
            .set_wheel_mesh(meshes.wheel)
            .then_some(viper)
            .ok_or(ViperError::Mesh("wheel"))
    }

    /// Speed driver of `ViperSpeedDriver(ramp, speed)`.
    pub fn speed_driver(ramp: f64, speed: f64) -> DriveMode {
        DriveMode::Speed { ramp, speed }
    }

    /// `ViperDCMotorControl` with the C++ defaults.
    pub fn dc_motor_control() -> DriveMode {
        RoverControl::dc_motor_defaults(4)
    }

    /// The 21 parts at assembly, in C++ body order.
    pub fn parts(&self) -> &[PartState] {
        &self.parts
    }

    /// The 28 links in C++ creation order. Body indices count from the chassis.
    pub fn links(&self) -> &[Link] {
        &self.links
    }

    /// `GetRoverMass`: the chassis, wheels, arms and uprights, without the steering rods, in kg.
    pub fn rover_mass(&self) -> f64 {
        self.parts[..17].iter().map(|p| p.mass).sum()
    }

    /// `GetWheelMass` in kg.
    pub fn wheel_mass(&self) -> f64 {
        self.parts[1].mass
    }

    /// The driver.
    pub fn control(&self) -> &RoverControl {
        &self.control
    }

    /// The driver, for its setters.
    pub fn control_mut(&mut self) -> &mut RoverControl {
        &mut self.control
    }

    /// `ViperDriver::SetSteering(angle, id)`. Returns false and changes nothing for an angle that is not finite.
    pub fn set_steering(&mut self, angle: f64, wheel: Wheel) -> bool {
        self.control.set_steering_slot(angle, wheel as usize)
    }

    /// `ViperDriver::SetLifting(angle)`. Returns false and changes nothing for an angle that is not finite.
    pub fn set_lifting(&mut self, angle: f64) -> bool {
        self.control.set_lifting(angle)
    }

    /// `ViperDirectControl::SetDirectControl`: drive speeds, steering and
    /// lift angles per wheel. Returns false and changes nothing outside
    /// direct control or for a value that is not finite.
    pub fn set_direct_control(&mut self, drive: [f64; 4], steer: [f64; 4], lift: [f64; 4]) -> bool {
        if *self.control.mode() != DriveMode::Direct
            || !drive
                .iter()
                .chain(&steer)
                .chain(&lift)
                .all(|v| v.is_finite())
        {
            return false;
        }
        self.control.set_drive_speeds(&drive);
        for i in 0..4 {
            self.control.set_steering_slot(steer[i], i);
            self.control.set_lifting_slot(lift[i], i);
        }
        true
    }

    /// `Viper::Update` at `time` with the drive shaft speeds in rad/s: the
    /// driver update alone, without the motors of the system. Returns
    /// `None` and changes nothing for an input that the driver rejects.
    pub fn update(&mut self, time: f64, shaft_speeds: &[f64; 4]) -> Option<RoverCommand> {
        self.control.update(time, shaft_speeds)
    }

    /// `Viper::Update` and `DoStepDynamics(step)`: the driver update at the
    /// simulation time with the current drive shaft speeds, the commands on
    /// the motors and shafts, then one step of `step` seconds. A new
    /// steering or lift angle acts in this step, as the header of
    /// `ChLinkMotorRotationAngle` documents; with
    /// [`Self::set_compiled_quirks`] it acts one step late without contacts,
    /// as compiled: the angle motors take their residual from the last
    /// `Update` (`ChSystem.cpp:1660-1672`). Rejects a
    /// step that is not positive and finite, a command that the motors do
    /// not take (a steering or lift angle beyond [`MAX_MOTOR_ANGLE`]) or a
    /// failed solve, and keeps the state, the driver included.
    pub fn step(&mut self, step: f64) -> Result<(), ViperError> {
        self.state
            .step(&mut self.control, step, self.compiled_quirks)
            .map(|_| ())
            .ok_or(ViperError::Step)
    }

    /// Simulation time in seconds.
    pub fn time(&self) -> f64 {
        self.state.system.time()
    }

    /// The rigid-body system of the rover.
    pub fn system(&self) -> &System {
        &self.state.system
    }

    /// System index of the body of `part` (`ViperPart::GetBody`).
    pub fn body_index(&self, part: Part) -> usize {
        self.state.first + part.index()
    }

    /// System index of the steering rod of `wheel`.
    pub fn steering_rod_index(&self, wheel: Wheel) -> usize {
        self.state.first + 17 + wheel as usize
    }

    /// Pose and motion of the reference frame of `part` in the world:
    /// `ViperPart::GetPos`, `GetRot`, `GetLinVel`, `GetAngVel`, `GetLinAcc`
    /// and `GetAngAcc`. The accelerations are those of the last step, as
    /// the getters document. With [`Self::set_compiled_quirks`] they are
    /// those of the step before, as compiled: `ChBodyAuxRef::Update`
    /// composes the reference frame in `StateScatter`, before
    /// `StateScatterAcceleration` stores the new center of mass
    /// acceleration (`ChTimestepperImplicit.cpp:594-595`).
    pub fn part_motion(&self, part: Part) -> Option<MovingFrame> {
        self.state.motion(part.index(), self.compiled_quirks)
    }

    /// Reproduces the compiled C++ where it departs from its documentation:
    /// the part accelerations of the step before (see [`Self::part_motion`])
    /// and the angle motors one step late (see [`Self::step`]). Off by default.
    pub fn set_compiled_quirks(&mut self, quirks: bool) {
        self.compiled_quirks = quirks;
    }

    /// Whether [`Self::set_compiled_quirks`] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// Pose and motion of the center of the steering rod of `wheel`.
    pub fn steering_rod_motion(&self, wheel: Wheel) -> Option<MovingFrame> {
        self.state.motion(17 + wheel as usize, false)
    }

    /// `ChShaft::GetPosDt` of each drive shaft in rad/s.
    pub fn shaft_speeds(&self) -> [f64; 4] {
        let speeds = self.state.shaft_speeds();
        std::array::from_fn(|i| speeds.get(i).copied().unwrap_or(0.))
    }

    /// `ChShaft::GetAppliedLoad` of the drive shaft of `wheel` in N m.
    pub fn shaft_load(&self, wheel: Wheel) -> f64 {
        self.state.shaft_load(wheel as usize).unwrap_or(0.)
    }

    /// `GetWheelContactForce`: contact force on the wheel in N in world axes.
    pub fn wheel_contact_force(&self, wheel: Wheel) -> Vec3 {
        self.state.contact(Part::Wheel(wheel).index()).0
    }

    /// `GetWheelContactTorque`: contact torque on the wheel in N m about its
    /// center of mass, in the axes of its center of mass frame.
    pub fn wheel_contact_torque(&self, wheel: Wheel) -> Vec3 {
        self.state.contact(Part::Wheel(wheel).index()).1
    }

    /// `GetWheelAppliedForce`: applied force on the wheel in N in world
    /// axes (`ChSystem::GetBodyAppliedForce`), gravity included.
    pub fn wheel_applied_force(&self, wheel: Wheel) -> Option<Vec3> {
        self.state.applied(Part::Wheel(wheel).index()).map(|a| a.0)
    }

    /// `GetWheelAppliedTorque`: applied torque on the wheel in N m in the
    /// axes of its center of mass frame, the gyroscopic term included.
    pub fn wheel_applied_torque(&self, wheel: Wheel) -> Option<Vec3> {
        self.state.applied(Part::Wheel(wheel).index()).map(|a| a.1)
    }

    /// `GetWheelTracTorque`: `GetMotorTorque` of the drive speed motor in N
    /// m after the last step; zero under DC motor control and before the
    /// first step, as the C++ motor reports then.
    pub fn wheel_traction_torque(&self, wheel: Wheel) -> f64 {
        self.state.traction_torque(wheel as usize)
    }

    /// `GetSteerMotor(id)->GetMotorAngle()` in rad, counted at the end of the last step.
    pub fn steer_motor_angle(&self, wheel: Wheel) -> f64 {
        self.angle_motor(self.steer[wheel as usize]).0
    }

    /// `GetSteerMotor(id)->GetMotorAngleDt()` in rad/s.
    pub fn steer_motor_rate(&self, wheel: Wheel) -> f64 {
        self.angle_motor(self.steer[wheel as usize]).1
    }

    /// `GetMotorAngle` of the lift motor of `wheel` in rad.
    pub fn lift_motor_angle(&self, wheel: Wheel) -> f64 {
        self.angle_motor(self.lift[wheel as usize]).0
    }

    fn angle_motor(&self, k: usize) -> (f64, f64) {
        self.state
            .angle_motor_state(k)
            .unwrap_or((f64::NAN, f64::NAN))
    }

    /// `GetDriveMotor(id)->GetMotorAngle()` in rad; `None` under DC motor
    /// control, where the C++ returns an empty pointer.
    pub fn drive_motor_angle(&self, wheel: Wheel) -> Option<f64> {
        self.state.drive_motor(wheel as usize).map(|m| m.0)
    }

    /// `GetDriveMotor(id)->GetMotorAngleDt()` in rad/s; `None` under DC motor control.
    pub fn drive_motor_rate(&self, wheel: Wheel) -> Option<f64> {
        self.state.drive_motor(wheel as usize).map(|m| m.1)
    }

    /// Length, rate and force of the suspension spring of `wheel`.
    pub fn spring_state(&self, wheel: Wheel) -> Option<crate::physics::SpringState> {
        self.state.system.spring_state(self.springs[wheel as usize])
    }
}

impl RoverModel for Viper {
    fn state(&self) -> &RoverSystem {
        &self.state
    }

    fn state_mut(&mut self) -> &mut RoverSystem {
        &mut self.state
    }
}
