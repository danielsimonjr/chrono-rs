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
    motor::MotorGauge,
    part::{self, PartState},
    rover::{DriveMode, Link, LinkKind, RoverCommand, RoverControl, VIPER},
};
use crate::{
    coupled::{Coupling, Couplings},
    drive::Drive,
    joints::{Joint, Solver},
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    physics::{Nsc, Spring, System},
    shaft::{checkpoint::Train, Shaft},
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
/// Rotational inertia of each drive shaft in kg m^2.
pub const SHAFT_INERTIA: f64 = 0.1;
/// Largest steering or lift angle in rad that a step accepts. The drive row
/// of an angle motor measures the relative rotation in (-pi, pi).
pub const MAX_MOTOR_ANGLE: f64 = 3.;
const SPRING_STIFFNESS: f64 = 800000.;
const SPRING_DAMPING: f64 = 10000.;

/// Joint indices of the motors of one wheel in [`Viper::system`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Motors {
    // The speed motor, or the revolute joint under DC motor control.
    drive: usize,
    // Drive rows of the angle motors.
    steer: usize,
    lift: usize,
}

/// A Viper rover: parts, links, driver and the rigid-body system that steps them.
#[derive(Clone, Debug)]
pub struct Viper {
    parts: Vec<PartState>,
    links: Vec<Link>,
    control: RoverControl,
    compiled_quirks: bool,
    state: Box<Dynamics>,
}

/// The stepped state of a [`Viper`].
#[derive(Clone, Debug)]
struct Dynamics {
    system: System,
    train: Train,
    couplings: Couplings,
    // System index of the chassis; the rover bodies follow in C++ order.
    first: usize,
    motors: [Motors; 4],
    // Steering, lift and drive motor gauges of each wheel.
    gauges: [[MotorGauge; 3]; 4],
    // Spring indices in the system.
    springs: [usize; 4],
    // Center of mass acceleration and quaternion second derivative of each
    // part at the end of the previous step, for the compiled part getters.
    previous: Vec<(Vec3, Quat)>,
    // Steering and lift angles that the angle motors held in the last step,
    // and whether that step had contacts.
    held: Option<([f64; 4], [f64; 4])>,
    contacted: bool,
}

// Second derivative of the rotation quaternion of `body`, as
// `ChBody::IntStateScatterAcceleration` stores it with `SetAngAccLocal`.
fn qddot(body: &crate::physics::Body) -> Quat {
    let q = body.orientation;
    let w = q.conjugate().rotate(body.angular_velocity) * 0.5;
    let a = q.conjugate().rotate(body.angular_acceleration) * 0.5;
    let dt = q * Quat::new(0., w.x, w.y, w.z);
    let linear = q * Quat::new(0., a.x, a.y, a.z);
    let quadratic = dt * (q.conjugate() * dt);
    Quat::new(
        linear.w + quadratic.w,
        linear.x + quadratic.x,
        linear.y + quadratic.y,
        linear.z + quadratic.z,
    )
}

/// The system of [`Viper::new`]: Chrono's `ChSystemNSC` contact settings,
/// gravity 9.81 m/s^2 along -Z, the recovery speed 0.6 m/s and the
/// Barzilai-Borwein solve to convergence.
pub fn default_system() -> System {
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    system.set_nsc(Some(Nsc::default()));
    system.set_max_penetration_recovery_speed(Some(0.6));
    system.joint_solver = Solver::BarzilaiBorwein;
    system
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
            add(
                &mut system,
                &mut parts,
                mesh_part(&wheel, 800., point(i, WHEEL_Y, 0.)),
            )?;
            add(
                &mut system,
                &mut parts,
                mesh_part(&upper[side], 2000., point(i, ARM_Y, ARM_Z)),
            )?;
            add(
                &mut system,
                &mut parts,
                mesh_part(&lower[side], 4500., point(i, ARM_Y, -ARM_Z)),
            )?;
            add(
                &mut system,
                &mut parts,
                mesh_part(&upright[side], 4500., point(i, WHEEL_Y, 0.)),
            )?;
        }
        // ChBodyEasyBox(0.1, 0.1, 0.1, 1000) at the wheel position, world-aligned.
        let rod_inertia = 1. / 12. * (0.01 + 0.01);
        for i in 0..4 {
            let center = parts[1 + 4 * i].reference.position;
            add(
                &mut system,
                &mut parts,
                part::fixed_body(
                    1.,
                    Vec3::new(rod_inertia, rod_inertia, rod_inertia),
                    Frame::new(center, Quat::IDENTITY),
                ),
            )?;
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
        let mut links = Vec::with_capacity(28);
        let mut joints = std::mem::take(&mut system.joints);
        let mut motors = [Motors::default(); 4];
        let mut gauges = [[MotorGauge::default(); 3]; 4];
        let mut springs = [0; 4];
        let assembly = |_| ViperError::Assembly;
        for i in 0..4 {
            let (wheel, upper, lower, upright, rod) =
                (1 + 4 * i, 2 + 4 * i, 3 + 4 * i, 4 + 4 * i, 17 + i);
            let upright_lower = point(i, JOINT_Y, -ARM_Z);
            let upright_upper = point(i, JOINT_Y, ARM_Z);
            let arm_lower = point(i, ARM_Y, -ARM_Z);
            let arm_upper = point(i, ARM_Y, ARM_Z);
            let center = point(i, WHEEL_Y, 0.);
            let lift_frame = at(arm_lower, z2x * lift_rot[i]);
            let drive_frame = at(center, z2y);
            let steer_frame = at(center, steer_rot[i]);
            let bodies = system.bodies();
            let s = |local: usize| first + local;
            let universal = |a: usize, b: usize, frame: Frame| {
                Joint::universal(
                    s(a),
                    s(b),
                    frame.position,
                    frame.rotation.rotate(Vec3::X),
                    frame.rotation.rotate(Vec3::Y),
                    bodies,
                )
                .ok_or(ViperError::Assembly)
            };
            // An angle motor: the revolute rows and a drive row about frame Z.
            let angle_motor = |a: usize, b: usize, frame: Frame, joints: &mut Vec<Joint>| {
                let axis = frame.rotation.rotate(Vec3::Z);
                joints.push(
                    Joint::lock_revolute(s(a), s(b), frame, bodies).ok_or(ViperError::Assembly)?,
                );
                let drive = Drive::angular_constant(s(a), s(b), axis, MAX_MOTOR_ANGLE, bodies)
                    .ok_or(ViperError::Assembly)?;
                joints.push(Joint::Drive(drive));
                Ok::<_, ViperError>(joints.len() - 1)
            };
            for (a, frame) in [(lower, upright_lower), (upper, upright_upper)] {
                let frame = at(frame, Quat::IDENTITY);
                joints.push(universal(a, upright, frame)?);
                links.push(Link::at(LinkKind::Universal, a, upright, frame));
            }
            motors[i].lift = angle_motor(0, lower, lift_frame, &mut joints)?;
            links.push(Link::at(LinkKind::AngleMotor, 0, lower, lift_frame));
            let hinge = at(arm_upper, z2x);
            joints.push(
                Joint::lock_revolute(s(0), s(upper), hinge, bodies).ok_or(ViperError::Assembly)?,
            );
            links.push(Link::at(LinkKind::Revolute, 0, upper, hinge));
            joints.push(
                if speed {
                    Joint::rotation_speed(s(rod), s(wheel), drive_frame, 0., 0., bodies)
                } else {
                    Joint::lock_revolute(s(rod), s(wheel), drive_frame, bodies)
                }
                .ok_or(ViperError::Assembly)?,
            );
            motors[i].drive = joints.len() - 1;
            links.push(Link::at(drive_kind, rod, wheel, drive_frame));
            motors[i].steer = angle_motor(rod, upright, steer_frame, &mut joints)?;
            links.push(Link::at(LinkKind::AngleMotor, rod, upright, steer_frame));
            let gauge = |a: usize, b: usize, frame: Frame| {
                MotorGauge::new(s(a), s(b), frame, bodies).ok_or(ViperError::Assembly)
            };
            gauges[i] = [
                gauge(rod, upright, steer_frame)?,
                gauge(0, lower, lift_frame)?,
                gauge(rod, wheel, drive_frame)?,
            ];
            let spring = Link {
                kind: LinkKind::Spring,
                first: 0,
                second: upright,
                frame: Frame::new(base.transform_point(arm_upper), Quat::IDENTITY),
                end: base.transform_point(upright_lower),
            };
            let geometry = Spring {
                a: s(0),
                b: s(upright),
                local_a: bodies[s(0)].point_to_local(spring.frame.position),
                local_b: bodies[s(upright)].point_to_local(spring.end),
                rest_length: spring.rest_length(),
                stiffness: SPRING_STIFFNESS,
                damping: SPRING_DAMPING,
            };
            springs[i] = system.spring_count();
            system.add_link(geometry).map_err(assembly)?;
            links.push(spring);
        }
        system.joints = joints;
        let mut train = Train::default();
        let mut couplings = Couplings::default();
        for i in 0..4 {
            train.shafts.push(Shaft {
                inertia: SHAFT_INERTIA,
                ..Shaft::default()
            });
            let link = Coupling::Rotation {
                shaft: train.shafts.len() - 1,
                body: first + 1 + 4 * i,
                axis: -Vec3::Z,
            };
            couplings
                .add(link, &system, &train)
                .ok_or(ViperError::Assembly)?;
        }
        Ok(Viper {
            parts,
            links,
            control,
            compiled_quirks: false,
            state: Box::new(Dynamics {
                system,
                train,
                couplings,
                first,
                motors,
                gauges,
                springs,
                previous: vec![(Vec3::ZERO, Quat::new(0., 0., 0., 0.)); 17],
                held: None,
                contacted: false,
            }),
        })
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
    /// the motors and shafts, then one step of `step` seconds. Rejects a
    /// step that is not positive and finite, a command that the motors do
    /// not take (a steering or lift angle beyond [`MAX_MOTOR_ANGLE`]) or a
    /// failed solve, and keeps the state, the driver included.
    pub fn step(&mut self, step: f64) -> Result<(), ViperError> {
        if !(step.is_finite() && step > 0.) {
            return Err(ViperError::Step);
        }
        let mut control = self.control.clone();
        let command = control
            .update(self.state.system.time(), &self.shaft_speeds())
            .ok_or(ViperError::Step)?;
        let mut system = self.state.system.clone();
        let mut train = self.state.train.clone();
        let mut couplings = self.state.couplings.clone();
        // ChLinkMotorRotationAngle takes its position residual from the
        // last Update. DoStepDynamics updates afresh on the first step and
        // when this step or the last one has NSC contacts
        // (ChSystem.cpp:1660-1672); otherwise the residual is that of the
        // end of the last step, which holds the angles of the last command.
        // A ChFunctionConst has no rate, so the new angles act one step late.
        let contacted = system.contacts().is_ok_and(|hits| !hits.is_empty());
        let (steer, lift) = match self.state.held {
            Some(held) if !contacted && !self.state.contacted => held,
            _ => (command.steer, command.lift),
        };
        for (i, m) in self.state.motors.iter().enumerate() {
            let angle = |value: f64, index: usize, system: &mut System| {
                let input = -value / MAX_MOTOR_ANGLE;
                match system.joints.get_mut(index) {
                    Some(Joint::Drive(d)) => d.set_steering(input),
                    _ => false,
                }
            };
            if !angle(steer[i], m.steer, &mut system)
                || !angle(lift[i], m.lift, &mut system)
                || command.steer[i].abs() > MAX_MOTOR_ANGLE
                || command.lift[i].abs() > MAX_MOTOR_ANGLE
            {
                return Err(ViperError::Step);
            }
            if let Some(drive) = command.drive.get(i) {
                let set = system
                    .joints
                    .get_mut(m.drive)
                    .is_some_and(|j| j.set_rotation_speed(drive[0]));
                if !set {
                    return Err(ViperError::Step);
                }
            }
            if let (Some(shaft), Some(&load)) = (train.shafts.get_mut(i), command.shaft_load.get(i))
            {
                shaft.torque = load;
            }
        }
        couplings
            .step(&mut system, &mut train, step)
            .map_err(|_| ViperError::Step)?;
        let mut gauges = self.state.gauges;
        for gauge in gauges.iter_mut().flatten() {
            gauge.angle = gauge.counted(system.bodies()).ok_or(ViperError::Step)?;
        }
        let parts = &self.state.system.bodies()[self.state.first..self.state.first + 17];
        self.state.previous = parts.iter().map(|b| (b.acceleration, qddot(b))).collect();
        self.state.held = Some((command.steer, command.lift));
        self.state.contacted = contacted;
        self.control = control;
        self.state.system = system;
        self.state.train = train;
        self.state.couplings = couplings;
        self.state.gauges = gauges;
        Ok(())
    }

    /// Simulation time in seconds.
    pub fn time(&self) -> f64 {
        self.state.system.time()
    }

    /// The rigid-body system of the rover.
    pub fn system(&self) -> &System {
        &self.state.system
    }

    /// System index of the body of `part`.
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
        let body = self.state.system.body(self.body_index(part))?;
        let mut motion = body.reference_moving_frame();
        if self.compiled_quirks {
            let (a, qdd) = *self.state.previous.get(part.index())?;
            // ChFrameMoving::TransformLocalToParent with the stale second
            // derivatives and the current pose and first derivatives.
            let q = body.orientation;
            let w = q.conjugate().rotate(body.angular_velocity) * 0.5;
            let qdt = q * Quat::new(0., w.x, w.y, w.z);
            let r = body.reference_to_com.position;
            let p = Quat::new(0., r.x, r.y, r.z);
            motion.acceleration = a
                + (qdd * p * q.conjugate()).vector() * 2.
                + (qdt * p * qdt.conjugate()).vector() * 2.;
            let q_ref = q * body.reference_to_com.rotation;
            let qdd_ref = qdd * body.reference_to_com.rotation;
            motion.angular_acceleration = (qdd_ref * q_ref.conjugate()).vector() * 2.;
        }
        Some(motion)
    }

    /// Reproduces the compiled C++ where it departs from its documentation:
    /// the part accelerations of the step before (see [`Self::part_motion`]).
    pub fn set_compiled_quirks(&mut self, quirks: bool) {
        self.compiled_quirks = quirks;
    }

    /// Pose and motion of the center of the steering rod of `wheel`.
    pub fn steering_rod_motion(&self, wheel: Wheel) -> Option<MovingFrame> {
        let body = self.state.system.body(self.steering_rod_index(wheel))?;
        Some(body.reference_moving_frame())
    }

    /// `ChShaft::GetPosDt` of each drive shaft in rad/s.
    pub fn shaft_speeds(&self) -> [f64; 4] {
        let speed = |i: usize| self.state.train.shafts.get(i).map_or(0., |s| s.speed);
        [speed(0), speed(1), speed(2), speed(3)]
    }

    /// `ChShaft::GetAppliedLoad` of the drive shaft of `wheel` in N m.
    pub fn shaft_load(&self, wheel: Wheel) -> f64 {
        self.state
            .train
            .shafts
            .get(wheel as usize)
            .map_or(0., |s| s.torque)
    }

    /// `GetWheelContactForce`: contact force on the wheel in N in world axes.
    pub fn wheel_contact_force(&self, wheel: Wheel) -> Vec3 {
        self.contact(wheel).0
    }

    /// `GetWheelContactTorque`: contact torque on the wheel in N m about its
    /// center of mass, in the axes of its center of mass frame.
    pub fn wheel_contact_torque(&self, wheel: Wheel) -> Vec3 {
        self.contact(wheel).1
    }

    fn contact(&self, wheel: Wheel) -> (Vec3, Vec3) {
        self.state
            .system
            .contact_load(self.body_index(Part::Wheel(wheel)))
            .map_or((Vec3::ZERO, Vec3::ZERO), |c| (c.force, c.torque))
    }

    /// `GetWheelAppliedForce`: applied force on the wheel in N in world
    /// axes (`ChSystem::GetBodyAppliedForce`), gravity included.
    pub fn wheel_applied_force(&self, wheel: Wheel) -> Option<Vec3> {
        self.state
            .system
            .applied_load(self.body_index(Part::Wheel(wheel)))
            .map(|a| a.force)
    }

    /// `GetWheelAppliedTorque`: applied torque on the wheel in N m in the
    /// axes of its center of mass frame, the gyroscopic term included.
    pub fn wheel_applied_torque(&self, wheel: Wheel) -> Option<Vec3> {
        self.state
            .system
            .applied_load(self.body_index(Part::Wheel(wheel)))
            .map(|a| a.torque)
    }

    /// `GetWheelTracTorque`: `GetMotorTorque` of the drive speed motor in N
    /// m after the last step; zero under DC motor control and before the
    /// first step, as the C++ motor reports then.
    pub fn wheel_traction_torque(&self, wheel: Wheel) -> f64 {
        let index = self.state.motors[wheel as usize].drive;
        if !self.control.speed_motors() {
            return 0.;
        }
        let joint = self.state.system.joints.get(index);
        joint
            .zip(self.state.system.link_reaction(index))
            .and_then(|(j, r)| j.rotation_speed_torque(r, self.state.system.bodies()))
            .unwrap_or(0.)
    }

    /// `GetSteerMotor(id)->GetMotorAngle()` in rad, counted at the end of the last step.
    pub fn steer_motor_angle(&self, wheel: Wheel) -> f64 {
        self.state.gauges[wheel as usize][0].angle
    }

    /// `GetMotorAngle` of the lift motor of `wheel` in rad.
    pub fn lift_motor_angle(&self, wheel: Wheel) -> f64 {
        self.state.gauges[wheel as usize][1].angle
    }

    /// `GetDriveMotor(id)->GetMotorAngle()` in rad; `None` under DC motor
    /// control, where the C++ returns an empty pointer.
    pub fn drive_motor_angle(&self, wheel: Wheel) -> Option<f64> {
        self.control
            .speed_motors()
            .then(|| self.state.gauges[wheel as usize][2].angle)
    }

    /// `GetDriveMotor(id)->GetMotorAngleDt()` in rad/s; `None` under DC motor control.
    pub fn drive_motor_rate(&self, wheel: Wheel) -> Option<f64> {
        if !self.control.speed_motors() {
            return None;
        }
        self.state.gauges[wheel as usize][2].rate(self.state.system.bodies())
    }

    /// `GetSteerMotor(id)->GetMotorAngleDt()` in rad/s.
    pub fn steer_motor_rate(&self, wheel: Wheel) -> Option<f64> {
        self.state.gauges[wheel as usize][0].rate(self.state.system.bodies())
    }

    /// Length, rate and force of the suspension spring of `wheel`.
    pub fn spring_state(&self, wheel: Wheel) -> Option<crate::physics::SpringState> {
        self.state
            .system
            .spring_state(self.state.springs[wheel as usize])
    }
}
