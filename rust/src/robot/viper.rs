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
//! each wheel about the wheel's local -Z axis. Units are meters, kilograms,
//! seconds and radians.
//!
//! The C++ wheel computes its mass properties in the constructor, before
//! the left wheels receive the mesh rotation of pi about Z, so all four
//! wheels share the properties of the unrotated mesh. The port keeps that.
//! The assembly and the driver match the C++; stepping and terrain contact
//! are not modeled.

use super::{
    part::{self, PartState},
    rover::{DriveMode, Link, LinkKind, RoverCommand, RoverControl, VIPER},
};
use crate::math::{Frame, Quat, Vec3};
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

/// Reason the rover cannot be built.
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
}

impl fmt::Display for ViperError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ViperError::Mesh(name) => write!(f, "the {name} mesh is invalid"),
            ViperError::Pose => f.write_str("the base pose is not finite"),
            ViperError::Driver => f.write_str("the drive mode is invalid"),
            ViperError::Assembly => f.write_str("the rover assembly is invalid"),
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

/// A Viper rover: parts, links and driver.
#[derive(Clone, Debug)]
pub struct Viper {
    parts: Vec<PartState>,
    links: Vec<Link>,
    control: RoverControl,
}

impl Viper {
    /// Builds the rover at the chassis reference pose with `mode`, as the
    /// constructor, `SetDriver` and `Initialize` of `Viper` do.
    pub fn new(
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
        let at = |p: Vec3, q: Quat| base * Frame::new(p, q);
        let mut parts = Vec::with_capacity(21);
        let mut add = |props, density: f64, offset: Vec3| {
            let body = part::mesh_body(props, density, at(offset, Quat::IDENTITY))
                .ok_or(ViperError::Assembly)?;
            parts.push(part::state(&body));
            Ok::<_, ViperError>(())
        };
        add(&chassis, 165., Vec3::ZERO)?;
        let point = |i: usize, y: f64, z: f64| Vec3::new(SIGNS[i][0] * X, SIGNS[i][1] * y, z);
        for i in 0..4 {
            let side = i % 2;
            add(&wheel, 800., point(i, WHEEL_Y, 0.))?;
            add(&upper[side], 2000., point(i, ARM_Y, ARM_Z))?;
            add(&lower[side], 4500., point(i, ARM_Y, -ARM_Z))?;
            add(&upright[side], 4500., point(i, WHEEL_Y, 0.))?;
        }
        // ChBodyEasyBox(0.1, 0.1, 0.1, 1000) at the wheel position, world-aligned.
        let rod_inertia = 1. / 12. * (0.01 + 0.01);
        for i in 0..4 {
            let center = parts[1 + 4 * i].reference.position;
            let body = part::fixed_body(
                1.,
                Vec3::new(rod_inertia, rod_inertia, rod_inertia),
                Frame::new(center, Quat::IDENTITY),
            )
            .ok_or(ViperError::Assembly)?;
            parts.push(part::state(&body));
        }

        let z2x = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        let z2y = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        let flip = Quat::from_axis_angle(Vec3::X, PI);
        let steer_rot = [Quat::IDENTITY, Quat::IDENTITY, flip, flip];
        let lift_rot = [Quat::IDENTITY, flip, Quat::IDENTITY, flip];
        let drive = if control.speed_motors() {
            LinkKind::SpeedMotor
        } else {
            LinkKind::Revolute
        };
        let mut links = Vec::with_capacity(28);
        for i in 0..4 {
            let (wheel, upper, lower, upright, rod) =
                (1 + 4 * i, 2 + 4 * i, 3 + 4 * i, 4 + 4 * i, 17 + i);
            let upright_lower = point(i, JOINT_Y, -ARM_Z);
            let upright_upper = point(i, JOINT_Y, ARM_Z);
            let arm_lower = point(i, ARM_Y, -ARM_Z);
            let arm_upper = point(i, ARM_Y, ARM_Z);
            let center = point(i, WHEEL_Y, 0.);
            links.push(Link::at(
                LinkKind::Universal,
                lower,
                upright,
                at(upright_lower, Quat::IDENTITY),
            ));
            links.push(Link::at(
                LinkKind::Universal,
                upper,
                upright,
                at(upright_upper, Quat::IDENTITY),
            ));
            links.push(Link::at(
                LinkKind::AngleMotor,
                0,
                lower,
                at(arm_lower, z2x * lift_rot[i]),
            ));
            links.push(Link::at(LinkKind::Revolute, 0, upper, at(arm_upper, z2x)));
            links.push(Link::at(drive, rod, wheel, at(center, z2y)));
            links.push(Link::at(
                LinkKind::AngleMotor,
                rod,
                upright,
                at(center, steer_rot[i]),
            ));
            links.push(Link {
                kind: LinkKind::Spring,
                first: 0,
                second: upright,
                frame: Frame::new(base.transform_point(arm_upper), Quat::IDENTITY),
                end: base.transform_point(upright_lower),
            });
        }
        Ok(Viper {
            parts,
            links,
            control,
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

    /// The 21 parts in C++ body order.
    pub fn parts(&self) -> &[PartState] {
        &self.parts
    }

    /// The 28 links in C++ creation order.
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

    /// `Viper::Update` at `time` with the drive shaft speeds in rad/s.
    pub fn update(&mut self, time: f64, shaft_speeds: &[f64; 4]) -> Option<RoverCommand> {
        self.control.update(time, shaft_speeds)
    }
}
