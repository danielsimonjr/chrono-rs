//! Curiosity Mars rover following `Curiosity` (`src/chrono_models/robot/curiosity`).
//!
//! The rover has 18 rigid bodies in the creation order of the C++ class:
//! chassis, differential bar, then for each side (left, right) the rocker,
//! the bogie, the differential link, the front (rocker) upright and the
//! back (bogie) upright, then the six wheels (left front, right front, left
//! middle, right middle, left back, right back). The rockers and bogies
//! (2000 kg/m^3), the differential bar and links (1000 kg/m^3) take their
//! mass properties from the collision meshes of `data/robot/curiosity/col`.
//! The chassis (750 kg, or 200 kg for the scarecrow), the uprights (6 kg)
//! and the wheels (a thin aluminum shell of radius 0.25 m, width 0.4 m and
//! thickness 0.8 mm) have fixed mass and diagonal inertia at the reference
//! frame. The right uprights are turned by pi about Z.
//!
//! The 19 links are, in C++ order: six drive motors (speed motors, or
//! revolute joints under DC motor control) between the front uprights, the
//! bogies and the back uprights and their wheels; the rocker and the bogie
//! steering angle motors; the differential revolute joints; the rocker to
//! chassis and the bogie to rocker revolute joints. A drive shaft of inertia
//! 0.1 kg m^2 connects to each wheel about the wheel's local -Y axis. Units
//! are meters, kilograms, seconds and radians.
//!
//! `CuriosityDriver::SetSteering(angle, id)` writes `steer_angles[id]` of a
//! four-element array, so the back wheels `C_LB` and `C_RB` (4 and 5) write
//! past its end. [`Curiosity::set_steering`] stores the back wheels in the
//! slots that `Update` reads for the bogie motors (2 and 3). The assembly
//! and the driver match the C++; stepping and terrain contact are not
//! modeled.

use super::{
    part::{self, PartState},
    rover::{DriveMode, Link, LinkKind, RoverCommand, RoverControl, CURIOSITY},
};
use crate::math::{Frame, Quat, Vec3};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fmt;

/// Text of the collision meshes of `data/robot/curiosity/col`, in Wavefront OBJ format.
#[derive(Clone, Copy, Debug)]
pub struct Meshes<'a> {
    /// `curiosity_F_L_arm.obj`, the left rocker
    pub rocker_left: &'a str,
    /// `curiosity_F_R_arm.obj`, the right rocker
    pub rocker_right: &'a str,
    /// `curiosity_B_L_arm.obj`, the left bogie
    pub bogie_left: &'a str,
    /// `curiosity_B_R_arm.obj`, the right bogie
    pub bogie_right: &'a str,
    /// `curiosity_balancer.obj`, the differential bar
    pub balancer: &'a str,
    /// `curiosity_bar_L.obj`, the left differential link
    pub bar_left: &'a str,
    /// `curiosity_bar_R.obj`, the right differential link
    pub bar_right: &'a str,
}

/// Chassis of `CuriosityChassisType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chassis {
    /// `FullRover`: 750 kg.
    FullRover,
    /// `Scarecrow`: 200 kg.
    Scarecrow,
}

/// Wheel of `CuriosityWheelID`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wheel {
    /// `C_LF`
    LeftFront,
    /// `C_RF`
    RightFront,
    /// `C_LM`
    LeftMiddle,
    /// `C_RM`
    RightMiddle,
    /// `C_LB`
    LeftBack,
    /// `C_RB`
    RightBack,
}

/// Reason the rover cannot be built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CuriosityError {
    /// A mesh is not valid OBJ text, or it has no usable mass properties.
    Mesh(&'static str),
    /// The base pose is not finite.
    Pose,
    /// The drive mode is invalid.
    Driver,
    /// A body is invalid.
    Assembly,
}

impl fmt::Display for CuriosityError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CuriosityError::Mesh(name) => write!(f, "the {name} mesh is invalid"),
            CuriosityError::Pose => f.write_str("the base pose is not finite"),
            CuriosityError::Driver => f.write_str("the drive mode is invalid"),
            CuriosityError::Assembly => f.write_str("the rover assembly is invalid"),
        }
    }
}

impl std::error::Error for CuriosityError {}

const WHEELS: [[f64; 3]; 6] = [
    [1.095, 1.063, 0.249],
    [1.095, -1.063, 0.249],
    [-0.089, 1.194, 0.249],
    [-0.089, -1.194, 0.249],
    [-1.163, 1.063, 0.249],
    [-1.163, -1.063, 0.249],
];
// Steering uprights LF, RF, LB, RB.
const UPRIGHTS: [[f64; 3]; 4] = [
    [1.095, 1.063, 0.64],
    [1.095, -1.063, 0.64],
    [-1.163, 1.063, 0.64],
    [-1.163, -1.063, 0.64],
];
// Rocker (LF, RF) and bogie (LB, RB) pivots.
const PIVOTS: [[f64; 3]; 4] = [
    [0.214, 0.604, 0.8754],
    [0.214, -0.604, 0.8754],
    [-0.54, 0.845, 0.6433],
    [-0.54, -0.845, 0.6433],
];
const DIFF_LEFT: [f64; 3] = [0.214, 0.672, 1.144];
const DIFF_RIGHT: [f64; 3] = [0.214, -0.672, 1.144];
const DIFF_BAR: [f64; 3] = [-0.142, 0.0, 1.172];

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// A Curiosity rover: parts, links and driver.
#[derive(Clone, Debug)]
pub struct Curiosity {
    parts: Vec<PartState>,
    links: Vec<Link>,
    control: RoverControl,
}

impl Curiosity {
    /// Builds the rover at the chassis reference pose with `mode`, as the
    /// constructor, `SetDriver` and `Initialize` of `Curiosity` do. The wheel
    /// type selects only the wheel mesh of the C++, which this port does not
    /// read: the wheel mass is analytic.
    pub fn new(
        meshes: &Meshes<'_>,
        chassis: Chassis,
        position: Vec3,
        rotation: Quat,
        mode: DriveMode,
    ) -> Result<Curiosity, CuriosityError> {
        let base = part::base_pose(position, rotation).ok_or(CuriosityError::Pose)?;
        let control = RoverControl::new(CURIOSITY, mode).ok_or(CuriosityError::Driver)?;
        let load = |text: &str, name: &'static str| {
            part::mesh_properties(text).ok_or(CuriosityError::Mesh(name))
        };
        let rocker = [
            load(meshes.rocker_left, "rocker_left")?,
            load(meshes.rocker_right, "rocker_right")?,
        ];
        let bogie = [
            load(meshes.bogie_left, "bogie_left")?,
            load(meshes.bogie_right, "bogie_right")?,
        ];
        let balancer = load(meshes.balancer, "balancer")?;
        let bar = [
            load(meshes.bar_left, "bar_left")?,
            load(meshes.bar_right, "bar_right")?,
        ];
        let at = |p: [f64; 3], q: Quat| base * Frame::new(v(p), q);
        let mut parts = Vec::with_capacity(18);
        let mut mesh = |props, density: f64, offset: [f64; 3]| {
            let body = part::mesh_body(props, density, at(offset, Quat::IDENTITY))
                .ok_or(CuriosityError::Assembly)?;
            parts.push(part::state(&body));
            Ok::<_, CuriosityError>(())
        };
        let fixed = |mass: f64, gyration: Vec3, reference: Frame| {
            part::fixed_body(mass, gyration * mass, reference)
                .map(|body| part::state(&body))
                .ok_or(CuriosityError::Assembly)
        };
        let chassis_part = match chassis {
            Chassis::FullRover => fixed(750., Vec3::new(0.85, 0.85, 1.), base)?,
            Chassis::Scarecrow => fixed(200., Vec3::new(0.4, 0.4, 0.5), base)?,
        };
        mesh(&balancer, 1000., DIFF_BAR)?;
        let mut sides = Vec::with_capacity(10);
        let steer_rot = Quat::from_axis_angle(Vec3::Z, PI);
        let upright = Vec3::new(0.007, 0.007, 0.004);
        for i in 0..2 {
            mesh(&rocker[i], 2000., PIVOTS[i])?;
            mesh(&bogie[i], 2000., PIVOTS[i + 2])?;
            mesh(&bar[i], 1000., [DIFF_LEFT, DIFF_RIGHT][i])?;
            let q = if i == 0 { Quat::IDENTITY } else { steer_rot };
            sides.push((
                fixed(6., upright, at(UPRIGHTS[i], q))?,
                fixed(6., upright, at(UPRIGHTS[i + 2], q))?,
            ));
        }
        // Thin aluminum shell: side and one face of a cylinder.
        let (radius, width, thickness, density) = (0.25, 0.40, 0.8e-3, 2700.);
        let inner = radius - thickness;
        let volume = (TAU * radius * width + PI * radius * radius) * thickness;
        let g1 = (3. * (radius * radius + inner * inner) + width * width) / 12.;
        let g2 = (radius * radius + inner * inner) / 2.;
        let mut wheels = Vec::with_capacity(6);
        for p in WHEELS {
            wheels.push(fixed(
                density * volume,
                Vec3::new(g1, g2, g1),
                at(p, Quat::IDENTITY),
            )?);
        }
        // Creation order: chassis, bar, per side rocker, bogie, link, uprights, then wheels.
        let mesh_parts = parts;
        let mut parts = vec![chassis_part, mesh_parts[0]];
        for (i, (front, back)) in sides.into_iter().enumerate() {
            parts.extend_from_slice(&mesh_parts[1 + 3 * i..4 + 3 * i]);
            parts.extend([front, back]);
        }
        parts.extend(wheels);

        // Body indices.
        let (rocker, bogie, link) = ([2, 7], [3, 8], [4, 9]);
        let (front, back) = ([5, 10], [6, 11]);
        let wheel = |i: usize| 12 + i;
        let z2y = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        let drive = if control.speed_motors() {
            LinkKind::SpeedMotor
        } else {
            LinkKind::Revolute
        };
        let mut links = Vec::with_capacity(19);
        let carrier = [front[0], front[1], bogie[0], bogie[1], back[0], back[1]];
        for (i, &c) in carrier.iter().enumerate() {
            links.push(Link::at(drive, c, wheel(i), at(WHEELS[i], z2y)));
        }
        let flip = Quat::from_axis_angle(Vec3::X, PI);
        for i in 0..2 {
            links.push(Link::at(
                LinkKind::AngleMotor,
                front[i],
                rocker[i],
                at(UPRIGHTS[i], flip),
            ));
        }
        for i in 0..2 {
            links.push(Link::at(
                LinkKind::AngleMotor,
                back[i],
                bogie[i],
                at(UPRIGHTS[i + 2], Quat::IDENTITY),
            ));
        }
        links.push(Link::at(
            LinkKind::Revolute,
            1,
            0,
            at(DIFF_BAR, Quat::IDENTITY),
        ));
        let diff = [DIFF_LEFT, DIFF_RIGHT];
        for i in 0..2 {
            links.push(Link::at(
                LinkKind::Revolute,
                rocker[i],
                link[i],
                at(diff[i], z2y),
            ));
        }
        for (i, d) in diff.iter().enumerate() {
            let p = [d[0] + (DIFF_BAR[0] - d[0]), d[1], d[2]];
            links.push(Link::at(
                LinkKind::Revolute,
                link[i],
                1,
                at(p, Quat::IDENTITY),
            ));
        }
        for i in 0..2 {
            links.push(Link::at(
                LinkKind::Revolute,
                rocker[i],
                0,
                at(PIVOTS[i], z2y),
            ));
        }
        for i in 0..2 {
            links.push(Link::at(
                LinkKind::Revolute,
                bogie[i],
                rocker[i],
                at(PIVOTS[i + 2], z2y),
            ));
        }
        Ok(Curiosity {
            parts,
            links,
            control,
        })
    }

    /// Speed driver of `CuriositySpeedDriver(ramp, speed)`.
    pub fn speed_driver(ramp: f64, speed: f64) -> DriveMode {
        DriveMode::Speed { ramp, speed }
    }

    /// `CuriosityDCMotorControl` with the C++ defaults.
    pub fn dc_motor_control() -> DriveMode {
        RoverControl::dc_motor_defaults(6)
    }

    /// The 18 parts in C++ body order.
    pub fn parts(&self) -> &[PartState] {
        &self.parts
    }

    /// The 19 links in C++ creation order.
    pub fn links(&self) -> &[Link] {
        &self.links
    }

    /// `GetRoverMass` in kg.
    pub fn rover_mass(&self) -> f64 {
        self.parts.iter().map(|p| p.mass).sum()
    }

    /// `GetWheelMass` in kg.
    pub fn wheel_mass(&self) -> f64 {
        self.parts[12].mass
    }

    /// The driver.
    pub fn control(&self) -> &RoverControl {
        &self.control
    }

    /// The driver, for its setters.
    pub fn control_mut(&mut self) -> &mut RoverControl {
        &mut self.control
    }

    /// `CuriosityDriver::SetSteering(angle, id)`. The middle wheels are not
    /// steered: the C++ ignores them, and this returns false without change.
    /// Returns false and changes nothing for an angle that is not finite.
    pub fn set_steering(&mut self, angle: f64, wheel: Wheel) -> bool {
        let slot = match wheel {
            Wheel::LeftFront => 0,
            Wheel::RightFront => 1,
            Wheel::LeftMiddle | Wheel::RightMiddle => return false,
            Wheel::LeftBack => 2,
            Wheel::RightBack => 3,
        };
        self.control.set_steering_slot(angle, slot)
    }

    /// `Curiosity::Update` at `time` with the drive shaft speeds in rad/s.
    pub fn update(&mut self, time: f64, shaft_speeds: &[f64; 6]) -> Option<RoverCommand> {
        self.control.update(time, shaft_speeds)
    }
}
