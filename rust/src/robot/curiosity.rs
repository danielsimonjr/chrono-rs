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
//! are meters, kilograms, seconds and radians. [`Curiosity::step`] runs
//! `Update` and `DoStepDynamics` on the system of the rover.
//!
//! `CuriosityDriver::SetSteering(angle, id)` writes `steer_angles[id]` of a
//! four-element array, so the back wheels `C_LB` and `C_RB` (4 and 5) write
//! past its end. [`Curiosity::set_steering`] stores the back wheels in the
//! slots that `Update` reads for the bogie motors (2 and 3). The wheels
//! collide once they have a mesh, see [`RoverModel::set_wheel_mesh`]: their
//! mass does not come from it.

use super::{
    part::{self, PartState},
    rover::{DriveMode, Link, LinkKind, RoverCommand, RoverControl, CURIOSITY},
    rover_parts::{Role, RoverParts},
    rover_step::{Angle, RoverSystem},
};
pub use super::{
    rover_parts::{RoverModel, WheelType},
    rover_step::SHAFT_INERTIA,
};
use crate::{
    joints::Solver,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, Body, System},
};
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

/// Side of a paired part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// Left, +Y.
    Left,
    /// Right, -Y.
    Right,
}

/// A rover part, as the C++ `CuriosityPart` members name them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// `GetChassis`
    Chassis,
    /// The differential bar
    DifferentialBar,
    /// A suspension rocker
    Rocker(Side),
    /// A suspension bogie
    Bogie(Side),
    /// A differential link
    DifferentialLink(Side),
    /// A front steering upright, on the rocker
    RockerUpright(Side),
    /// A back steering upright, on the bogie
    BogieUpright(Side),
    /// `GetWheel(id)`
    Wheel(Wheel),
}

impl Part {
    /// Index of the part in C++ body creation order (0 to 17).
    pub fn index(self) -> usize {
        let side = |s: Side| 5 * s as usize;
        match self {
            Part::Chassis => 0,
            Part::DifferentialBar => 1,
            Part::Rocker(s) => 2 + side(s),
            Part::Bogie(s) => 3 + side(s),
            Part::DifferentialLink(s) => 4 + side(s),
            Part::RockerUpright(s) => 5 + side(s),
            Part::BogieUpright(s) => 6 + side(s),
            Part::Wheel(w) => 12 + w as usize,
        }
    }

    /// The part of C++ body creation order `index`, `None` past 17.
    pub fn from_index(index: usize) -> Option<Part> {
        let side = |i: usize| [Side::Left, Side::Right][(i - 2) / 5];
        Some(match index {
            0 => Part::Chassis,
            1 => Part::DifferentialBar,
            2..=11 => match (index - 2) % 5 {
                0 => Part::Rocker(side(index)),
                1 => Part::Bogie(side(index)),
                2 => Part::DifferentialLink(side(index)),
                3 => Part::RockerUpright(side(index)),
                _ => Part::BogieUpright(side(index)),
            },
            12..=17 => Part::Wheel(Wheel::ALL[index - 12]),
            _ => return None,
        })
    }
}

impl Wheel {
    /// The six wheels in `CuriosityWheelID` order.
    pub const ALL: [Wheel; 6] = [
        Wheel::LeftFront,
        Wheel::RightFront,
        Wheel::LeftMiddle,
        Wheel::RightMiddle,
        Wheel::LeftBack,
        Wheel::RightBack,
    ];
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
    /// A step is rejected: see [`Curiosity::step`].
    Step,
}

impl fmt::Display for CuriosityError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CuriosityError::Mesh(name) => write!(f, "the {name} mesh is invalid"),
            CuriosityError::Pose => f.write_str("the base pose is not finite"),
            CuriosityError::Driver => f.write_str("the drive mode is invalid"),
            CuriosityError::Assembly => f.write_str("the rover assembly is invalid"),
            CuriosityError::Step => f.write_str("the step is rejected"),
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

/// Iterations of the `ChSolverBB` solve of [`default_system`].
pub const BB_ITERATIONS: usize = 2000;

/// The system of [`Curiosity::new`]: Chrono's `ChSystemNSC` contact
/// settings, gravity 9.81 m/s^2 along -Z, the recovery speed 0.6 m/s and
/// `ChSolverBB` with [`BB_ITERATIONS`] iterations and its best iterate. The
/// differential revolute joints close redundant loops, so a solve to a
/// fixed tolerance can fail; `ChSolverBB` stalls at 2000 iterations, where
/// up to 80000 iterations change velocities by less than 5e-8.
pub fn default_system() -> System {
    let mut system = super::rover_step::default_system();
    system.joint_solver = Solver::ChronoBb;
    let settings = BbContactSettings {
        max_iterations: BB_ITERATIONS,
        ..system.bb_contact_settings()
    };
    system.set_bb_contact_settings(settings);
    system
}

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// A Curiosity rover: parts, links, driver and the rigid-body system that steps them.
#[derive(Clone, Debug)]
pub struct Curiosity {
    parts: Vec<PartState>,
    links: Vec<Link>,
    control: RoverControl,
    compiled_quirks: bool,
    state: Box<RoverSystem>,
    // Joint indices of the rocker and the bogie revolute joints, left then right.
    suspension: Vec<usize>,
}

impl Curiosity {
    /// Builds the rover at the chassis reference pose with `mode` in the
    /// [`default_system`], as the constructor, `SetDriver` and `Initialize`
    /// of `Curiosity` do. The wheel mass is analytic: the wheel type selects
    /// only the mesh, which [`RoverModel::set_wheel_mesh`] takes.
    pub fn new(
        meshes: &Meshes<'_>,
        chassis: Chassis,
        position: Vec3,
        rotation: Quat,
        mode: DriveMode,
    ) -> Result<Curiosity, CuriosityError> {
        Curiosity::in_system(default_system(), meshes, chassis, position, rotation, mode)
    }

    /// Builds the rover into `system`, after the bodies that it holds, as
    /// `Curiosity(&sys)`, `SetDriver` and `Initialize` do. The system keeps
    /// its gravity, contact and solver settings.
    pub fn in_system(
        mut system: System,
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
        let mesh = |props, density: f64, offset: [f64; 3]| {
            part::mesh_body(props, density, at(offset, Quat::IDENTITY))
        };
        let fixed = |mass: f64, gyration: Vec3, reference: Frame| {
            part::fixed_body(mass, gyration * mass, reference)
        };
        // Creation order: chassis, bar, per side rocker, bogie, link,
        // uprights, then the wheels.
        let mut bodies: Vec<Option<Body>> = Vec::with_capacity(18);
        bodies.push(match chassis {
            Chassis::FullRover => fixed(750., Vec3::new(0.85, 0.85, 1.), base),
            Chassis::Scarecrow => fixed(200., Vec3::new(0.4, 0.4, 0.5), base),
        });
        bodies.push(mesh(&balancer, 1000., DIFF_BAR));
        let steer_rot = Quat::from_axis_angle(Vec3::Z, PI);
        let upright = Vec3::new(0.007, 0.007, 0.004);
        for i in 0..2 {
            let q = if i == 0 { Quat::IDENTITY } else { steer_rot };
            bodies.extend([
                mesh(&rocker[i], 2000., PIVOTS[i]),
                mesh(&bogie[i], 2000., PIVOTS[i + 2]),
                mesh(&bar[i], 1000., [DIFF_LEFT, DIFF_RIGHT][i]),
                fixed(6., upright, at(UPRIGHTS[i], q)),
                fixed(6., upright, at(UPRIGHTS[i + 2], q)),
            ]);
        }
        // Thin aluminum shell: side and one face of a cylinder.
        let (radius, width, thickness, density) = (0.25, 0.40, 0.8e-3, 2700.);
        let inner = radius - thickness;
        let volume = (TAU * radius * width + PI * radius * radius) * thickness;
        let g1 = (3. * (radius * radius + inner * inner) + width * width) / 12.;
        let g2 = (radius * radius + inner * inner) / 2.;
        for p in WHEELS {
            bodies.push(fixed(
                density * volume,
                Vec3::new(g1, g2, g1),
                at(p, Quat::IDENTITY),
            ));
        }
        let first = system.bodies().len();
        let mut parts = Vec::with_capacity(18);
        for body in bodies {
            let body = body.ok_or(CuriosityError::Assembly)?;
            parts.push(part::state(&body));
            system.add_body(body);
        }

        // Body indices.
        let (rocker, bogie, link) = ([2, 7], [3, 8], [4, 9]);
        let (front, back) = ([5, 10], [6, 11]);
        let wheel = |i: usize| 12 + i;
        let z2y = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        let speed = control.speed_motors();
        let drive = if speed {
            LinkKind::SpeedMotor
        } else {
            LinkKind::Revolute
        };
        let mut shapes = RoverParts::new("curiosity");
        let body = match chassis {
            Chassis::FullRover => "curiosity_chassis",
            Chassis::Scarecrow => "scarecrow_chassis",
        };
        shapes.push("chassis", body, Role::Chassis, false);
        let suspension = [
            ["diff bar", "curiosity_balancer"],
            ["rocker_L", "curiosity_F_L_arm"],
            ["bogie_L", "curiosity_B_L_arm"],
            ["diff link L", "curiosity_bar_L"],
            ["upright_FL", "curiosity_steer"],
            ["upright_RL", "curiosity_steer"],
            ["rocker_R", "curiosity_F_R_arm"],
            ["bogie_R", "curiosity_B_R_arm"],
            ["diff link R", "curiosity_bar_R"],
            ["upright_FR", "curiosity_steer"],
            ["upright_RR", "curiosity_steer"],
        ];
        for [name, file] in suspension {
            shapes.push(name, file, Role::Suspension, false);
        }
        for i in 0..6 {
            shapes.push("wheel", "", Role::Wheel, i % 2 == 1);
        }
        let mut rs = RoverSystem::new(system, first, shapes, 18, speed);
        let failed = CuriosityError::Assembly;
        let mut links = Vec::with_capacity(19);
        let carrier = [front[0], front[1], bogie[0], bogie[1], back[0], back[1]];
        for (i, &c) in carrier.iter().enumerate() {
            let frame = at(WHEELS[i], z2y);
            rs.drive(c, wheel(i), frame).ok_or(failed.clone())?;
            links.push(Link::at(drive, c, wheel(i), frame));
        }
        rs.shafts(-Vec3::Y).ok_or(failed.clone())?;
        let mut add =
            |rs: &mut RoverSystem, kind, a: usize, b: usize, frame: Frame, angle: Option<Angle>| {
                let added = match (kind, angle) {
                    (LinkKind::AngleMotor, Some(source)) => rs.angle_motor(a, b, frame, source),
                    (LinkKind::Revolute, _) => rs.revolute(a, b, frame),
                    _ => None,
                };
                links.push(Link::at(kind, a, b, frame));
                added.ok_or(failed.clone())
            };
        let flip = Quat::from_axis_angle(Vec3::X, PI);
        for i in 0..2 {
            let frame = at(UPRIGHTS[i], flip);
            add(
                &mut rs,
                LinkKind::AngleMotor,
                front[i],
                rocker[i],
                frame,
                Some(Angle::Steer(i)),
            )?;
        }
        for i in 0..2 {
            let frame = at(UPRIGHTS[i + 2], Quat::IDENTITY);
            let source = Some(Angle::Steer(i + 2));
            add(
                &mut rs,
                LinkKind::AngleMotor,
                back[i],
                bogie[i],
                frame,
                source,
            )?;
        }
        add(
            &mut rs,
            LinkKind::Revolute,
            1,
            0,
            at(DIFF_BAR, Quat::IDENTITY),
            None,
        )?;
        let diff = [DIFF_LEFT, DIFF_RIGHT];
        for i in 0..2 {
            add(
                &mut rs,
                LinkKind::Revolute,
                rocker[i],
                link[i],
                at(diff[i], z2y),
                None,
            )?;
        }
        for (i, d) in diff.iter().enumerate() {
            let p = [d[0] + (DIFF_BAR[0] - d[0]), d[1], d[2]];
            add(
                &mut rs,
                LinkKind::Revolute,
                link[i],
                1,
                at(p, Quat::IDENTITY),
                None,
            )?;
        }
        let mut suspension = Vec::with_capacity(4);
        for i in 0..2 {
            suspension.push(add(
                &mut rs,
                LinkKind::Revolute,
                rocker[i],
                0,
                at(PIVOTS[i], z2y),
                None,
            )?);
        }
        for i in 0..2 {
            suspension.push(add(
                &mut rs,
                LinkKind::Revolute,
                bogie[i],
                rocker[i],
                at(PIVOTS[i + 2], z2y),
                None,
            )?);
        }
        Ok(Curiosity {
            parts,
            links,
            control,
            compiled_quirks: false,
            state: Box::new(rs),
            suspension,
        })
    }

    /// `FixSuspension`: locks the rocker and bogie joints at their current angles,
    /// or releases them.
    pub fn fix_suspension(&mut self, fixed: bool) {
        for &joint in &self.suspension {
            self.state.lock(joint, fixed);
        }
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

    /// `Curiosity::Update` and `DoStepDynamics(step)`: the driver update at
    /// the simulation time with the current drive shaft speeds, the
    /// commands (steering clamped to 85 degrees) on the motors and shafts,
    /// then one step of `step` seconds. A new steering angle acts in
    /// this step, as the header of `ChLinkMotorRotationAngle` documents;
    /// with [`Self::set_compiled_quirks`] it acts one step late without
    /// contacts, as compiled: the angle motors take their residual from the
    /// last `Update` (`ChSystem.cpp:1660-1672`). Rejects a step that is not positive and
    /// finite or a failed solve, and keeps the state, the driver included.
    pub fn step(&mut self, step: f64) -> Result<(), CuriosityError> {
        self.state
            .step(&mut self.control, step, self.compiled_quirks)
            .map(|_| ())
            .ok_or(CuriosityError::Step)
    }

    /// Simulation time in seconds.
    pub fn time(&self) -> f64 {
        self.state.system.time()
    }

    /// The rigid-body system of the rover.
    pub fn system(&self) -> &System {
        &self.state.system
    }

    /// System index of the body of `part` (`CuriosityPart::GetBody`).
    pub fn body_index(&self, part: Part) -> usize {
        self.state.first + part.index()
    }

    /// Pose and motion of the reference frame of `part` in the world, as
    /// `GetBody()->GetFrameRefToAbs()` documents it: the accelerations of
    /// the last step. With [`Self::set_compiled_quirks`] those of the step
    /// before, as compiled (`ChTimestepperImplicit.cpp:594-595`).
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

    /// `ChShaft::GetPosDt` of each drive shaft in rad/s.
    pub fn shaft_speeds(&self) -> [f64; 6] {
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

    /// `GetWheelContactTorque`: contact torque on the wheel in N m in the
    /// axes of its center of mass frame.
    pub fn wheel_contact_torque(&self, wheel: Wheel) -> Vec3 {
        self.state.contact(Part::Wheel(wheel).index()).1
    }

    /// `GetWheelAppliedForce`: applied force on the wheel in N in world
    /// axes, gravity included.
    pub fn wheel_applied_force(&self, wheel: Wheel) -> Option<Vec3> {
        self.state.applied(Part::Wheel(wheel).index()).map(|a| a.0)
    }

    /// `GetWheelAppliedTorque`: applied torque on the wheel in N m in the
    /// axes of its center of mass frame, the gyroscopic term included.
    pub fn wheel_applied_torque(&self, wheel: Wheel) -> Option<Vec3> {
        self.state.applied(Part::Wheel(wheel).index()).map(|a| a.1)
    }

    /// `GetWheelTracTorque`: `GetMotorTorque` of the drive speed motor in N
    /// m after the last step; zero under DC motor control.
    pub fn wheel_traction_torque(&self, wheel: Wheel) -> f64 {
        self.state.traction_torque(wheel as usize)
    }

    /// `GetDriveMotor(id)->GetMotorAngle()` in rad; `None` under DC motor control.
    pub fn drive_motor_angle(&self, wheel: Wheel) -> Option<f64> {
        self.state.drive_motor(wheel as usize).map(|m| m.0)
    }

    /// `GetDriveMotor(id)->GetMotorAngleDt()` in rad/s; `None` under DC motor control.
    pub fn drive_motor_rate(&self, wheel: Wheel) -> Option<f64> {
        self.state.drive_motor(wheel as usize).map(|m| m.1)
    }

    /// `GetRockerSteerMotor(side)`: `GetMotorAngle` in rad and
    /// `GetMotorAngleDt` in rad/s.
    pub fn rocker_steer_motor(&self, side: Side) -> (f64, f64) {
        self.steer_motor(side as usize)
    }

    /// `GetBogieSteerMotor(side)`: `GetMotorAngle` in rad and
    /// `GetMotorAngleDt` in rad/s.
    pub fn bogie_steer_motor(&self, side: Side) -> (f64, f64) {
        self.steer_motor(2 + side as usize)
    }

    fn steer_motor(&self, k: usize) -> (f64, f64) {
        self.state
            .angle_motor_state(k)
            .unwrap_or((f64::NAN, f64::NAN))
    }
}

impl RoverModel for Curiosity {
    fn state(&self) -> &RoverSystem {
        &self.state
    }

    fn state_mut(&mut self) -> &mut RoverSystem {
        &mut self.state
    }
}
