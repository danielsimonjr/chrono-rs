//! Turtlebot 2 assembly following `TurtleBot` (`src/chrono_models/robot/turtlebot`).
//!
//! The robot has 26 rigid bodies in the creation order of the C++ class:
//! chassis, bottom, middle and top plate, then a driven and a passive wheel
//! on each side, then a short bottom rod, a short middle rod and a long top
//! rod for each of the six rod positions. Each body takes its mass,
//! center of mass and inertia from its triangle mesh at the part density, as
//! `Turtlebot_Part::Initialize` does: `RepairDuplicateVertices(1e-9)`,
//! `ComputeMassProperties` and the principal inertia. The reference frame of a
//! body is the mesh origin, placed at the chassis frame times the constant
//! offset of the part.
//!
//! The 40 links are, in C++ order: a speed motor with a revolute guide on each
//! driven wheel, a revolute joint on each passive wheel, and six rigid joints
//! for each rod position that connect chassis, rods and plates. Units are
//! meters, kilograms, seconds and radians. The base pose is the chassis
//! reference frame. The wheel motors turn the chassis relative to the wheel
//! about the link axis, so the default speed of -pi rad/s is the C++ value.
//!
//! The assembly matches the C++ robot to 1e-15. The rigid joints are
//! redundant, so a PSOR iterate that has not converged depends on the row
//! formulation and order. The C++ wheel motor is one six-row
//! `ChLinkMotorRotationSpeed`; the port uses a revolute joint and a drive row.
//! At the default 2000 sweeps the C++ itself has not converged after the
//! first step of 1/512 s: its state moves by 5e-4 when the sweeps rise to
//! 20000, and the Rust and C++ wheel speeds differ by 4.9e-6 m/s. Both
//! iterations converge to one result as the sweeps rise
//! ([`Turtlebot::set_solver_sweeps`]): at 80000 sweeps the Rust and C++ runs
//! of 64 steps agree to 2.2e-11. At 20000 sweeps the Rust run is 2.3e-9 from
//! that result and the C++ run 1.6e-8. Collision shapes are not modeled.
//! The C++ robot enables mesh collision on every part, so a run on a floor is
//! open.

use super::part;
use crate::{
    drive::Drive,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Nsc, System},
    solver::ChronoPsor,
};

pub use super::part::PartState;
use std::f64::consts::{FRAC_PI_2, PI};
use std::fmt;

/// Text of the eight meshes of `data/robot/turtlebot`, in Wavefront OBJ format.
#[derive(Clone, Copy, Debug)]
pub struct Meshes<'a> {
    /// `chassis.obj`
    pub chassis: &'a str,
    /// `active_wheel.obj`
    pub active_wheel: &'a str,
    /// `passive_wheel.obj`
    pub passive_wheel: &'a str,
    /// `support_rod_short.obj`
    pub rod_short: &'a str,
    /// `support_rod_long.obj`
    pub rod_long: &'a str,
    /// `plate_1.obj`, the bottom plate
    pub plate_1: &'a str,
    /// `plate_2.obj`, the middle plate
    pub plate_2: &'a str,
    /// `plate_3.obj`, the top plate
    pub plate_3: &'a str,
}

/// Driven wheel of `turtlebot::WheelID`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wheel {
    /// Left driven wheel, `LD`.
    Left,
    /// Right driven wheel, `RD`.
    Right,
}

/// Reason the robot cannot be built or advanced.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TurtlebotError {
    /// A mesh is not valid OBJ text, or it has no usable mass properties.
    Mesh(&'static str),
    /// The base pose is not finite.
    Pose,
    /// A body or joint is invalid.
    Assembly,
    /// The time step is not positive and finite, or the step failed.
    Step,
}

impl fmt::Display for TurtlebotError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TurtlebotError::Mesh(name) => write!(f, "the {name} mesh is invalid"),
            TurtlebotError::Pose => f.write_str("the base pose is not finite"),
            TurtlebotError::Assembly => f.write_str("the robot assembly is invalid"),
            TurtlebotError::Step => f.write_str("the time step failed"),
        }
    }
}

impl std::error::Error for TurtlebotError {}

/// Link kind of the assembly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkKind {
    /// `ChLinkLockLock`.
    Lock,
    /// `ChLinkLockRevolute`.
    Revolute,
    /// `ChLinkMotorRotationSpeed`.
    Motor,
}

/// Link between two bodies at a world frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Link {
    /// Link kind.
    pub kind: LinkKind,
    /// First body index. For a motor this is the wheel.
    pub first: usize,
    /// Second body index.
    pub second: usize,
    /// World frame of the link.
    pub frame: Frame,
}

const NAMES: [&str; 8] = [
    "chassis",
    "bottom_plate",
    "middle_plate",
    "top_plate",
    "LDWheel",
    "FPWheel",
    "RDWheel",
    "RPWheel",
];

// Short bottom, short middle and long top rod positions relative to the chassis.
const BOTTOM_RODS: [[f64; 3]; 6] = [
    [-0.0565, 0.11992, 0.09615],
    [0.0535, 0.11992, 0.09615],
    [0.11850, 0.08192, 0.09615],
    [0.11850, -0.08192, 0.09615],
    [0.0535, -0.11992, 0.09615],
    [-0.0565, -0.11992, 0.09615],
];
const MIDDLE_RODS: [[f64; 3]; 6] = [
    [-0.10394, 0.09792, 0.15015],
    [-0.0015, 0.16192, 0.15015],
    [0.0687, 0.13132, 0.15015],
    [0.0687, -0.13132, 0.15015],
    [-0.0015, -0.16192, 0.15015],
    [-0.10394, -0.09792, 0.15015],
];
const TOP_RODS: [[f64; 3]; 6] = [
    [-0.10394, 0.09792, 0.20615],
    [-0.0015, 0.16192, 0.20615],
    [0.0687, 0.13132, 0.20615],
    [0.0687, -0.13132, 0.20615],
    [-0.0015, -0.16192, 0.20615],
    [-0.10394, -0.09792, 0.20615],
];
const BOTTOM_PLATE: [f64; 3] = [0., 0., 0.14615];
const MIDDLE_PLATE: [f64; 3] = [0., 0., 0.20015];
const TOP_PLATE: [f64; 3] = [0., 0., 0.40615];
const DRIVE_WHEEL: [f64; 3] = [0., 0.11505, 0.03735];
const PASSIVE_WHEEL: [f64; 3] = [0.11505, 0., 0.02015];
const SOLVER_SWEEPS: usize = 2000;

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// A Turtlebot in a rigid-body system with its motors.
#[derive(Clone, Debug)]
pub struct Turtlebot {
    system: System,
    links: Vec<Link>,
    motors: [usize; 2],
}

impl Turtlebot {
    /// Builds the robot at the chassis reference pose, as the constructor and
    /// `Initialize` of `TurtleBot` do. Gravity is `gravity` in m/s^2. The two
    /// motors start at -pi rad/s. The solver is `ChSolverPSOR` with 2000 sweeps
    /// and tolerance zero.
    pub fn new(
        meshes: &Meshes<'_>,
        position: Vec3,
        rotation: Quat,
        gravity: Vec3,
    ) -> Result<Turtlebot, TurtlebotError> {
        let base = part::base_pose(position, rotation)
            .filter(|_| gravity.is_finite())
            .ok_or(TurtlebotError::Pose)?;
        let load = |text: &str, name: &'static str| {
            part::mesh_properties(text).ok_or(TurtlebotError::Mesh(name))
        };
        let props = [
            load(meshes.chassis, "chassis")?,
            load(meshes.active_wheel, "active_wheel")?,
            load(meshes.passive_wheel, "passive_wheel")?,
            load(meshes.rod_short, "rod_short")?,
            load(meshes.rod_long, "rod_long")?,
            load(meshes.plate_1, "plate_1")?,
            load(meshes.plate_2, "plate_2")?,
            load(meshes.plate_3, "plate_3")?,
        ];
        let [chassis, active, passive, short, long, p1, p2, p3] = props;
        let body = |p, density: f64, offset: [f64; 3]| {
            let reference = base * Frame::new(v(offset), Quat::IDENTITY);
            part::mesh_body(p, density, reference).ok_or(TurtlebotError::Assembly)
        };
        let mut system = System::new(gravity);
        if !system.set_nsc(Some(Nsc::default())) {
            return Err(TurtlebotError::Assembly);
        }
        system.joint_solver = Solver::ChronoPsor;
        let settings = ChronoPsor {
            max_iterations: SOLVER_SWEEPS,
            tolerance: 0.,
            ..Default::default()
        };
        if !system.set_chrono_psor_settings(settings) {
            return Err(TurtlebotError::Assembly);
        }
        // Creation order of `TurtleBot::Initialize`.
        system.add_body(body(&chassis, 100., [0.; 3])?);
        system.add_body(body(&p1, 20., BOTTOM_PLATE)?);
        system.add_body(body(&p2, 20., MIDDLE_PLATE)?);
        system.add_body(body(&p3, 20., TOP_PLATE)?);
        let mut drive_wheel = DRIVE_WHEEL;
        let mut passive_wheel = PASSIVE_WHEEL;
        for _ in 0..2 {
            system.add_body(body(&active, 200., drive_wheel)?);
            system.add_body(body(&passive, 200., passive_wheel)?);
            drive_wheel[1] = -drive_wheel[1];
            passive_wheel[0] = -passive_wheel[0];
        }
        for i in 0..6 {
            system.add_body(body(&short, 100., BOTTOM_RODS[i])?);
            system.add_body(body(&short, 100., MIDDLE_RODS[i])?);
            system.add_body(body(&long, 100., TOP_RODS[i])?);
        }

        let mut links = Vec::with_capacity(40);
        let mut joints = Vec::with_capacity(46);
        let mut motors = [0; 2];
        let z2y = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        let z2x = Quat::from_axis_angle(Vec3::Y, -FRAC_PI_2);
        let place = |offset: [f64; 3], q: Quat| base * Frame::new(v(offset), q);
        // Returns the index of the last joint that the link added.
        let mut link = |kind: LinkKind,
                        first: usize,
                        second: usize,
                        frame: Frame|
         -> Result<usize, TurtlebotError> {
            let bodies = system.bodies();
            let joint = if kind == LinkKind::Lock {
                Joint::weld_at(first, second, frame.position, bodies)
                    .ok_or(TurtlebotError::Assembly)?
            } else {
                Joint::lock_revolute(first, second, frame, bodies)
                    .ok_or(TurtlebotError::Assembly)?
            };
            joints.push(joint);
            if kind == LinkKind::Motor {
                let axis = frame.rotation.rotate(Vec3::Z);
                let drive = Drive::rotation(second, first, axis, -PI, None, bodies)
                    .ok_or(TurtlebotError::Assembly)?;
                joints.push(Joint::Drive(drive));
            }
            links.push(Link {
                kind,
                first,
                second,
                frame,
            });
            Ok(joints.len() - 1)
        };
        for (side, (wheel, passive)) in [(4, 5), (6, 7)].into_iter().enumerate() {
            let sign = if side == 0 { 1. } else { -1. };
            let at = [DRIVE_WHEEL[0], sign * DRIVE_WHEEL[1], DRIVE_WHEEL[2]];
            motors[side] = link(LinkKind::Motor, wheel, 0, place(at, z2y))?;
            let hinge = [sign * PASSIVE_WHEEL[0], 0., PASSIVE_WHEEL[2]];
            link(LinkKind::Revolute, passive, 0, place(hinge, z2x))?;
        }
        let lift = |p: [f64; 3], dz: f64| [p[0], p[1], p[2] + dz];
        for i in 0..6 {
            let rod = 8 + 3 * i;
            let (bottom, middle, top) = (BOTTOM_RODS[i], MIDDLE_RODS[i], TOP_RODS[i]);
            for (first, second, at) in [
                (rod, 0, bottom),
                (rod, 1, lift(bottom, 0.05)),
                (rod + 1, 1, bottom),
                (rod + 1, 2, lift(middle, 0.05)),
                (rod + 2, 2, top),
                (rod + 2, 3, lift(top, 0.2)),
            ] {
                link(LinkKind::Lock, first, second, place(at, Quat::IDENTITY))?;
            }
        }
        system.joints = joints;
        Ok(Turtlebot {
            system,
            links,
            motors,
        })
    }

    /// Sweeps of the `ChSolverPSOR` solver, 2000 by default, with tolerance
    /// zero. Returns false and changes nothing for zero sweeps or more than
    /// 100000.
    pub fn set_solver_sweeps(&mut self, sweeps: usize) -> bool {
        sweeps > 0
            && self.system.set_chrono_psor_settings(ChronoPsor {
                max_iterations: sweeps,
                tolerance: 0.,
                ..Default::default()
            })
    }

    /// The 40 links in C++ creation order.
    pub fn links(&self) -> &[Link] {
        &self.links
    }

    /// Number of bodies, 26.
    pub fn body_count(&self) -> usize {
        self.system.bodies().len()
    }

    /// Mass properties of body `index` in world axes.
    pub fn part(&self, index: usize) -> Option<PartState> {
        self.system.body(index).map(part::state)
    }

    /// `SetMotorSpeed`: angular speed of a driven wheel in rad/s. Returns
    /// false and changes nothing when the speed is not finite.
    pub fn set_motor_speed(&mut self, speed: f64, wheel: Wheel) -> bool {
        let index = self.motors[wheel as usize];
        if !speed.is_finite() {
            return false;
        }
        match self.system.joints.get_mut(index) {
            Some(Joint::Drive(drive)) => drive.set_speed(speed),
            _ => false,
        }
    }

    /// `GetActiveWheelSpeed`: world velocity of the wheel center of mass in m/s.
    pub fn wheel_speed(&self, wheel: Wheel) -> Vec3 {
        self.system.bodies()[4 + 2 * wheel as usize].velocity
    }

    /// `GetActiveWheelAngVel`: world angular velocity of the wheel in rad/s.
    pub fn wheel_angular_velocity(&self, wheel: Wheel) -> Vec3 {
        self.system.bodies()[4 + 2 * wheel as usize].angular_velocity
    }

    /// Chassis reference frame in the world.
    pub fn chassis_frame(&self) -> Frame {
        self.system.bodies()[0].collision_frame()
    }

    /// Chassis center of mass velocity and angular velocity in the world.
    pub fn chassis_velocity(&self) -> (Vec3, Vec3) {
        let body = &self.system.bodies()[0];
        (body.velocity, body.angular_velocity)
    }

    /// Simulation time in seconds.
    pub fn time(&self) -> f64 {
        self.system.time()
    }

    /// Advances the robot by `dt` seconds. Rejects a step that is not
    /// positive and finite, or a failed solve, and keeps the state.
    pub fn step(&mut self, dt: f64) -> Result<(), TurtlebotError> {
        if !(dt.is_finite() && dt > 0.) {
            return Err(TurtlebotError::Step);
        }
        self.system.step(dt).map_err(|_| TurtlebotError::Step)
    }
}

/// Part names in body order: eight named bodies, then the 18 rods.
pub fn part_name(index: usize) -> Option<String> {
    if let Some(name) = NAMES.get(index) {
        return Some((*name).to_string());
    }
    let k = index.checked_sub(8)?;
    (k < 18).then(|| {
        let level = ["bottom", "middle", "top"][k % 3];
        format!("{}-{level}-rod", k / 3)
    })
}
