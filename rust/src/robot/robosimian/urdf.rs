//! `RoboSimianURDF`: the RoboSimian that `ChParserURDF` builds from
//! `robot/robosimian/rs.urdf`.
//!
//! The model has 43 bodies, a fixed root without mass data, the torso, the
//! four limbs of ten bodies each and the sled, and 42 links. The joints 1 to 7
//! of a limb are angle motors, joint 8 is a speed motor and every fixed joint is
//! a weld. A link whose mass or a moment of inertia is below 1e-6 makes no body:
//! its children join its parent. Only the sled and the wheels collide. Units are
//! meters, kilograms, seconds and radians.
//!
//! The robot has the smooth contacts of a default `ChSystemSMC`. The caller
//! gives the texts and the mesh of the data directory. The visual meshes of the
//! URDF file are not read.

use super::{
    motor_index, parts::Role, ActuationMode, Joint, JointKind, Layout, Limb, LocomotionMode,
    RoboSimian, RoboSimianError, GRAVITY, LINK_NAMES, MOTORS,
};
use crate::{
    chrono_checkpoint::BodyState,
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    physics::{Body, HertzMaterial, Material, System},
    robot::{actuation::Phase, contact, part, shapes::ShapeForm, RobotActuation},
    surface::ConnectedAsset,
    urdf::{Kind, Robot, Shape},
};
use std::fmt::Write;

/// Least mass in kg and moment of inertia in kg m^2 of a link that becomes a body.
const INERTIA_THRESHOLD: f64 = 1e-6;
/// Elasticity of the contact material of the sled and the wheels.
const ELASTICITY: HertzMaterial = HertzMaterial {
    young: 1e7,
    poisson: 0.3_f32 as f64,
};
/// Largest URDF text in bytes and largest sled mesh file in bytes.
pub const MAX_MODEL: usize = 1 << 20;
/// Largest number of steps of [`RoboSimianUrdf::simulate_to_start_pose`].
pub const MAX_STEPS: usize = 1 << 16;
/// Largest checkpoint text in bytes.
pub const MAX_CHECKPOINT: usize = 1 << 20;

/// Files of the data directory that `RoboSimianURDF::Construct` reads.
#[derive(Clone, Copy, Debug)]
pub struct RoboSimianFiles<'a> {
    /// Text of `robot/robosimian/rs.urdf`.
    pub urdf: &'a str,
    /// Bytes of `robot/robosimian/stl/robosim_sled_coll.stl`.
    pub sled: &'a [u8],
    /// Text of `robot/robosimian/actuation/motor_names.txt`, the joint of each actuation.
    pub motor_names: &'a str,
}

/// End of [`RoboSimianUrdf::simulate_to_start_pose`].
#[derive(Clone, Debug, PartialEq)]
pub struct StartPose {
    /// Text of the checkpoint file.
    pub checkpoint: String,
    /// Height of wheel 1 less the wheel radius in m (`wheel_bottom`).
    pub wheel_bottom: f64,
}

/// The robot of `RoboSimianURDF`.
#[derive(Clone, Debug)]
pub struct RoboSimianUrdf {
    robot: RoboSimian,
    model: Robot,
    driver: RobotActuation,
    mode: LocomotionMode,
    directory: String,
    // Limb and motor of each actuation.
    motors: Vec<(Limb, usize)>,
    pose_duration: f64,
    wheel_radius: f64,
    sled: Vec<Vec3>,
    wheel: Vec<(ShapeForm, Frame)>,
    compiled_quirks: bool,
}

// Name of the joint in the table of `RoboSimian`, its limb and its motor.
fn joint_role(name: &str) -> Option<(&'static str, Option<Limb>)> {
    let short = match name {
        "base_to_torso" => return Some(("base_to_torso", None)),
        "sled_joint" => return Some(("sled", None)),
        _ => name.strip_prefix("limb")?,
    };
    let limb = Limb::from_index(short.get(..1)?.parse::<usize>().ok()?.checked_sub(1)?)?;
    let joint = short.get(1..)?.strip_prefix('_')?;
    let data = super::JOINTS.iter().find(|j| j.name == joint)?;
    Some((data.name, Some(limb)))
}

// Shapes of the boxes and cylinders of a link in its reference frame.
fn primitives(link: &crate::urdf::Link) -> Vec<(ShapeForm, Frame)> {
    let shapes = link.collisions.iter().filter_map(|c| {
        let form = match c.shape {
            Shape::Box { size } => ShapeForm::Cuboid(size),
            Shape::Cylinder { radius, length } => ShapeForm::Cylinder {
                radius,
                height: length,
            },
            Shape::Sphere { radius } => ShapeForm::Sphere(radius),
            _ => return None,
        };
        Some((form, c.origin))
    });
    shapes.collect()
}

// Half the X side of the bounding box of `ChBodyGeometry::CalculateAABB` in the reference frame.
fn half_width(shapes: &[(ShapeForm, Frame)]) -> Option<f64> {
    let mut side: Option<(f64, f64)> = None;
    for (form, frame) in shapes {
        let along = |axis: Vec3| frame.rotation.rotate(axis).x;
        let reach = match form {
            ShapeForm::Cuboid(size) => {
                0.5 * ((along(Vec3::X) * size.x).abs()
                    + (along(Vec3::Y) * size.y).abs()
                    + (along(Vec3::Z) * size.z).abs())
            }
            ShapeForm::Sphere(radius) => *radius,
            ShapeForm::Cylinder { radius, height } => {
                let z = along(Vec3::Z);
                0.5 * height * z.abs() + radius * (1. - z * z).max(0.).sqrt()
            }
            _ => continue,
        };
        let (low, high) = (frame.position.x - reach, frame.position.x + reach);
        side = Some(side.map_or((low, high), |(a, b)| (a.min(low), b.max(high))));
    }
    side.map(|(a, b)| 0.5 * (b - a))
}

impl RoboSimianUrdf {
    /// `Construct`: builds the robot with the root at `pose` and attaches the
    /// driver, whose tables are those of `LocomotionMode::tables` with a repeated
    /// cycle. The start pose takes 1 s and its hold 0.5 s, see [`Self::set_durations`].
    ///
    /// `RoboSimianURDF::SetInitialPose` stores a pose that `Construct` never
    /// reads: the compiled root is always at (0, 0, 1.5) without rotation. The
    /// robot here takes `pose`, with `compiled_quirks` the compiled one.
    pub fn new(
        files: RoboSimianFiles,
        mut driver: RobotActuation,
        pose: Frame,
        compiled_quirks: bool,
    ) -> Result<RoboSimianUrdf, RoboSimianError> {
        let base = part::base_pose(pose.position, pose.rotation).ok_or(RoboSimianError::Pose)?;
        let base = if compiled_quirks {
            Frame::new(Vec3::new(0., 0., 1.5), Quat::IDENTITY)
        } else {
            base
        };
        if files.urdf.len() > MAX_MODEL
            || files.sled.len() > MAX_MODEL
            || files.motor_names.len() > super::parts::MAX_NAME
        {
            return Err(RoboSimianError::Model);
        }
        if driver.motors() != MOTORS || !driver.set_time_offsets(1., 0.5) {
            return Err(RoboSimianError::Actuation);
        }
        let model = Robot::parse(files.urdf).map_err(|_| RoboSimianError::Model)?;
        let asset =
            ConnectedAsset::from_stl(files.sled, false).map_err(|_| RoboSimianError::Model)?;
        let sled = asset.mesh.vertices().to_vec();
        let motors = motor_list(files.motor_names).ok_or(RoboSimianError::Model)?;
        let mut robot = assemble(&model, base)?;
        let wheel_link = |limb: Limb| {
            let name = &robot.names[robot.wheel_body(limb)];
            model.links.iter().find(|l| l.name == *name)
        };
        let wheels = Limb::ALL.map(|limb| wheel_link(limb).map(primitives).unwrap_or_default());
        let wheel_radius = half_width(&wheels[0]).ok_or(RoboSimianError::Model)?;
        // The family and the mask of a default collision model.
        let filter = (0, contact::family_mask(&[]));
        robot.elasticity = ELASTICITY;
        let names = robot.names.clone();
        for (index, name) in names.into_iter().enumerate() {
            let limb = Limb::ALL
                .into_iter()
                .find(|&l| index == robot.wheel_body(l));
            let (role, shapes) = match limb {
                Some(limb) => (Role::Link(limb, 9), wheels[limb as usize].clone()),
                None if Some(index) == robot.layout.sled => (Role::Sled, Vec::new()),
                None if index == robot.layout.chassis => (Role::Chassis, Vec::new()),
                None if index == 0 => (Role::Base, Vec::new()),
                None => {
                    let at = index - robot.layout.limbs;
                    let limb = Limb::from_index(at / 10).ok_or(RoboSimianError::Model)?;
                    (Role::Link(limb, at % 10), Vec::new())
                }
            };
            robot.furnish_shapes(index, role, name, shapes, filter)?;
            robot.enable_part(index, matches!(role, Role::Sled | Role::Link(_, 9)));
        }
        if !robot.use_smooth_contacts() {
            return Err(RoboSimianError::Assembly);
        }
        for limb in Limb::ALL {
            robot.shapes.hold_contacts(robot.wheel_body(limb));
        }
        let mount = model.links.iter().find(|l| l.name == "sled");
        let mount = mount.and_then(|l| l.collisions.iter().find(|c| is_mesh(&c.shape)));
        let mount = mount.ok_or(RoboSimianError::Model)?.origin;
        if !robot.set_sled_hull(sled.iter().map(|&p| mount.transform_point(p)).collect()) {
            return Err(RoboSimianError::Model);
        }
        Ok(RoboSimianUrdf {
            robot,
            model,
            driver,
            mode: LocomotionMode::Drive,
            directory: ".".into(),
            motors,
            pose_duration: 1.,
            wheel_radius,
            sled,
            wheel: wheels.into_iter().next().unwrap_or_default(),
            compiled_quirks,
        })
    }

    /// `SetDurationStartPose` and `SetDurationHold` in s. False, with nothing
    /// changed, for a duration that is negative or not finite.
    pub fn set_durations(&mut self, pose: f64, hold: f64) -> bool {
        let changed = self.driver.set_time_offsets(pose, hold);
        if changed {
            self.pose_duration = pose;
        }
        changed
    }

    /// The bodies, links, motors and contacts of the robot. Body 0 is the root,
    /// body 1 the torso, bodies 2 to 41 the limbs and body 42 the sled.
    pub fn robot(&self) -> &RoboSimian {
        &self.robot
    }

    /// `GetURDF`: the parsed model.
    pub fn model(&self) -> &Robot {
        &self.model
    }

    /// `SetLocomotionMode`: the mode that names the checkpoint file, at first
    /// `Drive`. The tables of the mode, [`LocomotionMode::tables`], go to [`Self::new`].
    pub fn set_locomotion_mode(&mut self, mode: LocomotionMode) {
        self.mode = mode;
    }

    /// `GetLocomotionMode`.
    pub fn locomotion_mode(&self) -> LocomotionMode {
        self.mode
    }

    /// `SetOutputDirectory` of the checkpoint file, at first ".". False, with nothing
    /// changed, for a text longer than [`super::MAX_NAME`].
    pub fn set_output_directory(&mut self, directory: &str) -> bool {
        let fits = directory.len() <= super::parts::MAX_NAME;
        if fits {
            self.directory = directory.into();
        }
        fits
    }

    /// The file that the C++ writes in `SimulateToStartPose` and reads in `LoadCheckpoint`.
    /// It writes two slashes before the name, which gives the same file.
    pub fn checkpoint_path(&self) -> String {
        format!("{}/checkpoint.{}.txt", self.directory, self.mode.as_str())
    }

    /// `GetWheelRadius` in m: half the X side of the box around the shapes of wheel 1.
    pub fn wheel_radius(&self) -> f64 {
        self.wheel_radius
    }

    /// `GetSledGeometry`: the vertices of the collision mesh of the sled in m.
    pub fn sled_geometry(&self) -> &[Vec3] {
        &self.sled
    }

    /// `GetWheelGeometry`: the collision shapes of wheel 1 in its reference frame.
    pub fn wheel_geometry(&self) -> &[(ShapeForm, Frame)] {
        &self.wheel
    }

    /// `GetWheelPos`: the center of mass of the wheel of `limb` in m, 0.23 mm along the
    /// wheel axis from the reference frame of [`RoboSimian::wheel_position`].
    pub fn wheel_position(&self, limb: Limb) -> Vec3 {
        self.robot.system.bodies()[self.robot.wheel_body(limb)].position
    }

    /// `FixTorso`: fixes or releases the root, to which the torso is welded.
    pub fn fix_torso(&mut self, fixed: bool) {
        if let Some(body) = self.robot.system.body_mut(0) {
            body.fixed = fixed;
        }
    }

    /// `SetLocomotionPhase`: starts a phase of the driver.
    pub fn set_locomotion_phase(&mut self, phase: Phase) {
        self.driver.set_phase(phase);
    }

    /// `SetVerbose`: [`Self::message`] then gives the line that the driver prints. The C++ also
    /// lists the parsed bodies and joints, which [`Self::model`] holds.
    pub fn set_verbose(&mut self, verbose: bool) {
        self.driver.set_verbose(verbose);
    }

    /// The line that a verbose C++ object prints for the last [`Self::update_actuation`], None
    /// without a change of the phase.
    pub fn message(&self) -> Option<&str> {
        self.driver.message()
    }

    /// The driver of the 32 motors.
    pub fn driver(&self) -> &RobotActuation {
        &self.driver
    }

    /// `UpdateActuation(time)`: updates the driver and gives the negated
    /// actuations to the motors. Returns the phase change of the driver. Rejects
    /// a time that is not finite and changes nothing.
    pub fn update_actuation(
        &mut self,
        time: f64,
    ) -> Result<Option<(Phase, Phase)>, RoboSimianError> {
        if !time.is_finite() {
            return Err(RoboSimianError::Actuation);
        }
        let mut driver = self.driver.clone();
        let change = driver
            .update(time)
            .map_err(|_| RoboSimianError::Actuation)?;
        let mut setpoints = self.robot.setpoints;
        for (&(limb, motor), &value) in self.motors.iter().zip(driver.actuation()) {
            if !setpoints[limb as usize][motor].set(-value, time) {
                return Err(RoboSimianError::Actuation);
            }
        }
        self.robot.setpoints = setpoints;
        self.driver = driver;
        Ok(change)
    }

    /// Sets the function of one motor, 0 to 7 for `joint1` to `joint8`, see
    /// [`RoboSimian::activate`]. [`Self::update_actuation`] replaces it.
    pub fn activate(
        &mut self,
        limb: Limb,
        motor: usize,
        time: f64,
        value: f64,
    ) -> Result<(), RoboSimianError> {
        self.robot.activate(limb, motor, time, value)
    }

    /// `DoStepDynamics(step)` of the system with the motor functions of the last
    /// [`Self::update_actuation`]. See [`RoboSimian::step`].
    pub fn step(&mut self, step: f64) -> Result<(), RoboSimianError> {
        self.robot.step(step)
    }

    /// Adds a fixed floor below the root, see [`RoboSimian::add_floor`].
    pub fn add_floor(&mut self, height: f64, material: Material) -> bool {
        self.robot.add_floor(height, material)
    }

    /// `SimulateToStartPose(step)` without a visualization system: fixes the
    /// root, then updates the actuation and steps until the time exceeds the
    /// duration of the start pose. Rejects a step that is not positive and finite
    /// or that takes more than [`MAX_STEPS`] steps, a robot on a floor, and a
    /// failed step, and changes nothing.
    pub fn simulate_to_start_pose(&mut self, step: f64) -> Result<StartPose, RoboSimianError> {
        let left = (self.pose_duration - self.robot.time()) / step;
        if !(step.is_finite() && step > 0. && left < MAX_STEPS as f64) {
            return Err(RoboSimianError::Step);
        }
        let mut next = self.clone();
        next.fix_torso(true);
        next.free_bodies()?;
        while next.robot.time() <= next.pose_duration {
            next.update_actuation(next.robot.time())?;
            next.step(step)?;
        }
        let end = StartPose {
            checkpoint: next.checkpoint()?,
            wheel_bottom: next.wheel_position(Limb::FrontRight).z - next.wheel_radius,
        };
        *self = next;
        Ok(end)
    }

    // Bodies with a state; the fixed root has none.
    fn free_bodies(&self) -> Result<std::ops::Range<usize>, RoboSimianError> {
        let bodies = self.robot.system.bodies();
        if !bodies[0].fixed || bodies.len() != self.robot.items.len() {
            return Err(RoboSimianError::Checkpoint);
        }
        Ok(1..bodies.len())
    }

    /// Text of the `ChCheckpointASCII` file of the type `SYSTEM`: the time, the
    /// numbers of position and velocity states and the states, one per line. A
    /// body has its center of mass, its rotation, its velocity and its angular
    /// velocity in body axes; a wheel motor has a position state of zero and its
    /// angle as velocity state. The file has no block of accelerations and
    /// multipliers, which `ChCheckpointASCII::LoadState` accepts. Rejects a robot
    /// with a floor or a free root.
    pub fn checkpoint(&self) -> Result<String, RoboSimianError> {
        let range = self.free_bodies()?;
        let bodies = &self.robot.system.bodies()[range];
        let mut positions = Vec::new();
        let mut velocities = Vec::new();
        for body in bodies {
            // The center-of-mass frame of a `ChBodyAuxRef` has the axes of the reference
            // frame, the frame of a `Body` the principal axes.
            let (p, q) = (body.position, body.collision_frame().rotation);
            let v = body.velocity;
            let w = q.conjugate().rotate(body.angular_velocity);
            positions.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            velocities.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
        }
        for limb in Limb::ALL {
            positions.push(0.);
            velocities.push(self.robot.motor_angles(limb)[7]);
        }
        let mut text = String::new();
        let counts = (positions.len(), velocities.len());
        let head = writeln!(
            text,
            "SYSTEM\n{:e}\n{} {}",
            self.robot.time(),
            counts.0,
            counts.1
        );
        head.map_err(|_| RoboSimianError::Checkpoint)?;
        for value in positions.iter().chain(&velocities) {
            writeln!(text, "{value:e}").map_err(|_| RoboSimianError::Checkpoint)?;
        }
        Ok(text)
    }

    /// `LoadCheckpoint`: takes the time and the states of a checkpoint file of
    /// this robot, of [`Self::checkpoint`] or of the C++. The block of
    /// accelerations, multipliers and motor angles of a C++ file is not read: the
    /// motors take their angles from the joints, within half a turn, and the
    /// wheels their turns from the states.
    ///
    /// The compiled function does not restore the motor functions. The first
    /// update of the actuation then gives each motor its angle divided by the
    /// time as rate, and a free robot of the fixture jumps at 1.17 m/s. Here the
    /// motors start at the loaded time with the rate zero, with the compiled
    /// quirks as in C++. Rejects another file, a robot with a floor or a free
    /// root, and changes nothing.
    pub fn load_checkpoint(&mut self, text: &str) -> Result<(), RoboSimianError> {
        let next = self.restored(self.free_bodies()?, text);
        self.robot = next.ok_or(RoboSimianError::Checkpoint)?;
        Ok(())
    }

    fn restored(&self, range: std::ops::Range<usize>, text: &str) -> Option<RoboSimian> {
        if text.len() > MAX_CHECKPOINT {
            return None;
        }
        let mut lines = text.lines();
        if lines.next()?.trim() != "SYSTEM" {
            return None;
        }
        let number = |line: &str| line.trim().parse::<f64>().ok().filter(|x| x.is_finite());
        let time = number(lines.next()?)?;
        let (np, nv) = (7 * range.len() + 4, 6 * range.len() + 4);
        let mut counts = lines.next()?.split_ascii_whitespace();
        let mut same = |n: usize| counts.next()?.parse::<usize>().ok().filter(|&c| c == n);
        same(np)?;
        same(nv)?;
        let states: Vec<f64> = lines.take(np + nv).map(number).collect::<Option<_>>()?;
        let (x, v) = states.split_at_checked(np)?;
        if v.len() != nv {
            return None;
        }
        let mut robot = self.robot.clone();
        for (body, (x, v)) in range.zip(x.as_chunks::<7>().0.iter().zip(v.as_chunks::<6>().0)) {
            let rotation = Quat::new(x[3], x[4], x[5], x[6]);
            let target = robot.system.body_mut(body)?;
            let axes = target.collision_frame().rotation.conjugate() * target.orientation;
            let state = BodyState::new(
                Vec3::new(x[0], x[1], x[2]),
                rotation * axes,
                Vec3::new(v[0], v[1], v[2]),
                rotation.rotate(Vec3::new(v[3], v[4], v[5])),
            )?;
            state.apply(target)?;
        }
        if !robot.system.set_time(time) {
            return None;
        }
        for (limb, gauges) in robot.motor_gauges.iter_mut().enumerate() {
            for (motor, gauge) in gauges.iter_mut().enumerate() {
                gauge.angle = if motor == 7 { v[nv - 4 + limb] } else { 0. };
                gauge.angle = gauge.counted(robot.system.bodies())?;
            }
        }
        if !self.compiled_quirks {
            for point in robot.setpoints.iter_mut().flatten() {
                if !point.reset(time) {
                    return None;
                }
            }
        }
        robot.stepped = false;
        robot.contacted = false;
        Some(robot)
    }
}

fn is_mesh(shape: &Shape) -> bool {
    matches!(shape, Shape::Mesh { .. })
}

// Limb and motor of each of the 32 names, each motor once.
fn motor_list(text: &str) -> Option<Vec<(Limb, usize)>> {
    let mut seen = [[false; 8]; 4];
    let mut motors = Vec::with_capacity(MOTORS);
    for name in text.split_ascii_whitespace().take(MOTORS) {
        let (joint, limb) = joint_role(name)?;
        let (limb, motor) = (limb?, motor_index(joint)?);
        if std::mem::replace(&mut seen[limb as usize][motor], true) {
            return None;
        }
        motors.push((limb, motor));
    }
    (motors.len() == MOTORS).then_some(motors)
}

// `ChParserURDF::PopulateSystem`: the bodies and the links of the tree, the
// children of a link in the order of their joint names.
fn assemble(model: &Robot, base: Frame) -> Result<RoboSimian, RoboSimianError> {
    let error = || RoboSimianError::Model;
    let mut children = vec![Vec::new(); model.links.len()];
    for joint in &model.joints {
        children[joint.parent].push(joint);
    }
    for list in &mut children {
        list.sort_by(|a, b| b.name.cmp(&a.name));
    }
    let mut system = System::new(Vec3::new(0., 0., -GRAVITY));
    let mut names = Vec::new();
    let mut parts = Vec::new();
    let mut joints = Vec::new();
    let mut add = |name: &str, body: Body| {
        parts.push(part::state(&body));
        names.push(name.to_string());
        system.add_body(body)
    };
    // The root has no inertia data and takes the mass and the inertia of a new `ChBodyAuxRef`.
    let root = &model.links[model.root];
    let turned = |l: &crate::urdf::Link| {
        l.inertial
            .is_some_and(|i| i.origin.rotation.vector() != Vec3::ZERO)
    };
    // The checkpoint takes the axes of an inertial frame from the reference frame.
    if root.inertial.is_some() || model.links.iter().any(turned) {
        return Err(error());
    }
    let one = Vec3::new(1., 1., 1.);
    let mut body = part::fixed_body(1., one, base).ok_or_else(error)?;
    body.fixed = true;
    let root_body = add(&root.name, body);
    // Joints to visit with the frame and the body of the parent link.
    let mut stack: Vec<_> = children[model.root]
        .iter()
        .map(|&j| (j, base, root_body))
        .collect();
    while let Some((joint, frame, parent)) = stack.pop() {
        let link = &model.links[joint.child];
        let reference = frame * joint.origin;
        let inertial = link.inertial.filter(|i| {
            let least = i.inertia[0][0].min(i.inertia[1][1]).min(i.inertia[2][2]);
            i.mass.min(least) >= INERTIA_THRESHOLD
        });
        let body = match inertial {
            // The children of a link without a body join its parent.
            None if joint.kind == Kind::Fixed => parent,
            None => return Err(error()),
            Some(i) => {
                let t = i.inertia;
                let mut body = Body::from_local_inertia(
                    i.mass,
                    reference * i.origin,
                    Vec3::new(t[0][0], t[1][1], t[2][2]),
                    Vec3::new(t[0][1], t[0][2], t[1][2]),
                )
                .map_err(|_| error())?;
                let offset = body.frame().inverse() * reference;
                body.set_reference_to_com(offset).map_err(|_| error())?;
                let index = add(&link.name, body);
                let (name, limb) = joint_role(&joint.name).ok_or_else(error)?;
                let (kind, frame) = match joint.kind {
                    Kind::Fixed => (JointKind::Lock, reference),
                    Kind::Revolute => {
                        let axes = joint.axis.direction_axes_as_x(None).ok_or_else(error)?;
                        // Z of the motor frame along the axis.
                        let turn = Matrix33::from_columns(axes[1], axes[2], axes[0]);
                        let turn = Frame::from_rotation_matrix(Vec3::ZERO, turn);
                        let kind = if name == "joint8" {
                            JointKind::SpeedMotor
                        } else {
                            JointKind::AngleMotor
                        };
                        (kind, reference * turn.ok_or_else(error)?)
                    }
                    _ => return Err(error()),
                };
                joints.push(Joint {
                    name,
                    limb,
                    kind,
                    first: parent,
                    second: index,
                    frame,
                });
                index
            }
        };
        stack.extend(children[joint.child].iter().map(|&j| (j, reference, body)));
    }
    // The rest of the robot counts on these places of the bodies.
    let layout = Layout {
        chassis: 1,
        sled: Some(42),
        limbs: 2,
    };
    let expected = |index: usize| match index {
        0 => root.name.clone(),
        1 => "torso".into(),
        42 => "sled".into(),
        _ => format!(
            "limb{}_{}",
            (index - 2) / 10 + 1,
            LINK_NAMES[(index - 2) % 10]
        ),
    };
    if names.len() != 43 || !names.iter().enumerate().all(|(i, n)| *n == expected(i)) {
        return Err(error());
    }
    let robot = RoboSimian::assemble(system, parts, names, joints, ActuationMode::Speed, layout)?;
    let motors = robot.joints.iter().filter(|j| j.kind != JointKind::Lock);
    if motors.count() != MOTORS {
        return Err(error());
    }
    Ok(robot)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn half_width_is_that_of_the_box_around_rotated_shapes() {
        let turned = |x: f64, angle: f64| {
            let position = Vec3::new(x, 5., 7.);
            Frame::new(position, Quat::from_axis_angle(Vec3::Y, angle))
        };
        let cylinder = || ShapeForm::Cylinder {
            radius: 0.1,
            height: 1.,
        };
        let near = |shapes: &[(ShapeForm, Frame)], width: f64| {
            assert!((half_width(shapes).unwrap() - width).abs() < 1e-15);
        };
        near(&[(cylinder(), turned(3., 0.))], 0.1);
        near(&[(cylinder(), turned(3., FRAC_PI_2))], 0.5);
        // At 30 degrees the axis gives a quarter and the end cap cos(30) of the radius.
        let tilted = turned(0., FRAC_PI_2 / 3.);
        near(&[(cylinder(), tilted)], 0.25 + 0.1 * 0.75_f64.sqrt());
        let block = ShapeForm::Cuboid(Vec3::new(1., 9., 3.));
        near(&[(block, turned(0., FRAC_PI_2))], 1.5);
        // A sphere from -0.2 to 0.2 and one from 0.9 to 1.1.
        let ball = |x: f64, r: f64| (ShapeForm::Sphere(r), turned(x, 0.));
        near(&[ball(0., 0.2), ball(1., 0.1)], 0.65);
        assert!(half_width(&[]).is_none());
    }
}
