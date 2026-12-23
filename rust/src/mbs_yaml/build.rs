//! A running world from an [`MbsDescription`]: `ChParserMbsYAML::CreateSystem`,
//! `SetSimulationParameters`, `Populate` and `DoStepDynamics`.
//!
//! Every part of the description becomes an existing Rust element: bodies are
//! `ChBodyAuxRef` frames (REF pose, COM frame, inertia), joints follow `ChJoint`
//! (`ChLinkLock*`, `ChLinkUniversal` or a `ChLoadBodyBodyBushingGeneric` bushing),
//! distance constraints are `ChLinkDistance` rods, TSDA and RSDA elements carry the
//! `ChForceFunctors` laws, body loads are `ChLoadBodyForce` and `ChLoadBodyTorque`,
//! and motors are `ChLinkMotorRotationSpeed` and the three `ChLinkMotorLinear*`
//! kinds. A part that the port cannot build is refused with a [`BuildError`] that
//! names the part and the reason; nothing is ever replaced by a different element.
//! Lengths are in metres, angles in radians, times in seconds, forces in newtons.
use super::description::{
    BodyLoad, IntegratorType, JointType, LoadKind, MbsDescription, MotorActuation, RsdaTorque,
    SolverType, TsdaForce,
};
use super::utils::FunctionSpec;
use super::YamlError;
use crate::coupled::Spindle;
use crate::drive::Drive;
use crate::function_operator::Operator;
use crate::functions::{self, Interpolator};
use crate::geometry::Cuboid;
use crate::joints::{Joint, Mode, Solver};
use crate::loads::{Bushing, Modulation};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{Body, System};
use crate::shaft::MotorFunction;
use crate::tsda::{ForceLaw, Response};
use std::collections::BTreeMap;
use std::f64::consts::FRAC_PI_2;
use std::fmt;

/// The kind of description part that a [`BuildError`] refers to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// The input files themselves (a YAML or a missing file).
    Input,
    Simulation,
    Solver,
    Integrator,
    Body,
    Contact,
    Joint,
    Constraint,
    Tsda,
    Rsda,
    BodyLoad,
    LoadController,
    Motor,
    FeaBeam,
    FeaConstraint,
    /// The fluid file or the coupling of an FSI wrapper.
    Fluid,
}

impl Part {
    pub fn name(self) -> &'static str {
        match self {
            Self::Input => "input",
            Self::Simulation => "simulation",
            Self::Solver => "solver",
            Self::Integrator => "integrator",
            Self::Body => "body",
            Self::Contact => "contact",
            Self::Joint => "joint",
            Self::Constraint => "constraint",
            Self::Tsda => "TSDA",
            Self::Rsda => "RSDA",
            Self::BodyLoad => "body load",
            Self::LoadController => "load controller",
            Self::Motor => "motor",
            Self::FeaBeam => "FEA beam",
            Self::FeaConstraint => "FEA constraint",
            Self::Fluid => "fluid",
        }
    }
}

/// Why a description could not be built: the part kind, its name in the file
/// (empty for settings) and the reason.
#[derive(Clone, Debug, PartialEq)]
pub struct BuildError {
    pub part: Part,
    pub name: String,
    pub reason: String,
}

impl fmt::Display for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.name.is_empty() {
            write!(f, "{}: {}", self.part.name(), self.reason)
        } else {
            write!(f, "{} '{}': {}", self.part.name(), self.name, self.reason)
        }
    }
}

impl std::error::Error for BuildError {}

impl From<YamlError> for BuildError {
    fn from(e: YamlError) -> Self {
        Self {
            part: Part::Input,
            name: e.path,
            reason: e.message,
        }
    }
}

fn refuse<T>(part: Part, name: &str, reason: impl Into<String>) -> Result<T, BuildError> {
    Err(BuildError {
        part,
        name: name.into(),
        reason: reason.into(),
    })
}

/// Value and first derivative of a `ChFunction` that the YAML file describes, at `t`.
/// A controller function has no value of its own; `None` is returned for it.
pub fn sample_function(spec: &FunctionSpec, t: f64) -> Option<[f64; 2]> {
    let [y, dy, ..] = match spec {
        FunctionSpec::Constant(v) => functions::constant(*v),
        FunctionSpec::Polynomial(c) => functions::chrono_polynomial(t, c),
        FunctionSpec::Sine {
            amplitude,
            frequency,
            phase,
            shift,
        } => functions::sine(t, *amplitude, *frequency, *phase, *shift),
        FunctionSpec::Ramp { intercept, slope } => functions::ramp(t, *intercept, *slope),
        FunctionSpec::Data(points) => {
            let table = Interpolator::new(points.iter().map(|p| (p[0], p[1])).collect(), false)?;
            let (y, dy) = table.value_slope(t);
            [y, dy, 0., 0.]
        }
        FunctionSpec::Controller => return None,
        FunctionSpec::Repeat {
            base,
            start,
            width,
            shift,
        } => {
            let repeat = Operator::Repeat {
                start: *start,
                width: *width,
                shift: *shift,
            };
            let value = |x: f64| sample_function(base, x).map_or(f64::NAN, |s| s[0]);
            let slope = |x: f64| sample_function(base, x).map_or(f64::NAN, |s| s[1]);
            [
                repeat.value(t, &value, None),
                repeat.value(t, &slope, None),
                0.,
                0.,
            ]
        }
    };
    (y.is_finite() && dy.is_finite()).then_some([y, dy])
}

fn modulation(spec: &FunctionSpec) -> Option<Modulation> {
    Some(match *spec {
        FunctionSpec::Constant(v) => Modulation::Constant(v),
        FunctionSpec::Ramp { intercept, slope } => Modulation::Ramp { intercept, slope },
        FunctionSpec::Sine {
            amplitude,
            frequency,
            phase,
            shift,
        } => Modulation::Sine {
            amplitude,
            frequency_hz: frequency,
            phase,
            shift,
        },
        _ => return None,
    })
}

fn motor_function(spec: &FunctionSpec) -> Option<MotorFunction> {
    Some(match *spec {
        FunctionSpec::Constant(v) => MotorFunction::Constant(v),
        FunctionSpec::Ramp { intercept, slope } => MotorFunction::Ramp { intercept, slope },
        FunctionSpec::Sine {
            amplitude,
            frequency,
            phase,
            shift,
        } => MotorFunction::Sine {
            amplitude,
            frequency_hz: frequency,
            phase,
            shift,
        },
        _ => return None,
    })
}

/// How a built motor is driven at each step.
#[derive(Clone, Debug, PartialEq)]
enum Drives {
    /// Index of a speed drive in the joint list, set from the function at each step.
    Speed(usize),
    /// Index of a position drive in the joint list; its law is fixed when built.
    Position(usize),
    /// Index of a ChLinkMotorRotationSpeed in the joint list, set from the function at each step.
    RotationSpeed(usize),
    /// Index of a link load in the link-load list, set at each step.
    Force(usize),
}

/// A built motor (`ChLinkMotor`).
#[derive(Clone, Debug, PartialEq)]
pub struct BuiltMotor {
    pub name: String,
    pub linear: bool,
    /// Body indexes of `body1` and `body2`. The motor moves body 1 relative to body 2.
    pub body1: usize,
    pub body2: usize,
    /// Axis in the frame of body 2, which carries the motor frame.
    pub axis: Vec3,
    pub function: FunctionSpec,
    drive: Drives,
    /// Motor frame origin in the frames of body 1 and body 2, and the axis in
    /// the frame of body 1 (frame 1 of ChLinkMotor).
    frame: [Vec3; 3],
    /// The last external actuation, for a motor driven by a controller.
    setpoint: f64,
}

/// Speed of a ChLinkMotor from body 1 relative to body 2: for a linear motor the
/// Z of the velocity of frame 1 in the turning frame 2, with the velocities of
/// the frame points (ChLinkMotorLinear::Update), for a rotation motor the
/// relative spin about the Z axis of frame 1 (ChLinkMotorRotation::Update).
/// `axis2` is the motor axis in body 2, `frame` the frame origin in body 1 and
/// body 2 and the axis in body 1.
fn frame_speed([first, second]: [&Body; 2], linear: bool, axis2: Vec3, frame: [Vec3; 3]) -> f64 {
    let [local1, local2, axis1] = frame;
    let spin = |b: &Body| {
        if b.fixed {
            Vec3::ZERO
        } else {
            b.angular_velocity
        }
    };
    if !linear {
        return (spin(first) - spin(second)).dot(first.orientation.rotate(axis1));
    }
    let p1 = first.position + first.orientation.rotate(local1);
    let p2 = second.position + second.orientation.rotate(local2);
    let velocity = |b: &Body, p: Vec3| {
        if b.fixed {
            Vec3::ZERO
        } else {
            b.velocity + b.angular_velocity.cross(p - b.position)
        }
    };
    let relative = velocity(first, p1) - velocity(second, p2) - spin(second).cross(p1 - p2);
    relative.dot(second.orientation.rotate(axis2))
}

fn motor_frame(bodies: &[Body], [b1, b2]: [usize; 2], point: Vec3, axis: Vec3) -> [Vec3; 3] {
    let local = |b: &Body| b.orientation.conjugate().rotate(point - b.position);
    [
        local(&bodies[b1]),
        local(&bodies[b2]),
        bodies[b1].direction_to_local(axis),
    ]
}

/// A built external load controller (`ChLoadBodyForce` or `ChLoadBodyTorque` of zero value).
#[derive(Clone, Debug, PartialEq)]
pub struct BuiltController {
    pub name: String,
    pub load: usize,
    pub spec: BodyLoad,
    /// The last vector set by the controller, in the frame that `local_load` chose.
    value: Vec3,
    /// The vector of the previous step, which the compiled C++ applies (see
    /// [`Model::compiled_quirks`]); `None` before the first step.
    previous: Option<Vec3>,
}

/// A multibody model built from YAML files, ready to step with the solver and
/// integrator of its solver file.
#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    /// Body names in system order (file order), with the model prefix.
    pub body_names: Vec<String>,
    /// Names of the kinematic joints and their indexes in [`System::joints`].
    pub joints: Vec<(String, usize)>,
    /// Names of the bushings and their indexes in the bushing list.
    pub bushings: Vec<(String, usize)>,
    /// Names of the distance constraints and their indexes in [`System::joints`].
    pub constraints: Vec<(String, usize)>,
    /// Names of the TSDA elements and their spring indexes.
    pub tsdas: Vec<(String, usize)>,
    /// Names of the RSDA elements and their torsion indexes.
    pub rsdas: Vec<(String, usize)>,
    pub motors: Vec<BuiltMotor>,
    pub controllers: Vec<BuiltController>,
    pub description: MbsDescription,
    /// Reproduce the compiled C++ instead of the documented behaviour. Set when built
    /// ([`Model::build_with`]): the build then accepts the silent fallbacks of
    /// [`FALLBACKS`] and gives each body the initial velocities of its COM frame, as
    /// `SetLinVel` and `SetAngVelLocal` on a `ChBodyAuxRef` do (ChParserMbsYAML.cpp:1266),
    /// where the schema documents the velocity of the reference frame and the angular
    /// velocity in reference axes. At each step it also reproduces the load lag: in
    /// `ChParserMbsYAML::DoStepDynamics` (ChParserMbsYAML.cpp:1814) a load controller sets
    /// the force of a `ChLoadBodyForce` after the loads were last updated, and
    /// `ChSystem::AdvanceDynamics` (ChSystem.cpp:1670) updates them again only for an
    /// out-of-date system: the value set at the start of a step acts one step later. The
    /// system is out of date before its first step, so the first value acts in the first
    /// two steps.
    /// By default the value acts in the step that it was set for, as the parser
    /// documents ("applied ... in ChParserMbsYAML::DoStepDynamics").
    pub compiled_quirks: bool,
    system: System,
    timestep: f64,
    end_time: f64,
    iterations: usize,
}

/// `ChSystem::max_penetration_recovery_speed` (m/s), which the linearized implicit Euler
/// step uses to clamp constraint corrections.
const RECOVERY_SPEED: f64 = 0.6;

/// Names of built elements with their indexes in the lists of the system.
type Named = Vec<(String, usize)>;

/// Notes of the description for silent fallbacks of the C++ parser that change the
/// built model and that the schema forbids: an unknown joint type becomes LOCK
/// (ChParserMbsYAML.cpp:2216), parallel universal axes give a frame that is not a
/// rotation (ChParserMbsYAML.cpp:2242), and of two parts or materials with one name
/// the second is dropped. The build refuses them unless `compiled_quirks` is set.
pub const FALLBACKS: [&str; 4] = [
    "unknown joint type",
    "parallel universal axes",
    "repeated",
    "duplicate material name",
];

struct Builder<'a> {
    d: &'a MbsDescription,
    quirks: bool,
    frame: Frame,
    prefix: &'a str,
    ids: BTreeMap<String, usize>,
    system: System,
}

impl Builder<'_> {
    fn body_id(&self, part: Part, name: &str, body: &str) -> Result<usize, BuildError> {
        match self.ids.get(body) {
            Some(&id) => Ok(id),
            None => refuse(part, name, format!("no body named '{body}'")),
        }
    }
    fn pair(
        &self,
        part: Part,
        name: &str,
        b1: &str,
        b2: &str,
    ) -> Result<(usize, usize), BuildError> {
        let ids = (self.body_id(part, name, b1)?, self.body_id(part, name, b2)?);
        if ids.0 == ids.1 {
            return refuse(part, name, "both ends are the same body");
        }
        Ok(ids)
    }
    fn point(&self, p: Vec3) -> Vec3 {
        self.frame.transform_point(p)
    }
    fn direction(&self, v: Vec3) -> Vec3 {
        self.frame.rotation.rotate(v)
    }

    fn simulation(&mut self) -> Result<(f64, usize), BuildError> {
        let s = &self.d.sim;
        if s.frame_acceleration.is_some() {
            return refuse(
                Part::Simulation,
                "frame_acceleration",
                "a non-inertial frame is not supported",
            );
        }
        if !s.gravity.is_finite() {
            return refuse(Part::Simulation, "gravity", "not finite");
        }
        let i = &s.integrator;
        if i.kind != IntegratorType::EulerImplicitLinearized {
            return refuse(
                Part::Integrator,
                i.kind.name(),
                "only EULER_IMPLICIT_LINEARIZED is supported",
            );
        }
        if !(i.time_step.is_finite() && i.time_step > 0.) {
            return refuse(Part::Integrator, "time_step", "the step must be positive");
        }
        let v = &s.solver;
        if v.kind != SolverType::BarzilaiBorwein {
            return refuse(
                Part::Solver,
                v.kind.name(),
                "only BARZILAI_BORWEIN is supported",
            );
        }
        if v.max_iterations < 1 {
            return refuse(
                Part::Solver,
                "max_iterations",
                "at least one iteration is needed",
            );
        }
        for (key, ok) in [
            ("overrelaxation_factor", v.overrelaxation_factor == 1.),
            ("sharpness_factor", v.sharpness_factor == 1.),
            (
                "enable_diagonal_preconditioner",
                v.enable_diagonal_preconditioner,
            ),
            ("warm_start", !v.warm_start),
        ] {
            if !ok {
                return refuse(Part::Solver, key, "only the default value is supported");
            }
        }
        self.system.gravity = s.gravity;
        self.system.joint_solver = Solver::BarzilaiBorwein;
        if s.contact_method == "SMC" && !self.system.set_smc(Some(Default::default())) {
            return refuse(Part::Simulation, "contact_method", "SMC settings rejected");
        }
        Ok((i.time_step, v.max_iterations as usize))
    }

    fn contact(
        &self,
        name: &str,
        b: &super::description::Body,
        body: &mut Body,
    ) -> Result<(), BuildError> {
        let g = &b.geometry;
        let count = g.coll_spheres.len()
            + g.coll_boxes.len()
            + g.coll_cylinders.len()
            + g.coll_meshes.len()
            + g.coll_hulls.len();
        if count == 0 {
            return Ok(());
        }
        if self.d.sim.contact_method != "SMC" {
            return refuse(
                Part::Contact,
                name,
                "collision shapes need the SMC contact method",
            );
        }
        if count > 1
            || !(g.coll_cylinders.is_empty() && g.coll_meshes.is_empty() && g.coll_hulls.is_empty())
        {
            return refuse(
                Part::Contact,
                name,
                "only one centered sphere or box shape is supported",
            );
        }
        let material = if let Some(s) = g.coll_spheres.first() {
            if s.pos != Vec3::ZERO || !s.radius.is_finite() || s.radius <= 0. {
                return refuse(
                    Part::Contact,
                    name,
                    "the sphere must be centered on the body frame",
                );
            }
            body.radius = s.radius;
            s.material
        } else {
            let s = &g.coll_boxes[0];
            if s.pos != Vec3::ZERO || s.rot != Quat::IDENTITY {
                return refuse(
                    Part::Contact,
                    name,
                    "the box must be centered and aligned with the body frame",
                );
            }
            body.cuboid = Some(Cuboid::new(s.dims).ok_or_else(|| BuildError {
                part: Part::Contact,
                name: name.into(),
                reason: "invalid box dimensions".into(),
            })?);
            // The default safe margin of ChCollisionModel (ChCollisionModel.cpp:26), as Body::cuboid sets it.
            body.set_safe_margin(Body::SAFE_MARGIN);
            s.material
        };
        let Some(m) = usize::try_from(material)
            .ok()
            .and_then(|i| g.materials.get(i))
        else {
            return refuse(Part::Contact, name, "the shape has no contact material");
        };
        // ChContactMaterialData holds single-precision values.
        body.material.friction = Some(f64::from(m.mu));
        body.material.restitution = Some(f64::from(m.cr));
        body.hertz_material.young = f64::from(m.young);
        body.hertz_material.poisson = f64::from(m.poisson);
        Ok(())
    }

    fn bodies(&mut self) -> Result<Vec<String>, BuildError> {
        let mut names = Vec::new();
        for (name, b) in &self.d.bodies {
            let invalid = |reason: &str| refuse::<Body>(Part::Body, name, reason);
            if !b.fixed
                && ![
                    b.mass,
                    b.inertia_moments.x,
                    b.inertia_moments.y,
                    b.inertia_moments.z,
                ]
                .iter()
                .all(|v| *v > 0. && v.recip().is_finite())
            {
                invalid(
                    "the mass and the moments of inertia must be positive with finite inverses",
                )?;
            }
            let reference = self.frame * Frame::new(b.pos, b.rot);
            let com = reference * b.com;
            let mut body = if b.inertia_products == Vec3::ZERO {
                let mut body = match Body::new(if b.fixed { 1. } else { b.mass }, com.position) {
                    Ok(body) => body,
                    Err(_) => invalid("invalid mass or location")?,
                };
                body.orientation = com.rotation;
                body.inertia = b.inertia_moments;
                body.reference_to_com = b.com.inverse();
                body
            } else {
                match Body::from_local_inertia(b.mass, com, b.inertia_moments, b.inertia_products) {
                    Ok(mut body) => {
                        body.reference_to_com = body.reference_to_com * b.com.inverse();
                        body
                    }
                    Err(_) => invalid("invalid mass or inertia")?,
                }
            };
            body.fixed = b.fixed;
            // The initial linear velocity is in global axes: the model frame leaves it as written.
            if !b.fixed && self.quirks {
                body.velocity = b.lin_vel;
                body.angular_velocity = com.rotation.rotate(b.ang_vel);
            } else if !b.fixed {
                let w = reference.rotation.rotate(b.ang_vel);
                body.angular_velocity = w;
                body.velocity = b.lin_vel + w.cross(com.position - reference.position);
            }
            self.contact(name, b, &mut body)?;
            if body.validate().is_err() {
                invalid("invalid mass, inertia or state")?;
            }
            let full = format!("{}{name}", self.prefix);
            self.ids.insert(name.clone(), self.system.add_body(body));
            names.push(full);
        }
        Ok(names)
    }

    fn joints(&mut self) -> Result<(Named, Named), BuildError> {
        let (mut joints, mut bushings) = (Vec::new(), Vec::new());
        for (name, j) in &self.d.joints {
            let (a, b) = self.pair(Part::Joint, name, &j.body1, &j.body2)?;
            let f = self.frame * j.frame;
            let (p, x, y, z) = (
                f.position,
                f.rotation.rotate(Vec3::X),
                f.rotation.rotate(Vec3::Y),
                f.rotation.rotate(Vec3::Z),
            );
            let full = format!("{}{name}", self.prefix);
            if let Some(bd) = &j.bushing {
                // ChSolverBB throws for a system with stiffness or damping blocks.
                if self.d.sim.solver.kind == SolverType::BarzilaiBorwein {
                    return refuse(Part::Joint, name, "a bushing has stiffness and damping blocks, which BARZILAI_BORWEIN cannot solve");
                }
                let mut k = [[0.; 6]; 6];
                let mut c = [[0.; 6]; 6];
                for i in 0..3 {
                    (k[i][i], c[i][i]) = (bd.k_lin, bd.d_lin);
                    (k[i + 3][i + 3], c[i + 3][i + 3]) = (bd.k_rot, bd.d_rot);
                }
                let free: &[usize] = match j.kind {
                    JointType::Lock => &[],
                    JointType::Spherical => &[3, 4, 5],
                    JointType::Revolute => &[5],
                    JointType::Universal => &[3, 4],
                    _ => {
                        return refuse(
                            Part::Joint,
                            name,
                            format!("a bushing of type {} is not supported", j.kind.name()),
                        )
                    }
                };
                for &i in free {
                    (k[i][i], c[i][i]) = (bd.k_rot_dof, bd.d_rot_dof);
                }
                let Some(mount) = Bushing::new(a, b, f, k, c, self.system.bodies()) else {
                    return refuse(Part::Joint, name, "invalid bushing frame or coefficients");
                };
                let Some(id) = self.system.add_bushing(mount) else {
                    return refuse(Part::Joint, name, "the bushing was rejected");
                };
                bushings.push((full, id));
                continue;
            }
            let bodies = self.system.bodies();
            let joint = match j.kind {
                JointType::Lock => Joint::weld_at(a, b, p, bodies),
                // ChLinkLockSpherical: point rows in the axes of marker 2.
                JointType::Spherical => Joint::lock_spherical(a, b, p, bodies),
                JointType::Revolute => Joint::lock_revolute(a, b, f, bodies),
                JointType::Prismatic => Joint::prismatic(a, b, p, z, bodies),
                JointType::Cylindrical => Joint::cylindrical(a, b, p, z, bodies),
                JointType::Universal => Joint::universal(a, b, p, x, y, bodies),
                // ChLinkLockPointLine and ChLinkLockPointPlane keep the point of marker 1
                // (body 1) on the X line or on the XY plane of marker 2 (body 2).
                JointType::PointLine => Joint::point_line(b, a, p, x, bodies),
                JointType::PointPlane => Joint::point_plane(b, a, p, z, bodies),
            };
            let Some(joint) = joint else {
                return refuse(Part::Joint, name, "invalid joint geometry");
            };
            joints.push((full, self.system.joints.len()));
            self.system.joints.push(joint);
        }
        Ok((joints, bushings))
    }

    fn constraints(&mut self) -> Result<Vec<(String, usize)>, BuildError> {
        let mut out = Vec::new();
        for (name, c) in &self.d.constraints {
            let (a, b) = self.pair(Part::Constraint, name, &c.body1, &c.body2)?;
            let (p1, p2) = (self.point(c.point1), self.point(c.point2));
            let Some(joint) = Joint::distance_at(
                a,
                b,
                p1,
                p2,
                (p1 - p2).norm(),
                Mode::Rod,
                self.system.bodies(),
            ) else {
                return refuse(Part::Constraint, name, "the two points must be apart");
            };
            out.push((format!("{}{name}", self.prefix), self.system.joints.len()));
            self.system.joints.push(joint);
        }
        Ok(out)
    }

    fn tsdas(&mut self) -> Result<Vec<(String, usize)>, BuildError> {
        let mut out = Vec::new();
        for (name, t) in &self.d.tsdas {
            let (a, b) = self.pair(Part::Tsda, name, &t.body1, &t.body2)?;
            let curve = |rows: &[[f64; 2]]| Response::Curve(rows.to_vec());
            let zero = Response::Linear(0.);
            let (spring, damper, preload) = match &t.force {
                None => return refuse(Part::Tsda, name, "the keys select no force law"),
                Some(TsdaForce::LinearSpring { k, preload }) => {
                    (Response::Linear(*k), zero, *preload)
                }
                Some(TsdaForce::NonlinearSpring { preload, spring }) => {
                    (curve(spring), zero, *preload)
                }
                Some(TsdaForce::LinearDamper { c }) => (zero, Response::Linear(*c), 0.),
                Some(TsdaForce::DegressiveDamper {
                    c,
                    compression,
                    expansion,
                }) => (
                    zero,
                    Response::Degressive {
                        coefficients: *c,
                        compression: *compression,
                        expansion: *expansion,
                    },
                    0.,
                ),
                Some(TsdaForce::NonlinearDamper { damper }) => (zero, curve(damper), 0.),
                Some(TsdaForce::LinearSpringDamper { k, c, preload }) => {
                    (Response::Linear(*k), Response::Linear(*c), *preload)
                }
                Some(TsdaForce::NonlinearSpringDamper {
                    preload,
                    spring,
                    damper,
                }) => (curve(spring), curve(damper), *preload),
                Some(TsdaForce::MapSpringDamper {
                    preload,
                    deformation,
                    map,
                }) => (
                    zero,
                    Response::Map {
                        deformation: deformation.clone(),
                        rows: map.clone(),
                    },
                    *preload,
                ),
            };
            let law = ForceLaw {
                rest_length: t.free_length,
                spring,
                damper,
                stops: t.stops,
                preload,
                stop_curves: None,
            };
            let bodies = self.system.bodies();
            let local_a = bodies[a].point_to_local(self.point(t.point1));
            let local_b = bodies[b].point_to_local(self.point(t.point2));
            let id = self.system.spring_count();
            if !law.valid() || self.system.add_tsda(a, b, local_a, local_b, law).is_err() {
                return refuse(Part::Tsda, name, "invalid force law or attachment");
            }
            out.push((format!("{}{name}", self.prefix), id));
        }
        Ok(out)
    }

    fn rsdas(&mut self) -> Result<Vec<(String, usize)>, BuildError> {
        let mut out = Vec::new();
        for (name, r) in &self.d.rsdas {
            let (a, b) = self.pair(Part::Rsda, name, &r.body1, &r.body2)?;
            let (k, c, preload) = match r.torque {
                Some(RsdaTorque::LinearSpring { k, preload }) => (k, 0., preload),
                Some(RsdaTorque::LinearDamper { c }) => (0., c, 0.),
                Some(RsdaTorque::LinearSpringDamper { k, c, preload }) => (k, c, preload),
                Some(_) => {
                    return refuse(Part::Rsda, name, "only linear torque laws are supported")
                }
                None => return refuse(Part::Rsda, name, "the keys select no torque law"),
            };
            // The element starts at zero angle, so a free angle acts as a constant torque.
            let preload = preload + k * r.free_angle;
            let id = self.system.torsion_count();
            if self
                .system
                .add_torsion(a, b, self.direction(r.axis), k, c, preload)
                .is_err()
            {
                return refuse(Part::Rsda, name, "invalid torque law or axis");
            }
            out.push((format!("{}{name}", self.prefix), id));
        }
        Ok(out)
    }

    fn load(
        &mut self,
        part: Part,
        name: &str,
        l: &BodyLoad,
        modulation: Modulation,
    ) -> Result<usize, BuildError> {
        let body = self.body_id(part, name, &l.body)?;
        let force = l.kind == LoadKind::Force;
        // `ChLoadBodyForce` and `ChLoadBodyTorque` take the value and the point of the
        // file as they are: in body axes, or in global axes, which the model frame does
        // not change.
        let load = crate::loads::BodyLoad {
            body,
            vector: l.value,
            local: l.local_load,
            point: force.then_some(l.point),
            point_local: l.local_point,
            reaction: None,
            modulation,
            compiled_frame: None,
        };
        match self.system.add_load(load) {
            Some(id) => Ok(id),
            None => refuse(part, name, "invalid load"),
        }
    }

    fn loads(&mut self) -> Result<Vec<BuiltController>, BuildError> {
        for (name, l) in &self.d.body_loads {
            let m = match &l.modulation {
                None => Modulation::Constant(1.),
                Some(f) => match modulation(f) {
                    Some(m) => m,
                    None => {
                        return refuse(
                            Part::BodyLoad,
                            name,
                            "only CONSTANT, RAMP and SINE modulations are supported",
                        )
                    }
                },
            };
            self.load(Part::BodyLoad, name, l, m)?;
        }
        let mut out = Vec::new();
        for (name, l) in &self.d.load_controllers {
            let mut zero = l.clone();
            zero.value = Vec3::X;
            let load = self.load(Part::LoadController, name, &zero, Modulation::Constant(0.))?;
            out.push(BuiltController {
                name: format!("{}{name}", self.prefix),
                load,
                spec: l.clone(),
                value: Vec3::ZERO,
                previous: None,
            });
        }
        Ok(out)
    }

    fn motors(&mut self) -> Result<Vec<BuiltMotor>, BuildError> {
        let mut out = Vec::new();
        for (name, m) in &self.d.motors {
            let (b1, b2) = self.pair(Part::Motor, name, &m.body1, &m.body2)?;
            // `ChMatrix33::SetFromAxisX` normalizes the axis; a zero axis becomes X.
            let (p, axis) = (
                self.point(m.pos),
                self.direction(super::description::unit_or_x(m.axis)),
            );
            let fail = |reason: &str| refuse::<()>(Part::Motor, name, reason);
            let controlled = m.function == FunctionSpec::Controller;
            if !controlled && sample_function(&m.function, 0.).is_none() {
                fail("the actuation function cannot be evaluated")?;
            }
            // The guide or spindle constraint, then the motor row; body 2 carries the motor frame.
            // A SPEED rotation motor is one ChLinkMotorRotationSpeed with its spindle rows (below).
            let speed_rotation = !m.linear && m.actuation == MotorActuation::Speed;
            let bodies = self.system.bodies();
            let constraint = match (m.linear, m.guide) {
                _ if !m.linear => None,
                (_, 0) => None,
                (true, 1) => Some(Joint::prismatic(b2, b1, p, axis, bodies)),
                (true, 2) => Some(Joint::spherical(b2, b1, p, bodies)),
                _ => None,
            };
            if let Some(c) = constraint {
                let Some(c) = c else {
                    fail("invalid guide geometry")?;
                    unreachable!()
                };
                self.system.joints.push(c);
            }
            let bodies = self.system.bodies();
            let drive = match (m.linear, m.actuation) {
                (_, MotorActuation::None) => {
                    fail("no actuation type")?;
                    unreachable!()
                }
                (false, MotorActuation::Speed) => {
                    // ChParserMbsYAML: the frame is SetFromAxisX(axis) * QuatFromAngleY(pi/2), whose Z is the axis.
                    let spindle = match m.spindle {
                        0 => Spindle::Free,
                        2 => Spindle::Cylindrical,
                        _ => Spindle::Revolute,
                    };
                    let rotation =
                        super::utils::quat_from_axis_x(super::description::unit_or_x(m.axis))
                            .ok()
                            .map(|q| {
                                self.frame.rotation * q * Quat::from_axis_angle(Vec3::Y, FRAC_PI_2)
                            });
                    rotation
                        .and_then(|q| {
                            Joint::rotation_speed_spindle(
                                b1,
                                b2,
                                Frame::new(p, q),
                                0.,
                                0.,
                                spindle,
                                bodies,
                            )
                        })
                        .map(|j| (j, false))
                }
                (false, _) => {
                    fail("only SPEED rotation motors are supported")?;
                    unreachable!()
                }
                (true, MotorActuation::Position) => {
                    let Some(law) = motor_function(&m.function) else {
                        fail("a POSITION motor needs a CONSTANT, RAMP or SINE function")?;
                        unreachable!()
                    };
                    Drive::linear_position(b2, b1, p, axis, law, RECOVERY_SPEED, bodies)
                        .map(|d| (Joint::Drive(d), true))
                }
                (true, MotorActuation::Speed) => {
                    Drive::linear_tracked(b2, b1, p, axis, 0., RECOVERY_SPEED, bodies)
                        .map(|d| (Joint::Drive(d), false))
                }
                (true, MotorActuation::Force) => {
                    let m0 = if controlled {
                        Some(Modulation::Constant(0.))
                    } else {
                        modulation(&m.function)
                    };
                    let Some(m0) = m0 else {
                        fail("a FORCE motor needs a CONSTANT, RAMP, SINE or CONTROLLER function")?;
                        unreachable!()
                    };
                    let Some(id) = self.system.add_linear_motor_force(b2, b1, p, axis, m0) else {
                        fail("invalid motor geometry")?;
                        unreachable!()
                    };
                    out.push(BuiltMotor {
                        name: format!("{}{name}", self.prefix),
                        linear: true,
                        body1: b1,
                        body2: b2,
                        axis: self.system.bodies()[b2].direction_to_local(axis),
                        frame: motor_frame(self.system.bodies(), [b1, b2], p, axis),
                        function: m.function.clone(),
                        drive: Drives::Force(id),
                        setpoint: 0.,
                    });
                    continue;
                }
            };
            let Some((joint, position)) = drive else {
                fail("invalid motor geometry")?;
                unreachable!()
            };
            if position && controlled {
                fail("a POSITION motor cannot follow a controller")?;
            }
            let index = self.system.joints.len();
            self.system.joints.push(joint);
            out.push(BuiltMotor {
                name: format!("{}{name}", self.prefix),
                linear: m.linear,
                body1: b1,
                body2: b2,
                axis: self.system.bodies()[b2].direction_to_local(axis),
                frame: motor_frame(self.system.bodies(), [b1, b2], p, axis),
                function: m.function.clone(),
                drive: if position {
                    Drives::Position(index)
                } else if speed_rotation {
                    Drives::RotationSpeed(index)
                } else {
                    Drives::Speed(index)
                },
                setpoint: 0.,
            });
        }
        Ok(out)
    }
}

impl Model {
    /// `ChParserMbsYAML(file)` followed by `CreateSystem` and `Populate`: read the wrapper
    /// file `scene`, take the model and solver files that it names from `catalog` (by exact
    /// name) and build the world in the model frame with no name prefix.
    pub fn parse(scene: &str, catalog: &BTreeMap<&str, &str>) -> Result<Self, BuildError> {
        Self::parse_with(scene, catalog, false)
    }

    /// [`Model::parse`] with the choice of [`Model::compiled_quirks`].
    pub fn parse_with(
        scene: &str,
        catalog: &BTreeMap<&str, &str>,
        compiled_quirks: bool,
    ) -> Result<Self, BuildError> {
        let read = |name: &str| catalog.get(name).map(|text| (*text).to_owned());
        let exists = |name: &str| catalog.contains_key(name);
        let d = MbsDescription::load(scene, &read, ".", &exists)?;
        Self::build_with(d, Frame::IDENTITY, "", compiled_quirks)
    }

    /// `CreateSystem` and `Populate(sys, model_frame, model_prefix)` for a description.
    /// The model frame places every body, joint, point and axis of the file.
    pub fn build(d: MbsDescription, model_frame: Frame, prefix: &str) -> Result<Self, BuildError> {
        Self::build_with(d, model_frame, prefix, false)
    }

    /// [`Model::build`] with the choice of [`Model::compiled_quirks`].
    pub fn build_with(
        d: MbsDescription,
        model_frame: Frame,
        prefix: &str,
        compiled_quirks: bool,
    ) -> Result<Self, BuildError> {
        if !compiled_quirks {
            if let Some(note) = d
                .notes
                .iter()
                .find(|n| FALLBACKS.iter().any(|f| n.contains(f)))
            {
                return refuse(
                    Part::Input,
                    "",
                    format!("{note} (the C++ parser accepts it silently; see compiled_quirks)"),
                );
            }
        }
        if let Some((name, _)) = d.fea_beams.first() {
            return refuse(
                Part::FeaBeam,
                name,
                "FEA meshes are built by mbs_yaml::cable",
            );
        }
        if let Some((name, _)) = d.fea_constraints.first() {
            return refuse(
                Part::FeaConstraint,
                name,
                "FEA meshes are built by mbs_yaml::cable",
            );
        }
        if !(model_frame.position.is_finite() && (model_frame.rotation.norm() - 1.).abs() <= 1e-12)
        {
            return refuse(
                Part::Simulation,
                "model_frame",
                "the frame must be finite with a unit rotation",
            );
        }
        let mut b = Builder {
            d: &d,
            quirks: compiled_quirks,
            frame: model_frame,
            prefix,
            ids: BTreeMap::new(),
            system: System::new(Vec3::ZERO),
        };
        let (timestep, iterations) = b.simulation()?;
        let body_names = b.bodies()?;
        let (joints, bushings) = b.joints()?;
        let constraints = b.constraints()?;
        let tsdas = b.tsdas()?;
        let rsdas = b.rsdas()?;
        let controllers = b.loads()?;
        let motors = b.motors()?;
        let system = b.system;
        Ok(Self {
            name: d.name.clone(),
            body_names,
            joints,
            bushings,
            constraints,
            tsdas,
            rsdas,
            motors,
            controllers,
            compiled_quirks,
            timestep,
            end_time: d.sim.end_time,
            iterations,
            description: d,
            system,
        })
    }

    pub fn system(&self) -> &System {
        &self.system
    }
    /// Step size in seconds.
    pub fn timestep(&self) -> f64 {
        self.timestep
    }
    /// End time in seconds; negative for no end.
    pub fn end_time(&self) -> f64 {
        self.end_time
    }
    pub fn max_iterations(&self) -> usize {
        self.iterations
    }
    pub fn motor(&self, name: &str) -> Option<&BuiltMotor> {
        self.motors.iter().find(|m| m.name == name)
    }
    /// The command of a motor at time `t`: its function, or the last controller actuation.
    pub fn command(&self, motor: &BuiltMotor, t: f64) -> Option<f64> {
        match motor.function {
            FunctionSpec::Controller => Some(motor.setpoint),
            _ => sample_function(&motor.function, t).map(|s| s[0]),
        }
    }
    /// Velocity of body 1 relative to body 2 along the motor axis on body 2: rad/s for a
    /// rotation motor, m/s of the motor point for a linear motor.
    pub fn motor_speed(&self, motor: &BuiltMotor) -> f64 {
        let bodies = self.system.bodies();
        let pair = [&bodies[motor.body1], &bodies[motor.body2]];
        frame_speed(pair, motor.linear, motor.axis, motor.frame)
    }
    /// Reaction of a drive row: torque in N·m or force in N on body 1; zero before the first step.
    pub fn motor_reaction(&self, motor: &BuiltMotor) -> f64 {
        match motor.drive {
            Drives::Speed(i) | Drives::Position(i) => {
                self.system.drive_reaction(i).unwrap_or_default()
            }
            // GetMotorTorque: the torque on body 1 about Z of frame 2.
            Drives::RotationSpeed(i) => self
                .system
                .link_reaction(i)
                .and_then(|r| self.system.joints[i].rotation_speed_torque(r, self.system.bodies()))
                .unwrap_or_default(),
            Drives::Force(_) => f64::NAN,
        }
    }

    /// Set the actuation of a motor driven by a controller (`ChMotorController::GetActuation`).
    pub fn set_actuation(&mut self, motor: &str, value: f64) -> Option<()> {
        let m = self.motors.iter_mut().find(|m| m.name == motor)?;
        if m.function != FunctionSpec::Controller || !value.is_finite() {
            return None;
        }
        m.setpoint = value;
        Some(())
    }

    /// Set the vector of a load controller (`ChLoadController::GetLoad`), in body axes or
    /// in global axes as the file chose with `local_load`.
    pub fn set_load(&mut self, controller: &str, value: Vec3) -> Option<()> {
        let c = self.controllers.iter_mut().find(|c| c.name == controller)?;
        if !value.is_finite() {
            return None;
        }
        c.value = value;
        Some(())
    }

    /// Advance exactly one step (`ChParserMbsYAML::DoStepDynamics`). Motor commands are
    /// sampled at the start of the step. A failed step leaves the model unchanged.
    pub fn step(&mut self) -> Option<()> {
        let t = self.system.time();
        if self.end_time >= 0. && t >= self.end_time {
            return None;
        }
        let mut trial = self.system.clone();
        for c in &self.controllers {
            let value = match c.previous {
                Some(previous) if self.compiled_quirks => previous,
                _ => c.value,
            };
            let load = trial.loads.get_mut(c.load)?;
            // `SetForce(load, local_load)`: global axes are not those of the model frame.
            load.vector = value;
            load.modulation = Modulation::Constant(1.);
        }
        for m in &self.motors {
            let value = self.command(m, t)?;
            match m.drive {
                Drives::Speed(i) => {
                    let Joint::Drive(drive) = trial.joints.get_mut(i)? else {
                        return None;
                    };
                    if !drive.set_speed(value) {
                        return None;
                    }
                }
                Drives::RotationSpeed(i) => {
                    if !trial.joints.get_mut(i)?.set_rotation_speed(value) {
                        return None;
                    }
                }
                Drives::Position(_) => {}
                Drives::Force(id) => {
                    if m.function == FunctionSpec::Controller
                        && !trial.set_linear_motor_force(id, Modulation::Constant(value))
                    {
                        return None;
                    }
                }
            }
        }
        trial.step_bb(self.timestep, self.iterations).ok()?;
        for id in 0..trial.spring_count() {
            trial.spring_state(id)?;
        }
        self.system = trial;
        for c in &mut self.controllers {
            c.previous = Some(c.value);
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    /// Body 1 spins off the motor axis with the frame point away from its centre
    /// and body 2 turns; the speeds are the closed forms of ChLinkMotorLinear.cpp:86
    /// and ChLinkMotorRotation.cpp:96 and differ from the centre velocity and the
    /// frame-2 projection.
    #[test]
    fn motor_speeds_follow_the_motor_frames() {
        let mut first = Body::new(1., Vec3::new(0.2, 0.1, 0.)).unwrap();
        first.orientation = Quat::from_axis_angle(Vec3::Y, 0.3);
        first.velocity = Vec3::new(0.5, -0.2, 0.1);
        first.angular_velocity = Vec3::new(0., 2., 1.);
        let mut second = Body::new(1., Vec3::new(-0.1, 0., 0.3)).unwrap();
        second.orientation = Quat::from_axis_angle(Vec3::Z, 0.4);
        second.velocity = Vec3::new(0., 0.3, 0.);
        second.angular_velocity = Vec3::new(1.5, 0., 0.);
        let (point, axis) = (Vec3::new(0.5, 0.4, -0.2), Vec3::X);
        let frame = motor_frame(&[first.clone(), second.clone()], [0, 1], point, axis);
        let axis2 = second.orientation.conjugate().rotate(axis);
        let linear = frame_speed([&first, &second], true, axis2, frame);
        // Frame 1 and frame 2 coincide at the point now, so p1 - p2 = 0.
        let v1 = first.velocity + first.angular_velocity.cross(point - first.position);
        let v2 = second.velocity + second.angular_velocity.cross(point - second.position);
        assert!((linear - (v1 - v2).dot(axis)).abs() < 1e-15);
        assert!((linear - (first.velocity - second.velocity).dot(axis)).abs() > 0.1);
        // Rotation motor: the axis of frame 1 and of frame 2 differ once body 1 turns.
        let mut turned = first.clone();
        turned.orientation = Quat::from_axis_angle(Vec3::Z, 0.5) * first.orientation;
        let rotation = frame_speed([&turned, &second], false, axis2, frame);
        let relative = turned.angular_velocity - second.angular_velocity;
        let axis1 = turned.orientation.rotate(frame[2]);
        assert!((rotation - relative.dot(axis1)).abs() < 1e-15);
        assert!((rotation - relative.dot(second.orientation.rotate(axis2))).abs() > 0.1);
        // Once body 1 moves off the frame point of body 2, the turning frame 2
        // adds -omega_2 x (p1 - p2) to the speed of a linear motor.
        let mut moved = first.clone();
        moved.position += Vec3::new(0.05, -0.1, 0.2);
        let mut spun = second.clone();
        spun.angular_velocity = Vec3::new(0., 1.5, 0.5);
        let speed = frame_speed([&moved, &spun], true, axis2, frame);
        let p1 = moved.position + moved.orientation.rotate(frame[0]);
        let p2 = spun.position + spun.orientation.rotate(frame[1]);
        let v1 = moved.velocity + moved.angular_velocity.cross(p1 - moved.position);
        let v2 = spun.velocity + spun.angular_velocity.cross(p2 - spun.position);
        let relative = v1 - v2 - spun.angular_velocity.cross(p1 - p2);
        let axis = spun.orientation.rotate(axis2);
        assert!((speed - relative.dot(axis)).abs() < 1e-15);
        assert!((speed - (v1 - v2).dot(axis)).abs() > 0.1);
        // A fixed body neither moves nor spins.
        let mut ground = second.clone();
        ground.fixed = true;
        let still = frame_speed([&first, &ground], false, axis2, frame);
        assert!(
            (still
                - first
                    .angular_velocity
                    .dot(first.orientation.rotate(frame[2])))
            .abs()
                < 1e-15
        );
    }
}
