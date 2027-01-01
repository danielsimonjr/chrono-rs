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
    BodyLoad, FeaBeamType, FeaConstraint, IntegratorType, JointType, LoadKind, MbsDescription,
    MotorActuation, RsdaTorque, SolverType, TsdaForce,
};
use super::instances::{Attached, LoadController, MotorController};
use super::output::{accelerations, lock_state, Accelerations};
use super::utils::FunctionSpec;
use super::{ParserYaml, YamlError};
use crate::beam::ancf::CableSection;
use crate::constrained_hht::JacobianUpdate;
use crate::coupled::{Guide, Spindle};
use crate::fea::{
    builder::cable_segment,
    step::{AncfCable, Element, Mesh},
};
use crate::force_functors::ForceFunctor;
use crate::function_operator::Operator;
use crate::functions::{self, Interpolator};
use crate::joints::{
    wrapper::{bushing_matrices, WrapperJoint},
    Joint, Mode, MotorKind, Rotation, Solver,
};
use crate::links::TorsionCurve;
use crate::loads::{Bushing, LoadFunction, Modulation};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{BbContactSettings, Body, PositionDrive, Smc, SpeedDrive, System, YamlDrives};
use crate::rotation_spline::{from_rot_vec, rot_vec};
use crate::setpoint::Setpoint;
use crate::shaft::{MotorFunction, SetpointState};
use crate::solver::{Apgd, ChronoPsor};
use crate::timestepper::Type;
use crate::tsda::{ForceLaw, Response};
use std::collections::BTreeMap;
use std::f64::consts::FRAC_PI_2;
use std::fmt;
use std::sync::Arc;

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

pub(super) fn refuse<T>(
    part: Part,
    name: &str,
    reason: impl Into<String>,
) -> Result<T, BuildError> {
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
        } => functions::sine_rate_with(
            t,
            *amplitude,
            std::f64::consts::TAU * frequency,
            *phase,
            *shift,
            |angle| {
                // One ulp of motor position can select another Barzilai-Borwein iterate.
                // Use the same circular samples as the tire grid within its reduction range.
                if angle.abs() <= 2. * std::f64::consts::TAU {
                    crate::math::turn_sin_cos(angle)
                } else {
                    angle.sin_cos()
                }
            },
        ),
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
    /// The class of the motor.
    pub kind: MotorKind,
    /// Index of the rows of the guide or spindle and of the motor in the joint list; none for a FORCE motor that is FREE.
    pub(super) joint: Option<usize>,
    /// Index of the force or torque of a FORCE motor in the link-load list.
    pub(super) load: Option<usize>,
    /// Motor frame origin in the frames of body 1 and body 2, and the axis in
    /// the frame of body 1 (frame 1 of ChLinkMotor).
    frame: [Vec3; 3],
    /// The axes of the motor frame in the frames of body 1 and body 2.
    turn: [Quat; 2],
    /// `ChLinkMotorRotation::GetMotorAngle` (rad), with the full turns, at the last step.
    pub(super) angle: f64,
    /// The ChFunctionSetpoint of a controlled motor.
    pub(super) history: Setpoint,
    /// The setpoint at the end of the previous step (see [`Model::compiled_quirks`]).
    previous: Option<f64>,
    // Integrated command and its last scattered derivative for implicit speed drives.
    speed_state: [f64; 2],
}

// Store a trial sample directly. Reconstructing a ramp from the tangent
// would evaluate its intercept and slope a second time at the trial time.
fn position_setpoint(value: f64, rate: f64) -> MotorFunction {
    MotorFunction::Setpoint(SetpointState {
        value,
        rate,
        ..Default::default()
    })
}

impl PositionDrive for BuiltMotor {
    fn command_at(&self, time: f64) -> Option<MotorFunction> {
        // Preserve the analytic sine used by the rotation motor. General
        // functions supply both the current position and its derivative.
        if let Some(command) = self.sine_command() {
            return Some(command);
        }
        let [value, rate] = self.sample(time)?;
        Some(position_setpoint(value, rate))
    }
}

impl BuiltMotor {
    pub(super) fn set_actuation(&mut self, value: f64, time: f64) -> Option<()> {
        (self.function == FunctionSpec::Controller && self.history.set(value, time)).then_some(())
    }

    pub(crate) fn remember(&mut self) {
        self.previous = Some(self.history.held()[0]);
    }

    /// The value and the derivative that the motor takes in the step that starts at `t`.
    fn sample(&self, t: f64) -> Option<[f64; 2]> {
        if self.function != FunctionSpec::Controller {
            return sample_function(&self.function, t);
        }
        let [value, rate, _] = self.history.held();
        Some([value, rate])
    }

    /// One command for the current implicit solve. Controller setpoints are held
    /// across all Newton corrections, while prescribed functions follow trial time.
    fn trial_function(&self) -> LoadFunction {
        if self.function == FunctionSpec::Controller {
            let value = self.history.held()[0];
            return LoadFunction::new(move |_: f64| value);
        }
        let spec = self.function.clone();
        LoadFunction::new(move |t| sample_function(&spec, t).map_or(f64::NAN, |s| s[0]))
    }

    fn sine_command(&self) -> Option<MotorFunction> {
        match self.function {
            FunctionSpec::Sine {
                amplitude,
                frequency,
                phase,
                shift,
            } => Some(MotorFunction::Sine {
                amplitude,
                frequency_hz: frequency,
                phase,
                shift,
            }),
            _ => None,
        }
    }

    /// Apply this command at the start of one multibody step, including an FSI substep.
    pub(crate) fn drive(&self, system: &mut System, compiled_quirks: bool) -> Option<()> {
        let t = system.time();
        let [mut value, rate] = self.sample(t)?;
        let implicit = uses_implicit_corrections(system);
        // Analytic forces are evaluated at each trial time. ChFunctionSetpoint
        // holds the controller command for all corrections of the outer step.
        let law = if implicit && self.function != FunctionSpec::Controller {
            // Start general laws at the current sample. The implicit
            // view resamples these at each subsequent trial time.
            modulation(&self.function).unwrap_or(Modulation::Constant(value))
        } else {
            Modulation::Constant(value)
        };
        let mut joint = self.joint.map(|i| system.joints.get_mut(i));
        let joint = joint.as_mut().and_then(Option::as_deref_mut);
        let ok = match self.kind {
            MotorKind::LinearPosition | MotorKind::RotationAngle => {
                if compiled_quirks {
                    value = self
                        .previous
                        .filter(|_| self.function == FunctionSpec::Controller)
                        .unwrap_or(value);
                }
                if self.linear && self.function == FunctionSpec::Controller {
                    joint?.set_z_position(position_setpoint(value, rate))
                } else if self.linear {
                    let command =
                        self.sine_command()
                            .filter(|_| implicit)
                            .unwrap_or(MotorFunction::Ramp {
                                intercept: value - rate * t,
                                slope: rate,
                            });
                    joint?.set_z_position(command)
                } else {
                    joint?.set_rotation_angle(value, rate)
                }
            }
            MotorKind::LinearSpeed => joint?.set_z_speed(value, t),
            MotorKind::RotationSpeed => joint?.set_rotation_speed(value),
            MotorKind::LinearForce => system.set_linear_motor_force(self.load?, law),
            MotorKind::RotationTorque => system.set_motor_load(self.load?, law),
        };
        ok.then_some(())
    }

    /// The motor frame 1 in the motor frame 2.
    fn relative(&self, bodies: &[Body]) -> Frame {
        let frame = |id: usize, side: usize| {
            let b: &Body = &bodies[id];
            Frame::new(b.position, b.orientation) * Frame::new(self.frame[side], self.turn[side])
        };
        frame(self.body2, 1).inverse() * frame(self.body1, 0)
    }

    /// The angle nearest to the last one (the multi-turn code of `ChLinkMotorRotation::Update`).
    pub(super) fn track_angle(&mut self, bodies: &[Body]) {
        if !self.linear {
            let turn = std::f64::consts::TAU;
            let angle = rot_vec(self.relative(bodies).rotation).z;
            self.angle = angle - turn * ((angle - self.angle) / turn).round();
        }
    }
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
    pub(super) value: Vec3,
    /// The vector of the previous step, which the compiled C++ applies (see
    /// [`Model::compiled_quirks`]); `None` before the first step.
    previous: Option<Vec3>,
}

impl BuiltController {
    /// Install the command at the start of one multibody step, including an FSI substep.
    pub(crate) fn drive(&self, system: &mut System, compiled_quirks: bool) -> Option<()> {
        let value = match self.previous {
            Some(previous) if compiled_quirks => previous,
            _ => self.value,
        };
        let load = system.loads.get_mut(self.load)?;
        // `SetForce(load, local_load)`: global axes are not those of the model frame.
        load.vector = value;
        load.modulation = Modulation::Constant(1.);
        Some(())
    }

    pub(crate) fn remember(&mut self) {
        self.previous = Some(self.value);
    }
}

/// A multibody system with instances of the model of YAML files, ready to step with the solver and
/// integrator of its solver file. Each list of elements holds the instances one after another, each in file order.
/// `body_names` has an entry for each body of the system, those of removed instances included.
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
    /// Names of the FEA meshes and their indexes in the system.
    pub meshes: Vec<(String, usize)>,
    pub description: MbsDescription,
    // Only referenced OBJ files are retained when a model is cloned for a trial.
    collision_assets: BTreeMap<String, Arc<str>>,
    legacy_euler_force_seed: bool,
    /// Reproduce the compiled C++ instead of the documented behaviour. Set when built
    /// ([`Model::build_with`]): the build then accepts the silent fallbacks of
    /// [`FALLBACKS`] and gives each body the initial velocities of its COM frame, as
    /// `SetLinVel` and `SetAngVelLocal` on a `ChBodyAuxRef` do (ChParserMbsYAML.cpp:1266),
    /// where the schema documents the velocity of the reference frame and the angular
    /// velocity in reference axes. A body load controller sets the force or torque
    /// after the last update. The first step sees the new value because the system is
    /// out of date. Later, linearized and projected Euler use the previous value,
    /// implicit Euler scatters before evaluating forces, and HHT reads the previous
    /// value for the initial residual and the new one after scattering. For implicit
    /// steps, compiled mode also uses the last assembled lock Jacobian in the
    /// reaction residual. The separate [Self::set_legacy_psor_mass_factor] replays the pre-#580 solver.
    /// Failed Newton solves are refused in both modes.
    /// By default the value acts in the step that it was set for, as the parser
    /// documents ("applied ... in ChParserMbsYAML::DoStepDynamics"). For the same reason a POSITION
    /// motor with a controller solves a step with the constraint error of the actuation of the step before.
    pub compiled_quirks: bool,
    /// The torsion index, free angle (rad) and table law of each nonlinear RSDA.
    pub(super) curves: Vec<TorsionCurve>,
    pub(super) system: System,
    timestep: f64,
    end_time: f64,
    iterations: Option<usize>,
    /// Index of the first body of each instance.
    pub(super) starts: Vec<usize>,
    /// Calls of [`Model::populate`], those that failed included when compiled.
    pub(super) created: usize,
    /// Instances that took a step.
    pub(super) stepped: usize,
    /// Indexes of the body loads in the load list.
    pub(super) loads: Vec<usize>,
    /// Indexes of the links between nodes and bodies in the system.
    pub(super) mesh_links: Vec<usize>,
    /// The link frames of each kinematic joint, for the output.
    pub(super) mounts: Vec<WrapperJoint>,
    pub(super) parser: ParserYaml,
    /// The accelerations before the last step, which the compiled output holds.
    pub(super) stale: Vec<Accelerations>,
    pub(super) load_controllers: Attached<dyn LoadController>,
    pub(super) motor_controllers: Attached<dyn MotorController>,
    /// The matrix of the compiled system is singular; see [`Model::depopulate`].
    pub(super) singular: bool,
}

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
    curves: Vec<TorsionCurve>,
    system: System,
    loads: Vec<usize>,
    mounts: Vec<WrapperJoint>,
    /// Meshes of the instances before this one, which the compiled node lookup returns.
    first_meshes: &'a [(String, usize)],
}

// Linearized Krylov solves enter RigidWorld once without installing a
// persistent Newton stepper. They need the same trial commands and rollback.
fn linearized_krylov(system: &System) -> bool {
    system.timestepper_type() == Type::EulerImplicitLinearized
        && matches!(system.joint_solver, Solver::Krylov(_))
}

fn uses_implicit_corrections(system: &System) -> bool {
    system.implicit_stepper().is_some() || linearized_krylov(system)
}

fn rigid_krylov(integrator: Type, kind: SolverType) -> Option<crate::linear::IterativeLsMethod> {
    use crate::linear::IterativeLsMethod;
    match (integrator, kind) {
        (Type::EulerImplicitLinearized, SolverType::Bicgstab) => Some(IterativeLsMethod::Bicgstab),
        (
            Type::EulerImplicit | Type::EulerImplicitProjected | Type::EulerImplicitLinearized,
            SolverType::Minres,
        ) => Some(IterativeLsMethod::Minres),
        (
            Type::EulerImplicit | Type::EulerImplicitProjected | Type::EulerImplicitLinearized,
            SolverType::Gmres,
        ) => Some(IterativeLsMethod::Gmres),
        _ => None,
    }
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

    /// ChParserMbsYAML::SetIntegrator. Projected Euler uses the system defaults. HHT's default alpha is -0.2.
    fn set_integrator(&mut self) -> Result<(), BuildError> {
        let i = &self.d.sim.integrator;
        let kind = match i.kind {
            IntegratorType::EulerImplicitLinearized => Type::EulerImplicitLinearized,
            IntegratorType::EulerImplicitProjected => Type::EulerImplicitProjected,
            IntegratorType::EulerImplicit => Type::EulerImplicit,
            IntegratorType::Hht => Type::Hht,
        };
        let invalid = |_| BuildError {
            part: Part::Integrator,
            name: kind.name().into(),
            reason: "invalid iteration limit or tolerances".into(),
        };
        if !(i.time_step.is_finite() && i.time_step > 0.) {
            return refuse(
                Part::Integrator,
                kind.name(),
                "time_step must be finite and positive",
            );
        }
        self.system.set_timestepper_type(kind).map_err(invalid)?;
        let solver = &self.d.sim.solver;
        let krylov = rigid_krylov(kind, solver.kind);
        if krylov.is_some() {
            let can_seed = matches!(
                (kind, solver.kind),
                (
                    Type::EulerImplicitLinearized,
                    SolverType::Minres | SolverType::Gmres
                ) | (Type::EulerImplicitProjected, SolverType::Minres)
            );
            if solver.warm_start && !can_seed {
                return refuse(
                    Part::Integrator,
                    kind.name(),
                    format!("{} requires a cold start", solver.kind.name()),
                );
            }
            if !(1..=crate::linear::ITERATIVE_LS_MAX_ITERATIONS as i32)
                .contains(&solver.max_iterations)
                || !solver.tolerance.is_finite()
                || solver.tolerance < 0.
            {
                return refuse(
                    Part::Solver,
                    solver.kind.name(),
                    "requires max_iterations in 1..=100000 and a nonnegative finite tolerance",
                );
            }
        } else if solver.kind == SolverType::Bicgstab {
            return refuse(
                Part::Integrator,
                kind.name(),
                "BICGSTAB requires linearized Euler with a cold start",
            );
        }
        let Some(stepper) = self.system.implicit_stepper() else {
            return Ok(());
        };
        let mut controls = stepper.controls;
        if matches!(kind, Type::EulerImplicit | Type::Hht) {
            if !(1..=crate::physics::MAX_STEP_SOLVES as i32).contains(&i.max_iterations) {
                return refuse(
                    Part::Integrator,
                    kind.name(),
                    "max_iterations must be in 1..=100000",
                );
            }
            controls.max_iterations = i.max_iterations as usize;
            controls.relative_tolerance = i.rtol;
            controls.state_tolerance = i.atol_states;
            controls.multiplier_tolerance = i.atol_multipliers;
            // Do not commit a step that C++ marks as having exhausted its Newton iteration budget.
            controls.accept_terminated = false;
        }
        if kind == Type::Hht {
            controls.jacobian_update = if i.use_modified_newton {
                JacobianUpdate::EveryStep
            } else {
                JacobianUpdate::EveryIteration
            };
            controls.step_control = i.use_stepsize_control;
        }
        self.system
            .set_implicit_stepper(stepper.kind, controls)
            .map_err(invalid)?;
        match solver.kind {
            SolverType::Psor | SolverType::Apgd | SolverType::BarzilaiBorwein => {}
            SolverType::SparseLu | SolverType::SparseQr if !solver.warm_start => {}
            _ if krylov.is_some() => {}
            SolverType::Minres | SolverType::Gmres => {
                return refuse(
                    Part::Integrator,
                    kind.name(),
                    format!(
                        "{} requires implicit, linearized or projected Euler",
                        solver.kind.name()
                    ),
                );
            }
            _ => {
                return refuse(
                    Part::Integrator,
                    kind.name(),
                    "implicit corrections require PSOR, APGD, BARZILAI_BORWEIN or cold-start SPARSE_LU or SPARSE_QR",
                )
            }
        }
        Ok(())
    }

    /// The implicit view supports bilateral models and, with a direct solve, elastic bushings.
    fn check_implicit_model(&self) -> Result<(), BuildError> {
        let kind = self.system.timestepper_type();
        if kind == Type::EulerImplicitLinearized
            && !linearized_krylov(&self.system)
            && self.d.sim.solver.kind != SolverType::SparseQr
        {
            return Ok(());
        }
        let stiff = matches!(
            kind,
            Type::Hht
                | Type::EulerImplicit
                | Type::EulerImplicitProjected
                | Type::EulerImplicitLinearized
        ) && matches!(
            self.d.sim.solver.kind,
            SolverType::SparseLu | SolverType::SparseQr
        );
        if !self.d.fea_beams.is_empty() || !self.d.fea_constraints.is_empty() {
            return refuse(
                Part::Integrator,
                kind.name(),
                "finite elements are unsupported for this solver and integrator",
            );
        }
        if !stiff && self.d.joints.iter().any(|(_, j)| j.bushing.is_some()) {
            return refuse(
                Part::Integrator,
                kind.name(),
                "requires rigid bodies, with bushings only under SPARSE_LU or SPARSE_QR",
            );
        }
        for (_, motor) in &self.d.motors {
            if motor.actuation == MotorActuation::None {
                return refuse(
                    Part::Integrator,
                    kind.name(),
                    "unsupported implicit motor drive",
                );
            }
        }
        Ok(())
    }

    /// The step size and the requested iteration budget, if the selected method
    /// uses an iterative solver for this model.
    fn simulation(&mut self) -> Result<(f64, Option<usize>), BuildError> {
        self.set_integrator()?;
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
        let v = &s.solver;
        self.system.gravity = s.gravity;
        // ChParserMbsYAML::CreateSystem sets the Bullet effective curvature
        // radius to 0.2 m. Keep this override local to the parser's system.
        if s.contact_method == "SMC"
            && !self.system.set_smc(Some(Smc {
                effective_radius: Some(0.2),
                ..Smc::default()
            }))
        {
            return refuse(Part::Simulation, "contact_method", "SMC settings rejected");
        }
        if let Some(method) = rigid_krylov(self.system.timestepper_type(), v.kind) {
            self.system.joint_solver = Solver::Krylov(method);
            return Ok((i.time_step, Some(v.max_iterations as usize)));
        }
        match v.kind {
            SolverType::SparseLu | SolverType::SparseQr => {
                self.system.joint_solver = Solver::Psor;
                return Ok((i.time_step, None));
            }
            SolverType::BarzilaiBorwein | SolverType::Psor | SolverType::Apgd => {}
            _ => {
                return refuse(
                    Part::Solver,
                    v.kind.name(),
                    "the sparse direct solvers of external libraries are not supported",
                )
            }
        }
        if v.max_iterations < 1 {
            return refuse(
                Part::Solver,
                "max_iterations",
                "at least one iteration is needed",
            );
        }
        let max_iterations = v.max_iterations as usize;
        // The system bounds the iterations: 100,000 for PSOR and APGD and 4,096 for BARZILAI_BORWEIN.
        // ChSolverPSOR alone reads overrelaxation_factor and sharpness_factor (ChIterativeSolverVI.h:61), and ChSolverBB
        // alone enable_diagonal_preconditioner. SetSolver sets no tolerance, so all iterations run.
        let accepted = match v.kind {
            SolverType::Psor => {
                self.system.joint_solver = Solver::ChronoPsor;
                self.system.set_chrono_psor_settings(ChronoPsor {
                    max_iterations,
                    omega: v.overrelaxation_factor,
                    sharpness: v.sharpness_factor,
                    ..ChronoPsor::default()
                })
            }
            SolverType::Apgd => {
                self.system.joint_solver = Solver::Apgd;
                // The linearized fixtures predate the APGD line search fix.
                if self.quirks && i.kind == IntegratorType::EulerImplicitLinearized {
                    self.system
                        .set_compiled_quirks(crate::physics::CompiledQuirks {
                            apgd_search: true,
                            ..self.system.compiled_quirks()
                        });
                }
                self.system.set_apgd_settings(Apgd {
                    max_iterations,
                    ..Apgd::default()
                })
            }
            _ => {
                self.system.joint_solver = Solver::ChronoBb;
                self.system.set_bb_contact_settings(BbContactSettings {
                    max_iterations,
                    ..BbContactSettings::default()
                })
            }
        };
        if !accepted {
            return refuse(
                Part::Solver,
                v.kind.name(),
                "the iterations, the relaxation or the sharpness are outside the range of the solver",
            );
        }
        Ok((i.time_step, Some(max_iterations)))
    }

    /// The name of a solver for complementarity problems, which takes no stiffness or damping block.
    fn projected(&self) -> Option<&'static str> {
        let kind = self.d.sim.solver.kind;
        let solvers = [
            SolverType::BarzilaiBorwein,
            SolverType::Psor,
            SolverType::Apgd,
        ];
        solvers.contains(&kind).then(|| kind.name())
    }

    fn contact(
        &self,
        name: &str,
        b: &super::description::Body,
        body: &mut Body,
        assets: &BTreeMap<String, Arc<str>>,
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
        if self.d.sim.solver.kind == SolverType::SparseQr {
            return refuse(
                Part::Solver,
                "SPARSE_QR",
                "requires rigid bilateral rows without collision geometry",
            );
        }
        let kind = self.system.timestepper_type();
        if kind != Type::EulerImplicitLinearized {
            return refuse(
                Part::Integrator,
                kind.name(),
                "collision geometry requires linearized Euler",
            );
        }
        if linearized_krylov(&self.system) {
            return refuse(
                Part::Solver,
                self.d.sim.solver.kind.name(),
                "linearized Krylov solvers require a contact-free bilateral model",
            );
        }
        use crate::collision::ModelDefaults;
        use crate::physics::contact_material::ContactMethod;
        let method = match self.d.sim.contact_method {
            "SMC" => ContactMethod::Smc,
            "NSC" => {
                let solver = self.d.sim.solver.kind;
                if !matches!(
                    solver,
                    SolverType::Psor | SolverType::BarzilaiBorwein | SolverType::Apgd
                ) {
                    return refuse(
                        Part::Solver,
                        solver.name(),
                        "NSC contact requires PSOR, BARZILAI_BORWEIN or APGD",
                    );
                }
                ContactMethod::Nsc
            }
            _ => return refuse(Part::Contact, name, "unknown contact method"),
        };
        // Load only collision geometry. Visual filenames do not require OBJ contents.
        // TrimeshShape applies the scale and local pose to vertices in REF.
        let geometry = g
            .load_collision(&mut |file| assets.get(file).map(|text| text.to_string()))
            .ok_or_else(|| BuildError {
                part: Part::Contact,
                name: name.to_owned(),
                reason: "missing or invalid collision OBJ".into(),
            })?;
        if geometry
            .coll_hulls
            .iter()
            .any(|group| group.hulls.is_empty() || group.hulls.iter().any(Vec::is_empty))
            || geometry
                .coll_meshes
                .iter()
                .any(|shape| shape.mesh.mesh.faces().is_empty())
        {
            return refuse(Part::Contact, name, "empty collision OBJ");
        }
        let mut model = ModelDefaults::for_system(method).model();
        if geometry
            .create_collision_shapes(&mut model, Frame::IDENTITY, 0, method)
            .is_none()
            || !body.set_collision_model_with_materials(&model)
        {
            return refuse(Part::Contact, name, "invalid contact shapes");
        }
        // Detected contacts use the material of the selected child. Keep the first
        // material on the body for contacts without a shape identifier.
        let material = g
            .coll_spheres
            .first()
            .map(|s| s.material)
            .or_else(|| g.coll_boxes.first().map(|s| s.material))
            .or_else(|| g.coll_cylinders.first().map(|s| s.material))
            .or_else(|| g.coll_hulls.first().map(|s| s.material))
            .or_else(|| g.coll_meshes.first().map(|s| s.material))
            .unwrap_or(-1);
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

    fn uses_rigid_krylov(&self) -> bool {
        rigid_krylov(self.system.timestepper_type(), self.d.sim.solver.kind).is_some()
    }

    fn bodies(&mut self, assets: &BTreeMap<String, Arc<str>>) -> Result<Vec<String>, BuildError> {
        let mut names = Vec::new();
        let descriptor_frames = self.quirks
            && self.uses_rigid_krylov()
            && (linearized_krylov(&self.system)
                || self.d.sim.solver.kind == SolverType::Gmres
                    && self
                        .d
                        .motors
                        .iter()
                        .any(|(_, m)| m.linear && m.actuation == MotorActuation::Speed));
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
            // ChBodyAuxRef::SetFrameCOMToRef stores the inverse, then
            // SetFrameRefToAbs inverts it again. Preserve the two products
            // and raw ChFrame rotation for small constraint gaps.
            let (com, inverse) = if descriptor_frames
                && (b.rot.norm() - 1.).abs() <= 1e-12
                && (b.com.rotation.norm() - 1.).abs() <= 1e-12
            {
                use crate::{joints::lock::cross_q, mbd_matrix::Matrix, rotation::raw_quat_matrix};
                let compose = |frame: Frame, p: Vec3, q: Quat| Frame {
                    position: frame.position + Matrix(raw_quat_matrix(frame.rotation)) * p,
                    rotation: cross_q(frame.rotation, q),
                };
                let reference = compose(self.frame, b.pos, b.rot);
                let rotation = Matrix(raw_quat_matrix(b.com.rotation));
                let inverse = Frame {
                    position: -(rotation.transpose() * b.com.position),
                    rotation: b.com.rotation.conjugate(),
                };
                let com = compose(reference, -(rotation * inverse.position), b.com.rotation);
                (com, inverse)
            } else {
                (reference * b.com, b.com.inverse())
            };
            let mut body = if b.inertia_products == Vec3::ZERO {
                let mut body = match Body::new(if b.fixed { 1. } else { b.mass }, com.position) {
                    Ok(body) => body,
                    Err(_) => invalid("invalid mass or location")?,
                };
                body.orientation = com.rotation;
                body.inertia = b.inertia_moments;
                body.reference_to_com = inverse;
                body
            } else {
                match Body::from_local_inertia(b.mass, com, b.inertia_moments, b.inertia_products) {
                    Ok(mut body) => {
                        body.reference_to_com = body.reference_to_com * inverse;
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
                if descriptor_frames && b.inertia_products == Vec3::ZERO {
                    let w = b.ang_vel * 0.5;
                    let q = body.orientation;
                    let derivative = crate::joints::lock::cross_q(q, Quat::new(0., w.x, w.y, w.z));
                    body.rotation_state = Some((q, Some(derivative)));
                    body.angular_velocity = crate::mbd_matrix::gw(q) * derivative;
                    body.orientation = q.normalized();
                }
            } else if !b.fixed {
                let w = reference.rotation.rotate(b.ang_vel);
                body.angular_velocity = w;
                body.velocity = b.lin_vel + w.cross(com.position - reference.position);
            }
            self.contact(name, b, &mut body, assets)?;
            if body.validate().is_err() {
                invalid("invalid mass, inertia or state")?;
            }
            let full = format!("{}{name}", self.prefix);
            if !body.set_name(&full) {
                invalid("the name is too long")?;
            }
            self.ids.insert(name.clone(), self.system.add_body(body));
            names.push(full);
        }
        // Populate visits the original, unprefixed keys of the C++ map.
        // Keep all keys (even bodies without shapes) until after rehashing.
        // Only the collision proxies take that order. Body IDs remain stable.
        let start = self.system.bodies().len() - names.len();
        if self.system.nsc().is_some()
            && self.system.bodies()[start..]
                .iter()
                .filter(|b| b.collision_shape_count() > 0)
                .nth(1)
                .is_some()
        {
            let keys = self.d.bodies.iter().map(|(name, _)| name.as_str());
            let registered = crate::gnu_order::string_order(keys)
                .and_then(|order| self.system.bind_collision_models(&order));
            if registered.is_none() {
                return refuse(
                    Part::Contact,
                    self.prefix,
                    "failed to bind NSC collision models",
                );
            }
        }
        Ok(names)
    }

    fn joints(&mut self) -> Result<(Named, Named), BuildError> {
        let (mut joints, mut bushings) = (Vec::new(), Vec::new());
        for (name, j) in &self.d.joints {
            let (a, b) = self.pair(Part::Joint, name, &j.body1, &j.body2)?;
            let f = self.frame * j.frame;
            let (p, x, y) = (
                f.position,
                f.rotation.rotate(Vec3::X),
                f.rotation.rotate(Vec3::Y),
            );
            let full = format!("{}{name}", self.prefix);
            if let Some(bd) = &j.bushing {
                // ChSolverBB, ChSolverPSOR and ChSolverAPGD throw for a system with stiffness or damping blocks.
                if let Some(solver) = self.projected() {
                    return refuse(Part::Joint, name, format!("a bushing has stiffness and damping blocks, which {solver} cannot solve"));
                }
                let Some([k, c]) = bushing_matrices(j.kind, bd) else {
                    return refuse(
                        Part::Joint,
                        name,
                        format!("a bushing of type {} is not supported", j.kind.name()),
                    );
                };
                let Some(mut mount) = Bushing::new(a, b, f, k, c, self.system.bodies()) else {
                    return refuse(Part::Joint, name, "invalid bushing frame or coefficients");
                };
                mount.compiled_quirks = self.quirks;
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
                // These ChLinkLock masks use the two transverse axes of marker 2
                // and the imaginary part of the relative quaternion.
                JointType::Prismatic => {
                    Joint::mate(a, b, f, f, [true, true, false, true, true, true], bodies)
                }
                JointType::Cylindrical => {
                    Joint::mate(a, b, f, f, [true, true, false, true, true, false], bodies)
                }
                JointType::Universal => Joint::universal_compiled(a, b, p, x, y, bodies),
                // ChLinkLockPointLine and ChLinkLockPointPlane keep the point of marker 1
                // (body 1) on the X line or on the XY plane of marker 2 (body 2).
                JointType::PointLine => {
                    Joint::mate(a, b, f, f, [false, true, true, false, false, false], bodies)
                }
                JointType::PointPlane => Joint::mate(
                    a,
                    b,
                    f,
                    f,
                    [false, false, true, false, false, false],
                    bodies,
                ),
            };
            let Some(mut joint) = joint else {
                return refuse(Part::Joint, name, "invalid joint geometry");
            };
            if self.quirks && linearized_krylov(&self.system) {
                if let Joint::MotionImposed(link) = &mut joint {
                    link.set_marker_frame(bodies, f);
                }
            }
            let states = [a, b].map(|i| lock_state(&bodies[i]));
            let Some(mount) = WrapperJoint::new(j.kind, &full, states, f, None) else {
                return refuse(Part::Joint, name, "invalid joint geometry");
            };
            self.mounts.push(mount);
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
            let (mut spring, mut damper): (&[[f64; 2]], &[[f64; 2]]) = (&[], &[]);
            let (k, c, preload) = match &r.torque {
                Some(RsdaTorque::LinearSpring { k, preload }) => (*k, 0., *preload),
                Some(RsdaTorque::LinearDamper { c }) => (0., *c, 0.),
                Some(RsdaTorque::LinearSpringDamper { k, c, preload }) => (*k, *c, *preload),
                Some(RsdaTorque::NonlinearSpring { preload, spring: k }) => {
                    spring = k;
                    (0., 0., *preload)
                }
                Some(RsdaTorque::NonlinearDamper { damper: c }) => {
                    damper = c;
                    (0., 0., 0.)
                }
                Some(RsdaTorque::NonlinearSpringDamper {
                    preload,
                    spring: k,
                    damper: c,
                }) => {
                    (spring, damper) = (k, c);
                    (0., 0., *preload)
                }
                None => return refuse(Part::Rsda, name, "the keys select no torque law"),
            };
            // The element starts at zero angle, so a free angle acts as a constant torque.
            let preload = preload + k * r.free_angle;
            let id = self.system.torsion_count();
            let tabulated = !(spring.is_empty() && damper.is_empty());
            let added = if tabulated && self.system.implicit_stepper().is_some() {
                self.system
                    .add_model_rsda(a, b, r.axis, self.frame.rotation, [k, c, preload])
                    .is_some()
            } else {
                self.system
                    .add_torsion(a, b, self.direction(r.axis), k, c, preload)
                    .is_ok()
            };
            if !added {
                return refuse(Part::Rsda, name, "invalid torque law or axis");
            }
            if tabulated {
                // The table laws of ChForceFunctors have one evaluation for a TSDA and an RSDA.
                let Some(law) = ForceFunctor::nonlinear_spring_damper(spring, damper, preload)
                else {
                    return refuse(Part::Rsda, name, "invalid torque curve");
                };
                self.curves.push((id, r.free_angle, law));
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
            let known = l.modulation.as_ref().map(modulation);
            let law = known.unwrap_or(Some(Modulation::Constant(1.)));
            let id = self.load(
                Part::BodyLoad,
                name,
                l,
                law.unwrap_or(Modulation::Constant(0.)),
            )?;
            self.loads.push(id);
            if let (None, Some(spec)) = (law, &l.modulation) {
                if *spec == FunctionSpec::Controller {
                    return refuse(Part::BodyLoad, name, "a modulation has no controller");
                }
                let spec = spec.clone();
                let value = move |t: f64| sample_function(&spec, t).map_or(f64::NAN, |s| s[0]);
                if self
                    .system
                    .set_body_load_function(id, LoadFunction::new(value))
                    .is_none()
                {
                    return refuse(Part::BodyLoad, name, "the modulation cannot be evaluated");
                }
            }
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
            let controlled = m.function == FunctionSpec::Controller;
            if !controlled && sample_function(&m.function, 0.).is_none() {
                return refuse(
                    Part::Motor,
                    name,
                    "the actuation function cannot be evaluated",
                );
            }
            // ChParserMbsYAML: the frame is SetFromAxisX(axis) * QuatFromAngleY(pi/2), whose Z is the axis. Body 2 carries it.
            let Ok(turn) = super::utils::quat_from_axis_x(super::description::unit_or_x(m.axis))
            else {
                return refuse(Part::Motor, name, "invalid axis");
            };
            let turn = turn * Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
            let frame = Frame::new(p, self.frame.rotation * turn);
            let kind = match (m.linear, m.actuation) {
                (_, MotorActuation::None) => {
                    return refuse(Part::Motor, name, "no actuation type");
                }
                (true, MotorActuation::Position) => MotorKind::LinearPosition,
                (true, MotorActuation::Speed) => MotorKind::LinearSpeed,
                (true, MotorActuation::Force) => MotorKind::LinearForce,
                (false, MotorActuation::Position) => MotorKind::RotationAngle,
                (false, MotorActuation::Speed) => MotorKind::RotationSpeed,
                (false, MotorActuation::Force) => MotorKind::RotationTorque,
            };
            let guide = Guide::ALL.get(usize::from(m.guide)).copied();
            let spindle = Spindle::ALL.get(usize::from(m.spindle)).copied();
            let (guide, spindle) = (guide.unwrap_or_default(), spindle.unwrap_or_default());
            let mut mask = if m.linear {
                guide.mask()
            } else {
                spindle.mask()
            };
            mask[2] |= matches!(kind, MotorKind::LinearPosition | MotorKind::LinearSpeed);
            let bodies = self.system.bodies();
            let axis2 = bodies[b2].direction_to_local(axis);
            let mount = motor_frame(bodies, [b1, b2], p, axis);
            let turn = [b1, b2].map(|i| bodies[i].orientation.conjugate() * frame.rotation);
            let joint = match kind {
                MotorKind::RotationAngle | MotorKind::RotationSpeed => Some(
                    Joint::rotation_speed_spindle(b1, b2, frame, 0., 0., spindle, bodies),
                ),
                _ if mask == [false; 6] => None,
                _ => Some(Joint::mate(b1, b2, frame, frame, mask, bodies)),
            };
            let joint = match joint {
                Some(Some(mut joint)) => {
                    let force_guide = self.quirks
                        && linearized_krylov(&self.system)
                        && matches!(kind, MotorKind::LinearForce | MotorKind::RotationTorque);
                    if kind == MotorKind::RotationSpeed
                        && self.quirks
                        && linearized_krylov(&self.system)
                    {
                        if let Joint::RotationSpeed(link) = &mut joint {
                            link.set_marker_frame(bodies, frame);
                        }
                    }
                    if force_guide || kind == MotorKind::LinearSpeed && self.uses_rigid_krylov() {
                        if let Joint::MotionImposed(link) = &mut joint {
                            link.set_marker_frame(bodies, frame);
                        }
                    }
                    self.system.joints.push(joint);
                    Some(self.system.joints.len() - 1)
                }
                Some(None) => return refuse(Part::Motor, name, "invalid motor geometry"),
                None => None,
            };
            let rest = Modulation::Constant(0.);
            let load = match kind {
                MotorKind::LinearForce => {
                    Some(self.system.add_linear_motor_force(b2, b1, p, axis, rest))
                }
                MotorKind::RotationTorque => {
                    Some(self.system.add_rotation_motor_torque(b1, b2, axis, rest))
                }
                _ => None,
            };
            if load == Some(None) {
                return refuse(Part::Motor, name, "invalid motor geometry");
            }
            out.push(BuiltMotor {
                name: format!("{}{name}", self.prefix),
                linear: m.linear,
                body1: b1,
                body2: b2,
                axis: axis2,
                frame: mount,
                function: m.function.clone(),
                kind,
                joint,
                load: load.flatten(),
                turn,
                angle: 0.,
                history: Setpoint::default(),
                previous: None,
                speed_state: [0.; 2],
            });
        }
        Ok(out)
    }

    /// The meshes of `Populate`. The legacy C++ class left the points in model coordinates for each
    /// instance (ChParserMbsYAML.cpp:1492); the default places them in the model frame, as `Populate` documents.
    fn meshes(&mut self) -> Result<Vec<(String, usize)>, BuildError> {
        let mut out = Vec::new();
        for (name, beam) in &self.d.fea_beams {
            let no = |reason: &str| refuse(Part::FeaBeam, name, reason);
            if let Some(solver) = self.projected() {
                return refuse(
                    Part::FeaBeam,
                    name,
                    format!("a mesh has a stiffness matrix, which {solver} cannot solve"),
                );
            }
            // The reader refuses the sections and materials of the other types, as the compiled parser does.
            let sections = &self.d.fea_sections;
            let section = sections
                .iter()
                .find(|s| Some(&s.name) == beam.section.as_ref());
            let (FeaBeamType::AncfCable, Some(section)) = (beam.kind, section) else {
                return no("only ANCF_CABLE beams are supported");
            };
            let section = CableSection {
                young: section.young_modulus,
                density: section.density,
                rayleigh_damping: section.rayleigh_damping,
                ..CableSection::with_diameter(section.diameter)
            };
            let [start, end] = [beam.start, beam.end].map(|p| match self.quirks {
                true => p,
                false => self.point(p),
            });
            let count = usize::try_from(beam.num_elements).unwrap_or(0);
            let Some(segment) = cable_segment(count, start, end) else {
                return no("invalid end points or number of elements");
            };
            let Ok(mut mesh) = Mesh::new_mixed([0.; 3]) else {
                return no("the mesh was rejected");
            };
            mesh.set_compiled_quirks(self.quirks);
            let d = segment.direction;
            for p in &segment.positions {
                if mesh
                    .add_node(&[p.x, p.y, p.z, d.x, d.y, d.z], &[0.; 6], false)
                    .is_err()
                {
                    return no("invalid nodes");
                }
            }
            for &[a, b] in &segment.elements {
                let ends = [segment.positions[a], d, segment.positions[b], d];
                let Ok(cable) = AncfCable::new(&section, ends) else {
                    return no("invalid section or length");
                };
                if mesh
                    .add_element(&[a, b], Element::Cable(Box::new(cable)))
                    .is_err()
                {
                    return no("the mesh is too large");
                }
            }
            let full = format!("{}{name}", self.prefix);
            let Some(id) = self.system.add_mesh(mesh) else {
                return no("the meshes of the system are too large");
            };
            if !self.system.set_mesh_name(id, &full) {
                return no("the name is too long");
            }
            if super::instances::output_ids(beam, count + 1).is_none() {
                return no("Invalid beam output node");
            }
            out.push((full, id));
        }
        Ok(out)
    }

    /// The links between nodes and from nodes to bodies. The legacy `FindNodeXYZ` read one shared node list for all instances
    /// (ChParserMbsYAML.cpp:1201), so the bodies of a later instance hold the nodes of the first one.
    fn mesh_links(&mut self, meshes: &[(String, usize)]) -> Result<Vec<usize>, BuildError> {
        let mut out = Vec::new();
        for (name, link) in &self.d.fea_constraints {
            let part = Part::FeaConstraint;
            let (mesh, index, body, slope) = match link {
                FeaConstraint::NodeFrame { mesh, index, body } => (mesh, *index, body, None),
                FeaConstraint::NodeSlopeFrame {
                    mesh,
                    index,
                    body,
                    direction,
                } => (mesh, *index, body, Some(*direction)),
                FeaConstraint::NodeNode {
                    mesh1,
                    index1,
                    mesh2,
                    index2,
                } => {
                    if self.quirks {
                        return refuse(part, name, "the legacy C++ parser refused NODE_NODE");
                    }
                    // The two one-based references belong to this instance,
                    // including when other instances have the same names.
                    let endpoint = |mesh: &str, index: i32| {
                        let at = self.d.fea_beams.iter().position(|b| b.0 == mesh)?;
                        let node = usize::try_from(index).ok()?.checked_sub(1)?;
                        Some((meshes.get(at)?.1, node))
                    };
                    let ends = endpoint(mesh1, *index1).zip(endpoint(mesh2, *index2));
                    let Some(id) = ends.and_then(|(a, b)| self.system.add_mesh_node_link(a, b))
                    else {
                        return refuse(part, name, "invalid NODE_NODE endpoints");
                    };
                    out.push(id);
                    continue;
                }
            };
            let Some(at) = self.d.fea_beams.iter().position(|b| b.0 == *mesh) else {
                return refuse(part, name, format!("no FEA mesh named '{mesh}'"));
            };
            let mesh = match self.first_meshes.get(at).filter(|_| self.quirks) {
                Some(first) => first.1,
                None => meshes[at].1,
            };
            let node = usize::try_from(index).ok().and_then(|i| i.checked_sub(1));
            let id = self.body_id(part, name, body)?;
            let link = node.and_then(|node| match slope {
                None => self.system.node_frame_link(mesh, node, id, None),
                // `SetDirectionInBodyCoords`
                Some(direction) => {
                    let axes = self
                        .system
                        .body(id)?
                        .reference_moving_frame()
                        .frame
                        .rotation;
                    let world = axes.rotate(direction);
                    self.system
                        .node_slope_frame_link(mesh, node, id, Some(world))
                }
            });
            match link.and_then(|link| self.system.add_mesh_link(mesh, link)) {
                Some(id) => out.push(id),
                None => return refuse(part, name, "invalid node or direction"),
            }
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
        let mut model = Self::new_with_assets(d, compiled_quirks, catalog)?;
        model.populate(Frame::IDENTITY, "")?;
        Ok(model)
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
        let mut model = Self::new(d, compiled_quirks)?;
        model.populate(model_frame, prefix)?;
        Ok(model)
    }

    /// `ChParserMbsYAML` that loaded these files, with the system of `CreateSystem` and `SetSimulationParameters` and no
    /// instance of the model yet. Without a solver file that is a `ChSystemNSC` with its default settings, without
    /// gravity.
    pub fn new(d: MbsDescription, compiled_quirks: bool) -> Result<Self, BuildError> {
        Self::new_with_assets(d, compiled_quirks, &BTreeMap::new())
    }

    /// Like [Self::new], with Wavefront collision files keyed by the resolved names in the
    /// description. Each [Self::populate] builds the geometry in its own model frame.
    /// Missing or malformed collision assets reject the instance before it is added.
    pub fn new_with_assets(
        d: MbsDescription,
        compiled_quirks: bool,
        catalog: &BTreeMap<&str, &str>,
    ) -> Result<Self, BuildError> {
        let mut collision_assets = BTreeMap::new();
        for (_, body) in &d.bodies {
            let g = &body.geometry;
            let meshes = g.coll_meshes.iter().map(|m| &m.filename);
            let hulls = g.coll_hulls.iter().map(|h| &h.filename);
            for file in meshes.chain(hulls) {
                if let Some(text) = catalog.get(file.as_str()) {
                    collision_assets
                        .entry(file.clone())
                        .or_insert_with(|| Arc::from(*text));
                }
            }
        }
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
        let mut b = Builder {
            d: &d,
            quirks: compiled_quirks,
            frame: Frame::IDENTITY,
            prefix: "",
            ids: BTreeMap::new(),
            curves: Vec::new(),
            system: System::new(Vec3::ZERO),
            loads: Vec::new(),
            mounts: Vec::new(),
            first_meshes: &[],
        };
        let (timestep, iterations) = if d.has_solver {
            b.simulation()?
        } else {
            (d.sim.integrator.time_step, None)
        };
        let system = b.system;
        Ok(Self {
            name: d.name.clone(),
            body_names: Vec::new(),
            joints: Vec::new(),
            bushings: Vec::new(),
            constraints: Vec::new(),
            tsdas: Vec::new(),
            rsdas: Vec::new(),
            motors: Vec::new(),
            controllers: Vec::new(),
            meshes: Vec::new(),
            compiled_quirks,
            timestep,
            end_time: d.sim.end_time,
            iterations,
            parser: ParserYaml::of(&d, compiled_quirks),
            description: d,
            collision_assets,
            legacy_euler_force_seed: false,
            curves: Vec::new(),
            system,
            starts: Vec::new(),
            created: 0,
            stepped: 0,
            loads: Vec::new(),
            mesh_links: Vec::new(),
            mounts: Vec::new(),
            stale: Vec::new(),
            load_controllers: Attached::default(),
            motor_controllers: Attached::default(),
            singular: false,
        })
    }

    /// `Populate(sys, model_frame, model_prefix)`: add an instance of the model at the frame, with the prefix before
    /// each name, and return its index. The frame places the bodies, joints, points and axes of the file. Refused, with
    /// the model unchanged, without a model file, for an invalid frame, above [`super::instances::MAX_INSTANCES`]
    /// instances or [`super::instances::MAX_PARTS`] elements of several instances, and for a part that cannot be built.
    pub fn populate(&mut self, model_frame: Frame, prefix: &str) -> Result<usize, BuildError> {
        let instance = self.starts.len();
        if !self.description.has_model {
            self.created += usize::from(self.compiled_quirks);
            return refuse(Part::Input, "", "No YAML model loaded");
        }
        if self.compiled_quirks && self.created != instance {
            return refuse(
                Part::Input,
                "",
                "the compiled Populate reads outside of its lists after Depopulate",
            );
        }
        let Frame { position, rotation } = model_frame;
        // A NaN fails both comparisons.
        if !(position.norm() <= super::instances::MAX_OFFSET
            && (rotation.norm() - 1.).abs() <= 1e-12)
        {
            return refuse(
                Part::Simulation,
                "model_frame",
                "the frame must be near the origin with a unit rotation",
            );
        }
        self.check_limits(prefix)?;
        let mut b = Builder {
            d: &self.description,
            quirks: self.compiled_quirks,
            frame: model_frame,
            prefix,
            ids: BTreeMap::new(),
            curves: Vec::new(),
            system: self.system.clone(),
            loads: Vec::new(),
            mounts: Vec::new(),
            first_meshes: &self.meshes,
        };
        b.check_implicit_model()?;
        let body_names = b.bodies(&self.collision_assets)?;
        let (joints, bushings) = b.joints()?;
        let constraints = b.constraints()?;
        let tsdas = b.tsdas()?;
        let rsdas = b.rsdas()?;
        if !self.compiled_quirks
            && b.system.implicit_stepper().is_some()
            && b.system.sample_torsion_curves(&b.curves).is_none()
        {
            return refuse(Part::Rsda, prefix, "invalid initial torque");
        }
        let controllers = b.loads()?;
        let mut motors = b.motors()?;
        let meshes = b.meshes()?;
        let mesh_links = b.mesh_links(&meshes)?;
        // Two bodies that do not move hold a node of the first instance twice: rows without a solution of the LU.
        let twice = self.compiled_quirks
            && instance > 0
            && self.description.fea_constraints.iter().any(|(_, link)| {
                let (FeaConstraint::NodeFrame { body, .. }
                | FeaConstraint::NodeSlopeFrame { body, .. }) = link
                else {
                    return false;
                };
                b.ids.get(body).is_some_and(|&i| b.system.bodies()[i].fixed)
            });
        let Builder {
            mut system,
            curves,
            loads,
            mounts,
            ..
        } = b;
        system.force_update();
        if self.description.sim.solver.kind == SolverType::SparseQr
            && system.check_rigid_qr().is_err()
        {
            return refuse(
                Part::Solver,
                "SPARSE_QR",
                "corrections require a full-rank rigid system within sparse storage limits",
            );
        }
        for (i, m) in motors.iter_mut().enumerate() {
            m.track_angle(system.bodies());
            // The motors of all instances share one compiled function object.
            if let Some(first) = self.motors.get(i).filter(|_| self.compiled_quirks) {
                m.history = first.history;
            }
        }
        self.starts.push(self.system.bodies().len());
        self.system = system;
        self.body_names.extend(body_names);
        self.joints.extend(joints);
        self.bushings.extend(bushings);
        self.constraints.extend(constraints);
        self.tsdas.extend(tsdas);
        self.rsdas.extend(rsdas);
        self.controllers.extend(controllers);
        self.motors.extend(motors);
        self.meshes.extend(meshes);
        self.mesh_links.extend(mesh_links);
        self.curves.extend(curves);
        self.loads.extend(loads);
        self.mounts.extend(mounts);
        self.singular |= twice;
        self.stale.clear();
        self.created += 1;
        Ok(instance)
    }

    pub fn system(&self) -> &System {
        &self.system
    }
    /// Constraint violations and multipliers in the link order and signs of ChParserMbsYAML.
    /// A universal joint uses B minus A for the three point rows. Its dot row is unchanged.
    pub fn constraint_state(&self) -> Result<(Vec<f64>, Vec<f64>), crate::physics::Error> {
        let rows = self.system.load_constraint_jacobians()?;
        let mut reactions = self.system.state_gather_reactions()?;
        let mut gaps = Vec::with_capacity(rows.len());
        for group in rows.chunk_by(|a, b| a.joint == b.joint) {
            let joint = &self.system.joints[group[0].joint];
            for (index, row) in group.iter().enumerate() {
                let sign = joint.output_row_sign(index);
                reactions[gaps.len()] *= sign;
                gaps.push(sign * row.gap);
            }
        }
        Ok((gaps, reactions))
    }
    /// Step size in seconds.
    pub fn timestep(&self) -> f64 {
        self.timestep
    }
    /// End time in seconds; negative for no end.
    pub fn end_time(&self) -> f64 {
        self.end_time
    }
    /// Configured iteration budget for BARZILAI_BORWEIN, PSOR, APGD or a supported Krylov method.
    pub fn max_iterations(&self) -> Option<usize> {
        self.iterations
    }
    pub fn motor(&self, name: &str) -> Option<&BuiltMotor> {
        self.motors.iter().find(|m| m.name == name)
    }
    /// The command of a motor at time `t`: its function, or the last controller actuation.
    pub fn command(&self, motor: &BuiltMotor, t: f64) -> Option<f64> {
        match motor.function {
            FunctionSpec::Controller => Some(motor.history.held()[0]),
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
    /// `ChLinkMotorLinear::GetMotorPos` (m) or `ChLinkMotorRotation::GetMotorAngle` (rad, with the full turns).
    pub fn motor_position(&self, motor: &BuiltMotor) -> f64 {
        if motor.linear {
            motor.relative(self.system.bodies()).position.z
        } else {
            motor.angle
        }
    }
    /// `GetMotorForce` in N or `GetMotorTorque` in N·m on body 1: the reaction of the motor row, zero before the first
    /// step, or the actuation of a FORCE motor at the present time.
    pub fn motor_reaction(&self, motor: &BuiltMotor) -> f64 {
        let Some(joint) = motor.joint.filter(|_| motor.load.is_none()) else {
            return self.command(motor, self.system.time()).unwrap_or(f64::NAN);
        };
        let bodies = self.system.bodies();
        self.system
            .link_reaction(joint)
            .and_then(|r| {
                if motor.linear {
                    let axis = bodies[motor.body2].direction_to_world(motor.axis);
                    Some(r.loads[0].force.dot(axis))
                } else {
                    self.system.joints[joint].rotation_speed_torque(&r, bodies)
                }
            })
            .unwrap_or_default()
    }

    /// Set the actuation of the motor of that full name, driven by a controller, for the present time.
    pub fn set_actuation(&mut self, motor: &str, value: f64) -> Option<()> {
        let t = self.system.time();
        let m = self.motors.iter_mut().find(|m| m.name == motor)?;
        m.set_actuation(value, t)
    }

    /// Set the vector of the load controller of that full name (`ChLoadController::GetLoad`), in body axes or
    /// in global axes as the file chose with `local_load`.
    pub fn set_load(&mut self, controller: &str, value: Vec3) -> Option<()> {
        let c = self.controllers.iter_mut().find(|c| c.name == controller)?;
        if !value.is_finite() {
            return None;
        }
        c.value = value;
        Some(())
    }

    /// Reproduce the archived implicit Euler PSOR histories in which the
    /// next Newton solve was seeded with the previous force instead of its impulse.
    pub fn set_legacy_euler_force_seed(&mut self, on: bool) {
        self.legacy_euler_force_seed = on;
    }

    /// Replay the pre-#580 PSOR behavior for an archived YAML model. Only HHT corrections use a non-unit mass factor.
    pub fn set_legacy_psor_mass_factor(&mut self, on: bool) {
        let mut quirks = self.system.compiled_quirks();
        quirks.psor_mass_factor = on;
        self.system.set_compiled_quirks(quirks);
    }

    pub(crate) fn rolls_back_controllers(&self) -> bool {
        uses_implicit_corrections(self.system())
    }

    /// Like [Self::step], reporting the selected integrator on failure. A failed solve cannot publish a trial state.
    pub fn try_step(&mut self) -> Result<(), BuildError> {
        if self.step().is_none() {
            return refuse(
                Part::Integrator,
                self.system.timestepper_type().name(),
                "step failed (end time, invalid input or solver non-convergence)",
            );
        }
        Ok(())
    }

    /// Advance exactly one step (`ChParserMbsYAML::DoStepDynamics`). The attached controllers are synchronized and
    /// advanced and give their loads and actuations, and the motor functions are sampled at the start of the step. A
    /// failed step leaves the system unchanged. For implicit corrections we also restore the
    /// loads and motor setpoints and request that advanced controllers roll back their own state.
    pub fn step(&mut self) -> Option<()> {
        let t = self.system.time();
        if self.end_time >= 0. && t >= self.end_time {
            return None;
        }
        self.with_controllers(t, Self::step_driven)
    }

    fn step_driven(&mut self) -> Option<()> {
        let mut trial = self.system.clone();
        for c in &self.controllers {
            c.drive(&mut trial, self.compiled_quirks)?;
        }
        self.drive(&mut trial)?;
        let speeds = if self.singular {
            drift(&mut trial, self.timestep)?;
            Vec::new()
        } else {
            self.solve(&mut trial, self.timestep)?
        };
        for (_, id) in &self.tsdas {
            trial.spring_state(*id)?;
        }
        if self.compiled_quirks {
            self.stale = self.system.bodies().iter().map(accelerations).collect();
        }
        self.system = trial;
        for drive in speeds {
            self.motors[drive.motor].speed_state = drive.state;
        }
        self.stepped = self.starts.len();
        for c in &mut self.controllers {
            c.remember();
        }
        for m in &mut self.motors {
            m.remember();
            m.track_angle(self.system.bodies());
        }
        Some(())
    }

    /// Give the motors and the nonlinear RSDAs in `system`, a copy of the system of the model, their commands and
    /// torques for the step that starts now. None if a function has no value.
    pub(crate) fn drive(&self, system: &mut System) -> Option<()> {
        for m in &self.motors {
            m.drive(system, self.compiled_quirks)?;
        }
        system.sample_torsion_curves(&self.curves)
    }

    /// `ChSystem::DoStepDynamics` of `system` with the solver of the solver file.
    pub(crate) fn solve(&self, system: &mut System, dt: f64) -> Option<Vec<SpeedDrive>> {
        let solver = &self.description.sim.solver;
        if uses_implicit_corrections(system) {
            // The trial starts with the previous body loads in compiled mode.
            // Publish the new commands at the first scatter, once per outer step.
            let pending = self
                .controllers
                .iter()
                .filter(|c| self.compiled_quirks && c.previous.is_some())
                .map(|c| (c.load, c.value))
                .collect();
            // Lock masks and motor guides both use Joint::mate. Only the locks
            // reuse the Jacobian from the preceding setup for the multiplier residual.
            let mut lock_masks = Vec::new();
            if self.compiled_quirks && !self.joints.is_empty() {
                lock_masks.resize(system.joints.len(), false);
                for &(_, id) in &self.joints {
                    lock_masks[id] = matches!(
                        system.joints.get(id)?,
                        Joint::Anchored {
                            rotation: Rotation::LockFixed { .. }
                                | Rotation::LockSpherical { .. }
                                | Rotation::LockRevolute { .. },
                            ..
                        } | Joint::MotionImposed(_)
                    );
                }
            }
            // The compact modulation handles constants, ramps and sines directly.
            // The remaining prescribed functions live only for this trial solve.
            let mut motor_functions = Vec::new();
            let mut positions = Vec::new();
            let mut linear_positions = Vec::new();
            let mut force_guides = Vec::new();
            let mut speeds = Vec::new();
            for (id, motor) in self.motors.iter().enumerate() {
                if self.compiled_quirks
                    && linearized_krylov(system)
                    && matches!(
                        motor.kind,
                        MotorKind::LinearForce | MotorKind::RotationTorque
                    )
                {
                    force_guides.extend(motor.joint);
                }
                if self.compiled_quirks
                    && system.timestepper_type() == Type::Hht
                    && motor.kind == MotorKind::LinearPosition
                {
                    linear_positions.push(motor.joint?);
                }
                // Linear sine laws are already sampled by the imposed motion
                // joint. Other time-dependent position commands must be
                // refreshed when the integrator scatters a trial state.
                if matches!(
                    motor.kind,
                    MotorKind::LinearPosition | MotorKind::RotationAngle
                ) && !matches!(
                    (&motor.function, motor.linear),
                    (FunctionSpec::Constant(_), _) | (FunctionSpec::Sine { .. }, true)
                ) {
                    positions.push((motor.joint?, motor as &dyn PositionDrive));
                }
                if matches!(
                    motor.kind,
                    MotorKind::LinearSpeed | MotorKind::RotationSpeed
                ) {
                    speeds.push(SpeedDrive {
                        motor: id,
                        joint: motor.joint?,
                        linear: motor.linear,
                        command: motor.trial_function(),
                        state: motor.speed_state,
                    });
                }
                if motor.load.is_some()
                    && motor.function != FunctionSpec::Controller
                    && modulation(&motor.function).is_none()
                {
                    motor_functions.push((motor.load?, motor.trial_function()));
                }
            }
            // Populate adds bodies in the reference build's unordered-map
            // iteration order. Permute only the private descriptor, retaining
            // each public body index and the declared order of instances.
            let mut slots = Vec::new();
            let descriptor_frames = self.compiled_quirks
                && (linearized_krylov(system)
                    || solver.kind == SolverType::Gmres && speeds.iter().any(|d| d.linear));
            // Implicit GMRES also needs the reference reduction order for
            // Newton convergence without changing how joint frames are built.
            let implicit_gmres = self.compiled_quirks
                && solver.kind == SolverType::Gmres
                && system.timestepper_type() == Type::EulerImplicit;
            if descriptor_frames || implicit_gmres {
                let order = crate::gnu_order::string_order(
                    self.description
                        .bodies
                        .iter()
                        .map(|(name, _)| name.as_str()),
                )?;
                let mut next = 0;
                let mut rank = vec![None; system.bodies().len()];
                for &start in &self.starts {
                    for &offset in &order {
                        let id = start + offset;
                        if system.bodies().get(id)?.is_active() {
                            rank[id] = Some(next);
                            next += 1;
                        }
                    }
                }
                for (body, rank) in system.bodies().iter().zip(rank) {
                    if body.is_active() {
                        slots.push(rank?);
                    }
                }
            }
            let drives = YamlDrives {
                descriptor_frames: descriptor_frames && !slots.is_empty(),
                slots,
                krylov: rigid_krylov(system.timestepper_type(), solver.kind).map(|method| {
                    crate::linear::IterativeLsOptions {
                        method,
                        warm_start: solver.warm_start,
                        max_iterations: Some(solver.max_iterations as usize),
                        // ChIterativeSolverLS keeps Eigen's machine epsilon when the YAML tolerance is zero.
                        tolerance: (solver.tolerance > 0.).then_some(solver.tolerance),
                        precondition: solver.enable_diagonal_preconditioner,
                        ..Default::default()
                    }
                }),
                bb_diagonal: solver.enable_diagonal_preconditioner,
                legacy_euler_seed_scale: (self.legacy_euler_force_seed
                    && system.timestepper_type() == Type::EulerImplicit
                    && solver.kind == SolverType::Psor)
                    .then_some(1. / dt),
                positions: &positions,
                linear_positions,
                force_guides,
                functions: motor_functions,
                speeds: &mut speeds,
                curves: &self.curves,
            };
            system
                .advance_yaml_implicit(
                    dt,
                    lock_masks,
                    solver.warm_start,
                    solver.kind == SolverType::SparseQr,
                    pending,
                    drives,
                )
                .ok()?;
            return Some(speeds);
        }
        system
            .step_yaml(
                dt,
                solver.enable_diagonal_preconditioner,
                solver.warm_start,
                match solver.kind {
                    SolverType::SparseLu => crate::joints::DirectBilateral::Schur,
                    SolverType::SparseQr => crate::joints::DirectBilateral::SparseQr,
                    _ => crate::joints::DirectBilateral::None,
                },
            )
            .ok()?;
        // Linearized Euler solves at the start with sample_function's
        // portable sine. Even one ulp can change the BB iterate. Resample
        // at the accepted time so the final gap uses the new position.
        for motor in &self.motors {
            if matches!(
                motor.kind,
                MotorKind::LinearPosition | MotorKind::RotationAngle
            ) && !matches!(motor.function, FunctionSpec::Constant(_))
            {
                // The velocity solve may have used the preceding position.
                // Publish the current setpoint, as on an implicit scatter.
                motor.drive(system, false)?;
            }
        }
        Some(Vec::new())
    }
}

/// The step of the compiled system after `ChSolverSparseLU` failed: the change of the velocities is zero.
fn drift(system: &mut System, dt: f64) -> Option<()> {
    let state = system.state_gather().ok()?;
    let mut x = state.x;
    let (positions, _) = x.as_chunks_mut::<7>();
    for (x, v) in positions.iter_mut().zip(state.v.as_chunks::<6>().0) {
        for i in 0..3 {
            x[i] += dt * v[i];
        }
        let turn = from_rot_vec(Vec3::new(v[3], v[4], v[5]) * dt);
        let q = Quat::new(x[3], x[4], x[5], x[6]) * turn;
        x[3..].copy_from_slice(&[q.w, q.x, q.y, q.z]);
    }
    for id in system.mesh_ids() {
        let mesh = system.mesh_mut(id)?;
        for node in 0..mesh.node_count() {
            let (x, v) = mesh.node(node)?;
            // The nodes of a cable have as many coordinates as velocities.
            let x: Vec<f64> = x.iter().zip(v).map(|(x, v)| x + dt * v).collect();
            let v = v.to_vec();
            mesh.set_node_state(node, &x, &v, &vec![0.; v.len()]).ok()?;
        }
    }
    system.state_scatter(&x, &state.v, state.time + dt).ok()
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
