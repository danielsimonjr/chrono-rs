//! Typed description of a Chrono multibody YAML input: the wrapper file, the model
//! file and the solver file of `ChParserMbsYAML`.
//!
//! The reader keeps every value that the C++ parser keeps, with the same defaults,
//! the same conversions and the same errors. Keys that the C++ never reads are not
//! errors: they are listed in [`MbsDescription::ignored`]. Values that the C++
//! accepts but replaces (an unknown joint type becomes `LOCK`) or drops (a repeated
//! body name) are listed in [`MbsDescription::notes`]. Opening the files that a
//! model names is the job of the caller (see [`MbsDescription::load`]).
use super::syntax::{tree, At, Context, YamlError};
use super::utils::{
    check_version, quat_from_axis_z, read_body_geometry, read_function, read_points, read_rotation,
    read_vec3, BodyGeometry, FeaVisualSettings, FileHandler, FunctionSpec, GeometryContext,
    OutputSettings, Res, Rows, VisualSettings, VisualizationType,
};
use crate::math::{Frame, Quat, Vec3};

const DEG_TO_RAD: f64 = std::f64::consts::PI / 180.;

/// Solver of the solver file (`ReadSolverType`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolverType {
    BarzilaiBorwein,
    Psor,
    Apgd,
    Minres,
    Gmres,
    Bicgstab,
    PardisoMkl,
    Mumps,
    SparseLu,
    SparseQr,
}

impl SolverType {
    /// The name that the YAML file uses.
    pub fn name(self) -> &'static str {
        match self {
            Self::BarzilaiBorwein => "BARZILAI_BORWEIN",
            Self::Psor => "PSOR",
            Self::Apgd => "APGD",
            Self::Minres => "MINRES",
            Self::Gmres => "GMRES",
            Self::Bicgstab => "BICGSTAB",
            Self::PardisoMkl => "PARDISO",
            Self::Mumps => "MUMPS",
            Self::SparseLu => "SPARSE_LU",
            Self::SparseQr => "SPARSE_QR",
        }
    }
    fn read(a: &At) -> Res<Self> {
        Ok(match a.upper()?.as_str() {
            "BARZILAI_BORWEIN" => Self::BarzilaiBorwein,
            "PSOR" => Self::Psor,
            "APGD" => Self::Apgd,
            "MINRES" => Self::Minres,
            "GMRES" => Self::Gmres,
            "BICGSTAB" => Self::Bicgstab,
            "PARDISO" => Self::PardisoMkl,
            "MUMPS" => Self::Mumps,
            "SPARSE_LU" => Self::SparseLu,
            "SPARSE_QR" => Self::SparseQr,
            other => return Err(a.error(format!("unknown solver type {other}"))),
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct SolverSettings {
    pub kind: SolverType,
    pub lock_sparsity_pattern: bool,
    pub use_sparsity_pattern_learner: bool,
    pub tolerance: f64,
    pub enable_diagonal_preconditioner: bool,
    pub max_iterations: i32,
    pub overrelaxation_factor: f64,
    pub sharpness_factor: f64,
    pub warm_start: bool,
}

impl Default for SolverSettings {
    fn default() -> Self {
        Self {
            kind: SolverType::BarzilaiBorwein,
            lock_sparsity_pattern: false,
            use_sparsity_pattern_learner: true,
            tolerance: 0.,
            enable_diagonal_preconditioner: true,
            max_iterations: 100,
            overrelaxation_factor: 1.,
            sharpness_factor: 1.,
            warm_start: false,
        }
    }
}

/// Integrator of the solver file (`ReadIntegratorType`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntegratorType {
    EulerImplicitLinearized,
    EulerImplicitProjected,
    EulerImplicit,
    Hht,
}

impl IntegratorType {
    /// The name that the YAML file uses.
    pub fn name(self) -> &'static str {
        match self {
            Self::EulerImplicitLinearized => "EULER_IMPLICIT_LINEARIZED",
            Self::EulerImplicitProjected => "EULER_IMPLICIT_PROJECTED",
            Self::EulerImplicit => "EULER_IMPLICIT",
            Self::Hht => "HHT",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct IntegratorSettings {
    pub kind: IntegratorType,
    pub time_step: f64,
    pub rtol: f64,
    pub atol_states: f64,
    pub atol_multipliers: f64,
    pub max_iterations: i32,
    pub use_stepsize_control: bool,
    pub use_modified_newton: bool,
}

impl Default for IntegratorSettings {
    fn default() -> Self {
        Self {
            kind: IntegratorType::EulerImplicitLinearized,
            time_step: 1e-3,
            rtol: 1e-4,
            atol_states: 1e-4,
            atol_multipliers: 1e2,
            max_iterations: 50,
            use_stepsize_control: false,
            use_modified_newton: false,
        }
    }
}

/// Acceleration of the whole frame (`frame_acceleration` of the simulation block).
#[derive(Clone, Debug, PartialEq)]
pub struct FrameAcceleration {
    pub direction: Vec3,
    pub function: FunctionSpec,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Simulation {
    pub gravity: Vec3,
    /// `NSC` until a solver file sets it.
    pub contact_method: &'static str,
    /// Chrono, collision, Eigen and Pardiso threads.
    pub num_threads: [i32; 4],
    pub end_time: f64,
    pub enforce_realtime: bool,
    pub frame_acceleration: Option<FrameAcceleration>,
    pub solver: SolverSettings,
    pub integrator: IntegratorSettings,
}

impl Default for Simulation {
    fn default() -> Self {
        Self {
            gravity: Vec3::new(0., 0., -9.8),
            contact_method: "NSC",
            num_threads: [1; 4],
            end_time: -1.,
            enforce_realtime: false,
            frame_acceleration: None,
            solver: SolverSettings::default(),
            integrator: IntegratorSettings::default(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub fixed: bool,
    pub mass: f64,
    /// Centroidal frame relative to the body frame.
    pub com: Frame,
    pub inertia_moments: Vec3,
    pub inertia_products: Vec3,
    pub geometry: BodyGeometry,
}

/// `ChJoint::Type`, in the order of the enumeration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointType {
    Lock,
    Spherical,
    Revolute,
    Prismatic,
    Cylindrical,
    Universal,
    PointLine,
    PointPlane,
}

impl JointType {
    pub const NAMES: [&'static str; 8] = [
        "LOCK",
        "SPHERICAL",
        "REVOLUTE",
        "PRISMATIC",
        "CYLINDRICAL",
        "UNIVERSAL",
        "POINT_LINE",
        "POINT_PLANE",
    ];
    pub fn name(self) -> &'static str {
        Self::NAMES[self as usize]
    }
    fn read(a: &At) -> Res<Self> {
        let name = a.upper()?;
        Ok(match name.as_str() {
            "LOCK" => Self::Lock,
            "POINT_LINE" => Self::PointLine,
            "POINT_PLANE" => Self::PointPlane,
            "REVOLUTE" => Self::Revolute,
            "SPHERICAL" => Self::Spherical,
            "PRISMATIC" => Self::Prismatic,
            "CYLINDRICAL" => Self::Cylindrical,
            "UNIVERSAL" => Self::Universal,
            _ => {
                a.note("unknown joint type: LOCK is used");
                Self::Lock
            }
        })
    }
}

/// `ChJoint::BushingData`: stiffness and damping in the constrained and the free directions.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BushingData {
    pub k_lin: f64,
    pub d_lin: f64,
    pub k_rot: f64,
    pub d_rot: f64,
    pub k_lin_dof: f64,
    pub d_lin_dof: f64,
    pub k_rot_dof: f64,
    pub d_rot_dof: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub kind: JointType,
    pub body1: String,
    pub body2: String,
    /// Joint frame in the model frame; Z is the joint axis.
    pub frame: Frame,
    /// A joint with bushing data is a bushing, not a kinematic constraint.
    pub bushing: Option<BushingData>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DistanceConstraint {
    pub body1: String,
    pub body2: String,
    pub point1: Vec3,
    pub point2: Vec3,
}

/// Spring or damper force of a TSDA, chosen by the keys that the file holds.
#[derive(Clone, Debug, PartialEq)]
pub enum TsdaForce {
    LinearSpring {
        k: f64,
        preload: f64,
    },
    NonlinearSpring {
        preload: f64,
        spring: Vec<[f64; 2]>,
    },
    LinearDamper {
        c: f64,
    },
    DegressiveDamper {
        /// Compression and expansion coefficients.
        c: [f64; 2],
        compression: f64,
        expansion: f64,
    },
    NonlinearDamper {
        damper: Vec<[f64; 2]>,
    },
    LinearSpringDamper {
        k: f64,
        c: f64,
        preload: f64,
    },
    NonlinearSpringDamper {
        preload: f64,
        spring: Vec<[f64; 2]>,
        damper: Vec<[f64; 2]>,
    },
    MapSpringDamper {
        preload: f64,
        deformation: Vec<f64>,
        /// Rows of speed then one force per deformation, in file order.
        map: Vec<Vec<f64>>,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Tsda {
    pub body1: String,
    pub body2: String,
    pub point1: Vec3,
    pub point2: Vec3,
    pub free_length: f64,
    /// `None` when the keys of the file select no force law ("Unsupported TSDA element").
    pub force: Option<TsdaForce>,
    /// Minimum and maximum length of the end stops, if both keys are present.
    pub stops: Option<[f64; 2]>,
    pub vis_segment: bool,
    /// Radius, resolution and turns of a spring drawing.
    pub vis_spring: Option<(f64, i32, f64)>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum RsdaTorque {
    LinearSpring {
        k: f64,
        preload: f64,
    },
    NonlinearSpring {
        preload: f64,
        spring: Vec<[f64; 2]>,
    },
    LinearDamper {
        c: f64,
    },
    NonlinearDamper {
        damper: Vec<[f64; 2]>,
    },
    LinearSpringDamper {
        k: f64,
        c: f64,
        preload: f64,
    },
    NonlinearSpringDamper {
        preload: f64,
        spring: Vec<[f64; 2]>,
        damper: Vec<[f64; 2]>,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Rsda {
    pub body1: String,
    pub body2: String,
    pub pos: Vec3,
    /// Unit vector.
    pub axis: Vec3,
    /// Radians.
    pub free_angle: f64,
    pub torque: Option<RsdaTorque>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoadKind {
    Force,
    Torque,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BodyLoad {
    pub kind: LoadKind,
    pub body: String,
    pub local_load: bool,
    pub local_point: bool,
    pub value: Vec3,
    pub point: Vec3,
    pub modulation: Option<FunctionSpec>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotorActuation {
    Position,
    Speed,
    Force,
    None,
}

impl MotorActuation {
    /// `ChParserMbsYAML::GetMotorActuationTypeString`. Its "unknown" belongs to a value outside of the enumeration.
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Position => "position",
            Self::Speed => "speed",
            Self::Force => "force",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Motor {
    pub linear: bool,
    /// 0 free, 1 prismatic, 2 spherical. Used by a linear motor.
    pub guide: u8,
    /// 0 free, 1 revolute, 2 cylindrical. Used by a rotation motor.
    pub spindle: u8,
    pub body1: String,
    pub body2: String,
    pub pos: Vec3,
    pub axis: Vec3,
    pub actuation: MotorActuation,
    pub function: FunctionSpec,
    /// The function is an external controller.
    pub has_controller: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FeaBeamSection {
    pub name: String,
    pub diameter: f64,
    pub young_modulus: f64,
    pub density: f64,
    pub rayleigh_damping: f64,
}

/// Beam element type (`ReadFEABeamType`), in the order of the enumeration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FeaBeamType {
    Euler,
    AncfCable,
    Ancf3243,
    Ancf3333,
    Iga,
    Timoshenko,
}

#[derive(Clone, Debug, PartialEq)]
pub enum OutputNodes {
    None,
    All,
    /// 1-based node indexes.
    List(Vec<i32>),
}

#[derive(Clone, Debug, PartialEq)]
pub struct FeaBeam {
    pub kind: FeaBeamType,
    pub start: Vec3,
    pub end: Vec3,
    pub up: Vec3,
    pub num_elements: i32,
    pub visualization: FeaVisualSettings,
    pub output_nodes: OutputNodes,
    /// Name of the section (all types but the ANCF 3243 and 3333 beams).
    pub section: Option<String>,
    /// Name of the material (ANCF 3243 and 3333 beams).
    pub material: Option<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum FeaConstraint {
    /// A node fixed to a body.
    NodeFrame {
        mesh: String,
        index: i32,
        body: String,
    },
    /// A node and its slope direction fixed to a body.
    NodeSlopeFrame {
        mesh: String,
        index: i32,
        body: String,
        direction: Vec3,
    },
    NodeNode {
        mesh1: String,
        index1: i32,
        mesh2: String,
        index2: i32,
    },
}

/// The description of one multibody input: wrapper, model and solver files together.
#[derive(Clone, Debug, PartialEq)]
pub struct MbsDescription {
    pub name: String,
    pub use_degrees: bool,
    pub files: FileHandler,
    pub sim: Simulation,
    pub vis_type: VisualizationType,
    pub visual: VisualSettings,
    pub output: OutputSettings,
    pub bodies: Vec<(String, Body)>,
    pub joints: Vec<(String, Joint)>,
    pub constraints: Vec<(String, DistanceConstraint)>,
    pub tsdas: Vec<(String, Tsda)>,
    pub rsdas: Vec<(String, Rsda)>,
    pub body_loads: Vec<(String, BodyLoad)>,
    pub load_controllers: Vec<(String, BodyLoad)>,
    pub motors: Vec<(String, Motor)>,
    pub fea_sections: Vec<FeaBeamSection>,
    pub fea_beams: Vec<(String, FeaBeam)>,
    pub fea_constraints: Vec<(String, FeaConstraint)>,
    /// `HasModelData`: a model file was read.
    pub has_model: bool,
    /// `HasSolverData`: a solver file was read.
    pub has_solver: bool,
    /// Keys of the files that the C++ parser never reads.
    pub ignored: Vec<String>,
    /// Values that the C++ parser replaces or drops without a message.
    pub notes: Vec<String>,
}

impl Default for MbsDescription {
    fn default() -> Self {
        Self {
            name: "model".into(),
            use_degrees: true,
            files: FileHandler::default(),
            sim: Simulation::default(),
            vis_type: VisualizationType::None,
            visual: VisualSettings::default(),
            output: OutputSettings::default(),
            bodies: Vec::new(),
            joints: Vec::new(),
            constraints: Vec::new(),
            tsdas: Vec::new(),
            rsdas: Vec::new(),
            body_loads: Vec::new(),
            load_controllers: Vec::new(),
            motors: Vec::new(),
            fea_sections: Vec::new(),
            fea_beams: Vec::new(),
            fea_constraints: Vec::new(),
            has_model: false,
            has_solver: false,
            ignored: Vec::new(),
            notes: Vec::new(),
        }
    }
}

fn not_implemented(a: &At, what: &str) -> YamlError {
    a.error(format!("{what} is not implemented by ChParserMbsYAML"))
}

// `unordered_map::insert` keeps the first entry of a name.
fn insert<T>(list: &mut Vec<(String, T)>, name: String, value: T, at: &At, what: &str) {
    if list.iter().any(|(n, _)| *n == name) {
        at.note(&format!(
            "repeated {what} name '{name}': the first one is kept"
        ));
    } else {
        list.push((name, value));
    }
}

/// `ChParserYAML::ReadFrameAcceleration` of a `simulation` block.
pub(super) fn read_frame_acceleration(sim: &At) -> Res<Option<FrameAcceleration>> {
    let Some(f) = sim.opt("frame_acceleration") else {
        return Ok(None);
    };
    let direction = vec3_key(&f, "direction")?;
    let function = f.must("function")?;
    let length = direction.norm();
    if length.is_nan() || length <= 0. {
        return Err(f.error("the direction has no length"));
    }
    Ok(Some(FrameAcceleration {
        direction: unit_or_x(direction),
        function: read_function(&function, true)?,
    }))
}

pub(super) fn string_key(a: &At, key: &str) -> Res<String> {
    a.must(key)?.string()
}

pub(super) fn vec3_key(a: &At, key: &str) -> Res<Vec3> {
    read_vec3(&a.must(key)?)
}

// ChVector3::Normalize gives (1, 0, 0) for a vector of zero length.
pub(super) fn unit_or_x(v: Vec3) -> Vec3 {
    v.normalized()
}

fn read_bushing(a: &At) -> Res<BushingData> {
    let mut b = BushingData {
        k_lin: a.must("stiffness_linear")?.f64()?,
        d_lin: a.must("damping_linear")?.f64()?,
        k_rot: a.must("stiffness_rotational")?.f64()?,
        d_rot: a.must("damping_rotational")?.f64()?,
        ..BushingData::default()
    };
    if let Some(dof) = a.opt("DOF") {
        b.k_lin_dof = dof.must("stiffness_linear")?.f64()?;
        b.d_lin_dof = dof.must("damping_linear")?.f64()?;
        b.k_rot_dof = dof.must("stiffness_rotational")?.f64()?;
        b.d_rot_dof = dof.must("damping_rotational")?.f64()?;
    }
    Ok(b)
}

fn joint_frame(a: &At, kind: JointType) -> Res<Frame> {
    let position = vec3_key(a, "location")?;
    let rotation = match kind {
        JointType::Revolute | JointType::Prismatic | JointType::Cylindrical => {
            let axis = unit_or_x(vec3_key(a, "axis")?);
            quat_from_axis_z(axis).map_err(|e| a.error(e.message))?
        }
        JointType::Universal => {
            let x = vec3_key(a, "axis1")?;
            let y = vec3_key(a, "axis2")?;
            let z = x.cross(y);
            if z.norm().is_nan() || z.norm() < f64::MIN_POSITIVE {
                a.note("parallel universal axes: the joint frame is not a rotation");
            }
            let y = z.cross(x);
            Quat::from_axes(unit_or_x(x), unit_or_x(y), unit_or_x(z))
        }
        _ => Quat::IDENTITY,
    };
    Ok(Frame { position, rotation })
}

fn stops(a: &At) -> Res<Option<[f64; 2]>> {
    match (a.opt("minimum_length"), a.opt("maximum_length")) {
        (Some(min), Some(max)) => Ok(Some([min.f64()?, max.f64()?])),
        _ => Ok(None),
    }
}

fn read_tsda(a: &At) -> Res<Tsda> {
    let mut tsda = Tsda {
        body1: string_key(a, "body1")?,
        body2: string_key(a, "body2")?,
        point1: vec3_key(a, "point1")?,
        point2: vec3_key(a, "point2")?,
        free_length: 0.,
        force: None,
        stops: None,
        vis_segment: false,
        vis_spring: None,
    };
    // The force law follows from the keys, in this order of precedence.
    let (k, c) = (a.opt("spring_coefficient"), a.opt("damping_coefficient"));
    let mut kind = match (&k, &c) {
        (Some(_), Some(_)) => "spring-damper",
        (Some(_), None) => "spring",
        (None, Some(_))
            if a.opt("degressivity_compression").is_some()
                && a.opt("degressivity_expansion").is_some() =>
        {
            "degressive"
        }
        (None, Some(_)) => "damper",
        // Port keys: a coefficient per stroke, as the full DegressiveDamperForce constructor. C++ reads none of them.
        (None, None)
            if a.opt("damping_coefficient_compression").is_some()
                && a.opt("damping_coefficient_expansion").is_some() =>
        {
            "degressive-split"
        }
        (None, None) => "",
    };
    match (
        a.opt("spring_curve_data").is_some(),
        a.opt("damping_curve_data").is_some(),
    ) {
        (true, true) => kind = "nonlinear-spring-damper",
        (true, false) => kind = "nonlinear-spring",
        (false, true) => kind = "nonlinear-damper",
        _ => {}
    }
    if a.opt("map_data").is_some() {
        kind = "map";
    }
    let preload = a.opt("preload").map(|p| p.f64()).transpose()?.unwrap_or(0.);
    let free = |tsda: &mut Tsda| -> Res<()> {
        tsda.free_length = a.must("free_length")?.f64()?;
        Ok(())
    };
    tsda.force = match kind {
        "spring" => {
            free(&mut tsda)?;
            tsda.stops = stops(a)?;
            Some(TsdaForce::LinearSpring {
                k: a.must("spring_coefficient")?.f64()?,
                preload,
            })
        }
        "nonlinear-spring" => {
            free(&mut tsda)?;
            let spring = read_points(&a.must("spring_curve_data")?, "spring_curve_data")?;
            tsda.stops = stops(a)?;
            Some(TsdaForce::NonlinearSpring { preload, spring })
        }
        "damper" => Some(TsdaForce::LinearDamper {
            c: a.must("damping_coefficient")?.f64()?,
        }),
        "degressive" => Some(TsdaForce::DegressiveDamper {
            c: [a.must("damping_coefficient")?.f64()?; 2],
            compression: a.must("degressivity_compression")?.f64()?,
            expansion: a.must("degressivity_expansion")?.f64()?,
        }),
        "degressive-split" => {
            let or_zero = |key: &str| Ok(a.opt(key).map(|p| p.f64()).transpose()?.unwrap_or(0.));
            Some(TsdaForce::DegressiveDamper {
                c: [
                    a.must("damping_coefficient_compression")?.f64()?,
                    a.must("damping_coefficient_expansion")?.f64()?,
                ],
                compression: or_zero("degressivity_compression")?,
                expansion: or_zero("degressivity_expansion")?,
            })
        }
        "nonlinear-damper" => Some(TsdaForce::NonlinearDamper {
            damper: read_points(&a.must("damping_curve_data")?, "damping_curve_data")?,
        }),
        "spring-damper" => {
            free(&mut tsda)?;
            let k = a.must("spring_coefficient")?.f64()?;
            let c = a.must("damping_coefficient")?.f64()?;
            tsda.stops = stops(a)?;
            Some(TsdaForce::LinearSpringDamper { k, c, preload })
        }
        "nonlinear-spring-damper" => {
            free(&mut tsda)?;
            let spring = read_points(&a.must("spring_curve_data")?, "spring_curve_data")?;
            let damper = read_points(&a.must("damping_curve_data")?, "damping_curve_data")?;
            tsda.stops = stops(a)?;
            Some(TsdaForce::NonlinearSpringDamper {
                preload,
                spring,
                damper,
            })
        }
        "map" => {
            let deformation = a.must("deformation")?;
            let map = a.must("map_data")?;
            if !deformation.is_seq()
                || !map.is_seq()
                || map.at(0).is_none_or(|r| r.len() != deformation.len() + 1)
            {
                return Err(
                    map.error("map_data rows must hold a speed and one force per deformation")
                );
            }
            let defs = deformation
                .items()?
                .iter()
                .map(|d| d.f64())
                .collect::<Res<Vec<_>>>()?;
            let mut rows = Vec::new();
            for row in map.items()? {
                let mut values = Vec::new();
                for j in 0..=defs.len() {
                    values.push(row.at(j).ok_or_else(|| row.error("missing value"))?.f64()?);
                }
                rows.push(values);
            }
            tsda.stops = stops(a)?;
            Some(TsdaForce::MapSpringDamper {
                preload,
                deformation: defs,
                map: rows,
            })
        }
        _ => {
            a.note("unsupported TSDA element: no force law");
            None
        }
    };
    if let Some(vis) = a.opt("visualization") {
        match vis.must("type")?.upper()?.as_str() {
            "SEGMENT" => tsda.vis_segment = true,
            "SPRING" => {
                let radius = vis
                    .opt("radius")
                    .map(|v| v.f64())
                    .transpose()?
                    .unwrap_or(0.05);
                let resolution = vis
                    .opt("resolution")
                    .map(|v| v.i32())
                    .transpose()?
                    .unwrap_or(65);
                let turns = vis.opt("turns").map(|v| v.f64()).transpose()?.unwrap_or(5.);
                tsda.vis_spring = Some((radius, resolution, turns));
            }
            _ => return Err(vis.error("incorrect TSDA visualization shape type")),
        }
    }
    Ok(tsda)
}

fn read_rsda(a: &At, degrees: bool) -> Res<Rsda> {
    let mut rsda = Rsda {
        body1: string_key(a, "body1")?,
        body2: string_key(a, "body2")?,
        pos: Vec3::ZERO,
        axis: unit_or_x(vec3_key(a, "axis")?),
        free_angle: 0.,
        torque: None,
    };
    if let Some(v) = a.opt("location") {
        rsda.pos = read_vec3(&v)?;
    }
    let (k, c) = (a.opt("spring_coefficient"), a.opt("damping_coefficient"));
    let mut kind = match (&k, &c) {
        (Some(_), Some(_)) => "spring-damper",
        (Some(_), None) => "spring",
        (None, Some(_)) => "damper",
        (None, None) => "",
    };
    match (
        a.opt("spring_curve_data").is_some(),
        a.opt("damping_curve_data").is_some(),
    ) {
        (true, true) => kind = "nonlinear-spring-damper",
        (true, false) => kind = "nonlinear-spring",
        (false, true) => kind = "nonlinear-damper",
        _ => {}
    }
    let preload = a.opt("preload").map(|p| p.f64()).transpose()?.unwrap_or(0.);
    let angle = |rsda: &mut Rsda| -> Res<()> {
        rsda.free_angle = a.must("free_angle")?.f64()?;
        Ok(())
    };
    rsda.torque = match kind {
        "spring" => {
            angle(&mut rsda)?;
            Some(RsdaTorque::LinearSpring {
                k: a.must("spring_coefficient")?.f64()?,
                preload,
            })
        }
        "nonlinear-spring" => {
            angle(&mut rsda)?;
            Some(RsdaTorque::NonlinearSpring {
                preload,
                spring: read_points(&a.must("spring_curve_data")?, "spring_curve_data")?,
            })
        }
        "damper" => Some(RsdaTorque::LinearDamper {
            c: a.must("damping_coefficient")?.f64()?,
        }),
        "nonlinear-damper" => Some(RsdaTorque::NonlinearDamper {
            damper: read_points(&a.must("damping_curve_data")?, "damping_curve_data")?,
        }),
        "spring-damper" => {
            angle(&mut rsda)?;
            Some(RsdaTorque::LinearSpringDamper {
                k: a.must("spring_coefficient")?.f64()?,
                c: a.must("damping_coefficient")?.f64()?,
                preload,
            })
        }
        "nonlinear-spring-damper" => {
            angle(&mut rsda)?;
            let spring = read_points(&a.must("spring_curve_data")?, "spring_curve_data")?;
            // The C++ checks the shape of the spring curve only.
            let damper = a.must("damping_curve_data")?;
            let mut points = Vec::new();
            for row in damper.items()? {
                points.push([
                    row.at(0).ok_or_else(|| row.error("missing x"))?.f64()?,
                    row.at(1).ok_or_else(|| row.error("missing y"))?.f64()?,
                ]);
            }
            points.sort_by(|p, q| p[0].total_cmp(&q[0]));
            if points.windows(2).any(|w| w[0][0] == w[1][0]) {
                return Err(damper.error("point already exists"));
            }
            Some(RsdaTorque::NonlinearSpringDamper {
                preload,
                spring,
                damper: points,
            })
        }
        _ => {
            a.note("unsupported RSDA element: no torque law");
            None
        }
    };
    if degrees {
        rsda.free_angle *= DEG_TO_RAD;
    }
    Ok(rsda)
}

fn load_kind(a: &At) -> Res<LoadKind> {
    match a.upper()?.as_str() {
        "FORCE" => Ok(LoadKind::Force),
        "TORQUE" => Ok(LoadKind::Torque),
        _ => Err(a.error("unknown body load type")),
    }
}

fn read_load(a: &At, degrees: bool, controller: bool) -> Res<BodyLoad> {
    let kind = load_kind(&a.must("type")?)?;
    let mut load = BodyLoad {
        kind,
        body: string_key(a, "body")?,
        local_load: true,
        local_point: true,
        value: Vec3::ZERO,
        point: Vec3::ZERO,
        modulation: None,
    };
    if let Some(v) = a.opt("local_load") {
        load.local_load = v.bool()?;
    }
    if !controller {
        if let Some(v) = a.opt("load") {
            load.value = read_vec3(&v)?;
        }
    }
    if kind == LoadKind::Force {
        load.local_point = a.must("local_point")?.bool()?;
        load.point = vec3_key(a, "point")?;
    }
    if !controller {
        if let Some(f) = a.opt("modulation_function") {
            load.modulation = Some(read_function(&f, degrees)?);
        }
    }
    Ok(load)
}

fn read_motor(a: &At, degrees: bool) -> Res<Motor> {
    for key in [
        "body1",
        "body2",
        "location",
        "axis",
        "actuation_type",
        "actuation_function",
    ] {
        a.must(key)?;
    }
    let linear = match a.must("type")?.upper()?.as_str() {
        "ROTATION" => false,
        "LINEAR" => true,
        _ => return Err(a.error("unknown motor type")),
    };
    let body1 = string_key(a, "body1")?;
    let body2 = string_key(a, "body2")?;
    let pos = vec3_key(a, "location")?;
    let axis = vec3_key(a, "axis")?;
    let actuation_node = a.must("actuation_type")?;
    let actuation = match actuation_node.upper()?.as_str() {
        "POSITION" => MotorActuation::Position,
        "SPEED" => MotorActuation::Speed,
        "FORCE" => MotorActuation::Force,
        _ => {
            actuation_node.note("unknown actuation type: the motor has none");
            MotorActuation::None
        }
    };
    let function = read_function(&a.must("actuation_function")?, degrees)?;
    let (mut guide, mut spindle) = (1, 1);
    if linear {
        if let Some(g) = a.opt("guide") {
            guide = match g.upper()?.as_str() {
                "FREE" => 0,
                "PRISMATIC" => 1,
                "SPHERICAL" => 2,
                _ => return Err(g.error("unknown motor guide constraint type")),
            };
        }
    } else if let Some(s) = a.opt("spindle") {
        spindle = match s.upper()?.as_str() {
            "FREE" => 0,
            "REVOLUTE" => 1,
            "CYLINDRICAL" => 2,
            _ => return Err(s.error("unknown motor spindle constraint type")),
        };
    }
    let has_controller = function == FunctionSpec::Controller;
    Ok(Motor {
        linear,
        guide,
        spindle,
        body1,
        body2,
        pos,
        axis,
        actuation,
        function,
        has_controller,
    })
}

fn read_body(a: &At, degrees: bool, geometry: &GeometryContext) -> Res<Body> {
    let fixed = a
        .opt("fixed")
        .map(|v| v.bool())
        .transpose()?
        .unwrap_or(false);
    let location = a.must("location")?;
    if !fixed {
        a.must("mass")?;
        a.must("inertia")?.must("moments")?;
    }
    let mut body = Body {
        pos: read_vec3(&location)?,
        rot: Quat::IDENTITY,
        lin_vel: Vec3::ZERO,
        ang_vel: Vec3::ZERO,
        fixed,
        mass: 1.,
        com: Frame {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        },
        inertia_moments: Vec3::new(1., 1., 1.),
        inertia_products: Vec3::ZERO,
        geometry: BodyGeometry::default(),
    };
    if let Some(v) = a.opt("orientation") {
        body.rot = read_rotation(&v, degrees)?;
    }
    if let Some(v) = a.opt("initial_linear_velocity") {
        body.lin_vel = read_vec3(&v)?;
    }
    if let Some(v) = a.opt("initial_angular_velocity") {
        body.ang_vel = read_vec3(&v)?;
    }
    if !fixed {
        body.mass = a.must("mass")?.f64()?;
    }
    if let Some(com) = a.opt("com") {
        let position = com
            .opt("location")
            .map(|v| read_vec3(&v))
            .transpose()?
            .unwrap_or(Vec3::ZERO);
        let rotation = com
            .opt("orientation")
            .map(|v| read_rotation(&v, degrees))
            .transpose()?
            .unwrap_or(Quat::IDENTITY);
        body.com = Frame { position, rotation };
    }
    if !fixed {
        let inertia = a.must("inertia")?;
        body.inertia_moments = vec3_key(&inertia, "moments")?;
        if let Some(v) = inertia.opt("products") {
            body.inertia_products = read_vec3(&v)?;
        }
    }
    body.geometry = read_body_geometry(a, geometry)?;
    Ok(body)
}

fn node_ref(a: &At) -> Res<(String, i32)> {
    Ok((string_key(a, "mesh")?, a.must("index")?.i32()?))
}

impl MbsDescription {
    /// Read the simulation file, then the model and the solver file that it names.
    /// `read` returns the text of a file by the name that the simulation file gives;
    /// `exists` answers whether a mesh or other asset that the model names is there.
    pub fn load(
        simulation: &str,
        read: &dyn Fn(&str) -> Option<String>,
        reference: &str,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<Self> {
        let mut d = Self::default();
        let (model_name, solver_name) = d.read_simulation(simulation)?;
        let model = read(&model_name).ok_or_else(|| YamlError {
            path: model_name.clone(),
            message: "file not found".into(),
        })?;
        d.read_model(&model_name, &model, reference, exists)?;
        let solver = read(&solver_name).ok_or_else(|| YamlError {
            path: solver_name.clone(),
            message: "file not found".into(),
        })?;
        d.read_solver(&solver_name, &solver)?;
        Ok(d)
    }

    pub(super) fn document<T>(
        &mut self,
        label: &str,
        text: &str,
        read: impl FnOnce(&mut Self, &At) -> Res<T>,
    ) -> Res<T> {
        let root = tree(text).ok_or_else(|| YamlError {
            path: label.into(),
            message: "malformed or unsupported YAML".into(),
        })?;
        let ctx = Context::new();
        let at = At::root(&root, label, &ctx);
        check_version(&at.must("chrono-version")?)?;
        let value = read(self, &at)?;
        self.ignored.extend(ctx.unread(label, &root));
        self.notes.extend(ctx.into_notes());
        Ok(value)
    }

    /// `ChParserMbsYAML::LoadSimData` and the file names of `LoadFile`.
    pub fn read_simulation(&mut self, text: &str) -> Res<(String, String)> {
        self.read_wrapper("simulation", text, "MBS", |_, a| {
            Ok((string_key(a, "model")?, string_key(a, "solver")?))
        })
    }

    /// A wrapper file of the given `type`: `ChParserYAML::LoadSimData` (output, visualization
    /// and the `simulation` block), then the keys of that kind through `rest`.
    pub fn read_wrapper<T>(
        &mut self,
        label: &str,
        text: &str,
        kind: &str,
        rest: impl FnOnce(&mut Self, &At) -> Res<T>,
    ) -> Res<T> {
        self.document(label, text, |d, a| {
            if a.must("type")?.upper()? != kind {
                return Err(a.error(format!("the file is not of type {kind}")));
            }
            d.read_sim_data(a)?;
            rest(d, a)
        })
    }

    /// `ChParserMbsYAML::LoadSimData`: the `simulation`, `output` and `visualization` blocks of a document of the caller.
    pub fn read_settings(&mut self, label: &str, text: &str) -> Res<()> {
        let root = tree(text).ok_or_else(|| YamlError {
            path: label.into(),
            message: "malformed or unsupported YAML".into(),
        })?;
        let ctx = Context::new();
        self.read_sim_data(&At::root(&root, label, &ctx))
    }

    fn read_sim_data(&mut self, a: &At) -> Res<()> {
        let d = self;
        {
            let (output, mut visual) = super::parser::read_sim_data(a)?;
            if let Some(output) = output {
                d.output = output;
            }
            let sim = a.must("simulation")?;
            if let Some(v) = sim.opt("end_time") {
                d.sim.end_time = v.f64()?;
            }
            if let Some(v) = sim.opt("enforce_realtime") {
                d.sim.enforce_realtime = v.bool()?;
            }
            if let Some(v) = sim.opt("gravity") {
                d.sim.gravity = read_vec3(&v)?;
            }
            d.sim.frame_acceleration = read_frame_acceleration(&sim)?;
            if let Some(nt) = sim.opt("num_threads") {
                for (i, key) in ["chrono", "collision", "eigen", "pardiso"]
                    .iter()
                    .enumerate()
                {
                    if let Some(v) = nt.opt(key) {
                        d.sim.num_threads[i] = v.i32()?;
                    }
                }
            }
            if let Some(v) = a.opt("visualization").and_then(|v| v.opt("type")) {
                d.vis_type = VisualizationType::read(&v)?;
            }
            // Rendering needs a body visualization type, whatever the block says.
            let mut settings = visual.take().unwrap_or_default();
            settings.render = d.vis_type != VisualizationType::None;
            d.visual = settings;
        }
        Ok(())
    }

    /// `ChParserMbsYAML::LoadSolverData`.
    pub fn read_solver(&mut self, label: &str, text: &str) -> Res<()> {
        self.document(label, text, |d, a| {
            let method = a.must("contact_method")?;
            d.sim.contact_method = match method.upper()?.as_str() {
                "SMC" => "SMC",
                "NSC" => "NSC",
                _ => return Err(method.error("incorrect contact method")),
            };
            if let Some(i) = a.opt("integrator") {
                let kind = i.must("type")?;
                let step = i.must("time_step")?;
                let g = &mut d.sim.integrator;
                g.kind = match kind.upper()?.as_str() {
                    "EULER_IMPLICIT_LINEARIZED" => IntegratorType::EulerImplicitLinearized,
                    "EULER_IMPLICIT_PROJECTED" => IntegratorType::EulerImplicitProjected,
                    "EULER_IMPLICIT" => IntegratorType::EulerImplicit,
                    "HHT" => IntegratorType::Hht,
                    _ => return Err(kind.error("unknown integrator type")),
                };
                g.time_step = step.f64()?;
                if matches!(g.kind, IntegratorType::Hht | IntegratorType::EulerImplicit) {
                    for (key, slot) in [
                        ("rel_tolerance", &mut g.rtol),
                        ("abs_tolerance_states", &mut g.atol_states),
                        ("abs_tolerance_multipliers", &mut g.atol_multipliers),
                    ] {
                        if let Some(v) = i.opt(key) {
                            *slot = v.f64()?;
                        }
                    }
                    if let Some(v) = i.opt("max_iterations") {
                        // Read as a double and stored in an int.
                        g.max_iterations = v.f64()? as i32;
                    }
                }
                if g.kind == IntegratorType::Hht {
                    if let Some(v) = i.opt("use_stepsize_control") {
                        g.use_stepsize_control = v.bool()?;
                    }
                    if let Some(v) = i.opt("use_modified_newton") {
                        g.use_modified_newton = v.bool()?;
                    }
                }
            }
            if let Some(s) = a.opt("solver") {
                let g = &mut d.sim.solver;
                g.kind = SolverType::read(&s.must("type")?)?;
                let flag = |key: &str, slot: &mut bool| -> Res<()> {
                    if let Some(v) = s.opt(key) {
                        *slot = v.bool()?;
                    }
                    Ok(())
                };
                match g.kind {
                    SolverType::PardisoMkl | SolverType::Mumps => {
                        flag("lock_sparsity_pattern", &mut g.lock_sparsity_pattern)?;
                    }
                    SolverType::SparseLu | SolverType::SparseQr => {
                        flag("lock_sparsity_pattern", &mut g.lock_sparsity_pattern)?;
                        flag(
                            "use_sparsity_pattern_learner",
                            &mut g.use_sparsity_pattern_learner,
                        )?;
                    }
                    SolverType::BarzilaiBorwein | SolverType::Apgd | SolverType::Psor => {
                        if let Some(v) = s.opt("max_iterations") {
                            g.max_iterations = v.i32()?;
                        }
                        if let Some(v) = s.opt("overrelaxation_factor") {
                            g.overrelaxation_factor = v.f64()?;
                        }
                        if let Some(v) = s.opt("sharpness_factor") {
                            g.sharpness_factor = v.f64()?;
                        }
                        flag(
                            "enable_diagonal_preconditioner",
                            &mut g.enable_diagonal_preconditioner,
                        )?;
                        flag("warm_start", &mut g.warm_start)?;
                    }
                    SolverType::Bicgstab | SolverType::Minres | SolverType::Gmres => {
                        if let Some(v) = s.opt("max_iterations") {
                            g.max_iterations = v.i32()?;
                        }
                        if let Some(v) = s.opt("tolerance") {
                            g.tolerance = v.f64()?;
                        }
                        flag(
                            "enable_diagonal_preconditioner",
                            &mut g.enable_diagonal_preconditioner,
                        )?;
                        flag("warm_start", &mut g.warm_start)?;
                    }
                }
            }
            Ok(())
        })?;
        self.has_solver = true;
        Ok(())
    }

    /// `ChParserMbsYAML::LoadModelData`. `reference` is the folder of the model file.
    pub fn read_model(
        &mut self,
        label: &str,
        text: &str,
        reference: &str,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<()> {
        self.document(label, text, |d, a| {
            let model = a.must("model")?;
            if let Some(v) = model.opt("name") {
                d.name = v.string()?;
            }
            if let Some(v) = model.opt("angle_degrees") {
                d.use_degrees = v.bool()?;
            }
            d.files = FileHandler::read(&model)?;
            let degrees = d.use_degrees;
            let files = d.files.clone();
            let geometry = GeometryContext {
                degrees,
                files: &files,
                reference,
                exists,
            };
            if let Some(list) = model.opt("bodies") {
                for b in list.items()? {
                    let name = string_key(&b, "name")?;
                    let body = read_body(&b, degrees, &geometry)?;
                    insert(&mut d.bodies, name, body, &b, "body");
                }
            }
            if let Some(list) = model.opt("joints") {
                for j in list.items()? {
                    for key in ["name", "type", "body1", "body2", "location"] {
                        j.must(key)?;
                    }
                    let name = string_key(&j, "name")?;
                    let kind = JointType::read(&j.must("type")?)?;
                    let bushing = j
                        .opt("bushing_data")
                        .map(|b| read_bushing(&b))
                        .transpose()?;
                    let joint = Joint {
                        kind,
                        body1: string_key(&j, "body1")?,
                        body2: string_key(&j, "body2")?,
                        frame: joint_frame(&j, kind)?,
                        bushing,
                    };
                    insert(&mut d.joints, name, joint, &j, "joint");
                }
            }
            if let Some(list) = model.opt("constraints") {
                for c in list.items()? {
                    for key in ["name", "type", "body1", "body2"] {
                        c.must(key)?;
                    }
                    let name = string_key(&c, "name")?;
                    match c.must("type")?.upper()?.as_str() {
                        "DISTANCE" => {
                            let constraint = DistanceConstraint {
                                body1: string_key(&c, "body1")?,
                                body2: string_key(&c, "body2")?,
                                point1: vec3_key(&c, "point1")?,
                                point2: vec3_key(&c, "point2")?,
                            };
                            insert(&mut d.constraints, name, constraint, &c, "constraint");
                        }
                        "REVOLUTE-SPHERICAL" | "REVOLUTE-TRANSLATIONAL" => {
                            c.note("composite constraints are not read: the entry is dropped");
                        }
                        _ => c.note("unknown constraint type: the entry is dropped"),
                    }
                }
            }
            if let Some(list) = model.opt("tsdas") {
                for t in list.items()? {
                    for key in ["name", "body1", "body2", "point1", "point2"] {
                        t.must(key)?;
                    }
                    let name = string_key(&t, "name")?;
                    insert(&mut d.tsdas, name, read_tsda(&t)?, &t, "TSDA");
                }
            }
            if let Some(list) = model.opt("rsdas") {
                for r in list.items()? {
                    for key in ["name", "body1", "body2", "axis"] {
                        r.must(key)?;
                    }
                    let name = string_key(&r, "name")?;
                    insert(&mut d.rsdas, name, read_rsda(&r, degrees)?, &r, "RSDA");
                }
            }
            if let Some(list) = model.opt("body_loads") {
                for l in list.items()? {
                    for key in ["name", "type", "body"] {
                        l.must(key)?;
                    }
                    let name = string_key(&l, "name")?;
                    insert(
                        &mut d.body_loads,
                        name,
                        read_load(&l, degrees, false)?,
                        &l,
                        "body load",
                    );
                }
            }
            if let Some(list) = model.opt("load_controllers") {
                for l in list.items()? {
                    for key in ["name", "type", "body"] {
                        l.must(key)?;
                    }
                    let name = string_key(&l, "name")?;
                    insert(
                        &mut d.load_controllers,
                        name,
                        read_load(&l, degrees, true)?,
                        &l,
                        "load controller",
                    );
                }
            }
            if let Some(list) = model.opt("motors") {
                for m in list.items()? {
                    for key in ["name", "type"] {
                        m.must(key)?;
                    }
                    let name = string_key(&m, "name")?;
                    insert(&mut d.motors, name, read_motor(&m, degrees)?, &m, "motor");
                }
            }
            if let Some(fea) = model.opt("FEA") {
                if fea.opt("beams").is_some() {
                    d.read_beams(&fea)?;
                }
                if let Some(shells) = fea.opt("shells") {
                    return Err(not_implemented(&shells, "FEA shells"));
                }
                if fea.opt("constraints").is_some() {
                    d.read_fea_constraints(&fea)?;
                }
            }
            Ok(())
        })?;
        self.has_model = true;
        Ok(())
    }

    fn read_beams(&mut self, fea: &At) -> Res<()> {
        let mut sections = Vec::<FeaBeamSection>::new();
        if let Some(list) = fea.opt("beam_sections") {
            for s in list.items()? {
                let name = string_key(&s, "name")?;
                let kind = s.must("type")?;
                match kind.upper()?.as_str() {
                    "ANCF_CABLE" => sections.push(FeaBeamSection {
                        name,
                        diameter: s.must("diameter")?.f64()?,
                        young_modulus: s.must("Young_modulus")?.f64()?,
                        density: s.must("density")?.f64()?,
                        rayleigh_damping: s.must("Rayleigh_damping")?.f64()?,
                    }),
                    "EULER_SIMPLE" | "COSSERAT" | "TIMOSHENKO" => {
                        return Err(not_implemented(&kind, "this FEA beam section type"));
                    }
                    _ => return Err(kind.error("unknown FEA beam section type")),
                }
            }
        }
        let mut materials = Vec::<String>::new();
        if let Some(list) = fea.opt("materials") {
            for m in list.items()? {
                let name = string_key(&m, "name")?;
                let kind = m.must("type")?;
                match kind.upper()?.as_str() {
                    "BEAM_ANCF" => return Err(not_implemented(&kind, "the BEAM_ANCF material")),
                    "HEXA_ANCF" | "SHELL_ANCF" | "SHELL_KIRCHHOFF" | "SHELL_REISSNER" => {
                        // The C++ stores no material for these types.
                        m.note("material type is not stored by the beam reader");
                        materials.push(name);
                    }
                    _ => return Err(kind.error("unknown FEA element material type")),
                }
            }
        }
        for b in fea.must("beams")?.items()? {
            for key in ["name", "type", "num_elements", "start_point", "end_point"] {
                b.must(key)?;
            }
            let name = string_key(&b, "name")?;
            let type_node = b.must("type")?;
            let kind = match type_node.upper()?.as_str() {
                "EULER" => FeaBeamType::Euler,
                "ANCF_CABLE" => FeaBeamType::AncfCable,
                "ANCF_3243" => FeaBeamType::Ancf3243,
                "ANCF_3333" => FeaBeamType::Ancf3333,
                "IGA" => FeaBeamType::Iga,
                "TIMOSHENKO" => FeaBeamType::Timoshenko,
                _ => return Err(type_node.error("unknown FEA beam type")),
            };
            let num_elements = b.must("num_elements")?.i32()?;
            let start = vec3_key(&b, "start_point")?;
            let end = vec3_key(&b, "end_point")?;
            let mut beam = FeaBeam {
                kind,
                start,
                end,
                up: Vec3::ZERO,
                num_elements,
                visualization: FeaVisualSettings::default(),
                output_nodes: OutputNodes::None,
                section: None,
                material: None,
            };
            match kind {
                FeaBeamType::Ancf3243 | FeaBeamType::Ancf3333 => {
                    let m = b.must("material")?;
                    let name = m.string()?;
                    if !materials.contains(&name) {
                        return Err(m.error("cannot find the FEA material"));
                    }
                    beam.material = Some(name);
                }
                _ => {
                    let s = b.must("section")?;
                    let name = s.string()?;
                    if !sections.iter().any(|x| x.name == name) {
                        return Err(s.error("cannot find the beam section"));
                    }
                    beam.section = Some(name);
                    if kind == FeaBeamType::Euler {
                        beam.up = vec3_key(&b, "up")?;
                    }
                }
            }
            if let Some(v) = b.opt("visualization") {
                beam.visualization = FeaVisualSettings::read(&v)?;
            }
            if let Some(out) = b.opt("output_nodes") {
                beam.output_nodes = if out.is_scalar() && out.upper()? == "ALL" {
                    OutputNodes::All
                } else if out.is_seq() {
                    OutputNodes::List(out.items()?.iter().map(|n| n.i32()).collect::<Res<_>>()?)
                } else {
                    return Err(out.error("invalid beam output nodes: expected 'all' or a list"));
                };
            }
            insert(&mut self.fea_beams, name, beam, &b, "FEA beam");
        }
        self.fea_sections = sections;
        Ok(())
    }

    fn read_fea_constraints(&mut self, fea: &At) -> Res<()> {
        for c in fea.must("constraints")?.items()? {
            for key in ["name", "type"] {
                c.must(key)?;
            }
            let name = string_key(&c, "name")?;
            let kind = c.must("type")?;
            let constraint = match kind.upper()?.as_str() {
                "NODE_FRAME" => {
                    let node = c.must("node")?;
                    let body = c.must("body")?;
                    let (mesh, index) = node_ref(&node)?;
                    FeaConstraint::NodeFrame {
                        mesh,
                        index,
                        body: body.string()?,
                    }
                }
                "NODESLOPE_FRAME" => {
                    let node = c.must("node")?;
                    let body = c.must("body")?;
                    let direction = c.must("body_direction")?;
                    let (mesh, index) = node_ref(&node)?;
                    FeaConstraint::NodeSlopeFrame {
                        mesh,
                        index,
                        body: body.string()?,
                        direction: read_vec3(&direction)?,
                    }
                }
                "NODE_NODE" => {
                    let (mesh1, index1) = node_ref(&c.must("node1")?)?;
                    let (mesh2, index2) = node_ref(&c.must("node2")?)?;
                    FeaConstraint::NodeNode {
                        mesh1,
                        index1,
                        mesh2,
                        index2,
                    }
                }
                "NODE_FACE" => return Err(not_implemented(&kind, "the NODE_FACE constraint")),
                _ => return Err(kind.error("unknown FEA constraint type")),
            };
            insert(
                &mut self.fea_constraints,
                name,
                constraint,
                &c,
                "FEA constraint",
            );
        }
        Ok(())
    }
}

fn force_rows(path: &str, force: &Option<TsdaForce>, stops: Option<[f64; 2]>, out: &mut Rows) {
    out.flag(&format!("{path}.has_force"), force.is_some());
    let Some(force) = force else { return };
    let spring_stops = |kind: &str, preload: f64, out: &mut Rows| {
        out.text(&format!("{path}.force.type"), kind);
        {
            out.num(&format!("{path}.force.preload"), preload);
        }
        out.flag(&format!("{path}.force.stops"), stops.is_some());
        let [min, max] = stops.unwrap_or([0., 0.]);
        if stops.is_some() {
            out.num(&format!("{path}.force.min_length"), min);
            out.num(&format!("{path}.force.max_length"), max);
        }
    };
    match force {
        TsdaForce::LinearSpring { k, preload } => {
            spring_stops("LinearSpring", *preload, out);
            out.num(&format!("{path}.force.k"), *k);
        }
        TsdaForce::NonlinearSpring { preload, spring } => {
            spring_stops("NonlinearSpring", *preload, out);
            out.pairs(&format!("{path}.force.spring"), spring);
        }
        TsdaForce::LinearDamper { c } => {
            out.text(&format!("{path}.force.type"), "LinearDamper");
            out.num(&format!("{path}.force.c"), *c);
        }
        TsdaForce::DegressiveDamper {
            c,
            compression,
            expansion,
        } => {
            out.text(&format!("{path}.force.type"), "DegressiveDamper");
            out.num(&format!("{path}.force.c"), c[0]);
            if c[1] != c[0] {
                out.num(&format!("{path}.force.c_expansion"), c[1]);
            }
            out.num(&format!("{path}.force.compression"), *compression);
            out.num(&format!("{path}.force.expansion"), *expansion);
        }
        TsdaForce::NonlinearDamper { damper } => {
            out.text(&format!("{path}.force.type"), "NonlinearDamper");
            out.pairs(&format!("{path}.force.damper"), damper);
        }
        TsdaForce::LinearSpringDamper { k, c, preload } => {
            spring_stops("LinearSpringDamper", *preload, out);
            out.num(&format!("{path}.force.k"), *k);
            out.num(&format!("{path}.force.c"), *c);
        }
        TsdaForce::NonlinearSpringDamper {
            preload,
            spring,
            damper,
        } => {
            spring_stops("NonlinearSpringDamper", *preload, out);
            out.pairs(&format!("{path}.force.spring"), spring);
            out.pairs(&format!("{path}.force.damper"), damper);
        }
        TsdaForce::MapSpringDamper {
            preload,
            deformation,
            map,
        } => {
            spring_stops("MapSpringDamper", *preload, out);
            out.list(&format!("{path}.force.deformation"), deformation);
            out.num(&format!("{path}.force.rows"), map.len() as f64);
            for (i, row) in map.iter().enumerate() {
                out.list(&format!("{path}.force.row.{i}"), row);
            }
        }
    }
}

fn torque_rows(path: &str, torque: &Option<RsdaTorque>, out: &mut Rows) {
    out.flag(&format!("{path}.has_torque"), torque.is_some());
    let Some(torque) = torque else { return };
    let kind = |name: &str, out: &mut Rows| out.text(&format!("{path}.torque.type"), name);
    match torque {
        RsdaTorque::LinearSpring { k, preload } => {
            kind("LinearSpringTorque", out);
            out.num(&format!("{path}.torque.k"), *k);
            out.num(&format!("{path}.torque.preload"), *preload);
        }
        RsdaTorque::NonlinearSpring { preload, spring } => {
            kind("NonlinearSpringTorque", out);
            out.num(&format!("{path}.torque.preload"), *preload);
            out.pairs(&format!("{path}.torque.spring"), spring);
        }
        RsdaTorque::LinearDamper { c } => {
            kind("LinearDamperTorque", out);
            out.num(&format!("{path}.torque.c"), *c);
        }
        RsdaTorque::NonlinearDamper { damper } => {
            kind("NonlinearDamperTorque", out);
            out.pairs(&format!("{path}.torque.damper"), damper);
        }
        RsdaTorque::LinearSpringDamper { k, c, preload } => {
            kind("LinearSpringDamperTorque", out);
            out.num(&format!("{path}.torque.k"), *k);
            out.num(&format!("{path}.torque.c"), *c);
            out.num(&format!("{path}.torque.preload"), *preload);
        }
        RsdaTorque::NonlinearSpringDamper {
            preload,
            spring,
            damper,
        } => {
            kind("NonlinearSpringDamperTorque", out);
            out.num(&format!("{path}.torque.preload"), *preload);
            out.pairs(&format!("{path}.torque.spring"), spring);
            out.pairs(&format!("{path}.torque.damper"), damper);
        }
    }
}

fn load_rows(path: &str, l: &BodyLoad, out: &mut Rows) {
    out.num(
        &format!("{path}.type"),
        if l.kind == LoadKind::Force { 0. } else { 1. },
    );
    out.text(&format!("{path}.body"), &l.body);
    out.flag(&format!("{path}.local_load"), l.local_load);
    out.flag(&format!("{path}.local_point"), l.local_point);
    out.vec3(&format!("{path}.value"), l.value);
    out.vec3(&format!("{path}.point"), l.point);
    out.flag(&format!("{path}.has_modulation"), l.modulation.is_some());
    if let Some(f) = &l.modulation {
        f.rows(&format!("{path}.modulation"), out);
    }
}

impl MbsDescription {
    /// The members of the description as flat rows, sorted by name inside each group.
    /// The C++ reference dumps the members of `ChParserMbsYAML` in the same form.
    pub fn rows(&self) -> Rows {
        fn sorted<T>(list: &[(String, T)]) -> Vec<&(String, T)> {
            let mut v: Vec<_> = list.iter().collect();
            v.sort_by(|a, b| a.0.cmp(&b.0));
            v
        }
        let mut out = Rows::default();
        out.text("name", &self.name);
        out.flag("use_degrees", self.use_degrees);
        self.files.rows("files", &mut out);
        let s = &self.sim;
        out.vec3("sim.gravity", s.gravity);
        out.text("sim.contact_method", s.contact_method);
        for (key, n) in ["chrono", "collision", "eigen", "pardiso"]
            .iter()
            .zip(s.num_threads)
        {
            out.num(&format!("sim.threads.{key}"), f64::from(n));
        }
        out.num("sim.end_time", s.end_time);
        out.flag("sim.enforce_realtime", s.enforce_realtime);
        out.flag("sim.has_frame_acceleration", s.frame_acceleration.is_some());
        if let Some(f) = &s.frame_acceleration {
            out.vec3("sim.frame_acceleration.direction", f.direction);
            f.function.rows("sim.frame_acceleration.function", &mut out);
        }
        let g = &s.solver;
        out.text("sim.solver.type", g.kind.name());
        out.flag("sim.solver.lock_sparsity_pattern", g.lock_sparsity_pattern);
        out.flag(
            "sim.solver.use_sparsity_pattern_learner",
            g.use_sparsity_pattern_learner,
        );
        out.num("sim.solver.tolerance", g.tolerance);
        out.flag(
            "sim.solver.enable_diagonal_preconditioner",
            g.enable_diagonal_preconditioner,
        );
        out.num("sim.solver.max_iterations", f64::from(g.max_iterations));
        out.num("sim.solver.overrelaxation_factor", g.overrelaxation_factor);
        out.num("sim.solver.sharpness_factor", g.sharpness_factor);
        out.flag("sim.solver.warm_start", g.warm_start);
        let i = &s.integrator;
        out.text("sim.integrator.type", i.kind.name());
        out.num("sim.integrator.time_step", i.time_step);
        out.num("sim.integrator.rtol", i.rtol);
        out.num("sim.integrator.atol_states", i.atol_states);
        out.num("sim.integrator.atol_multipliers", i.atol_multipliers);
        out.num("sim.integrator.max_iterations", f64::from(i.max_iterations));
        out.flag(
            "sim.integrator.use_stepsize_control",
            i.use_stepsize_control,
        );
        out.flag("sim.integrator.use_modified_newton", i.use_modified_newton);
        out.text("vis_type", self.vis_type.name());
        self.visual.rows("visual", &mut out);
        self.output.rows("output", &mut out);
        for (name, b) in sorted(&self.bodies) {
            let p = format!("body.{name}");
            out.vec3(&format!("{p}.pos"), b.pos);
            out.quat(&format!("{p}.rot"), b.rot);
            out.vec3(&format!("{p}.lin_vel"), b.lin_vel);
            out.vec3(&format!("{p}.ang_vel"), b.ang_vel);
            out.flag(&format!("{p}.fixed"), b.fixed);
            out.num(&format!("{p}.mass"), b.mass);
            out.frame(&format!("{p}.com"), b.com);
            out.vec3(&format!("{p}.moments"), b.inertia_moments);
            out.vec3(&format!("{p}.products"), b.inertia_products);
            b.geometry.rows(&format!("{p}.geometry"), &mut out);
        }
        for (name, j) in sorted(&self.joints) {
            let p = format!("joint.{name}");
            out.num(&format!("{p}.type"), j.kind as usize as f64);
            out.text(&format!("{p}.body1"), &j.body1);
            out.text(&format!("{p}.body2"), &j.body2);
            out.frame(&format!("{p}.frame"), j.frame);
            out.flag(&format!("{p}.kinematic"), j.bushing.is_none());
            out.flag(&format!("{p}.has_bushing"), j.bushing.is_some());
            if let Some(b) = j.bushing {
                for (k, v) in [
                    ("k_lin", b.k_lin),
                    ("d_lin", b.d_lin),
                    ("k_rot", b.k_rot),
                    ("d_rot", b.d_rot),
                    ("k_lin_dof", b.k_lin_dof),
                    ("d_lin_dof", b.d_lin_dof),
                    ("k_rot_dof", b.k_rot_dof),
                    ("d_rot_dof", b.d_rot_dof),
                ] {
                    out.num(&format!("{p}.bushing.{k}"), v);
                }
            }
        }
        for (name, c) in sorted(&self.constraints) {
            let p = format!("constraint.{name}");
            out.text(&format!("{p}.body1"), &c.body1);
            out.text(&format!("{p}.body2"), &c.body2);
            out.vec3(&format!("{p}.point1"), c.point1);
            out.vec3(&format!("{p}.point2"), c.point2);
        }
        for (name, t) in sorted(&self.tsdas) {
            let p = format!("tsda.{name}");
            out.text(&format!("{p}.body1"), &t.body1);
            out.text(&format!("{p}.body2"), &t.body2);
            out.vec3(&format!("{p}.point1"), t.point1);
            out.vec3(&format!("{p}.point2"), t.point2);
            out.num(&format!("{p}.free_length"), t.free_length);
            force_rows(&p, &t.force, t.stops, &mut out);
            out.flag(&format!("{p}.vis_segment"), t.vis_segment);
            out.flag(&format!("{p}.vis_spring"), t.vis_spring.is_some());
            if let Some((radius, resolution, turns)) = t.vis_spring {
                out.num(&format!("{p}.vis_spring.radius"), radius);
                out.num(&format!("{p}.vis_spring.resolution"), f64::from(resolution));
                out.num(&format!("{p}.vis_spring.turns"), turns);
            }
        }
        for (name, r) in sorted(&self.rsdas) {
            let p = format!("rsda.{name}");
            out.text(&format!("{p}.body1"), &r.body1);
            out.text(&format!("{p}.body2"), &r.body2);
            out.vec3(&format!("{p}.pos"), r.pos);
            out.vec3(&format!("{p}.axis"), r.axis);
            out.num(&format!("{p}.free_angle"), r.free_angle);
            torque_rows(&p, &r.torque, &mut out);
        }
        for (name, l) in sorted(&self.body_loads) {
            load_rows(&format!("bodyload.{name}"), l, &mut out);
        }
        for (name, l) in sorted(&self.load_controllers) {
            load_rows(&format!("loadcontroller.{name}"), l, &mut out);
        }
        for (name, m) in sorted(&self.motors) {
            let p = format!("motor.{name}");
            out.num(&format!("{p}.type"), if m.linear { 0. } else { 1. });
            out.num(&format!("{p}.guide"), f64::from(m.guide));
            out.num(&format!("{p}.spindle"), f64::from(m.spindle));
            out.text(&format!("{p}.body1"), &m.body1);
            out.text(&format!("{p}.body2"), &m.body2);
            out.vec3(&format!("{p}.pos"), m.pos);
            out.vec3(&format!("{p}.axis"), m.axis);
            out.num(&format!("{p}.actuation"), m.actuation as usize as f64);
            m.function.rows(&format!("{p}.function"), &mut out);
            out.flag(&format!("{p}.has_controller"), m.has_controller);
        }
        for (i, s) in self.fea_sections.iter().enumerate() {
            let p = format!("section.{i}");
            // ChBeamSectionCableANCF stores the area and the inertia of the circle, not the diameter.
            let radius = 0.5 * s.diameter;
            out.num(&format!("{p}.area"), std::f64::consts::PI * radius.powi(2));
            out.num(
                &format!("{p}.inertia"),
                std::f64::consts::FRAC_PI_4 * radius.powi(4),
            );
            out.num(&format!("{p}.young_modulus"), s.young_modulus);
            out.num(&format!("{p}.density"), s.density);
            out.num(&format!("{p}.rayleigh_damping"), s.rayleigh_damping);
        }
        for (name, b) in sorted(&self.fea_beams) {
            let p = format!("beam.{name}");
            out.num(&format!("{p}.type"), b.kind as usize as f64);
            out.vec3(&format!("{p}.start"), b.start);
            out.vec3(&format!("{p}.end"), b.end);
            out.vec3(&format!("{p}.up"), b.up);
            out.num(&format!("{p}.num_elements"), f64::from(b.num_elements));
            b.visualization
                .rows(&format!("{p}.visualization"), &mut out);
            out.flag(
                &format!("{p}.output_all_nodes"),
                b.output_nodes == OutputNodes::All,
            );
            if let OutputNodes::List(list) = &b.output_nodes {
                out.num(&format!("{p}.output_nodes.n"), list.len() as f64);
                for (i, n) in list.iter().enumerate() {
                    out.num(&format!("{p}.output_nodes.{i}"), f64::from(*n));
                }
            } else {
                out.num(&format!("{p}.output_nodes.n"), 0.);
            }
            let section = b
                .section
                .as_ref()
                .and_then(|n| self.fea_sections.iter().position(|s| s.name == *n));
            out.num(&format!("{p}.section"), section.map_or(-1., |i| i as f64));
        }
        for (name, c) in sorted(&self.fea_constraints) {
            let p = format!("feaconstraint.{name}");
            match c {
                FeaConstraint::NodeFrame { mesh, index, body } => {
                    out.num(&format!("{p}.type"), 0.);
                    out.text(&format!("{p}.node1"), &format!("{mesh}:{index}"));
                    out.text(&format!("{p}.body"), body);
                }
                FeaConstraint::NodeSlopeFrame {
                    mesh,
                    index,
                    body,
                    direction,
                } => {
                    out.num(&format!("{p}.type"), 1.);
                    out.text(&format!("{p}.node1"), &format!("{mesh}:{index}"));
                    out.text(&format!("{p}.body"), body);
                    out.vec3(&format!("{p}.direction"), *direction);
                }
                FeaConstraint::NodeNode {
                    mesh1,
                    index1,
                    mesh2,
                    index2,
                } => {
                    out.num(&format!("{p}.type"), 2.);
                    out.text(&format!("{p}.node1"), &format!("{mesh1}:{index1}"));
                    out.text(&format!("{p}.node2"), &format!("{mesh2}:{index2}"));
                }
            }
        }
        out
    }
}
