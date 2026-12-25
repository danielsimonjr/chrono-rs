//! The classes of chrono/functions as their `ArchiveOut` and `ArchiveIn` functions see
//! them: one table of the members, in order, for every reader and writer of this crate.

/// The base class of a law: the static type of a pointer to it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Family {
    /// `ChFunction`.
    Scalar,
    /// `ChFunctionPosition`.
    Position,
    /// `ChFunctionRotation`.
    Rotation,
}

impl Family {
    /// The three base classes.
    pub const ALL: [Self; 3] = [Self::Scalar, Self::Position, Self::Rotation];

    /// The C++ name of the base class.
    pub fn name(self) -> &'static str {
        match self {
            Self::Scalar => "ChFunction",
            Self::Position => "ChFunctionPosition",
            Self::Rotation => "ChFunctionRotation",
        }
    }

    /// `typeid` name of the base class, which its version token prints: none of the three
    /// is registered in the class factory.
    pub fn type_name(self) -> &'static str {
        match self {
            Self::Scalar => "N6chrono10ChFunctionE",
            Self::Position => "N6chrono18ChFunctionPositionE",
            Self::Rotation => "N6chrono18ChFunctionRotationE",
        }
    }
}

/// The type of an archived member.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Kind {
    Real,
    Int,
    Unsigned,
    Bool,
    /// `std::vector<double>`.
    Reals,
    /// An Eigen vector (ChMatrixEigenExtensions.h).
    Vector,
    /// `std::map<double, double>`.
    Table,
    Vector2,
    Vector3,
    Quaternion,
    /// `std::vector<ChQuaternion<>>`.
    Quaternions,
    /// An enum with the names and values of its mapper.
    Choice(&'static [(&'static str, i32)]),
    /// `std::shared_ptr<ChFunction>`.
    Function,
    /// `std::shared_ptr<ChLine>`.
    Line,
}

/// Whether `ArchiveOut` writes, and `ArchiveIn` reads, the version of the class itself
/// before that of its base.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum OwnVersion {
    Both,
    Neither,
    /// Only `ArchiveIn` asks for it, so that the compiled class cannot read its own
    /// archive.
    Read,
}

/// One class: the name in the class factory, its base and what it archives.
#[derive(Debug)]
pub struct FunctionClass {
    /// The name of `CH_FACTORY_REGISTER`.
    pub name: &'static str,
    /// The base class.
    pub family: Family,
    pub(super) own_version: OwnVersion,
    pub(super) members: &'static [(&'static str, Kind)],
}

impl FunctionClass {
    const fn new(
        name: &'static str,
        family: Family,
        own_version: OwnVersion,
        members: &'static [(&'static str, Kind)],
    ) -> Self {
        Self {
            name,
            family,
            own_version,
            members,
        }
    }

    /// The names of the members in the order of the archive.
    pub fn members(&self) -> impl Iterator<Item = &'static str> {
        self.members.iter().map(|m| m.0)
    }
}

pub(super) const OPERATIONS: &[(&str, i32)] = &[
    ("ADD", 0),
    ("SUB", 1),
    ("MUL", 2),
    ("DIV", 3),
    ("POW", 4),
    ("MAX", 5),
    ("MIN", 6),
    ("MODULO", 7),
    ("FABS", 8),
    ("FUNCT", 9),
];
const POSITION_MODES: &[(&str, i32)] = &[
    ("ZERO_ORDER_HOLD", 0),
    ("FIRST_ORDER_HOLD", 1),
    ("SOH", 2),
    ("OVERRIDE", 3),
];
/// ChFunctionPositionSetpoint.cpp and ChFunctionRotationSetpoint.cpp both define a class
/// `eChSetpointMode_mapper` with other entries, and the linker keeps one: the compiled
/// archive names the value 2 SOH, a mode that ChFunctionRotationSetpoint does not have.
const ROTATION_MODES: &[(&str, i32)] = &[
    ("ZERO_ORDER_HOLD", 0),
    ("FIRST_ORDER_HOLD", 1),
    ("OVERRIDE", 2),
    ("SOH", 2),
];
/// The mapper of ChFunctionRotationABCFunctions has no ROTATION_VECTOR (value 1).
const REPRESENTATIONS: &[(&str, i32)] = &[
    ("ANGLE_AXIS", 0),
    ("EULER_ANGLES_ZXZ", 2),
    ("CARDAN_ANGLES_ZXY", 3),
    ("CARDAN_ANGLES_ZYX", 4),
    ("CARDAN_ANGLES_XYZ", 5),
    ("RODRIGUES", 6),
];

use Family::{Position, Rotation, Scalar};
use Kind::*;
use OwnVersion::{Both, Neither, Read};

const HEIGHT_WIDTH: &[(&str, Kind)] = &[("m_height", Real), ("m_width", Real)];
const SPLINE: &[(&str, Kind)] = &[
    ("rotations", Quaternions),
    ("p", Int),
    ("space_fx", Function),
    ("closed", Bool),
];

/// The registered classes of chrono/functions that [super::FunctionLaw] reads and writes,
/// sorted by name. ChFunctionSequence has its own archive
/// ([crate::chrono_archive::SequenceArchive]).
pub static FUNCTION_CLASSES: &[FunctionClass] = &[
    FunctionClass::new(
        "ChFunctionBSpline",
        Scalar,
        Neither,
        &[
            ("m_p", Int),
            ("m_cpoints", Vector),
            ("m_knots", Vector),
            ("m_n", Int),
        ],
    ),
    FunctionClass::new("ChFunctionConst", Scalar, Both, &[("m_constant", Real)]),
    FunctionClass::new(
        "ChFunctionConstAcc",
        Scalar,
        Both,
        &[
            ("m_displacement", Real),
            ("m_duration", Real),
            ("m_accel2_start", Real),
            ("m_accel1_end", Real),
        ],
    ),
    FunctionClass::new(
        "ChFunctionConstJerk",
        Scalar,
        Neither,
        &[
            ("m_q0", Real),
            ("m_q1", Real),
            ("m_v0", Real),
            ("m_v1", Real),
            ("m_vmax_lim", Real),
            ("m_amax_lim", Real),
            ("m_jmax_lim", Real),
            ("m_Ta", Real),
            ("m_Tv", Real),
            ("m_Td", Real),
            ("m_Tj1", Real),
            ("m_Tj2", Real),
            ("m_T", Real),
            ("m_amax_reached", Real),
            ("m_amin_reached", Real),
            ("m_vmax_reached", Real),
            ("m_sign", Int),
        ],
    ),
    FunctionClass::new("ChFunctionCycloidal", Scalar, Neither, HEIGHT_WIDTH),
    FunctionClass::new(
        "ChFunctionDerivative",
        Scalar,
        Both,
        &[("m_operand_fun", Function), ("m_der_order", Int)],
    ),
    FunctionClass::new(
        "ChFunctionFillet3",
        Scalar,
        Both,
        &[
            ("m_width", Real),
            ("m_val_start", Real),
            ("m_val_end", Real),
            ("m_der_start", Real),
            ("m_der_end", Real),
        ],
    ),
    FunctionClass::new(
        "ChFunctionIntegral",
        Scalar,
        Both,
        &[
            ("m_integrand_fun", Function),
            ("m_integration_order", Int),
            ("m_offset", Real),
            ("m_x_start", Real),
            ("m_x_end", Real),
            ("m_num_samples", Unsigned),
        ],
    ),
    FunctionClass::new(
        "ChFunctionInterp",
        Scalar,
        Both,
        &[("m_table", Table), ("m_extrapolate", Bool)],
    ),
    FunctionClass::new(
        "ChFunctionMirror",
        Scalar,
        Both,
        &[("m_operand_fun", Function), ("m_mirror_axis", Real)],
    ),
    FunctionClass::new(
        "ChFunctionOperator",
        Scalar,
        Both,
        &[
            ("m_first_fun", Function),
            ("m_second_fun", Function),
            ("operation_type", Choice(OPERATIONS)),
        ],
    ),
    FunctionClass::new("ChFunctionPoly", Scalar, Both, &[("m_coeffs", Reals)]),
    FunctionClass::new(
        "ChFunctionPoly23",
        Scalar,
        Both,
        &[("m_ampl", Real), ("m_x_start", Real), ("m_x_end", Real)],
    ),
    FunctionClass::new("ChFunctionPoly345", Scalar, Both, HEIGHT_WIDTH),
    FunctionClass::new(
        "ChFunctionPositionLine",
        Position,
        Read,
        &[("m_trajectory_line", Line), ("m_space_fun", Function)],
    ),
    FunctionClass::new(
        "ChFunctionPositionSetpoint",
        Position,
        Both,
        &[
            ("mode", Choice(POSITION_MODES)),
            ("P", Vector3),
            ("P_ds", Vector3),
            ("P_dsds", Vector3),
        ],
    ),
    FunctionClass::new(
        "ChFunctionPositionXYZFunctions",
        Position,
        Read,
        &[("px", Function), ("py", Function), ("pz", Function)],
    ),
    FunctionClass::new(
        "ChFunctionRamp",
        Scalar,
        Both,
        &[("m_y0", Real), ("m_ang_coeff", Real)],
    ),
    FunctionClass::new(
        "ChFunctionRepeat",
        Scalar,
        Both,
        &[
            ("fa", Function),
            ("m_slice_start", Real),
            ("m_slice_width", Real),
            ("m_slice_shift", Real),
        ],
    ),
    FunctionClass::new(
        "ChFunctionRotationABCFunctions",
        Rotation,
        Both,
        &[
            ("angleA", Function),
            ("angleB", Function),
            ("angleC", Function),
            ("angle_set", Choice(REPRESENTATIONS)),
        ],
    ),
    FunctionClass::new(
        "ChFunctionRotationAxis",
        Rotation,
        Both,
        &[("fangle", Function), ("axis", Vector3)],
    ),
    FunctionClass::new("ChFunctionRotationBSpline", Rotation, Both, SPLINE),
    FunctionClass::new("ChFunctionRotationSQUAD", Rotation, Both, SPLINE),
    FunctionClass::new(
        "ChFunctionRotationSetpoint",
        Rotation,
        Both,
        &[
            ("mode", Choice(ROTATION_MODES)),
            ("Q", Quaternion),
            ("W", Vector3),
            ("A", Vector3),
        ],
    ),
    FunctionClass::new(
        "ChFunctionSetpoint",
        Scalar,
        Both,
        &[("Y", Real), ("Y_dx", Real), ("Y_dxdx", Real)],
    ),
    FunctionClass::new(
        "ChFunctionSine",
        Scalar,
        Both,
        &[
            ("m_ampl", Real),
            ("m_phase", Real),
            ("m_shift", Real),
            ("m_angular_rate", Real),
        ],
    ),
    FunctionClass::new(
        "ChFunctionSineStep",
        Scalar,
        Both,
        &[("m_p1", Vector2), ("m_p2", Vector2), ("m_dp", Vector2)],
    ),
];

/// The class with the factory name `name`.
pub fn function_class(name: &str) -> Option<&'static FunctionClass> {
    let k = FUNCTION_CLASSES
        .binary_search_by_key(&name, |c| c.name)
        .ok()?;
    Some(&FUNCTION_CLASSES[k])
}
