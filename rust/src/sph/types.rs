//! The data types of `src/chrono_fsi/sph/ChFsiDataTypesSPH.h` with their text forms, the console
//! text of `ChFsiPrintUtilsSPH.h`, and the enumerations of `ChFsiDefinitionsSPH.h` that no other
//! module of the port owns.
//!
//! `Real3` is [crate::math::Vec3], `Real4` is `[Real; 4]`, and the boxes are
//! `geometry::Aabb` and `geometry::IntAabb`. The port computes in 64-bit arithmetic, as the C++
//! does with `CHRONO_SPH_USE_DOUBLE`.

use crate::cxx_text::stream;
use crate::math::Vec3;
use crate::mbs_yaml::sph::BcType;

/// `Real` with `CHRONO_SPH_USE_DOUBLE`.
pub type Real = f64;
/// `Real_max`: the largest finite [Real].
pub const REAL_MAX: Real = Real::MAX;
/// `uint`.
pub type Uint = u32;

/// `Real2`: a pair of reals.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Real2 {
    pub x: Real,
    pub y: Real,
}

impl From<Real2> for [Real; 2] {
    fn from(v: Real2) -> Self {
        [v.x, v.y]
    }
}

/// `ToChVector` of a `Real2`: the pair in the XY plane.
impl From<Real2> for Vec3 {
    fn from(v: Real2) -> Self {
        Self::new(v.x, v.y, 0.)
    }
}

/// `ToReal4` of a vector and a scalar.
pub fn real4(v: Vec3, m: Real) -> [Real; 4] {
    [v.x, v.y, v.z, m]
}

/// `ToUint3`: a negative number wraps around 2^32.
pub fn to_uint3(v: [i32; 3]) -> [Uint; 3] {
    v.map(|x| x as Uint)
}

/// A component of the vectors that [stream_fields] and [print_struct] write: a [Real] (six
/// significant digits, as `std::ostream` by default) or the `int` of `int2`, `int3` and `int4`.
pub trait Field: Copy {
    fn text(self) -> String;
}

impl Field for Real {
    fn text(self) -> String {
        stream(self)
    }
}

impl Field for i32 {
    fn text(self) -> String {
        self.to_string()
    }
}

/// `operator<<` of `Real2`, `Real3` and `Real4`: the components with two blanks between them. None
/// for a vector of another length.
pub fn stream_fields<T: Field>(v: &[T]) -> Option<String> {
    (2..=4).contains(&v.len()).then(|| {
        let text: Vec<String> = v.iter().map(|x| x.text()).collect();
        text.join("  ")
    })
}

/// `printStruct` of `Real2`, `Real3`, `Real4`, `int2`, `int3` and `int4`: the line `x = .., y = .., `
/// that the C++ writes to the console, returned instead of printed. None for a vector of another
/// length.
pub fn print_struct<T: Field>(v: &[T]) -> Option<String> {
    (2..=4).contains(&v.len()).then(|| {
        let mut out = String::new();
        for (name, x) in ["x", "y", "z", "w"].iter().zip(v) {
            out += &format!("{name} = {}, ", x.text());
        }
        out + "\n"
    })
}

/// `Rheology` of an implicit granular problem. No compiled kernel reads it; the granular problem
/// takes [super::crm::Rheology].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Rheology {
    #[default]
    InertiaRheology,
    NonlocalFluidity,
}

impl Rheology {
    pub const ALL: [Self; 2] = [Self::InertiaRheology, Self::NonlocalFluidity];

    /// The C++ name.
    pub fn name(self) -> &'static str {
        match self {
            Self::InertiaRheology => "INERTIA_RHEOLOGY",
            Self::NonlocalFluidity => "NONLOCAL_FLUIDITY",
        }
    }
}

/// `SolverType`: the linear solver of the pressure system of the implicit step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SolverType {
    #[default]
    Jacobi,
    Bicgstab,
    Gmres,
    Cr,
    Cg,
    Sap,
}

impl SolverType {
    pub const ALL: [Self; 6] = [
        Self::Jacobi,
        Self::Bicgstab,
        Self::Gmres,
        Self::Cr,
        Self::Cg,
        Self::Sap,
    ];

    /// The C++ name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Jacobi => "JACOBI",
            Self::Bicgstab => "BICGSTAB",
            Self::Gmres => "GMRES",
            Self::Cr => "CR",
            Self::Cg => "CG",
            Self::Sap => "SAP",
        }
    }
}

/// `PeriodicSide`: the flags of the periodic directions, combined with a bitwise or. `ALL` has every
/// bit of 16 set.
pub mod periodic_side {
    pub const NONE: u32 = 0;
    pub const X: u32 = 1;
    pub const Y: u32 = 2;
    pub const Z: u32 = 4;
    pub const ALL: u32 = 0xffff;
}

/// `BC_NONE`: no boundary condition along any axis of the computational domain.
pub const BC_NONE: [BcType; 3] = [BcType::None; 3];
/// `BC_ALL_PERIODIC`.
pub const BC_ALL_PERIODIC: [BcType; 3] = [BcType::Periodic; 3];

/// The boundary conditions of a set of [periodic_side] flags: `BC_X_PERIODIC` for `X`, and so on.
/// None for a flag that names no direction.
pub fn boundary_conditions(sides: u32) -> Option<[BcType; 3]> {
    use periodic_side::{ALL, X, Y, Z};
    (sides == ALL || sides & !(X | Y | Z) == 0).then(|| {
        [X, Y, Z].map(|side| {
            if sides & side != 0 {
                BcType::Periodic
            } else {
                BcType::None
            }
        })
    })
}

/// `OutputLevel`: the columns of the marker files of [super::output].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum OutputLevel {
    /// Position, speed and acceleration.
    State,
    /// The state with the velocity, the density and the pressure (the default of
    /// `ChFsiFluidSystemSPH`).
    #[default]
    StatePressure,
    /// The full state of a fluid (CFD) problem.
    CfdFull,
    /// The full state of a granular (CRM) problem, with the normal and the shear stress.
    CrmFull,
}

impl OutputLevel {
    pub const ALL: [Self; 4] = [
        Self::State,
        Self::StatePressure,
        Self::CfdFull,
        Self::CrmFull,
    ];

    /// The C++ name.
    pub fn name(self) -> &'static str {
        match self {
            Self::State => "STATE",
            Self::StatePressure => "STATE_PRESSURE",
            Self::CfdFull => "CFD_FULL",
            Self::CrmFull => "CRM_FULL",
        }
    }
}

/// `MarkerGroup`: the markers that the getters of a system return. The markers are held with the
/// SPH particles first, then the fixed walls, then the solids, so each group is one range.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MarkerGroup {
    /// The SPH particles.
    Fluid,
    /// The boundary markers of the FSI solids, without the fixed walls.
    Solid,
    /// Every marker.
    #[default]
    All,
}

impl MarkerGroup {
    pub const ALL: [Self; 3] = [Self::Fluid, Self::Solid, Self::All];

    /// The C++ name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Fluid => "FLUID",
            Self::Solid => "SOLID",
            Self::All => "ALL",
        }
    }

    /// `FsiDataManager::GetMarkerRange` for `fluid` particles, `walls` fixed markers and `total`
    /// markers in all.
    pub fn range(self, fluid: usize, walls: usize, total: usize) -> std::ops::Range<usize> {
        match self {
            Self::Fluid => 0..fluid.min(total),
            Self::Solid => fluid.saturating_add(walls).min(total)..total,
            Self::All => 0..total,
        }
    }
}

/// `MarkerGroupImpl`: the groups by marker code that the copies between the sorted and the original
/// arrays select.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MarkerSet {
    /// SPH, ghost and helper particles (code below -0.5).
    Fluid,
    /// Markers of the solids (code above 0.5).
    Solid,
    /// Fixed walls (code 0).
    Boundary,
    NonFluid,
    NonSolid,
    NonBoundary,
    All,
}

impl MarkerSet {
    pub const ALL: [Self; 7] = [
        Self::Fluid,
        Self::Solid,
        Self::Boundary,
        Self::NonFluid,
        Self::NonSolid,
        Self::NonBoundary,
        Self::All,
    ];

    /// `IsInMarkerGroup` for a marker code.
    pub fn contains(self, code: f64) -> bool {
        match self {
            Self::Fluid => code < -0.5,
            Self::Solid => code > 0.5,
            Self::Boundary => code < 0.5 && code > -0.5,
            Self::NonFluid => code > -0.5,
            Self::NonSolid => code < 0.5,
            Self::NonBoundary => !(-0.5..=0.5).contains(&code),
            Self::All => true,
        }
    }
}
