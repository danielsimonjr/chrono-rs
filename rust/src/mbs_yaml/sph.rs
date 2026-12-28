//! Typed description of a Chrono::FSI-SPH YAML fluid specification: `ChParserSphYAML`
//! (`LoadFile`, `LoadSimData`, `LoadModelData`, `LoadSolverData`, `ReadSPHParameters` and
//! `ReadSoilProperties`) with the `ChFsiFluidSystemSPH::FluidProperties`, `SoilProperties`
//! and `SPHParameters` that it fills.
//!
//! The simulation file names a model file (`fsisph_model.schema`) and a solver file
//! (`fsisph_solver.schema`), both relative to it. Every value keeps the default of the C++
//! structure unless the file sets it. Keys that neither the schema nor the C++ reader
//! knows, and values outside the enumerations and ranges of the schema, are errors; with
//! `compiled_quirks` they are kept as the compiled C++ keeps them (unknown keys ignored,
//! unknown names replaced by the default of the reader, numbers kept whatever their
//! range) and listed in `ignored` and `notes`. Lengths are in metres, times in seconds, densities in kg/m³, pressures and
//! moduli in Pa, viscosities in Pa·s.
use super::description::{read_frame_acceleration, FrameAcceleration};
use super::syntax::{tree, At, Context, YamlError};
use super::utils::{
    check_version, read_function, read_points, read_vec3, FileHandler, FunctionSpec,
    OutputSettings, Res, Rows, VisualSettings, COLORMAPS,
};
use crate::math::Vec3;
use crate::sph::boundary::Method as BoundaryMethod;
pub use crate::sph::boundary::Problem;
use crate::sph::crm::{Rheology, Viscosity};
use crate::sph::shifting::Method as Shifting;
use crate::sph::{Eos, Kernel};

/// Largest number of rows in a wave tank bottom profile.
pub const MAX_PROFILE_POINTS: usize = 10_000;

/// `fsi::sph::BoxSide` bits of a Cartesian wall code.
pub mod box_side {
    pub const X_POS: i32 = 1;
    pub const X_NEG: i32 = 1 << 1;
    pub const Y_POS: i32 = 1 << 2;
    pub const Y_NEG: i32 = 1 << 3;
    pub const Z_POS: i32 = 1 << 4;
    pub const Z_NEG: i32 = 1 << 5;
}

/// `fsi::sph::CylSide` bits of a cylindrical wall code.
pub mod cyl_side {
    pub const SIDE_INT: i32 = 1;
    pub const SIDE_EXT: i32 = 1 << 1;
    pub const Z_NEG: i32 = 1 << 2;
    pub const Z_POS: i32 = 1 << 3;
}

/// `ChParserSphYAML::GeometryType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometryType {
    Cartesian,
    Cylindrical,
}

/// `fsi::sph::IntegrationScheme`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntegrationScheme {
    Euler,
    Rk2,
    Verlet,
    Symplectic,
    ImplicitSph,
}

impl IntegrationScheme {
    /// `ChFsiFluidSystemSPH::GetSphIntegrationSchemeString`, with the C++ spelling of each name.
    pub fn label(self) -> &'static str {
        match self {
            Self::Euler => "WCSPH_EULER",
            Self::Rk2 => "WCSPH_RK2",
            Self::Verlet => "WC_SPH_VERLET",
            Self::Symplectic => "WCSPH_SYMPLECTIC",
            Self::ImplicitSph => "ISPH",
        }
    }
}

/// `fsi::sph::BCType` of one axis of the computational domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BcType {
    None,
    Periodic,
    InletOutlet,
}

/// `ChFsiProblemWavetank::WavemakerType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wavemaker {
    Piston,
    Flap,
}

/// Names in the order of the tables of the reader, for the listing.
pub(super) fn name_of<T: PartialEq + Copy>(table: &[(&'static str, T)], value: T) -> &'static str {
    table
        .iter()
        .find(|(_, v)| *v == value)
        .map_or("?", |(n, _)| n)
}

const PROBLEMS: [(&str, Problem); 2] = [("CFD", Problem::Cfd), ("CRM", Problem::Crm)];
const GEOMETRIES: [(&str, GeometryType); 2] = [
    ("CARTESIAN", GeometryType::Cartesian),
    ("CYLINDRICAL", GeometryType::Cylindrical),
];
const RHEOLOGIES: [(&str, Rheology); 2] = [("MU_OF_I", Rheology::MuOfI), ("MCC", Rheology::Mcc)];
const WAVEMAKERS: [(&str, Wavemaker); 2] =
    [("PISTON", Wavemaker::Piston), ("FLAP", Wavemaker::Flap)];
const EOS: [(&str, Eos); 2] = [("ISOTHERMAL", Eos::Isothermal), ("TAIT", Eos::Tait)];
const KERNELS: [(&str, Kernel); 4] = [
    ("QUADRATIC", Kernel::Quadratic),
    ("CUBIC_SPLINE", Kernel::CubicSpline),
    ("QUINTIC_SPLINE", Kernel::QuinticSpline),
    ("WENDLAND", Kernel::Wendland),
];
const SCHEMES: [(&str, IntegrationScheme); 5] = [
    ("EULER", IntegrationScheme::Euler),
    ("RK2", IntegrationScheme::Rk2),
    ("VERLET", IntegrationScheme::Verlet),
    ("SYMPLECTIC", IntegrationScheme::Symplectic),
    ("IMPLICIT_SPH", IntegrationScheme::ImplicitSph),
];
const BOUNDARIES: [(&str, BoundaryMethod); 2] = [
    ("ADAMI", BoundaryMethod::Adami),
    ("HOLMES", BoundaryMethod::Holmes),
];
const SHIFTINGS: [(&str, Option<Shifting>); 6] = [
    ("NONE", None),
    ("PPST", Some(Shifting::Ppst)),
    ("XSPH", Some(Shifting::Xsph)),
    ("PPST_XSPH", Some(Shifting::PpstXsph)),
    ("DIFFUSION", Some(Shifting::Diffusion)),
    ("DIFFUSION_XSPH", Some(Shifting::DiffusionXsph)),
];
const VISCOSITIES: [(&str, Viscosity); 3] = [
    ("LAMINAR", Viscosity::Laminar),
    ("ARTIFICIAL_UNILATERAL", Viscosity::ArtificialUnilateral),
    ("ARTIFICIAL_BILATERAL", Viscosity::ArtificialBilateral),
];
const BC_TYPES: [(&str, BcType); 3] = [
    ("NONE", BcType::None),
    ("PERIODIC", BcType::Periodic),
    ("INLET_OUTLET", BcType::InletOutlet),
];

/// Reading options shared by the fluid readers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ReadOptions {
    /// Reproduce the compiled C++: unknown keys are ignored and unknown enumeration names
    /// replaced by the default of the reader (both listed), and the quirks that each reader
    /// names are kept.
    pub compiled_quirks: bool,
}

/// One YAML document: its root, the keys read from it and the options.
pub(super) struct Document<'a> {
    pub(super) options: ReadOptions,
    pub(super) ignored: &'a mut Vec<String>,
    pub(super) notes: &'a mut Vec<String>,
}

impl Document<'_> {
    /// Parse `text`, check its version, call `read` on the root and check that every key
    /// was read.
    pub(super) fn read<T>(
        &mut self,
        label: &str,
        text: &str,
        read: impl FnOnce(&At, ReadOptions) -> Res<T>,
    ) -> Res<T> {
        let root = tree(text).ok_or_else(|| YamlError {
            path: label.into(),
            message: "malformed or unsupported YAML".into(),
        })?;
        let ctx = Context::new();
        let at = At::root(&root, label, &ctx);
        check_version(&at.must("chrono-version")?)?;
        let value = read(&at, self.options)?;
        let unread = ctx.unread(label, &root);
        if !self.options.compiled_quirks {
            if let Some(path) = unread.first() {
                return Err(YamlError {
                    path: path.clone(),
                    message: "unknown key".into(),
                });
            }
        }
        self.ignored.extend(unread);
        self.notes.extend(ctx.into_notes());
        Ok(value)
    }
}

/// Accept `key` of `a`, which the schema allows but the C++ reader does not read where it
/// stands (`context`): the whole value counts as read, with a note, instead of an unknown
/// key.
pub(super) fn unread_by_cpp(a: &At, key: &str, context: &str) {
    fn touch(a: &At) {
        for (_, child) in a.entries() {
            touch(&child);
        }
        for i in 0..if a.is_seq() { a.len() } else { 0 } {
            if let Some(item) = a.at(i) {
                touch(&item);
            }
        }
    }
    if let Some(v) = a.opt(key) {
        touch(&v);
        v.note(&format!("not read by the C++ {context}"));
    }
}

/// An enumeration value by its upper-case name. An unknown name is an error that names it and
/// the valid names, or with `compiled_quirks` the legacy C++ `fallback`, with a note.
pub(super) fn choice<T: Copy>(
    a: &At,
    options: ReadOptions,
    table: &[(&str, T)],
    fallback: T,
) -> Res<T> {
    let text = a.upper()?;
    if let Some((_, v)) = table.iter().find(|(n, _)| *n == text) {
        return Ok(*v);
    }
    if options.compiled_quirks {
        a.note(&format!("unknown value '{text}' replaced by the default"));
        return Ok(fallback);
    }
    let valid: Vec<&str> = table.iter().map(|(n, _)| *n).collect();
    Err(a.error(format!(
        "unknown value '{}'; valid values: {}",
        a.string()?,
        valid.join(", ")
    )))
}

/// A number of a schema with `minimum: 0`. The C++ reader checks no range, so
/// `compiled_quirks` keeps any number.
fn non_negative(a: &At, options: ReadOptions) -> Res<f64> {
    let v = a.f64()?;
    if v < 0. && !options.compiled_quirks {
        return Err(a.error("must not be negative"));
    }
    Ok(v)
}

/// An integer of a schema with a `minimum`; any integer with `compiled_quirks`.
fn at_least(a: &At, min: i32, options: ReadOptions) -> Res<i32> {
    let v = a.i32()?;
    if v < min && !options.compiled_quirks {
        return Err(a.error(format!("must be at least {min}")));
    }
    Ok(v)
}

/// `ChFsiFluidSystemSPH::FluidProperties` (CFD problems).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FluidProperties {
    /// kg/m³.
    pub density: f64,
    /// Pa·s.
    pub viscosity: f64,
    /// m.
    pub char_length: f64,
}

impl Default for FluidProperties {
    fn default() -> Self {
        Self {
            density: 1000.,
            viscosity: 0.1,
            char_length: 1.,
        }
    }
}

/// `ChFsiFluidSystemSPH::SoilProperties` (CRM problems).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoilProperties {
    pub density: f64,
    pub young_modulus: f64,
    pub poisson_ratio: f64,
    pub mu_i0: f64,
    pub mu_fric_s: f64,
    pub mu_fric_2: f64,
    pub average_diam: f64,
    pub cohesion_coeff: f64,
    pub rheology_model: Rheology,
    pub mcc_m: f64,
    pub mcc_kappa: f64,
    pub mcc_lambda: f64,
    pub mcc_v_lambda: f64,
}

impl Default for SoilProperties {
    fn default() -> Self {
        Self {
            density: 1000.,
            young_modulus: 1e6,
            poisson_ratio: 0.3,
            mu_i0: 0.03,
            mu_fric_s: 0.7,
            mu_fric_2: 0.7,
            average_diam: 0.005,
            cohesion_coeff: 0.,
            rheology_model: Rheology::MuOfI,
            mcc_m: 0.,
            mcc_kappa: 0.,
            mcc_lambda: 0.,
            mcc_v_lambda: 2.,
        }
    }
}

impl SoilProperties {
    /// `ChParserSphYAML::ReadSoilProperties`: only the keys present change.
    pub fn read(&mut self, a: &At, options: ReadOptions) -> Res<()> {
        let p = self;
        for (key, slot) in [
            ("density", &mut p.density),
            ("Young_modulus", &mut p.young_modulus),
            ("mu_I0", &mut p.mu_i0),
            ("mu_fric_s", &mut p.mu_fric_s),
            ("mu_fric_2", &mut p.mu_fric_2),
            ("average_diam", &mut p.average_diam),
            ("cohesion_coefficient", &mut p.cohesion_coeff),
            ("mcc_M", &mut p.mcc_m),
            ("mcc_kappa", &mut p.mcc_kappa),
            ("mcc_lambda", &mut p.mcc_lambda),
            ("mcc_v_lambda", &mut p.mcc_v_lambda),
        ] {
            if let Some(v) = a.opt(key) {
                *slot = non_negative(&v, options)?;
            }
        }
        if let Some(v) = a.opt("Poisson_ratio") {
            p.poisson_ratio = v.f64()?;
        }
        if let Some(v) = a.opt("rheology_model") {
            p.rheology_model = choice(&v, options, &RHEOLOGIES, Rheology::MuOfI)?;
        }
        Ok(())
    }

    pub(super) fn rows(&self, path: &str, out: &mut Rows) {
        let p = self;
        for (key, v) in [
            ("density", p.density),
            ("Young_modulus", p.young_modulus),
            ("Poisson_ratio", p.poisson_ratio),
            ("mu_I0", p.mu_i0),
            ("mu_fric_s", p.mu_fric_s),
            ("mu_fric_2", p.mu_fric_2),
            ("average_diam", p.average_diam),
            ("cohesion_coeff", p.cohesion_coeff),
        ] {
            out.num(&format!("{path}.{key}"), v);
        }
        out.text(
            &format!("{path}.rheology_model"),
            name_of(&RHEOLOGIES, p.rheology_model),
        );
        for (key, v) in [
            ("mcc_M", p.mcc_m),
            ("mcc_kappa", p.mcc_kappa),
            ("mcc_lambda", p.mcc_lambda),
            ("mcc_v_lambda", p.mcc_v_lambda),
        ] {
            out.num(&format!("{path}.{key}"), v);
        }
    }
}

/// `ChFsiFluidSystemSPH::SPHParameters`, with the defaults of its constructor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphParameters {
    pub integration_scheme: IntegrationScheme,
    pub eos_type: Eos,
    pub viscosity_method: Viscosity,
    pub boundary_method: BoundaryMethod,
    pub kernel_type: Kernel,
    /// `None` for `NONE`.
    pub shifting_method: Option<Shifting>,
    pub num_bce_layers: i32,
    /// m.
    pub initial_spacing: f64,
    /// Kernel length over the initial spacing.
    pub d0_multiplier: f64,
    /// m/s.
    pub max_velocity: f64,
    pub shifting_xsph_eps: f64,
    pub shifting_ppst_push: f64,
    pub shifting_ppst_pull: f64,
    pub shifting_beta_implicit: f64,
    pub shifting_diffusion_a: f64,
    pub shifting_diffusion_afsm: f64,
    pub shifting_diffusion_afst: f64,
    pub min_distance_coefficient: f64,
    pub density_reinit_steps: i32,
    pub use_density_based_projection: bool,
    pub use_consistent_gradient_discretization: bool,
    pub use_consistent_laplacian_discretization: bool,
    pub artificial_viscosity: f64,
    pub use_delta_sph: bool,
    pub delta_sph_coefficient: f64,
    pub free_surface_threshold: f64,
    pub num_proximity_search_steps: i32,
    pub use_variable_time_step: bool,
}

impl Default for SphParameters {
    fn default() -> Self {
        Self {
            integration_scheme: IntegrationScheme::Rk2,
            eos_type: Eos::Isothermal,
            viscosity_method: Viscosity::ArtificialUnilateral,
            boundary_method: BoundaryMethod::Adami,
            kernel_type: Kernel::CubicSpline,
            shifting_method: Some(Shifting::Xsph),
            num_bce_layers: 3,
            initial_spacing: 0.01,
            d0_multiplier: 1.2,
            max_velocity: 1.,
            shifting_xsph_eps: 0.5,
            shifting_ppst_push: 3.,
            shifting_ppst_pull: 1.,
            shifting_beta_implicit: 1.,
            shifting_diffusion_a: 1.,
            shifting_diffusion_afsm: 2.9,
            shifting_diffusion_afst: 2.,
            min_distance_coefficient: 0.01,
            density_reinit_steps: 200_000_000,
            use_density_based_projection: false,
            use_consistent_gradient_discretization: false,
            use_consistent_laplacian_discretization: false,
            artificial_viscosity: 0.02,
            use_delta_sph: true,
            delta_sph_coefficient: 0.1,
            free_surface_threshold: 2.4,
            num_proximity_search_steps: 1,
            use_variable_time_step: false,
        }
    }
}

impl SphParameters {
    /// `ChParserSphYAML::ReadSPHParameters`: only the keys present change. The integration
    /// step (s), required when the `integration` block is present, is returned.
    pub fn read(&mut self, yaml: &At, options: ReadOptions) -> Res<Option<f64>> {
        let p = self;
        if let Some(a) = yaml.opt("sph") {
            if let Some(v) = a.opt("eos_type") {
                p.eos_type = choice(&v, options, &EOS, Eos::Isothermal)?;
            }
            if let Some(v) = a.opt("use_delta_sph") {
                p.use_delta_sph = v.bool()?;
            }
            for (key, slot) in [
                ("delta_sph_coefficient", &mut p.delta_sph_coefficient),
                ("max_velocity", &mut p.max_velocity),
                ("min_distance_coefficient", &mut p.min_distance_coefficient),
            ] {
                if let Some(v) = a.opt(key) {
                    *slot = non_negative(&v, options)?;
                }
            }
            if let Some(v) = a.opt("density_reinit_steps") {
                p.density_reinit_steps = at_least(&v, 0, options)?;
            }
            if let Some(v) = a.opt("use_density_based_projection") {
                p.use_density_based_projection = v.bool()?;
            }
            if let Some(v) = a.opt("free_surface_threshold") {
                p.free_surface_threshold = v.f64()?;
            }
        }
        if let Some(a) = yaml.opt("kernel") {
            if let Some(v) = a.opt("kernel_type") {
                p.kernel_type = choice(&v, options, &KERNELS, Kernel::CubicSpline)?;
            }
            for (key, slot) in [
                ("initial_spacing", &mut p.initial_spacing),
                ("d0_multiplier", &mut p.d0_multiplier),
            ] {
                if let Some(v) = a.opt(key) {
                    *slot = non_negative(&v, options)?;
                }
            }
        }
        if let Some(a) = yaml.opt("discretization") {
            if let Some(v) = a.opt("use_consistent_gradient_discretization") {
                p.use_consistent_gradient_discretization = v.bool()?;
            }
            if let Some(v) = a.opt("use_consistent_laplacian_discretization") {
                p.use_consistent_laplacian_discretization = v.bool()?;
            }
        }
        if let Some(a) = yaml.opt("boundary_conditions") {
            if let Some(v) = a.opt("boundary_method") {
                p.boundary_method = choice(&v, options, &BOUNDARIES, BoundaryMethod::Adami)?;
            }
            if let Some(v) = a.opt("num_bce_layers") {
                p.num_bce_layers = at_least(&v, 1, options)?;
            }
        }
        let mut step = None;
        if let Some(a) = yaml.opt("integration") {
            step = Some(non_negative(&a.must("time_step")?, options)?);
            if let Some(v) = a.opt("integration_scheme") {
                p.integration_scheme = choice(&v, options, &SCHEMES, IntegrationScheme::Rk2)?;
            }
            if let Some(v) = a.opt("use_variable_time_step") {
                p.use_variable_time_step = v.bool()?;
            }
        }
        if let Some(a) = yaml.opt("proximity_search") {
            if let Some(v) = a.opt("num_proximity_search_steps") {
                p.num_proximity_search_steps = at_least(&v, 1, options)?;
            }
        }
        if let Some(a) = yaml.opt("particle_shifting") {
            if let Some(v) = a.opt("shifting_method") {
                p.shifting_method = choice(&v, options, &SHIFTINGS, Some(Shifting::Xsph))?;
            }
            for (key, slot) in [
                ("shifting_xsph_eps", &mut p.shifting_xsph_eps),
                ("shifting_ppst_push", &mut p.shifting_ppst_push),
                ("shifting_ppst_pull", &mut p.shifting_ppst_pull),
                ("shifting_beta_implicit", &mut p.shifting_beta_implicit),
                ("shifting_diffusion_AFSM", &mut p.shifting_diffusion_afsm),
                ("shifting_diffusion_AFST", &mut p.shifting_diffusion_afst),
            ] {
                if let Some(v) = a.opt(key) {
                    *slot = v.f64()?;
                }
            }
            if let Some(v) = a.opt("shifting_diffusion_A") {
                let x = v.f64()?;
                if !(1. ..=6.).contains(&x) && !options.compiled_quirks {
                    return Err(v.error("must be between 1 and 6"));
                }
                p.shifting_diffusion_a = x;
            }
        }
        if let Some(a) = yaml.opt("viscosity") {
            if let Some(v) = a.opt("viscosity_method") {
                p.viscosity_method =
                    choice(&v, options, &VISCOSITIES, Viscosity::ArtificialUnilateral)?;
            }
            if let Some(v) = a.opt("artificial_viscosity") {
                p.artificial_viscosity = non_negative(&v, options)?;
            }
        }
        Ok(step)
    }

    pub fn rows(&self, path: &str, out: &mut Rows) {
        let p = self;
        let t = |out: &mut Rows, key: &str, v: &str| out.text(&format!("{path}.{key}"), v);
        t(
            out,
            "integration_scheme",
            name_of(&SCHEMES, p.integration_scheme),
        );
        t(out, "eos_type", name_of(&EOS, p.eos_type));
        t(
            out,
            "viscosity_method",
            name_of(&VISCOSITIES, p.viscosity_method),
        );
        t(
            out,
            "boundary_method",
            name_of(&BOUNDARIES, p.boundary_method),
        );
        t(out, "kernel_type", name_of(&KERNELS, p.kernel_type));
        t(
            out,
            "shifting_method",
            name_of(&SHIFTINGS, p.shifting_method),
        );
        for (key, v) in [
            ("num_bce_layers", f64::from(p.num_bce_layers)),
            ("initial_spacing", p.initial_spacing),
            ("d0_multiplier", p.d0_multiplier),
            ("max_velocity", p.max_velocity),
            ("shifting_xsph_eps", p.shifting_xsph_eps),
            ("shifting_ppst_push", p.shifting_ppst_push),
            ("shifting_ppst_pull", p.shifting_ppst_pull),
            ("shifting_beta_implicit", p.shifting_beta_implicit),
            ("shifting_diffusion_A", p.shifting_diffusion_a),
            ("shifting_diffusion_AFSM", p.shifting_diffusion_afsm),
            ("shifting_diffusion_AFST", p.shifting_diffusion_afst),
            ("min_distance_coefficient", p.min_distance_coefficient),
            ("density_reinit_steps", f64::from(p.density_reinit_steps)),
        ] {
            out.num(&format!("{path}.{key}"), v);
        }
        out.flag(
            &format!("{path}.use_density_based_projection"),
            p.use_density_based_projection,
        );
        out.flag(
            &format!("{path}.use_consistent_gradient_discretization"),
            p.use_consistent_gradient_discretization,
        );
        out.flag(
            &format!("{path}.use_consistent_laplacian_discretization"),
            p.use_consistent_laplacian_discretization,
        );
        out.num(
            &format!("{path}.artificial_viscosity"),
            p.artificial_viscosity,
        );
        out.flag(&format!("{path}.use_delta_sph"), p.use_delta_sph);
        out.num(
            &format!("{path}.delta_sph_coefficient"),
            p.delta_sph_coefficient,
        );
        out.num(
            &format!("{path}.free_surface_threshold"),
            p.free_surface_threshold,
        );
        out.num(
            &format!("{path}.num_proximity_search_steps"),
            f64::from(p.num_proximity_search_steps),
        );
        out.flag(
            &format!("{path}.use_variable_time_step"),
            p.use_variable_time_step,
        );
    }
}

/// `ChParserSphYAML::BoxDomain` (CARTESIAN): full dimensions, origin (the center of the
/// bottom face) and a [`box_side`] wall code.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxDomain {
    pub dimensions: Vec3,
    pub origin: Vec3,
    pub wall_code: i32,
}

/// `ChParserSphYAML::AnnulusDomain` (CYLINDRICAL): radii, height, origin and a
/// [`cyl_side`] wall code.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnnulusDomain {
    pub inner_radius: f64,
    pub outer_radius: f64,
    pub height: f64,
    pub origin: Vec3,
    pub wall_code: i32,
}

/// A fluid domain or a container of either geometry type.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Domain {
    Box(BoxDomain),
    Annulus(AnnulusDomain),
}

impl Domain {
    pub fn wall_code(&self) -> i32 {
        match self {
            Self::Box(b) => b.wall_code,
            Self::Annulus(a) => a.wall_code,
        }
    }

    fn rows(&self, path: &str, out: &mut Rows) {
        match self {
            Self::Box(b) => {
                out.vec3(&format!("{path}.dimensions"), b.dimensions);
                out.vec3(&format!("{path}.origin"), b.origin);
                out.num(&format!("{path}.wall_code"), f64::from(b.wall_code));
            }
            Self::Annulus(a) => {
                out.num(&format!("{path}.inner_radius"), a.inner_radius);
                out.num(&format!("{path}.outer_radius"), a.outer_radius);
                out.num(&format!("{path}.height"), a.height);
                out.vec3(&format!("{path}.origin"), a.origin);
                out.num(&format!("{path}.wall_code"), f64::from(a.wall_code));
            }
        }
    }
}

/// `ChParserSphYAML::ComputationalDomain`: bounds (m) and the boundary condition per axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ComputationalDomain {
    pub min: Vec3,
    pub max: Vec3,
    pub bc: [BcType; 3],
}

/// `ChParserSphYAML::Wavetank`.
#[derive(Clone, Debug, PartialEq)]
pub struct WaveTank {
    pub kind: Wavemaker,
    /// Tank dimensions and origin (m).
    pub dimensions: Vec3,
    pub origin: Vec3,
    /// Water depth (m).
    pub depth: f64,
    pub end_wall: bool,
    /// Bottom profile: height (m) over the position along the tank (m).
    pub profile: Option<Vec<[f64; 2]>>,
    /// Wave maker displacement (m, or rad for a flap) over time.
    pub actuation: FunctionSpec,
    /// Time before the actuation starts (s).
    pub actuation_delay: f64,
}

/// `fsisph_simulation.schema` visualization settings of the SPH run-time visualization
/// (`ChSphVisualizationVSG::Settings`). The C++ reads them only in a build with VSG.
#[derive(Clone, Debug, PartialEq)]
pub struct SphVisual {
    pub sph_markers: bool,
    pub bndry_bce_markers: bool,
    pub rigid_bce_markers: bool,
    pub flex_bce_markers: bool,
    pub active_boxes: bool,
    /// Colored quantity (`NONE`, `HEIGHT`, `VELOCITY`, `DENSITY`, `PRESSURE`), colormap,
    /// range, height direction and bimodal flag.
    pub color_type: &'static str,
    pub color_map: &'static str,
    pub color_range: Option<[f64; 2]>,
    pub color_up: Vec3,
    pub bimodal: bool,
    /// Whether the file has a `visibility` block, its planes (point, normal), whether all (true) or any plane hides a marker,
    /// and whether the planes apply to SPH particles and to boundary BCE markers.
    pub visibility: bool,
    pub planes: Vec<(Vec3, Vec3)>,
    pub planes_all: bool,
    pub planes_sph: bool,
    pub planes_bce: bool,
    /// Splashsurf smoothing length, cube size and surface threshold, when present.
    pub splashsurf: Option<[f64; 3]>,
}

impl Default for SphVisual {
    fn default() -> Self {
        Self {
            sph_markers: true,
            bndry_bce_markers: true,
            rigid_bce_markers: true,
            flex_bce_markers: true,
            active_boxes: false,
            color_type: "NONE",
            color_map: "JET",
            color_range: None,
            color_up: Vec3::Z,
            bimodal: false,
            visibility: false,
            planes: Vec::new(),
            planes_all: true,
            planes_sph: true,
            planes_bce: true,
            splashsurf: None,
        }
    }
}

/// A name of `table`, as a static string; an unknown one as in [choice].
pub(super) fn listed(
    a: &At,
    options: ReadOptions,
    table: &[&'static str],
    fallback: &'static str,
) -> Res<&'static str> {
    let table: Vec<_> = table.iter().map(|n| (*n, *n)).collect();
    choice(a, options, &table, fallback)
}

impl SphVisual {
    /// The settings of a file without a `visualization` block. The default is that of
    /// YAML_schema_fsisph_simulation.md; the constructor of the compiled settings
    /// (ChSphVisualizationVSG.cpp:998) hides the boundary markers and takes the FAST colormap.
    fn new(options: ReadOptions) -> Self {
        let mut s = Self::default();
        if options.compiled_quirks {
            s.bndry_bce_markers = false;
            s.color_map = "FAST";
        }
        s
    }

    fn read(a: &At, options: ReadOptions) -> Res<Self> {
        let mut s = Self::new(options);
        for (key, slot) in [
            ("sph_markers", &mut s.sph_markers),
            ("bndry_bce_markers", &mut s.bndry_bce_markers),
            ("rigid_bce_markers", &mut s.rigid_bce_markers),
            ("flex_bce_markers", &mut s.flex_bce_markers),
            ("active_boxes", &mut s.active_boxes),
        ] {
            if let Some(v) = a.opt(key) {
                *slot = v.bool()?;
            }
        }
        if let Some(c) = a.opt("color_map") {
            s.color_type = listed(
                &c.must("type")?,
                options,
                &["NONE", "HEIGHT", "VELOCITY", "DENSITY", "PRESSURE"],
                "NONE",
            )?;
            if let Some(v) = c.opt("map") {
                s.color_map = listed(&v, options, &COLORMAPS, "JET")?;
            }
            match (c.opt("min"), c.opt("max")) {
                (Some(lo), Some(hi)) => s.color_range = Some([lo.f64()?, hi.f64()?]),
                _ if s.color_type == "NONE" => {}
                _ => return Err(c.error("min and max are required unless type is NONE")),
            }
            if let Some(v) = c.opt("up") {
                s.color_up = read_vec3(&v)?;
            }
            if let Some(v) = c.opt("bimodal") {
                s.bimodal = v.bool()?;
            }
            if s.color_type == "PRESSURE" && c.opt("bimodal").is_none() {
                return Err(c.error("a PRESSURE coloring needs 'bimodal'"));
            }
        }
        if let Some(v) = a.opt("visibility") {
            s.visibility = true;
            for p in v.must("planes")?.items()? {
                s.planes.push((
                    read_vec3(&p.must("point")?)?,
                    read_vec3(&p.must("normal")?)?,
                ));
            }
            if let Some(m) = v.opt("mode") {
                s.planes_all = listed(&m, options, &["ALL", "ANY"], "ALL")? == "ALL";
            }
            if let Some(b) = v.opt("SPH") {
                s.planes_sph = b.bool()?;
            }
            if let Some(b) = v.opt("BCE") {
                s.planes_bce = b.bool()?;
            }
        }
        if let Some(v) = a.opt("splashsurf") {
            let mut p = [1.5, 0.5, 0.6];
            for (key, slot) in ["smoothing_length", "cube_size", "surface_threshold"]
                .iter()
                .zip(p.iter_mut())
            {
                if let Some(x) = v.opt(key) {
                    *slot = x.f64()?;
                }
            }
            s.splashsurf = Some(p);
        }
        Ok(s)
    }

    /// The members as rows below `path`; the limits, the direction and the planes only where they are used.
    pub fn rows(&self, path: &str, out: &mut Rows) {
        for (key, value) in [
            ("sph_markers", self.sph_markers),
            ("bndry_bce_markers", self.bndry_bce_markers),
            ("rigid_bce_markers", self.rigid_bce_markers),
            ("flex_bce_markers", self.flex_bce_markers),
            ("active_boxes", self.active_boxes),
        ] {
            out.flag(&format!("{path}.{key}"), value);
        }
        out.text(&format!("{path}.color_map"), self.color_map);
        out.text(&format!("{path}.color_type"), self.color_type);
        if let (Some([low, high]), true) = (self.color_range, self.color_type != "NONE") {
            out.num(&format!("{path}.color_range.x"), low);
            out.num(&format!("{path}.color_range.y"), high);
            let pressure = self.color_type == "PRESSURE";
            out.flag(&format!("{path}.bimodal"), self.bimodal && pressure);
            if self.color_type == "HEIGHT" {
                out.vec3(&format!("{path}.color_up"), self.color_up);
            }
        }
        for (key, on) in [("sph", self.planes_sph), ("bce", self.planes_bce)] {
            let p = format!("{path}.visibility_{key}");
            let on = on && self.visibility;
            out.flag(&p, on);
            if on {
                out.text(
                    &format!("{p}.mode"),
                    if self.planes_all { "ALL" } else { "ANY" },
                );
                out.num(&format!("{p}.planes.n"), self.planes.len() as f64);
                for (i, (point, normal)) in self.planes.iter().enumerate() {
                    out.vec3(&format!("{p}.planes.{i}.point"), *point);
                    out.vec3(&format!("{p}.planes.{i}.normal"), *normal);
                }
            }
        }
        out.flag(&format!("{path}.splashsurf"), self.splashsurf.is_some());
        if let Some([smoothing_length, cube_size, surface_threshold]) = self.splashsurf {
            out.num(
                &format!("{path}.splashsurf.smoothing_length"),
                smoothing_length,
            );
            out.num(&format!("{path}.splashsurf.cube_size"), cube_size);
            out.num(
                &format!("{path}.splashsurf.surface_threshold"),
                surface_threshold,
            );
        }
    }
}

/// The description of one SPH simulation file and the model and solver files that it names.
#[derive(Clone, Debug, PartialEq)]
pub struct SphDescription {
    pub name: String,
    pub use_degrees: bool,
    pub files: FileHandler,
    /// Names of the model and solver files, relative to the simulation file.
    pub model_file: String,
    pub solver_file: String,
    pub physics_problem: Problem,
    pub geometry_type: GeometryType,
    pub fluid_props: FluidProperties,
    pub soil_props: SoilProperties,
    /// Hydrostatic initial pressure from the height of the free surface (m).
    pub depth_based_pressure: bool,
    pub zero_height: Option<f64>,
    /// Initial particle velocity (m/s).
    pub initial_velocity: Option<Vec3>,
    pub wave_tank: Option<WaveTank>,
    pub fluid_domain: Option<Domain>,
    pub container: Option<Domain>,
    pub computational_domain: Option<ComputationalDomain>,
    /// End time (s, negative for none), gravity (m/s²) and frame acceleration.
    pub end_time: f64,
    pub gravity: Vec3,
    pub frame_acceleration: Option<FrameAcceleration>,
    /// Integration step (s).
    pub time_step: f64,
    pub sph: SphParameters,
    pub output: OutputSettings,
    /// Common visualization settings. `render` is false: the C++ renders the fluid only
    /// through VSG.
    pub visual: VisualSettings,
    pub sph_visual: SphVisual,
    /// Keys that the compiled C++ does not read (with `compiled_quirks`).
    pub ignored: Vec<String>,
    /// Values that the compiled C++ replaces without a message (with `compiled_quirks`).
    pub notes: Vec<String>,
}

impl Default for SphDescription {
    fn default() -> Self {
        Self {
            name: "model".into(),
            use_degrees: true,
            files: FileHandler::default(),
            model_file: String::new(),
            solver_file: String::new(),
            physics_problem: Problem::Cfd,
            geometry_type: GeometryType::Cartesian,
            fluid_props: FluidProperties::default(),
            soil_props: SoilProperties::default(),
            depth_based_pressure: false,
            zero_height: None,
            initial_velocity: None,
            wave_tank: None,
            fluid_domain: None,
            container: None,
            computational_domain: None,
            end_time: -1.,
            gravity: Vec3::new(0., 0., -9.8),
            frame_acceleration: None,
            time_step: 1e-4,
            sph: SphParameters::default(),
            output: OutputSettings::default(),
            visual: VisualSettings::default(),
            sph_visual: SphVisual::default(),
            ignored: Vec::new(),
            notes: Vec::new(),
        }
    }
}

/// Join a name to the folder of another name, as `GetReferenceDirectory() + "/" + name`.
pub(super) fn sibling(of: &str, name: &str) -> String {
    match of.rfind('/') {
        Some(i) => format!("{}/{name}", &of[..i]),
        None => name.to_owned(),
    }
}

pub(super) fn missing(path: &str) -> YamlError {
    YamlError {
        path: path.into(),
        message: "file not found".into(),
    }
}

/// `ReadWallFlagsCartesian`.
fn box_walls(a: &At) -> Res<i32> {
    let mut code = 0;
    for (key, neg, pos) in [
        ("x", box_side::X_NEG, box_side::X_POS),
        ("y", box_side::Y_NEG, box_side::Y_POS),
        ("z", box_side::Z_NEG, box_side::Z_POS),
    ] {
        code |= pair(&a.must(key)?, neg, pos)?;
    }
    Ok(code)
}

fn pair(a: &At, neg: i32, pos: i32) -> Res<i32> {
    if !a.is_seq() || a.len() != 2 {
        return Err(a.error("expected two flags (negative, positive)"));
    }
    let item = |i| a.at(i).ok_or_else(|| a.error("missing flag"));
    Ok(if item(0)?.bool()? { neg } else { 0 } | if item(1)?.bool()? { pos } else { 0 })
}

/// `ReadWallFlagsCylindrical`. The compiled C++ (ChParserSphYAML.cpp:1009) sets the bits
/// of `BoxSide::Z_NEG` and `BoxSide::Z_POS` for the `z` flags, which `CylSide` does not
/// know, so the bottom and top walls are never built; `quirks` reproduces that.
fn cylinder_walls(a: &At, quirks: bool) -> Res<i32> {
    let (neg, pos) = if quirks {
        (box_side::Z_NEG, box_side::Z_POS)
    } else {
        (cyl_side::Z_NEG, cyl_side::Z_POS)
    };
    Ok(
        pair(&a.must("side")?, cyl_side::SIDE_INT, cyl_side::SIDE_EXT)?
            | pair(&a.must("z")?, neg, pos)?,
    )
}

fn read_domain(a: &At, geometry: GeometryType, quirks: bool) -> Res<Domain> {
    Ok(match geometry {
        GeometryType::Cartesian => Domain::Box(BoxDomain {
            dimensions: read_vec3(&a.must("dimensions")?)?,
            origin: a
                .opt("box_origin")
                .map_or(Ok(Vec3::ZERO), |v| read_vec3(&v))?,
            wall_code: a.opt("box_walls").map_or(Ok(0), |v| box_walls(&v))?,
        }),
        GeometryType::Cylindrical => Domain::Annulus(AnnulusDomain {
            inner_radius: a.must("inner_radius")?.f64()?,
            outer_radius: a.must("outer_radius")?.f64()?,
            height: a.must("height")?.f64()?,
            origin: a
                .opt("cyl_origin")
                .map_or(Ok(Vec3::ZERO), |v| read_vec3(&v))?,
            wall_code: a
                .opt("cyl_walls")
                .map_or(Ok(0), |v| cylinder_walls(&v, quirks))?,
        }),
    })
}

impl SphDescription {
    /// `ChParserSphYAML(file)`: read the simulation `text`, then its model and solver files
    /// through `read`, by the names that it gives (relative to its folder). `label` names
    /// the simulation file in errors and in the folder of the other two.
    pub fn load(
        label: &str,
        text: &str,
        read: &dyn Fn(&str) -> Option<String>,
        options: ReadOptions,
    ) -> Res<Self> {
        let mut d = Self::default();
        let (mut ignored, mut notes) = (Vec::new(), Vec::new());
        let mut doc = Document {
            options,
            ignored: &mut ignored,
            notes: &mut notes,
        };
        doc.read(label, text, |a, _| {
            if a.must("type")?.upper()? != "SPH" {
                return Err(a.error("the file is not of type SPH"));
            }
            d.read_sim_data(a, options)?;
            d.model_file = a.must("model")?.string()?;
            d.solver_file = a.must("solver")?.string()?;
            Ok(())
        })?;
        let model_name = sibling(label, &d.model_file);
        let model = read(&d.model_file).ok_or_else(|| missing(&model_name))?;
        doc.read(&model_name, &model, |a, o| d.read_model(a, o))?;
        let solver_name = sibling(label, &d.solver_file);
        let solver = read(&d.solver_file).ok_or_else(|| missing(&solver_name))?;
        doc.read(&solver_name, &solver, |a, o| {
            if let Some(step) = d.sph.read(a, o)? {
                d.time_step = step;
            }
            Ok(())
        })?;
        d.ignored = ignored;
        d.notes = notes;
        Ok(d)
    }

    /// `ChParserSphYAML::LoadSimData`.
    fn read_sim_data(&mut self, a: &At, options: ReadOptions) -> Res<()> {
        self.sph_visual = SphVisual::new(options);
        if let Some(v) = a.opt("output") {
            self.output = OutputSettings::read(&v)?;
        }
        if let Some(v) = a.opt("visualization") {
            self.visual = VisualSettings::read(&v)?;
            self.sph_visual = SphVisual::read(&v, options)?;
        }
        self.visual.render = false;
        if let Some(sim) = a.opt("simulation") {
            if let Some(v) = sim.opt("end_time") {
                self.end_time = v.f64()?;
            }
            if let Some(v) = sim.opt("gravity") {
                self.gravity = read_vec3(&v)?;
            }
            self.frame_acceleration = read_frame_acceleration(&sim)?;
        }
        Ok(())
    }

    /// `ChParserSphYAML::LoadModelData`.
    fn read_model(&mut self, yaml: &At, options: ReadOptions) -> Res<()> {
        let quirks = options.compiled_quirks;
        let model = yaml.must("model")?;
        self.physics_problem = choice(
            &model.must("physics_problem")?,
            options,
            &PROBLEMS,
            Problem::Cfd,
        )?;
        self.geometry_type = choice(
            &model.must("geometry_type")?,
            options,
            &GEOMETRIES,
            GeometryType::Cartesian,
        )?;
        if let Some(v) = model.opt("name") {
            self.name = v.string()?;
        }
        if let Some(v) = model.opt("angle_degrees") {
            self.use_degrees = v.bool()?;
        }
        self.files = FileHandler::read(&model)?;
        if let Some(a) = model.opt("fluid_properties") {
            let p = &mut self.fluid_props;
            for (key, slot) in [
                ("density", &mut p.density),
                ("viscosity", &mut p.viscosity),
                ("characteristic_length", &mut p.char_length),
            ] {
                if let Some(v) = a.opt(key) {
                    *slot = non_negative(&v, options)?;
                }
            }
        }
        if let Some(a) = model.opt("soil_properties") {
            self.soil_props.read(&a, options)?;
        }
        if let Some(a) = model.opt("initial_states") {
            if let Some(v) = a.opt("depth_based_pressure") {
                self.depth_based_pressure = v.bool()?;
            }
            if let Some(v) = a.opt("zero_height") {
                self.zero_height = Some(v.f64()?);
            }
            if let Some(v) = a.opt("initial_velocity") {
                self.initial_velocity = Some(read_vec3(&v)?);
            }
        }
        if let Some(a) = model.opt("wave_tank") {
            if self.physics_problem != Problem::Cfd {
                return Err(a.error("a wave tank needs a CFD problem"));
            }
            if self.geometry_type != GeometryType::Cartesian {
                return Err(a.error("a wave tank needs CARTESIAN geometry"));
            }
            let kind = a.must("type")?;
            let dimensions = read_vec3(&a.must("tank_dimensions")?)?;
            let depth = non_negative(&a.must("water_depth")?, options)?;
            let actuation = a.must("actuation_function")?;
            let mut tank = WaveTank {
                kind: choice(&kind, options, &WAVEMAKERS, Wavemaker::Piston)?,
                dimensions,
                origin: Vec3::ZERO,
                depth,
                end_wall: true,
                profile: None,
                actuation: FunctionSpec::Constant(0.),
                actuation_delay: 0.,
            };
            if let Some(v) = a.opt("tank_origin") {
                tank.origin = read_vec3(&v)?;
            }
            if let Some(v) = a.opt("end_wall") {
                tank.end_wall = v.bool()?;
            }
            if let Some(v) = a.opt("profile") {
                if !v.is_seq() {
                    return Err(v.error("the profile must be a sequence"));
                }
                if v.len() > MAX_PROFILE_POINTS {
                    return Err(v.error(format!("more than {MAX_PROFILE_POINTS} points")));
                }
                // ChFunctionInterp::AddPoint keeps the points sorted and throws for a
                // repeated abscissa, as read_points does.
                tank.profile = Some(read_points(&v, "profile")?);
            }
            tank.actuation = read_function(&actuation, self.use_degrees)?;
            if let Some(v) = actuation.opt("delay") {
                tank.actuation_delay = v.f64()?;
            }
            self.wave_tank = Some(tank);
            for key in ["fluid_domain", "container", "computational_domain"] {
                unread_by_cpp(&model, key, "with a wave tank");
            }
            return Ok(());
        }
        let geometry = self.geometry_type;
        let fluid = read_domain(&model.must("fluid_domain")?, geometry, quirks)?;
        self.fluid_domain = Some(fluid);
        if let Some(a) = model.opt("container") {
            if fluid.wall_code() != 0 {
                return Err(a.error("a container cannot be added to a fluid domain with walls"));
            }
            self.container = Some(read_domain(&a, geometry, quirks)?);
        }
        if let Some(a) = model.opt("computational_domain") {
            let mut c = ComputationalDomain {
                min: read_vec3(&a.must("aabb_min")?)?,
                max: read_vec3(&a.must("aabb_max")?)?,
                bc: [BcType::None; 3],
            };
            for (i, (key, neg, pos)) in [
                ("x_bc_type", box_side::X_NEG, box_side::X_POS),
                ("y_bc_type", box_side::Y_NEG, box_side::Y_POS),
                ("z_bc_type", box_side::Z_NEG, box_side::Z_POS),
            ]
            .into_iter()
            .enumerate()
            {
                if let Some(v) = a.opt(key) {
                    let bc = choice(&v, options, &BC_TYPES, BcType::None)?;
                    if bc != BcType::None
                        && geometry == GeometryType::Cartesian
                        && fluid.wall_code() & (neg | pos) != 0
                    {
                        return Err(v.error("a boundary condition on an axis with fluid walls"));
                    }
                    c.bc[i] = bc;
                }
            }
            self.computational_domain = Some(c);
        }
        Ok(())
    }

    /// The values as `path,value` rows, in the layout of the C++ reference table.
    pub fn rows(&self, out: &mut Rows, path: &str) {
        out.text(&format!("{path}.name"), &self.name);
        out.flag(&format!("{path}.use_degrees"), self.use_degrees);
        self.files.rows(&format!("{path}.files"), out);
        out.text(
            &format!("{path}.physics_problem"),
            name_of(&PROBLEMS, self.physics_problem),
        );
        out.text(
            &format!("{path}.geometry_type"),
            name_of(&GEOMETRIES, self.geometry_type),
        );
        let f = &self.fluid_props;
        out.num(&format!("{path}.fluid.density"), f.density);
        out.num(&format!("{path}.fluid.viscosity"), f.viscosity);
        out.num(&format!("{path}.fluid.char_length"), f.char_length);
        self.soil_props.rows(&format!("{path}.soil"), out);
        out.flag(
            &format!("{path}.depth_based_pressure"),
            self.depth_based_pressure,
        );
        out.num(
            &format!("{path}.zero_height"),
            self.zero_height.unwrap_or(f64::NAN),
        );
        out.flag(
            &format!("{path}.initial_velocity"),
            self.initial_velocity.is_some(),
        );
        out.vec3(
            &format!("{path}.velocity"),
            self.initial_velocity.unwrap_or(Vec3::ZERO),
        );
        out.flag(&format!("{path}.has_wavetank"), self.wave_tank.is_some());
        if let Some(w) = &self.wave_tank {
            let p = format!("{path}.wavetank");
            out.text(&format!("{p}.type"), name_of(&WAVEMAKERS, w.kind));
            out.vec3(&format!("{p}.dimensions"), w.dimensions);
            out.vec3(&format!("{p}.origin"), w.origin);
            out.num(&format!("{p}.depth"), w.depth);
            out.flag(&format!("{p}.end_wall"), w.end_wall);
            out.flag(&format!("{p}.has_profile"), w.profile.is_some());
            if let Some(points) = &w.profile {
                out.pairs(&format!("{p}.profile"), points);
            }
            w.actuation.rows(&format!("{p}.actuation"), out);
            out.num(&format!("{p}.actuation_delay"), w.actuation_delay);
        }
        for (key, d) in [
            ("fluid_domain", &self.fluid_domain),
            ("container", &self.container),
        ] {
            out.flag(&format!("{path}.has_{key}"), d.is_some());
            if let Some(d) = d {
                d.rows(&format!("{path}.{key}"), out);
            }
        }
        out.flag(
            &format!("{path}.has_computational_domain"),
            self.computational_domain.is_some(),
        );
        if let Some(c) = &self.computational_domain {
            let p = format!("{path}.computational_domain");
            out.vec3(&format!("{p}.min"), c.min);
            out.vec3(&format!("{p}.max"), c.max);
            for (axis, bc) in ["x", "y", "z"].iter().zip(c.bc) {
                out.text(&format!("{p}.bc.{axis}"), name_of(&BC_TYPES, bc));
            }
        }
        out.num(&format!("{path}.sim.end_time"), self.end_time);
        out.vec3(&format!("{path}.sim.gravity"), self.gravity);
        out.num(&format!("{path}.sim.time_step"), self.time_step);
        out.flag(
            &format!("{path}.sim.has_frame_acceleration"),
            self.frame_acceleration.is_some(),
        );
        if let Some(f) = &self.frame_acceleration {
            out.vec3(
                &format!("{path}.sim.frame_acceleration.direction"),
                f.direction,
            );
            f.function
                .rows(&format!("{path}.sim.frame_acceleration.function"), out);
        }
        self.sph.rows(&format!("{path}.sph"), out);
        self.visual.rows(&format!("{path}.visual"), out);
        self.output.rows(&format!("{path}.output"), out);
        self.sph_visual.rows(&format!("{path}.sph_visual"), out);
    }
}
