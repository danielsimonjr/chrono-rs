//! `ParseJSON` of chrono_dem/utils/ChDemJsonParser.h: the simulation
//! settings of the DEM demos (`data/dem/*.json`) into
//! `ChDemSimulationParameters`.
//!
//! A member is read only when it has the type that the C++ tests: a number
//! (`IsNumber`), an integer of 32 bits (`IsInt`) or a string. A member of
//! another type is skipped, as there. Numbers of `float` members are rounded
//! to single precision. An unknown name of an enumeration rejects the file.
//! The C++ has then already written the members before it; here a rejected
//! file leaves the parameters unchanged. A duplicate key, which rapidjson
//! resolves to its first value, is a syntax error, as for every JSON reader
//! of the crate.
use super::integration::Integrator;
use crate::json::Value;

/// The text that `ShowJSONUsage` prints: the members that [parse_json] reads.
pub const JSON_USAGE: &str = "\
JSON fields:
sphere_radius
sphere_density
box_X
box_Y
box_Z
time_integrator (forward_euler|chung|centered_difference|extended_taylor)
step_size
time_end
grav_X
grav_Y
grav_Z
normalStiffS2S
normalStiffS2W
normalStiffS2M
normalDampS2S
normalDampS2W
normalDampS2M
tangentStiffS2S
tangentStiffS2W
tangentStiffS2M
tangentDampS2S
tangentDampS2W
tangentDampS2M
friction_mode (frictionless|single_step|multi_step)
static_friction_coeffS2S
static_friction_coeffS2W
static_friction_coeffS2M
rolling_mode (no_resistance|schwartz)
rolling_friction_coeffS2S
rolling_friction_coeffS2W
rolling_friction_coeffS2M
cohesion_ratio
adhesion_ratio_s2w
adhesion_ratio_s2m
verbose
psi_T
psi_L
output_dir
checkpoint_file
write_mode (csv|binary|hdf5|none)
";

/// `CHDEM_FRICTION_MODE`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FrictionMode {
    #[default]
    Frictionless,
    SingleStep,
    MultiStep,
}

/// `CHDEM_ROLLING_MODE`. The parser does not name `ELASTIC_PLASTIC`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RollingMode {
    #[default]
    NoResistance,
    Schwartz,
}

/// `CHDEM_RUN_MODE`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RunMode {
    #[default]
    Frictionless,
    OneStep,
    MultiStep,
}

/// `CHDEM_OUTPUT_MODE`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum OutputMode {
    #[default]
    Csv,
    Binary,
    Hdf5,
    None,
}

/// `ChDemSimulationParameters`, in the units of the file (the demos use cm,
/// g and s). The C++ structure has no initial values; the default is the
/// value-initialized structure: zero, the first enumerator of each
/// enumeration (`FORWARD_EULER` for the integrator) and empty paths.
#[derive(Clone, Debug, PartialEq)]
pub struct SimulationParameters {
    pub sphere_radius: f32,
    pub sphere_density: f32,
    pub box_x: f32,
    pub box_y: f32,
    pub box_z: f32,
    pub time_integrator: Integrator,
    pub step_size: f32,
    pub time_end: f32,
    pub gravity: [f32; 3],
    /// Sphere-sphere, sphere-wall and sphere-mesh values of each coefficient.
    pub normal_stiffness: [f64; 3],
    pub normal_damping: [f64; 3],
    pub tangent_damping: [f64; 3],
    pub tangent_stiffness: [f64; 3],
    pub friction_mode: FrictionMode,
    pub static_friction: [f32; 3],
    pub rolling_mode: RollingMode,
    pub rolling_friction: [f32; 3],
    pub cohesion_ratio: f32,
    pub adhesion_ratio_s2w: f32,
    pub adhesion_ratio_s2m: f32,
    /// `CHDEM_VERBOSITY`, any integer as the C++ casts it.
    pub verbose: i32,
    pub run_mode: RunMode,
    pub psi_t: u32,
    pub psi_l: u32,
    pub psi_r: f32,
    pub output_dir: String,
    pub checkpoint_file: String,
    pub write_mode: OutputMode,
}

impl Default for SimulationParameters {
    fn default() -> Self {
        Self {
            sphere_radius: 0.,
            sphere_density: 0.,
            box_x: 0.,
            box_y: 0.,
            box_z: 0.,
            time_integrator: Integrator::ForwardEuler,
            step_size: 0.,
            time_end: 0.,
            gravity: [0.; 3],
            normal_stiffness: [0.; 3],
            normal_damping: [0.; 3],
            tangent_damping: [0.; 3],
            tangent_stiffness: [0.; 3],
            friction_mode: FrictionMode::default(),
            static_friction: [0.; 3],
            rolling_mode: RollingMode::default(),
            rolling_friction: [0.; 3],
            cohesion_ratio: 0.,
            adhesion_ratio_s2w: 0.,
            adhesion_ratio_s2m: 0.,
            verbose: 0,
            run_mode: RunMode::default(),
            psi_t: 0,
            psi_l: 0,
            psi_r: 0.,
            output_dir: String::new(),
            checkpoint_file: String::new(),
            write_mode: OutputMode::default(),
        }
    }
}

impl SimulationParameters {
    /// Values in the order of the members of the C++ structure, with each
    /// enumeration as its C++ value and each path as its length in bytes.
    pub fn values(&self) -> Vec<f64> {
        let integrator = match self.time_integrator {
            Integrator::ForwardEuler => 0.,
            Integrator::Chung => 1.,
            Integrator::CenteredDifference => 2.,
            Integrator::ExtendedTaylor => 3.,
        };
        let f = f64::from;
        let mut v = vec![
            f(self.sphere_radius),
            f(self.sphere_density),
            f(self.box_x),
            f(self.box_y),
            f(self.box_z),
            integrator,
            f(self.step_size),
            f(self.time_end),
        ];
        v.extend(self.gravity.map(f));
        for c in [
            self.normal_stiffness,
            self.normal_damping,
            self.tangent_damping,
            self.tangent_stiffness,
        ] {
            v.extend(c);
        }
        v.push(self.friction_mode as u8 as f64);
        v.extend(self.static_friction.map(f));
        v.push(self.rolling_mode as u8 as f64);
        v.extend(self.rolling_friction.map(f));
        v.extend([
            f(self.cohesion_ratio),
            f(self.adhesion_ratio_s2w),
            f(self.adhesion_ratio_s2m),
            f64::from(self.verbose),
            self.run_mode as u8 as f64,
            f64::from(self.psi_t),
            f64::from(self.psi_l),
            f(self.psi_r),
            self.output_dir.len() as f64,
            self.checkpoint_file.len() as f64,
            self.write_mode as u8 as f64,
        ]);
        v
    }
}

/// Why a settings file was rejected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ParseError {
    /// Not a JSON object, or longer than [MAX_TEXT].
    Syntax,
    /// The member with an unknown name, or a negative `psi_T` or `psi_L`.
    Invalid(&'static str),
}

/// Longest settings file, in bytes.
pub const MAX_TEXT: usize = 1 << 20;

/// `ParseJSON(json_file, params)` on the text of the file. Comments are
/// allowed (`kParseCommentsFlag`). A negative `psi_T` or `psi_L`, which the
/// C++ wraps into an unsigned value above 2^31 (ChDemJsonParser.h:319, 323),
/// is rejected; [parse_json_with] with `compiled_quirks` gives the wrapped
/// value.
pub fn parse_json(text: &str, params: &mut SimulationParameters) -> Result<(), ParseError> {
    parse_json_with(text, params, false)
}

/// [parse_json], with the psi factors of the C++ when `compiled_quirks` is
/// true: a negative `psi_T` or `psi_L` becomes `2^32 + value`.
pub fn parse_json_with(
    text: &str,
    params: &mut SimulationParameters,
    compiled_quirks: bool,
) -> Result<(), ParseError> {
    if text.len() > MAX_TEXT {
        return Err(ParseError::Syntax);
    }
    let doc = Value::parse_with_comments(text).ok_or(ParseError::Syntax)?;
    if !matches!(doc, Value::Object(_)) {
        return Err(ParseError::Syntax);
    }
    let mut p = params.clone();
    let number = |key: &str| doc.get(key).and_then(Value::as_f64);
    let single = |key, out: &mut f32| {
        if let Some(v) = number(key) {
            *out = v as f32;
        }
    };
    // `IsInt`: an integer that fits 32 bits.
    let int = |key| match doc.get(key) {
        Some(Value::Int(i)) => i32::try_from(*i).ok(),
        _ => None,
    };
    let text_of = |key| doc.get(key).and_then(Value::as_str);
    let choose = |key: &'static str, names: &[&str]| -> Result<Option<usize>, ParseError> {
        match text_of(key) {
            None => Ok(None),
            Some(t) => names
                .iter()
                .position(|&n| n == t)
                .map(Some)
                .ok_or(ParseError::Invalid(key)),
        }
    };
    single("sphere_radius", &mut p.sphere_radius);
    single("sphere_density", &mut p.sphere_density);
    single("box_X", &mut p.box_x);
    single("box_Y", &mut p.box_y);
    single("box_Z", &mut p.box_z);
    let integrators = [
        "forward_euler",
        "chung",
        "centered_difference",
        "extended_taylor",
    ];
    if let Some(i) = choose("time_integrator", &integrators)? {
        p.time_integrator = [
            Integrator::ForwardEuler,
            Integrator::Chung,
            Integrator::CenteredDifference,
            Integrator::ExtendedTaylor,
        ][i];
    }
    single("time_end", &mut p.time_end);
    for (k, key) in ["grav_X", "grav_Y", "grav_Z"].into_iter().enumerate() {
        single(key, &mut p.gravity[k]);
    }
    let walls = ["S2S", "S2W", "S2M"];
    for (name, out) in [
        ("normalStiff", &mut p.normal_stiffness),
        ("normalDamp", &mut p.normal_damping),
        ("tangentStiff", &mut p.tangent_stiffness),
        ("tangentDamp", &mut p.tangent_damping),
    ] {
        for (k, wall) in walls.iter().enumerate() {
            if let Some(v) = number(&format!("{name}{wall}")) {
                out[k] = v;
            }
        }
    }
    let frictions = ["frictionless", "single_step", "multi_step"];
    if let Some(i) = choose("friction_mode", &frictions)? {
        p.friction_mode = [
            FrictionMode::Frictionless,
            FrictionMode::SingleStep,
            FrictionMode::MultiStep,
        ][i];
    }
    for (k, wall) in walls.iter().enumerate() {
        if let Some(v) = number(&format!("static_friction_coeff{wall}")) {
            p.static_friction[k] = v as f32;
        }
    }
    if let Some(i) = choose("rolling_mode", &["no_resistance", "schwartz"])? {
        p.rolling_mode = [RollingMode::NoResistance, RollingMode::Schwartz][i];
    }
    for (k, wall) in walls.iter().enumerate() {
        if let Some(v) = number(&format!("rolling_friction_coeff{wall}")) {
            p.rolling_friction[k] = v as f32;
        }
    }
    single("cohesion_ratio", &mut p.cohesion_ratio);
    single("adhesion_ratio_s2w", &mut p.adhesion_ratio_s2w);
    single("adhesion_ratio_s2m", &mut p.adhesion_ratio_s2m);
    if let Some(v) = int("verbose") {
        p.verbose = v;
    }
    for (key, out) in [("psi_T", &mut p.psi_t), ("psi_L", &mut p.psi_l)] {
        if let Some(v) = int(key) {
            *out = if compiled_quirks {
                v as u32
            } else {
                u32::try_from(v).map_err(|_| ParseError::Invalid(key))?
            };
        }
    }
    single("psi_R", &mut p.psi_r);
    if let Some(i) = choose("run_mode", &["frictionless", "one_step", "multi_step"])? {
        p.run_mode = [RunMode::Frictionless, RunMode::OneStep, RunMode::MultiStep][i];
    }
    if let Some(t) = text_of("output_dir") {
        p.output_dir = t.to_string();
    }
    if let Some(t) = text_of("checkpoint_file") {
        p.checkpoint_file = t.to_string();
    }
    if let Some(i) = choose("write_mode", &["binary", "csv", "hdf5", "none"])? {
        p.write_mode = [
            OutputMode::Binary,
            OutputMode::Csv,
            OutputMode::Hdf5,
            OutputMode::None,
        ][i];
    }
    single("step_size", &mut p.step_size);
    *params = p;
    Ok(())
}
