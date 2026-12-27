//! FMI 2.0 and 3.0 model descriptions as fmu-forge writes and reads them for
//! Chrono::FMI (`ChFmuForgeExport.h` and `ChFmuForgeImport.h` of
//! `src/chrono_fmi/fmi2` and `src/chrono_fmi/fmi3`).
//!
//! [Exporter] is `FmuComponentBase` with the Chrono additions of
//! `FmuChronoComponentBase`: the attribute rules of the `FmuVariable` constructor,
//! value references, unit registration, the vector, quaternion, coordinate system
//! and moving-frame families, state derivatives, dependencies and the
//! `modelDescription.xml` writer. [Description::parse] is the reader of `FmuUnit`
//! with the family accessors of `FmuChronoUnit`.
//!
//! Chrono uses no FMI 3 clocks, arrays or binary variables in its components;
//! the reader keeps array dimensions and the clock type only as declared text and
//! the exporter refuses them. Units of time are seconds throughout.

pub mod external;
mod family;
pub mod vdp;
pub mod winch;
mod write;

pub use family::{Family, FamilyKind};

use std::collections::BTreeMap;

/// The FMI standard of a description.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Version {
    Fmi2,
    Fmi3,
}

/// `FmuVariable::Type` of FMI 3, in its enumeration order, which is the order of
/// the variable set. FMI 2 uses `Float64` as Real, `Int32` as Integer, `Boolean`
/// and `String` only, in the FMI 2 order Real, Integer, Boolean, String.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Type {
    Float32,
    Float64,
    Int8,
    UInt8,
    Int16,
    UInt16,
    Int32,
    UInt32,
    Int64,
    UInt64,
    Boolean,
    String,
    Binary,
}

impl Type {
    const FMI3: [(&'static str, Type); 13] = [
        ("Float32", Type::Float32),
        ("Float64", Type::Float64),
        ("Int8", Type::Int8),
        ("UInt8", Type::UInt8),
        ("Int16", Type::Int16),
        ("UInt16", Type::UInt16),
        ("Int32", Type::Int32),
        ("UInt32", Type::UInt32),
        ("Int64", Type::Int64),
        ("UInt64", Type::UInt64),
        ("Boolean", Type::Boolean),
        ("String", Type::String),
        ("Binary", Type::Binary),
    ];
    const FMI2: [(&'static str, Type); 4] = [
        ("Real", Type::Float64),
        ("Integer", Type::Int32),
        ("Boolean", Type::Boolean),
        ("String", Type::String),
    ];

    /// Element name in a description of `version`; `None` for a type the
    /// version lacks.
    pub fn name(self, version: Version) -> Option<&'static str> {
        let table: &[(&str, Type)] = match version {
            Version::Fmi2 => &Self::FMI2,
            Version::Fmi3 => &Self::FMI3,
        };
        table.iter().find(|(_, t)| *t == self).map(|(n, _)| *n)
    }

    pub fn parse(version: Version, name: &str) -> Option<Self> {
        let table: &[(&str, Type)] = match version {
            Version::Fmi2 => &Self::FMI2,
            Version::Fmi3 => &Self::FMI3,
        };
        table.iter().find(|(n, _)| *n == name).map(|(_, t)| *t)
    }

    /// Order of the variable set: the position in the version's type table.
    fn rank(self, version: Version) -> usize {
        match version {
            Version::Fmi2 => Self::FMI2.iter().position(|(_, t)| *t == self).unwrap_or(4),
            Version::Fmi3 => self as usize,
        }
    }

    fn is_float(self) -> bool {
        matches!(self, Type::Float32 | Type::Float64)
    }
}

/// `FmuVariable::CausalityType`. `StructuralParameter` exists in FMI 3 only.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Causality {
    StructuralParameter,
    Parameter,
    CalculatedParameter,
    Input,
    Output,
    Local,
    Independent,
}

/// `FmuVariable::VariabilityType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Variability {
    Constant,
    Fixed,
    Tunable,
    Discrete,
    Continuous,
}

/// `FmuVariable::InitialType` after the constructor resolved it; `None` writes
/// no attribute.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Initial {
    None,
    Exact,
    Approx,
    Calculated,
}

macro_rules! names {
    ($ty:ty, $($v:ident = $s:literal),+) => {
        impl $ty {
            pub fn name(self) -> &'static str {
                match self { $(Self::$v => $s),+ }
            }
            pub fn parse(text: &str) -> Option<Self> {
                match text { $($s => Some(Self::$v),)+ _ => None }
            }
        }
    };
}
names!(
    Causality,
    StructuralParameter = "structuralParameter",
    Parameter = "parameter",
    CalculatedParameter = "calculatedParameter",
    Input = "input",
    Output = "output",
    Local = "local",
    Independent = "independent"
);
names!(
    Variability,
    Constant = "constant",
    Fixed = "fixed",
    Tunable = "tunable",
    Discrete = "discrete",
    Continuous = "continuous"
);
names!(
    Initial,
    None = "none",
    Exact = "exact",
    Approx = "approx",
    Calculated = "calculated"
);

/// `FmuMachineState` of the two standards, for [Variable::is_set_allowed].
/// `AnySettable` is the FMI 2 query state; the last four are FMI 3 states.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MachineState {
    Instantiated,
    InitializationMode,
    StepCompleted,
    EventMode,
    ContinuousTimeMode,
    Terminated,
    AnySettable,
    IntermediateUpdate,
    Configuration,
    Reconfiguration,
    ClockActivation,
}

/// A start value: the current value of the bound variable at export.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Real(f64),
    Integer(i64),
    Boolean(bool),
    Text(String),
}

/// One `ScalarVariable` (FMI 2) or typed variable (FMI 3).
#[derive(Clone, Debug, PartialEq)]
pub struct Variable {
    pub name: String,
    pub value_reference: u32,
    pub ty: Type,
    pub causality: Causality,
    pub variability: Variability,
    pub initial: Initial,
    /// Unit name; "1" is dimensionless.
    pub unit: String,
    pub description: String,
    /// Start value text as written.
    pub start: Option<String>,
    /// FMI 2: one-based index of the state; FMI 3: value reference of the state.
    pub derivative: Option<u32>,
}

/// Resolve `initial` as the `FmuVariable` constructor does and apply its checks.
/// `initial = None` is FMI 3 `automatic` or the FMI 2 default `none`. The error
/// is the C++ message.
pub fn resolve_initial(
    version: Version,
    name: &str,
    ty: Type,
    causality: Causality,
    variability: Variability,
    initial: Option<Initial>,
) -> Result<Initial, String> {
    use Causality as C;
    use Variability as V;
    let input = causality == C::Input;
    let output = causality == C::Output;
    let local = causality == C::Local;
    let parameter = causality == C::Parameter;
    let structural = causality == C::StructuralParameter;
    let calculated = causality == C::CalculatedParameter;
    let constant = variability == V::Constant;
    let fixed_or_tunable = matches!(variability, V::Fixed | V::Tunable);
    let changing = matches!(variability, V::Discrete | V::Continuous);
    if version == Version::Fmi2 {
        if structural || ty.name(version).is_none() {
            return Err(format!("variable '{name}': not an FMI 2.0 attribute"));
        }
        let mut init = initial.unwrap_or(Initial::None);
        if (constant && (output || local)) || (fixed_or_tunable && parameter) {
            if init == Initial::None {
                init = Initial::Exact;
            } else if init != Initial::Exact {
                return Err("initial not set properly.".into());
            }
        } else if fixed_or_tunable && (calculated || local) {
            if init == Initial::None {
                init = Initial::Calculated;
            } else if !matches!(init, Initial::Approx | Initial::Calculated) {
                return Err("initial not set properly.".into());
            }
        } else if changing && (output || local) && init == Initial::None {
            init = Initial::Calculated;
        }
        if variability == V::Continuous && ty != Type::Float64 {
            return Err("Only a variable of type = 'Real' can be 'continuous'.".into());
        }
        if causality == C::Independent && init != Initial::None {
            return Err("If causality = 'independent', it is neither allowed to define a value for initial nor a value for start.".into());
        }
        if input && init != Initial::None {
            return Err("If causality = 'input', it is not allowed to define a value for initial and a value for start must be defined.".into());
        }
        check_common(name, causality, variability, version)?;
        return Ok(init);
    }
    // `None` is `automatic`; `Some(Initial::None)` is an explicit `none`, which only
    // the last branch accepts.
    let init = initial;
    let improper = || format!("'initial' attribute for variable '{name}' not set properly.");
    let resolved = if (constant && (output || local))
        || (fixed_or_tunable && (structural || parameter))
        || (changing && input)
    {
        match init {
            None | Some(Initial::Exact) => Initial::Exact,
            _ => return Err(improper()),
        }
    } else if fixed_or_tunable && (calculated || local) {
        match init {
            None => Initial::Calculated,
            Some(i @ (Initial::Approx | Initial::Calculated)) => i,
            _ => return Err(improper()),
        }
    } else if changing && (output || local) {
        match init {
            None => Initial::Calculated,
            Some(Initial::None) => return Err(improper()),
            Some(i) => i,
        }
    } else if matches!(init, None | Some(Initial::None)) {
        Initial::None
    } else {
        return Err(format!(
            "'initial' attribute for variable '{name}' can be set to 'automatic' or 'none' only."
        ));
    };
    if variability == V::Continuous && !ty.is_float() {
        return Err(format!(
            "Variable '{name}': only variables of type <Float32> or <Float64> may be continuous."
        ));
    }
    check_common(name, causality, variability, version)?;
    Ok(resolved)
}

/// Tables 18 and 19 of FMI 3 (and the same rules of FMI 2).
fn check_common(
    name: &str,
    causality: Causality,
    variability: Variability,
    version: Version,
) -> Result<(), String> {
    use Causality as C;
    use Variability as V;
    let parameters = matches!(
        causality,
        C::StructuralParameter | C::Parameter | C::CalculatedParameter
    );
    let fmi3 = version == Version::Fmi3;
    let msg = |text: &str| {
        if fmi3 {
            format!("Variable '{name}': {text}")
        } else {
            text.to_owned()
        }
    };
    if variability == V::Constant && (parameters || causality == C::Input) {
        return Err(msg("constants always have their value already set, thus their causality can be only 'output' or 'local'"));
    }
    if matches!(variability, V::Discrete | V::Continuous) && parameters {
        return Err(msg(
            "parameters and calculatedParameters cannot be discrete nor continuous",
        ));
    }
    if causality == C::Independent && variability != V::Continuous {
        return Err(msg(
            "for an 'independent' variable only variability = 'continuous' makes sense.",
        ));
    }
    if causality == C::Input && matches!(variability, V::Fixed | V::Tunable) {
        return Err(msg(
            "a fixed or tunable 'input' has the properties of a fixed or tunable parameter",
        ));
    }
    Ok(())
}

impl Variable {
    /// `FmuVariable::IsSetAllowed` of the variable's standard.
    pub fn is_set_allowed(&self, version: Version, state: MachineState) -> bool {
        use Causality as C;
        use MachineState as S;
        use Variability as V;
        let input = self.causality == C::Input;
        let tunable_parameter = self.causality == C::Parameter && self.variability == V::Tunable;
        if version == Version::Fmi2 {
            if self.variability != V::Constant {
                match self.initial {
                    Initial::Approx => return matches!(state, S::Instantiated | S::AnySettable),
                    Initial::Exact => {
                        return matches!(
                            state,
                            S::Instantiated | S::InitializationMode | S::AnySettable
                        )
                    }
                    _ => {}
                }
            }
            return (input || tunable_parameter)
                && matches!(
                    state,
                    S::InitializationMode | S::StepCompleted | S::AnySettable
                );
        }
        let variable = self.variability != V::Constant;
        let structural = self.causality == C::StructuralParameter;
        match state {
            S::Instantiated => variable && matches!(self.initial, Initial::Exact | Initial::Approx),
            S::InitializationMode => variable && self.initial == Initial::Exact,
            S::EventMode | S::StepCompleted => input || tunable_parameter,
            S::ContinuousTimeMode => input && self.variability == V::Continuous,
            S::Configuration => structural && matches!(self.variability, V::Fixed | V::Tunable),
            S::Reconfiguration => structural && self.variability == V::Tunable,
            // A variable is in requiredIntermediateVariables only when a component lists it; Chrono lists none.
            S::IntermediateUpdate | S::Terminated | S::ClockActivation | S::AnySettable => false,
        }
    }
}

/// `UnitDefinition`: exponents of the SI base units and of the radian.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unit {
    /// kg, m, s, A, K, mol, cd, rad.
    pub exponents: [i32; 8],
}

/// The `common_unitdefinitions` of fmu-forge with "1" and "" that every component has.
pub const COMMON_UNITS: [(&str, [i32; 8]); 17] = [
    ("1", [0; 8]),
    ("", [0; 8]),
    ("kg", [1, 0, 0, 0, 0, 0, 0, 0]),
    ("m", [0, 1, 0, 0, 0, 0, 0, 0]),
    ("s", [0, 0, 1, 0, 0, 0, 0, 0]),
    ("A", [0, 0, 0, 1, 0, 0, 0, 0]),
    ("K", [0, 0, 0, 0, 1, 0, 0, 0]),
    ("mol", [0, 0, 0, 0, 0, 1, 0, 0]),
    ("cd", [0, 0, 0, 0, 0, 0, 1, 0]),
    ("rad", [0, 0, 0, 0, 0, 0, 0, 1]),
    ("m/s", [0, 1, -1, 0, 0, 0, 0, 0]),
    ("m/s2", [0, 1, -2, 0, 0, 0, 0, 0]),
    ("rad/s", [0, 0, -1, 0, 0, 0, 0, 1]),
    ("rad/s2", [0, 0, -2, 0, 0, 0, 0, 1]),
    ("N", [1, 1, -2, 0, 0, 0, 0, 0]),
    ("Nm", [1, 2, -2, 0, 0, 0, 0, 0]),
    ("N/m2", [1, -1, -2, 0, 0, 0, 0, 0]),
];

/// Limits of a description, read or built: variables, units, text bytes.
pub const MAX_VARIABLES: usize = 10_000;
pub const MAX_UNITS: usize = 256;
pub const MAX_TEXT: usize = 4 * 1024 * 1024;

/// A complete model description.
#[derive(Clone, Debug, PartialEq)]
pub struct Description {
    pub version: Version,
    pub model_name: String,
    /// FMI 2 `guid` or FMI 3 `instantiationToken`.
    pub token: String,
    pub cosimulation: bool,
    pub model_exchange: bool,
    pub units: BTreeMap<String, Unit>,
    /// In the order of the variable set (type, then value reference).
    pub variables: Vec<Variable>,
    /// FMI 2 indices or FMI 3 value references.
    pub outputs: Vec<u32>,
    /// (derivative, dependencies), sorted by derivative.
    pub derivatives: Vec<(u32, Vec<u32>)>,
    /// (variable, dependencies), sorted by variable.
    pub initial_unknowns: Vec<(u32, Vec<u32>)>,
}

impl Description {
    /// The reference of a variable in the model structure: its one-based index
    /// (FMI 2) or its value reference (FMI 3).
    pub fn reference(&self, name: &str) -> Option<u32> {
        let i = self.variables.iter().position(|v| v.name == name)?;
        Some(match self.version {
            Version::Fmi2 => i as u32 + 1,
            Version::Fmi3 => self.variables[i].value_reference,
        })
    }

    pub fn variable(&self, name: &str) -> Option<&Variable> {
        self.variables.iter().find(|v| v.name == name)
    }

    /// Value references of a family member as `FmuChronoUnit` looks them up:
    /// `GetVecVariable`, `GetQuatVariable`, `GetCoordsysVariable` and
    /// `GetFrameMovingVariable` read these names in this order. `None` if one
    /// is missing or not Real.
    pub fn family_references(&self, kind: FamilyKind, name: &str) -> Option<Vec<u32>> {
        kind.components(name)
            .iter()
            .map(|n| {
                let v = self.variable(n)?;
                (v.ty == Type::Float64).then_some(v.value_reference)
            })
            .collect()
    }

    /// Canonical rows: `model`, then `unit`, `var`, `output`, `derivative` and
    /// `unknown` rows, with fields joined by commas and a field that holds a
    /// comma or a quote quoted as in CSV.
    pub fn rows(&self) -> Vec<Vec<String>> {
        let mut rows = vec![vec![
            "model".to_owned(),
            match self.version {
                Version::Fmi2 => "2.0".to_owned(),
                Version::Fmi3 => "3.0".to_owned(),
            },
            self.model_name.clone(),
            u8::from(self.cosimulation).to_string(),
            u8::from(self.model_exchange).to_string(),
        ]];
        for (name, u) in &self.units {
            let mut row = vec!["unit".to_owned(), name.clone()];
            row.extend(u.exponents.iter().map(i32::to_string));
            rows.push(row);
        }
        for (i, v) in self.variables.iter().enumerate() {
            rows.push(vec![
                "var".to_owned(),
                (i + 1).to_string(),
                v.name.clone(),
                v.value_reference.to_string(),
                v.ty.name(self.version).unwrap_or("Unknown").to_owned(),
                v.causality.name().to_owned(),
                v.variability.name().to_owned(),
                v.initial.name().to_owned(),
                if v.ty.is_float() {
                    v.unit.clone()
                } else {
                    String::new()
                },
                v.start.clone().unwrap_or_default(),
                v.derivative.map(|d| d.to_string()).unwrap_or_default(),
                v.description.clone(),
            ]);
        }
        rows.extend(
            self.outputs
                .iter()
                .map(|o| vec!["output".to_owned(), o.to_string()]),
        );
        let list = |deps: &[u32]| {
            deps.iter()
                .map(u32::to_string)
                .collect::<Vec<_>>()
                .join(" ")
        };
        for (kind, set) in [
            ("derivative", &self.derivatives),
            ("unknown", &self.initial_unknowns),
        ] {
            rows.extend(
                set.iter()
                    .map(|(r, d)| vec![kind.to_owned(), r.to_string(), list(d)]),
            );
        }
        rows
    }

    /// [Description::rows] as CSV text, one line a row.
    pub fn rows_text(&self) -> String {
        let mut out = String::new();
        for row in self.rows() {
            let fields: Vec<String> = row.iter().map(|f| csv_field(f)).collect();
            out.push_str(&fields.join(","));
            out.push('\n');
        }
        out
    }
}

fn csv_field(f: &str) -> String {
    if f.contains([',', '"', '\n']) {
        format!("\"{}\"", f.replace('"', "\"\""))
    } else {
        f.to_owned()
    }
}

#[derive(Clone, Debug)]
struct Entry {
    variable: Variable,
    value: Value,
}

/// `FmuComponentBase` with `FmuChronoComponentBase`: builds the variable set and
/// writes the description. Every failed call leaves the exporter unchanged.
#[derive(Clone, Debug)]
pub struct Exporter {
    version: Version,
    model_identifier: String,
    token: String,
    cosimulation: bool,
    model_exchange: bool,
    entries: Vec<Entry>,
    units: BTreeMap<String, Unit>,
    families: BTreeMap<String, FamilyKind>,
    counters: BTreeMap<Type, u32>,
    derivatives: BTreeMap<String, (String, Vec<String>)>,
    dependencies: BTreeMap<String, Vec<String>>,
    /// Reproduce the FMI 3 `addDerivative` of `ChFmuForgeExport.h`, which
    /// collects the state names with the derivative names and then refuses
    /// every declaration.
    pub compiled_quirks: bool,
}

impl Exporter {
    /// A component with the `time` variable (independent, continuous, s).
    pub fn new(
        version: Version,
        model_identifier: &str,
        token: &str,
        cosimulation: bool,
        model_exchange: bool,
    ) -> Self {
        let mut units = BTreeMap::new();
        for (name, e) in &COMMON_UNITS[..2] {
            units.insert((*name).to_owned(), Unit { exponents: *e });
        }
        let mut exporter = Self {
            version,
            model_identifier: model_identifier.to_owned(),
            token: token.to_owned(),
            cosimulation,
            model_exchange,
            entries: Vec::new(),
            units,
            families: BTreeMap::new(),
            counters: BTreeMap::new(),
            derivatives: BTreeMap::new(),
            dependencies: BTreeMap::new(),
            compiled_quirks: false,
        };
        let added = exporter.add(
            "time",
            Value::Real(0.),
            "s",
            "time",
            Causality::Independent,
            Variability::Continuous,
            None,
        );
        debug_assert!(added.is_ok());
        exporter
    }

    pub fn version(&self) -> Version {
        self.version
    }

    /// The family of each family name (`variables_vec` and its siblings of the C++
    /// class: the names of the vector, quaternion, coordinate-system and moving-frame
    /// variables), which `declare_derivative` and `declare_dependencies` expand.
    pub fn families(&self) -> &BTreeMap<String, FamilyKind> {
        &self.families
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// `AddFmuVariable`. The type follows the value: Real is Float64, Integer
    /// is Int32, Boolean and Text are Boolean and String.
    #[allow(clippy::too_many_arguments)]
    pub fn add(
        &mut self,
        name: &str,
        value: Value,
        unit: &str,
        description: &str,
        causality: Causality,
        variability: Variability,
        initial: Option<Initial>,
    ) -> Result<u32, String> {
        let ty = match value {
            Value::Real(_) => Type::Float64,
            Value::Integer(_) => Type::Int32,
            Value::Boolean(_) => Type::Boolean,
            Value::Text(_) => Type::String,
        };
        if self.entries.len() >= MAX_VARIABLES
            || name.len() + description.len() + unit.len() > MAX_TEXT
        {
            return Err("too many or too long FMU variables".into());
        }
        let unit_def = match self.units.get(unit) {
            Some(u) => *u,
            None => COMMON_UNITS
                .iter()
                .find(|(n, _)| *n == unit)
                .map(|(_, e)| Unit { exponents: *e })
                .ok_or("Variable unit is not registered within this FmuComponentBase. Call 'addUnitDefinition' first.")?,
        };
        if name.is_empty() || self.find(name).is_some() {
            return Err("Cannot add two FMU variables with the same name.".into());
        }
        let initial = resolve_initial(self.version, name, ty, causality, variability, initial)?;
        let counter = match self.version {
            Version::Fmi2 => self.counters.get(&ty).copied().unwrap_or(0) + 1,
            Version::Fmi3 => self.entries.len() as u32,
        };
        // fmu-forge writes a start where one is required: initial exact or
        // approx, or an input.
        let required =
            matches!(initial, Initial::Exact | Initial::Approx) || causality == Causality::Input;
        let start = required.then(|| start_text(self.version, &value));
        self.units.insert(unit.to_owned(), unit_def);
        if self.version == Version::Fmi2 {
            self.counters.insert(ty, counter);
        }
        self.entries.push(Entry {
            variable: Variable {
                name: name.to_owned(),
                value_reference: counter,
                ty,
                causality,
                variability,
                initial,
                unit: unit.to_owned(),
                description: description.to_owned(),
                start,
                derivative: None,
            },
            value,
        });
        Ok(counter)
    }

    fn find(&self, name: &str) -> Option<usize> {
        self.entries.iter().position(|e| e.variable.name == name)
    }

    /// Current value of a variable.
    pub fn value(&self, name: &str) -> Option<&Value> {
        self.find(name).map(|i| &self.entries[i].value)
    }

    /// `addUnitDefinition`: a unit with its exponents (kg, m, s, A, K, mol, cd, rad).
    pub fn add_unit(&mut self, name: &str, exponents: [i32; 8]) -> Result<(), String> {
        if self.units.len() >= MAX_UNITS || name.len() > 64 {
            return Err("too many or too long unit definitions".into());
        }
        self.units.insert(name.to_owned(), Unit { exponents });
        Ok(())
    }

    /// `AddFmuVecVariable`, `AddFmuQuatVariable`, `AddFmuCsysVariable`,
    /// `AddFmuFrameVariable` (a coordinate system) and `AddFmuFrameMovingVariable`:
    /// one Real variable per component, all or none.
    #[allow(clippy::too_many_arguments)]
    pub fn add_family(
        &mut self,
        family: &Family,
        name: &str,
        unit: &str,
        unit_dt: &str,
        description: &str,
        causality: Causality,
        variability: Variability,
        initial: Option<Initial>,
    ) -> Result<(), String> {
        let saved = (
            self.entries.len(),
            self.units.clone(),
            self.counters.clone(),
        );
        let mut result = Ok(());
        for (component, value, unit_kind, text) in family.members(name, description) {
            let unit = match unit_kind {
                0 => unit,
                1 => "1",
                _ => unit_dt,
            };
            // A Chrono family may use the "automatic" initial: FMI 2 has none.
            let init = if self.version == Version::Fmi2 {
                initial.or(Some(Initial::None))
            } else {
                initial
            };
            if let Err(e) = self.add(
                &component,
                Value::Real(value),
                unit,
                &text,
                causality,
                variability,
                init,
            ) {
                result = Err(e);
                break;
            }
        }
        if result.is_err() {
            self.entries.truncate(saved.0);
            self.units = saved.1;
            self.counters = saved.2;
            return result;
        }
        self.families.insert(name.to_owned(), family.kind());
        Ok(())
    }

    fn expand(&self, name: &str, dependency: bool) -> Result<Vec<String>, String> {
        match self.families.get(name) {
            None => Ok(vec![name.to_owned()]),
            Some(kind)
                if dependency || matches!(kind, FamilyKind::Vector | FamilyKind::Quaternion) =>
            {
                Ok(kind.components(name))
            }
            Some(FamilyKind::Coordsys) => Err("Derivative of type ChCoordsys not allowed.".into()),
            Some(_) => Err("Derivative of type ChFrameMoving not allowed.".into()),
        }
    }

    /// `DeclareStateDerivative` with family expansion: the derivative and the
    /// state may be vectors or quaternions of equal size.
    pub fn declare_derivative(
        &mut self,
        derivative: &str,
        state: &str,
        dependencies: &[&str],
    ) -> Result<(), String> {
        let ders = self.expand(derivative, false)?;
        let states = self
            .expand(state, false)
            .map_err(|e| e.replace("Derivative", "State"))?;
        let deps = self.expand_all(dependencies)?;
        if self.compiled_quirks && self.version == Version::Fmi3 {
            // ChFmuForgeExport.h (fmi3) appends the states to the derivative list.
            return Err("Incorrect state derivative declaration (number of derivatives does not match number of states).".into());
        }
        if ders.len() != states.len() {
            return Err("Incorrect state derivative declaration (number of derivatives does not match number of states).".into());
        }
        for (d, s) in ders.iter().zip(&states) {
            if self.find(s).is_none() {
                return Err("No state variable with given name exists.".into());
            }
            if self.find(d).is_none() {
                return Err("No state derivative variable with given name exists.".into());
            }
        }
        for (d, s) in ders.into_iter().zip(states) {
            self.derivatives.entry(d).or_insert((s, deps.clone()));
        }
        Ok(())
    }

    fn expand_all(&self, names: &[&str]) -> Result<Vec<String>, String> {
        let mut out = Vec::new();
        for n in names {
            out.extend(self.expand(n, true)?);
        }
        Ok(out)
    }

    /// `DeclareVariableDependencies` with family expansion; repeated calls append.
    pub fn declare_dependencies(
        &mut self,
        variable: &str,
        dependencies: &[&str],
    ) -> Result<(), String> {
        let vars = self.expand(variable, true)?;
        let deps = self.expand_all(dependencies)?;
        if vars.iter().any(|v| self.find(v).is_none()) {
            return Err("No primary variable with given name exists.".into());
        }
        if deps.iter().any(|d| self.find(d).is_none()) {
            return Err("No dependency variable with given name exists.".into());
        }
        if deps.len().saturating_mul(vars.len()) > MAX_VARIABLES * 16 {
            return Err("too many dependencies".into());
        }
        for v in vars {
            self.dependencies
                .entry(v)
                .or_default()
                .extend(deps.iter().cloned());
        }
        Ok(())
    }

    /// Set a variable's current value; the start written at export follows it.
    /// Refuses a value of another type.
    pub fn set_value(&mut self, name: &str, value: Value) -> Result<(), String> {
        let i = self.find(name).ok_or("unknown FMU variable")?;
        let entry = &mut self.entries[i];
        if std::mem::discriminant(&entry.value) != std::mem::discriminant(&value) {
            return Err("FMU variable type mismatch".into());
        }
        if entry.variable.start.is_some() {
            entry.variable.start = Some(start_text(self.version, &value));
        }
        entry.value = value;
        Ok(())
    }

    /// The description that `ExportModelDescription` writes, after its checks of
    /// the dependencies of outputs and calculated parameters.
    pub fn description(&self) -> Result<Description, String> {
        let mut order: Vec<usize> = (0..self.entries.len()).collect();
        let key = |i: &usize| {
            let v = &self.entries[*i].variable;
            (v.ty.rank(self.version), v.value_reference)
        };
        order.sort_by_key(key);
        let mut variables: Vec<Variable> = order
            .iter()
            .map(|&i| self.entries[i].variable.clone())
            .collect();
        let table: BTreeMap<String, u32> = variables
            .iter()
            .enumerate()
            .map(|(i, v)| {
                let r = match self.version {
                    Version::Fmi2 => i as u32 + 1,
                    Version::Fmi3 => v.value_reference,
                };
                (v.name.clone(), r)
            })
            .collect();
        let reference = |name: &str| table.get(name).copied().unwrap_or(0);
        for v in &variables {
            if self.dependencies.contains_key(&v.name) {
                continue;
            }
            if v.causality == Causality::Output
                && matches!(v.initial, Initial::Approx | Initial::Calculated)
            {
                return Err(format!("Dependencies required for an 'output' variable with initial='approx' or 'calculated' ({}).", v.name));
            }
            if v.causality == Causality::CalculatedParameter {
                return Err(format!(
                    "Dependencies required for a 'calculatedParameter' variable ({}).",
                    v.name
                ));
            }
        }
        let refs: Vec<Option<u32>> = variables
            .iter()
            .map(|v| self.derivatives.get(&v.name).map(|(s, _)| reference(s)))
            .collect();
        for (v, r) in variables.iter_mut().zip(refs) {
            v.derivative = r;
        }
        let outputs = (0..variables.len())
            .filter(|&i| variables[i].causality == Causality::Output)
            .map(|i| reference(&variables[i].name))
            .collect();
        let deps = |list: &[String]| list.iter().map(|d| reference(d)).collect::<Vec<_>>();
        let mut derivatives: Vec<(u32, Vec<u32>)> = self
            .derivatives
            .iter()
            .map(|(d, (_, l))| (reference(d), deps(l)))
            .collect();
        derivatives.sort_by_key(|(r, _)| *r);
        let mut initial_unknowns: Vec<(u32, Vec<u32>)> = self
            .dependencies
            .iter()
            .map(|(v, l)| (reference(v), deps(l)))
            .collect();
        initial_unknowns.sort_by_key(|(r, _)| *r);
        Ok(Description {
            version: self.version,
            model_name: self.model_identifier.clone(),
            token: self.token.clone(),
            cosimulation: self.cosimulation,
            model_exchange: self.model_exchange,
            units: self.units.clone(),
            variables,
            outputs,
            derivatives,
            initial_unknowns,
        })
    }

    /// `ExportModelDescription`: the text of `modelDescription.xml`.
    pub fn to_xml(&self) -> Result<String, String> {
        Ok(write::xml(&self.description()?))
    }
}

/// `GetStartValAsString`: `std::to_string` in FMI 2, `ostream <<` in FMI 3.
fn start_text(version: Version, value: &Value) -> String {
    match (version, value) {
        (Version::Fmi2, Value::Real(x)) => crate::cxx_text::fixed_point(*x, 6),
        (Version::Fmi3, Value::Real(x)) => crate::cxx_text::stream(*x),
        (_, Value::Integer(i)) => i.to_string(),
        (_, Value::Boolean(b)) => u8::from(*b).to_string(),
        (_, Value::Text(s)) => s.clone(),
    }
}

impl Description {
    /// Read a `modelDescription.xml` of either standard, as `FmuUnit` does.
    /// Refuses text above [MAX_TEXT], more than [MAX_VARIABLES] variables,
    /// unknown types and attribute values, and references to missing variables.
    pub fn parse(text: &str) -> Result<Self, String> {
        write::parse(text)
    }

    /// `ExportModelDescription` text of this description.
    pub fn to_xml(&self) -> String {
        write::xml(self)
    }
}

/// Most lines of a program of [exporter_from_program].
pub const MAX_EXPORT_LINES: usize = 100_000;

/// Build a model description from a line program, for hosts that cannot hold an
/// [`Exporter`], such as the Wasm module. Fields are separated by tabs. The first line
/// is `exporter version(2|3) model_identifier token cosim(0|1) modex(0|1)
/// compiled_quirks(0|1)`; then `add name type(real|integer|boolean|string) value unit
/// description causality variability initial` (`AddFmuVariable`; an empty initial is the
/// default), `family kind(vec|quat|csys|framemoving) name values unit unit_dt description
/// causality variability initial` (the values separated by spaces), `derivative name
/// state dependencies` (`addDerivative`) and `dependencies name dependencies`
/// (`addDependencies`), the dependencies separated by spaces. Returns the canonical rows
/// of [`Description::rows_text`], or the message of the first refusal (a malformed line,
/// a refused variable or declaration, more than [`MAX_TEXT`] bytes or
/// [`MAX_EXPORT_LINES`] lines).
pub fn exporter_from_program(program: &str) -> Result<String, String> {
    if program.len() > MAX_TEXT || program.lines().nth(MAX_EXPORT_LINES).is_some() {
        return Err("program above the limits".into());
    }
    let bad = |line: &str| format!("malformed line: {line}");
    let mut lines = program.lines();
    let first = lines.next().unwrap_or_default();
    let flag = |s: &str| match s {
        "0" => Some(false),
        "1" => Some(true),
        _ => None,
    };
    let mut e = match first.split('\t').collect::<Vec<_>>().as_slice() {
        ["exporter", version, model, token, cosim, modex, quirks] => {
            let version = match *version {
                "2" => Version::Fmi2,
                "3" => Version::Fmi3,
                _ => return Err(bad(first)),
            };
            let (Some(c), Some(m), Some(q)) = (flag(cosim), flag(modex), flag(quirks)) else {
                return Err(bad(first));
            };
            let mut e = Exporter::new(version, model, token, c, m);
            e.compiled_quirks = q;
            e
        }
        _ => return Err(bad(first)),
    };
    let initial = |s: &str| -> Result<Option<Initial>, ()> {
        if s.is_empty() {
            Ok(None)
        } else {
            Initial::parse(s).map(Some).ok_or(())
        }
    };
    for line in lines {
        let f: Vec<&str> = line.split('\t').collect();
        let list =
            |s: &str| -> Vec<String> { s.split_ascii_whitespace().map(str::to_owned).collect() };
        match f.as_slice() {
            ["add", name, ty, value, unit, description, causality, variability, init] => {
                let value = match *ty {
                    "real" => value
                        .parse()
                        .ok()
                        .filter(|x: &f64| x.is_finite())
                        .map(Value::Real),
                    "integer" => value.parse().ok().map(Value::Integer),
                    "boolean" => flag(value).map(Value::Boolean),
                    "string" => Some(Value::Text((*value).to_owned())),
                    _ => None,
                };
                let (Some(value), Some(c), Some(v), Ok(i)) = (
                    value,
                    Causality::parse(causality),
                    Variability::parse(variability),
                    initial(init),
                ) else {
                    return Err(bad(line));
                };
                e.add(name, value, unit, description, c, v, i)?;
            }
            ["family", kind, name, values, unit, unit_dt, description, causality, variability, init] =>
            {
                let x: Option<Vec<f64>> = values
                    .split_ascii_whitespace()
                    .map(|s| s.parse().ok().filter(|x: &f64| x.is_finite()))
                    .collect();
                let x = x.ok_or_else(|| bad(line))?;
                let v3 = |a: &[f64]| [a[0], a[1], a[2]];
                let v4 = |a: &[f64]| [a[0], a[1], a[2], a[3]];
                let family = match (*kind, x.len()) {
                    ("vec", 3) => Family::Vector(v3(&x)),
                    ("quat", 4) => Family::Quaternion(v4(&x)),
                    ("csys", 7) => Family::Coordsys(v3(&x), v4(&x[3..])),
                    ("framemoving", 14) => {
                        Family::FrameMoving(v3(&x), v4(&x[3..]), v3(&x[7..]), v4(&x[10..]))
                    }
                    _ => return Err(bad(line)),
                };
                let (Some(c), Some(v), Ok(i)) = (
                    Causality::parse(causality),
                    Variability::parse(variability),
                    initial(init),
                ) else {
                    return Err(bad(line));
                };
                e.add_family(&family, name, unit, unit_dt, description, c, v, i)?;
            }
            ["derivative", name, state, deps] => {
                let deps = list(deps);
                let refs: Vec<&str> = deps.iter().map(String::as_str).collect();
                e.declare_derivative(name, state, &refs)?;
            }
            ["dependencies", name, deps] => {
                let deps = list(deps);
                let refs: Vec<&str> = deps.iter().map(String::as_str).collect();
                e.declare_dependencies(name, &refs)?;
            }
            _ => return Err(bad(line)),
        }
    }
    Ok(e.description()?.rows_text())
}
